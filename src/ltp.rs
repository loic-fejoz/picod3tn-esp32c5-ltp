//! `no_std` Embassy driver around `hardy_ltp::engine::Engine` over ESP-NOW.

use alloc::vec::Vec;
use core::future::pending;

use bytes::Bytes;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Timer};
use esp_println::println;
use esp_radio::esp_now::{BROADCAST_ADDRESS, EspNowReceiver, EspNowSender, ReceivedData};
use hardy_ltp::engine::{Engine, EngineConfig, Notice};
use hardy_ltp::types::EngineId;

use crate::health::HealthState;
use crate::radio::MAX_ESPNOW_PDU_LEN;

/// BPv7 client service ID used by `dtnpm-cla-ltp-kiss`.
pub const LTP_CLIENT_SERVICE_BPV7: u64 = 1;

/// Local LTP engine ID for this ESP32-C5 node.
pub const LOCAL_ENGINE_ID: u64 = 2;

/// Maximum LTP data payload per segment (leaves 50 B headroom inside `MAX_ESPNOW_PDU_LEN = 250`).
pub const MAX_LTP_SEGMENT_PAYLOAD_LEN: usize = 200;

/// Maximum LTP block / red-part size in bytes (bounded for 128 KB internal SRAM).
pub const MAX_LTP_BLOCK_SIZE: u64 = 16 * 1024;

/// Maximum concurrent receive sessions.
pub const MAX_RECV_SESSIONS: usize = 2;

/// Maximum concurrent outbound send sessions.
pub const MAX_SEND_SESSIONS: usize = 2;

/// Pacing delay between consecutive outbound ESP-NOW segments to avoid TX buffer overrun.
pub const TX_SEGMENT_PACING: Duration = Duration::from_millis(5);

/// Reassembled inbound block delivered by the LTP engine to the local BPA / app.
pub struct InboundBlock {
    pub source: EngineId,
    pub client_service: u64,
    pub data: Vec<u8>,
}

/// Outbound block queued by the local BPA / app for LTP transmission.
pub struct OutboundBlock {
    pub destination: EngineId,
    pub client_service: u64,
    pub data: Vec<u8>,
}

/// Build a bounded `EngineConfig` tuned for ESP32-C5 + ESP-NOW.
pub fn default_engine_config(local_engine_id: u64, initial_session_number: u64) -> EngineConfig {
    EngineConfig {
        engine_id: EngineId(local_engine_id),
        initial_session_number: initial_session_number.max(1),
        max_segment_payload_len: MAX_LTP_SEGMENT_PAYLOAD_LEN,
        max_block_size: MAX_LTP_BLOCK_SIZE,
        max_recv_sessions: MAX_RECV_SESSIONS,
        max_reports_per_session: 8,
        max_claims_per_report: 20,
        rtt_micros: 200_000,
        ack_margin_micros: 500_000,
        checkpoint_rtx_limit: 5,
        report_rtx_limit: 5,
        cancel_rtx_limit: 5,
        session_inactivity_timeout_micros: 30_000_000,
        allowed_client_services: Some(alloc::vec![LTP_CLIENT_SERVICE_BPV7]),
        ..EngineConfig::default()
    }
}

fn handle_rx_frame(engine: &mut Engine, rx_data: &ReceivedData, health: &HealthState) {
    let data = rx_data.data();
    if !data.is_empty() && data.len() <= MAX_ESPNOW_PDU_LEN {
        health.record_rx(rx_data.info.rx_control.rssi as i8);
        let now_us = Instant::now().as_micros();
        if let Err(err) = engine.handle_incoming_segment(EngineId(0), data, now_us) {
            println!("LTP RX segment parse error (len={}): {err}", data.len());
        }
    }
}

fn deliver_inbound<const N_IN: usize>(
    inbound: &Channel<CriticalSectionRawMutex, InboundBlock, N_IN>,
    block: InboundBlock,
) {
    if block.data.is_empty() {
        return;
    }
    if inbound.try_send(block).is_err() {
        println!("LTP inbound channel full, dropping block");
    }
}

fn drain_notices<const N_IN: usize>(
    engine: &mut Engine,
    inbound: &Channel<CriticalSectionRawMutex, InboundBlock, N_IN>,
) {
    while let Some(notice) = engine.poll_notice() {
        match notice {
            Notice::RedPartReceived {
                session,
                source,
                client_service,
                data,
                eob,
            } => {
                println!(
                    "LTP RX red part: session={} source={} len={} eob={}",
                    session.number,
                    source.0,
                    data.len(),
                    eob
                );
                deliver_inbound(
                    inbound,
                    InboundBlock {
                        source,
                        client_service,
                        data,
                    },
                );
            }
            Notice::GreenSegmentArrived {
                session,
                source,
                offset,
                data,
                eob,
            } => {
                if offset == 0 && eob {
                    println!(
                        "LTP RX green block: session={} source={} len={}",
                        session.number,
                        source.0,
                        data.len()
                    );
                    deliver_inbound(
                        inbound,
                        InboundBlock {
                            source,
                            client_service: LTP_CLIENT_SERVICE_BPV7,
                            data,
                        },
                    );
                } else {
                    println!(
                        "LTP RX partial green segment ignored: session={} offset={} len={} eob={}",
                        session.number,
                        offset,
                        data.len(),
                        eob
                    );
                }
            }
            Notice::TransmissionSessionCompleted { session } => {
                println!("LTP TX session {} completed", session.number);
            }
            Notice::TransmissionSessionCancelled { session, reason } => {
                println!("LTP TX session {} cancelled: {reason:?}", session.number);
            }
        }
    }
}

async fn pace_with_rx<const N_IN: usize>(
    engine: &mut Engine,
    receiver: &mut EspNowReceiver,
    inbound: &Channel<CriticalSectionRawMutex, InboundBlock, N_IN>,
    health: &HealthState,
) {
    let deadline = Instant::now() + TX_SEGMENT_PACING;
    while let Either::First(rx_data) = select(receiver.receive_async(), Timer::at(deadline)).await {
        handle_rx_frame(engine, &rx_data, health);
        drain_notices(engine, inbound);
    }
}

async fn drain_outputs<const N_IN: usize>(
    engine: &mut Engine,
    sender: &mut EspNowSender,
    receiver: &mut EspNowReceiver,
    inbound: &Channel<CriticalSectionRawMutex, InboundBlock, N_IN>,
    health: &HealthState,
) {
    let mut first = true;
    while let Some((_peer, seg)) = engine.poll_output() {
        if seg.len() > MAX_ESPNOW_PDU_LEN {
            println!(
                "LTP TX segment oversized ({} > {}), dropping",
                seg.len(),
                MAX_ESPNOW_PDU_LEN
            );
            continue;
        }
        if !first {
            pace_with_rx(engine, receiver, inbound, health).await;
        }
        first = false;
        match sender.send_async(&BROADCAST_ADDRESS, &seg).await {
            Ok(()) => health.record_tx(),
            Err(err) => println!("LTP ESP-NOW TX error: {err:?}"),
        }
    }
}

/// Run the sans-I/O `hardy_ltp::engine::Engine` event loop over ESP-NOW.
pub async fn run_driver<const N_IN: usize, const N_OUT: usize>(
    config: EngineConfig,
    sender: &mut EspNowSender,
    receiver: &mut EspNowReceiver,
    inbound: &Channel<CriticalSectionRawMutex, InboundBlock, N_IN>,
    outbound: &Channel<CriticalSectionRawMutex, OutboundBlock, N_OUT>,
    health: &HealthState,
) -> ! {
    let mut engine = Engine::new(config);
    println!(
        "LTP driver started (engine_id={}, initial_session={})",
        engine.engine_id().0,
        engine.config().initial_session_number
    );

    loop {
        let timer_fut = async {
            match engine.next_timer_deadline() {
                Some(deadline_us) => Timer::at(Instant::from_micros(deadline_us)).await,
                None => pending::<()>().await,
            }
        };

        let can_send = engine.active_send_sessions() < MAX_SEND_SESSIONS;
        let outbound_fut = async {
            if can_send {
                outbound.receive().await
            } else {
                pending::<OutboundBlock>().await
            }
        };

        match select3(receiver.receive_async(), outbound_fut, timer_fut).await {
            Either3::First(rx_data) => {
                handle_rx_frame(&mut engine, &rx_data, health);
            }
            Either3::Second(block) => {
                if block.data.is_empty() {
                    println!("LTP TX ignoring empty outbound block");
                } else {
                    let now_us = Instant::now().as_micros();
                    let red_len = block.data.len() as u64;
                    if let Err(err) = engine.request_transmission(
                        block.destination,
                        block.client_service,
                        Bytes::from(block.data),
                        red_len,
                        now_us,
                    ) {
                        println!("LTP TX request error: {err}");
                    }
                }
            }
            Either3::Third(()) => {
                let now_us = Instant::now().as_micros();
                engine.handle_timer_tick(now_us);
            }
        }

        drain_notices(&mut engine, inbound);
        drain_outputs(&mut engine, sender, receiver, inbound, health).await;
        health.set_ltp_sessions(engine.active_send_sessions(), engine.active_recv_sessions());
    }
}
