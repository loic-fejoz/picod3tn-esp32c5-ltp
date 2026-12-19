//! `picod3tn-esp32c5` — `no_std` DTN Bundle Protocol Agent (BPA) node on ESP32-C5
//! using `libpicod3tn`, `hardy-ltp`, and ESP-NOW.

#![no_std]
#![no_main]

extern crate alloc;

mod ltp;
mod radio;
mod rng;

use core::hint::black_box;

use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::peripherals::TIMG0;
use esp_hal::timer::timg::{MwdtStage, TimerGroup, Wdt};
use esp_println::println;
use libpicod3tn::exports::bpv7::eid::Eid;
use libpicod3tn::time::DtnTime;

use crate::ltp::{InboundBlock, LOCAL_ENGINE_ID, OutboundBlock};
use crate::radio::{BAND_LABEL, DEFAULT_CHANNEL, MAX_TX_POWER_QDBM, PHY_RATE_LABEL};

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    println!("PANIC: {info}");
    esp_hal::system::software_reset();
}

static INBOUND_BLOCKS: Channel<CriticalSectionRawMutex, InboundBlock, 2> = Channel::new();
static OUTBOUND_BLOCKS: Channel<CriticalSectionRawMutex, OutboundBlock, 2> = Channel::new();

fn init_watchdog(wdt0: &mut Wdt<TIMG0<'static>>) {
    wdt0.set_timeout(
        MwdtStage::Stage0,
        esp_hal::time::Duration::from_millis(8_000),
    );
    wdt0.enable();
    // esp-hal 1.2.3 omits `esp32c5` from `wdt_conf_update_en` in `Wdt::set_timeout` /
    // `set_wdt_enabled`, leaving the bootloader's ~550 ms flashboot WDT active until latched.
    let tg0 = TIMG0::regs();
    // SAFETY: `0x50D8_3AA1` is the documented TIMG0 WDT write-protect unlock key on ESP32-C5;
    // unlocking, latching `wdt_conf_update_en`, and re-locking (`0`) occurs before tasks start.
    tg0.wdtwprotect()
        .write(|w| unsafe { w.wdt_wkey().bits(0x50D8_3AA1) });
    tg0.wdtconfig0()
        .modify(|_, w| w.wdt_conf_update_en().set_bit());
    // SAFETY: `0` re-enables TIMG0 WDT write protection.
    tg0.wdtwprotect().write(|w| unsafe { w.wdt_wkey().bits(0) });
    wdt0.feed();
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(size: 128 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let mut wdt0 = timg0.wdt;
    init_watchdog(&mut wdt0);

    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    // Phase 0 compilation & link proof: exercise libpicod3tn, hardy-bpv7, and both RNGs.
    let _ = black_box(DtnTime::MIN);
    let _ = black_box(Eid::LocalNode);

    let mut entropy = [0u8; 16];
    getrandom::getrandom(&mut entropy).expect("getrandom v0.2 failed");
    getrandom04::fill(&mut entropy).expect("getrandom v0.4 failed");
    let _ = black_box(entropy);

    let mut radio = radio::init_esp_now(peripherals.WIFI);
    println!(
        "picod3tn-esp32c5 Phase 2 up: band={} ch={} rate={} pwr={}.{:02}dBm engine_id={}",
        BAND_LABEL,
        DEFAULT_CHANNEL,
        PHY_RATE_LABEL,
        MAX_TX_POWER_QDBM / 4,
        (MAX_TX_POWER_QDBM % 4) * 25,
        LOCAL_ENGINE_ID,
    );

    let ltp_fut = ltp::run_driver(
        ltp::default_engine_config(LOCAL_ENGINE_ID),
        &mut radio.sender,
        &mut radio.receiver,
        &INBOUND_BLOCKS,
        &OUTBOUND_BLOCKS,
    );

    let echo_fut = async {
        loop {
            let block = INBOUND_BLOCKS.receive().await;
            println!(
                "LTP echo: received {} bytes from engine {}",
                block.data.len(),
                block.source.0
            );
            OUTBOUND_BLOCKS
                .send(OutboundBlock {
                    destination: block.source,
                    client_service: block.client_service,
                    data: block.data,
                })
                .await;
        }
    };

    let wdt_fut = async {
        loop {
            wdt0.feed();
            Timer::after(Duration::from_secs(2)).await;
        }
    };

    join3(ltp_fut, echo_fut, wdt_fut).await;
}
