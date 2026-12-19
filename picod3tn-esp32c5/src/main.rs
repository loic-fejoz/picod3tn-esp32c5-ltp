//! `picod3tn-esp32c5` — `no_std` DTN Bundle Protocol Agent (BPA) node on ESP32-C5
//! using `libpicod3tn`, `hardy-ltp`, and ESP-NOW.

#![no_std]
#![no_main]

extern crate alloc;

mod radio;
mod rng;

use core::fmt::{self, Write as _};
use core::hint::black_box;

use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::peripherals::TIMG0;
use esp_hal::timer::timg::{MwdtStage, TimerGroup, Wdt};
use esp_println::println;
use esp_radio::esp_now::BROADCAST_ADDRESS;
use hardy_ltp::engine::{Engine, EngineConfig};
use libpicod3tn::exports::bpv7::eid::Eid;
use libpicod3tn::time::DtnTime;

use crate::radio::{
    BAND_LABEL, DEFAULT_CHANNEL, MAX_ESPNOW_PDU_LEN, MAX_TX_POWER_QDBM, PHY_RATE_LABEL,
};

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    println!("PANIC: {info}");
    esp_hal::system::software_reset();
}

#[derive(Clone)]
struct RawFrame {
    data: [u8; MAX_ESPNOW_PDU_LEN],
    len: usize,
}

impl RawFrame {
    const fn new() -> Self {
        Self {
            data: [0u8; MAX_ESPNOW_PDU_LEN],
            len: 0,
        }
    }
}

struct MacDisplay([u8; 6]);

impl fmt::Display for MacDisplay {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [a, b, c, d, e, g] = self.0;
        write!(f, "{a:02x}:{b:02x}:{c:02x}:{d:02x}:{e:02x}:{g:02x}")
    }
}

struct BufWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> BufWriter<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }
}

impl fmt::Write for BufWriter<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let bytes = s.as_bytes();
        let avail = self.buf.len().saturating_sub(self.pos);
        if bytes.len() > avail {
            return Err(fmt::Error);
        }
        self.buf[self.pos..self.pos + bytes.len()].copy_from_slice(bytes);
        self.pos += bytes.len();
        Ok(())
    }
}

static TX_QUEUE: Channel<CriticalSectionRawMutex, RawFrame, 8> = Channel::new();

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

    // Phase 0 compilation & link proof: exercise libpicod3tn, hardy-bpv7, hardy-ltp, and both RNGs.
    let _ = black_box(DtnTime::MIN);
    let _ = black_box(Eid::LocalNode);
    let _engine = black_box(Engine::new(EngineConfig::default()));

    let mut entropy = [0u8; 16];
    getrandom::getrandom(&mut entropy).expect("getrandom v0.2 failed");
    getrandom04::fill(&mut entropy).expect("getrandom v0.4 failed");
    let _ = black_box(entropy);

    let mut radio = radio::init_esp_now(peripherals.WIFI);
    println!(
        "picod3tn-esp32c5 Phase 1 up: band={} ch={} rate={} pwr={}.{:02}dBm",
        BAND_LABEL,
        DEFAULT_CHANNEL,
        PHY_RATE_LABEL,
        MAX_TX_POWER_QDBM / 4,
        (MAX_TX_POWER_QDBM % 4) * 25,
    );

    let tx_fut = async {
        const PING_INTERVAL: Duration = Duration::from_secs(2);
        let mut seq: u32 = 0;
        let mut next_ping = Instant::now() + PING_INTERVAL;

        loop {
            match select(TX_QUEUE.receive(), Timer::at(next_ping)).await {
                Either::First(frame) => {
                    let res = radio
                        .sender
                        .send_async(&BROADCAST_ADDRESS, &frame.data[..frame.len])
                        .await;
                    println!("ESP-NOW TX echo len={} ok={}", frame.len, res.is_ok());
                }
                Either::Second(()) => {
                    next_ping = Instant::now() + PING_INTERVAL;
                    seq = seq.wrapping_add(1);
                    let mut buf = [0u8; 64];
                    let mut w = BufWriter::new(&mut buf);
                    if write!(w, "PICOD3TN-ESP32C5 PING #{seq}").is_ok() {
                        let len = w.pos;
                        let res = radio
                            .sender
                            .send_async(&BROADCAST_ADDRESS, &buf[..len])
                            .await;
                        println!("ESP-NOW TX ping #{seq} len={} ok={}", len, res.is_ok());
                    }
                }
            }
        }
    };

    let rx_fut = async {
        loop {
            let rx_data = radio.receiver.receive_async().await;
            let data = rx_data.data();
            let src = MacDisplay(rx_data.info.src_address);
            let rssi = rx_data.info.rx_control.rssi;
            if let Ok(text) = core::str::from_utf8(data) {
                println!(
                    "ESP-NOW RX from {src} rssi={rssi} len={} text={text:?}",
                    data.len()
                );
            } else {
                println!(
                    "ESP-NOW RX from {src} rssi={rssi} len={} (binary)",
                    data.len()
                );
            }

            if !data.is_empty()
                && data.len() <= MAX_ESPNOW_PDU_LEN
                && !data.starts_with(b"ECHO:")
                && !data.starts_with(b"PICOD3TN-ESP32C5 PING")
            {
                const PREFIX: &[u8] = b"ECHO:";
                let copy_len = data.len().min(MAX_ESPNOW_PDU_LEN - PREFIX.len());
                let mut reply = RawFrame::new();
                reply.data[..PREFIX.len()].copy_from_slice(PREFIX);
                reply.data[PREFIX.len()..PREFIX.len() + copy_len]
                    .copy_from_slice(&data[..copy_len]);
                reply.len = PREFIX.len() + copy_len;
                if TX_QUEUE.try_send(reply).is_err() {
                    println!("ESP-NOW TX queue full, dropping echo");
                }
            }
        }
    };

    let wdt_fut = async {
        loop {
            wdt0.feed();
            Timer::after(Duration::from_secs(2)).await;
        }
    };

    join3(tx_fut, rx_fut, wdt_fut).await;
}
