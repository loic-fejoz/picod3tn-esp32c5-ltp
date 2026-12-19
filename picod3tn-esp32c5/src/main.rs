//! `picod3tn-esp32c5` — `no_std` DTN Bundle Protocol Agent (BPA) node on ESP32-C5
//! using `libpicod3tn`, `hardy-ltp`, and ESP-NOW.

#![no_std]
#![no_main]

extern crate alloc;

mod rng;

use core::hint::black_box;

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::{MwdtStage, TimerGroup};
use hardy_ltp::engine::{Engine, EngineConfig};
use libpicod3tn::exports::bpv7::eid::Eid;
use libpicod3tn::time::DtnTime;

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    esp_hal::system::software_reset();
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(size: 128 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let mut wdt0 = timg0.wdt;
    wdt0.set_timeout(
        MwdtStage::Stage0,
        esp_hal::time::Duration::from_millis(8_000),
    );
    wdt0.enable();
    // esp-hal 1.2.3 omits `esp32c5` from `wdt_conf_update_en` in `Wdt::set_timeout` /
    // `set_wdt_enabled`, leaving the bootloader's ~550 ms flashboot WDT active until latched.
    {
        let tg0 = esp_hal::peripherals::TIMG0::regs();
        tg0.wdtwprotect()
            .write(|w| unsafe { w.wdt_wkey().bits(0x50D8_3AA1) });
        tg0.wdtconfig0()
            .modify(|_, w| w.wdt_conf_update_en().set_bit());
        tg0.wdtwprotect().write(|w| unsafe { w.wdt_wkey().bits(0) });
    }
    wdt0.feed();

    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    // Phase 0 compilation & link proof: exercise libpicod3tn, hardy-bpv7, hardy-ltp, and both RNGs.
    let _ = black_box(DtnTime::MIN);
    let _ = black_box(Eid::LocalNode);
    let _engine = black_box(Engine::new(EngineConfig::default()));

    let mut entropy = [0u8; 16];
    getrandom::getrandom(&mut entropy).expect("getrandom v0.2 failed");
    getrandom04::fill(&mut entropy).expect("getrandom v0.4 failed");
    let _ = black_box(entropy);

    loop {
        wdt0.feed();
        Timer::after(Duration::from_secs(1)).await;
    }
}
