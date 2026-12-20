//! `picod3tn-esp32c5` — `no_std` DTN Bundle Protocol Agent (BPA) node on ESP32-C5
//! using `libpicod3tn`, `hardy-ltp`, and ESP-NOW.

#![no_std]
#![no_main]

extern crate alloc;

mod bpa;
mod button;
mod health;
mod led;
mod ltp;
mod radio;
mod rng;
mod senml;
mod spool;

use core::hint::black_box;

use embassy_executor::Spawner;
use embassy_futures::join::{join3, join4, join5};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Input, InputConfig, Output, OutputConfig, Pull};
use esp_hal::peripherals::TIMG0;
use esp_hal::rng::Rng;
use esp_hal::timer::timg::{MwdtStage, TimerGroup, Wdt};
use esp_println::println;

use crate::bpa::{
    DESKTOP_ENGINE_ADDR, DESKTOP_ENGINE_ID, DESKTOP_NODE_NUMBER, ECHO_SERVICE_NAME,
    ECHO_SERVICE_NUMBER, LOCAL_DTN_NODE_NAME, LOCAL_NODE_NUMBER, LTP_CLA_ID, dtn_eid, ipn_eid,
};
use crate::button::{
    BUTTON_B_SERVICE_NAME, BatteryMonitor, CHAT_DEST_NODE_NAME, CHAT_DEST_SERVICE_NAME,
};
use crate::health::HealthState;
use crate::led::{
    D1_LED_SERVICE_NAME, D1_LED_SERVICE_NUMBER, Polarity, USER_LED_SERVICE_NAME,
    USER_LED_SERVICE_NUMBER,
};
use crate::ltp::{InboundBlock, LOCAL_ENGINE_ID, OutboundBlock};
use crate::radio::{BAND_LABEL, DEFAULT_CHANNEL, MAX_TX_POWER_QDBM, PHY_RATE_LABEL};
use crate::senml::{
    SENML_DEST_NODE_NAME, SENML_DEST_SERVICE_NAME, SENML_MAX_STORED_BUNDLES, SENML_SRC_SERVICE_NAME,
};
use crate::spool::EmbassySpool;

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

    let mut entropy = [0u8; 16];
    getrandom::getrandom(&mut entropy).expect("getrandom v0.2 failed");
    getrandom04::fill(&mut entropy).expect("getrandom v0.4 failed");
    let _ = black_box(entropy);

    let user_led_pin = Output::new(
        peripherals.GPIO27,
        Polarity::ActiveLow.off_level(),
        OutputConfig::default(),
    );
    let d1_led_pin = Output::new(
        peripherals.GPIO0,
        Polarity::ActiveHigh.off_level(),
        OutputConfig::default(),
    );
    let button_b = Input::new(
        peripherals.GPIO28,
        InputConfig::default().with_pull(Pull::Up),
    );
    let battery: Mutex<CriticalSectionRawMutex, BatteryMonitor<'_>> = Mutex::new(
        BatteryMonitor::new(peripherals.ADC1, peripherals.GPIO6, peripherals.GPIO26),
    );

    let mut radio = radio::init_esp_now(peripherals.WIFI);
    // Sample hardware TRNG after Wi-Fi/RF init so the RNG has real analog entropy.
    let rng = Rng::new();
    let initial_session = u64::from(rng.random()).max(1);
    let initial_bundle_seq = u64::from(rng.random());
    let local_nodes = [
        ipn_eid(LOCAL_NODE_NUMBER, 0),
        dtn_eid(LOCAL_DTN_NODE_NAME, ""),
    ];
    let echo_eids = [
        ipn_eid(LOCAL_NODE_NUMBER, ECHO_SERVICE_NUMBER),
        dtn_eid(LOCAL_DTN_NODE_NAME, ECHO_SERVICE_NAME),
    ];
    let user_led_eids = [
        ipn_eid(LOCAL_NODE_NUMBER, USER_LED_SERVICE_NUMBER),
        dtn_eid(LOCAL_DTN_NODE_NAME, USER_LED_SERVICE_NAME),
    ];
    let d1_led_eids = [
        ipn_eid(LOCAL_NODE_NUMBER, D1_LED_SERVICE_NUMBER),
        dtn_eid(LOCAL_DTN_NODE_NAME, D1_LED_SERVICE_NAME),
    ];
    let local_endpoints = [
        echo_eids[0].clone(),
        echo_eids[1].clone(),
        user_led_eids[0].clone(),
        user_led_eids[1].clone(),
        d1_led_eids[0].clone(),
        d1_led_eids[1].clone(),
    ];
    let button_src = dtn_eid(LOCAL_DTN_NODE_NAME, BUTTON_B_SERVICE_NAME);
    let chat_dest = dtn_eid(CHAT_DEST_NODE_NAME, CHAT_DEST_SERVICE_NAME);
    let senml_src = dtn_eid(LOCAL_DTN_NODE_NAME, SENML_SRC_SERVICE_NAME);
    let senml_dest = dtn_eid(SENML_DEST_NODE_NAME, SENML_DEST_SERVICE_NAME);
    let desktop_eid = ipn_eid(DESKTOP_NODE_NUMBER, 0);
    let spool =
        EmbassySpool::new_with_reserved(8, SENML_MAX_STORED_BUNDLES, 32 * 1024, initial_bundle_seq);
    let health = HealthState::new();

    println!(
        "picod3tn-esp32c5 Phase 4 up: band={} ch={} rate={} pwr={}.{:02}dBm engine_id={} initial_seq={} nodes=[{}, {}] senml={}->{}",
        BAND_LABEL,
        DEFAULT_CHANNEL,
        PHY_RATE_LABEL,
        MAX_TX_POWER_QDBM / 4,
        (MAX_TX_POWER_QDBM % 4) * 25,
        LOCAL_ENGINE_ID,
        initial_bundle_seq,
        local_nodes[0],
        local_nodes[1],
        senml_src,
        senml_dest,
    );

    let ltp_fut = ltp::run_driver(
        ltp::default_engine_config(LOCAL_ENGINE_ID, initial_session),
        &mut radio.sender,
        &mut radio.receiver,
        &INBOUND_BLOCKS,
        &OUTBOUND_BLOCKS,
        &health,
    );

    let wdt_fut = async {
        loop {
            wdt0.feed();
            Timer::after(Duration::from_secs(2)).await;
        }
    };

    let cla_and_wdt = join4(
        ltp_fut,
        bpa::ltp_cla_rx(&spool, &INBOUND_BLOCKS),
        bpa::ltp_cla_tx(&spool, &OUTBOUND_BLOCKS, DESKTOP_ENGINE_ID),
        wdt_fut,
    );

    let bpa_core = join3(
        bpa::dispatcher(&spool, &local_nodes, &local_endpoints),
        bpa::static_router(&spool, desktop_eid),
        bpa::static_forwarder(&spool, LTP_CLA_ID, DESKTOP_ENGINE_ADDR),
    );

    let app_endpoints = join5(
        bpa::echo_endpoint(&spool, &echo_eids),
        led::led_endpoint(
            &spool,
            &user_led_eids,
            user_led_pin,
            Polarity::ActiveLow,
            "user-led",
            health.user_led_slot(),
        ),
        led::led_endpoint(
            &spool,
            &d1_led_eids,
            d1_led_pin,
            Polarity::ActiveHigh,
            "d1-led",
            health.d1_led_slot(),
        ),
        button::button_b_task(&spool, &health, button_b, &battery, button_src, chat_dest),
        senml::senml_task(&spool, &health, &battery, senml_src, senml_dest),
    );

    join3(cla_and_wdt, bpa_core, app_endpoints).await;
}
