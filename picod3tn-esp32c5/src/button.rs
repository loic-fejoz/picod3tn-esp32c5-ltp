//! Phase 4 Button B (`GPIO28`) health telemetry task and XIAO ESP32-C5 battery ADC monitor.

use alloc::string::String;
use core::fmt::Write as _;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::Blocking;
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcConfig, AdcPin, Attenuation};
use esp_hal::gpio::{Input, Level, Output, OutputConfig};
use esp_hal::peripherals::{ADC1, GPIO6, GPIO26};
use esp_println::println;
use libpicod3tn::exports::bpv7::builder::Builder;
use libpicod3tn::exports::bpv7::eid::Eid;
use libpicod3tn::spool::FullBundle;

use crate::bpa::DEFAULT_BUNDLE_LIFETIME;
use crate::health::HealthState;
use crate::radio::{BAND_LABEL, DEFAULT_CHANNEL, MAX_TX_POWER_QDBM, PHY_RATE_LABEL};
use crate::spool::EmbassySpool;

/// Local service name for Button B (`dtn://esp32c5/b-button`).
pub const BUTTON_B_SERVICE_NAME: &str = "b-button";

/// Destination node name for health chat messages (`dtn://f4jxq-2/chat`).
pub const CHAT_DEST_NODE_NAME: &str = "f4jxq-2";

/// Destination service name for health chat messages.
pub const CHAT_DEST_SERVICE_NAME: &str = "chat";

const DEBOUNCE: Duration = Duration::from_millis(50);
const ADC_SETTLE: Duration = Duration::from_millis(2);
const ADC_SAMPLES: u32 = 16;
const MAX_ADC_POLLS: u32 = 10_000;

/// XIAO ESP32-C5 battery voltage monitor (`GPIO6` ADC1 + `GPIO26` 1:2 divider enable).
pub struct BatteryMonitor<'d> {
    adc: Adc<'d, ADC1<'d>, Blocking>,
    pin: AdcPin<GPIO6<'d>, ADC1<'d>, AdcCalCurve<ADC1<'d>>>,
    enable: Output<'d>,
}

impl<'d> BatteryMonitor<'d> {
    /// Configure `ADC1` on `GPIO6` (11 dB attenuation, curve-calibrated) and `GPIO26` load-switch enable.
    pub fn new(adc1: ADC1<'d>, sense_pin: GPIO6<'d>, enable_pin: GPIO26<'d>) -> Self {
        let mut cfg = AdcConfig::new();
        let pin = cfg
            .enable_pin_with_cal::<GPIO6<'d>, AdcCalCurve<ADC1<'d>>>(sense_pin, Attenuation::_11dB);
        let adc = Adc::new(adc1, cfg);
        let enable = Output::new(enable_pin, Level::Low, OutputConfig::default());
        Self { adc, pin, enable }
    }

    /// Sample battery voltage in millivolts (averaged over 16 readings, scaled by 2x for the 1:2 divider).
    ///
    /// Returns `None` if an ADC conversion times out; always disables the divider before returning.
    pub async fn read_mv(&mut self) -> Option<u32> {
        self.enable.set_high();
        Timer::after(ADC_SETTLE).await;

        let mut sum_mv: u32 = 0;
        let mut ok = true;
        for _ in 0..ADC_SAMPLES {
            let mut polls = 0u32;
            let sample = loop {
                if let Ok(v) = self.adc.read_oneshot(&mut self.pin) {
                    break Some(v);
                }
                polls += 1;
                if polls >= MAX_ADC_POLLS {
                    break None;
                }
                core::hint::spin_loop();
            };
            let Some(v) = sample else {
                ok = false;
                break;
            };
            sum_mv = sum_mv.saturating_add(u32::from(v));
        }

        self.enable.set_low();
        ok.then_some((sum_mv * 2) / ADC_SAMPLES)
    }
}

fn lipo_percent(mv: u32) -> u8 {
    if mv <= 3_000 {
        0
    } else if mv >= 4_200 {
        100
    } else {
        ((mv - 3_000) * 100 / 1_200) as u8
    }
}

fn format_health_report(
    health: &HealthState,
    spool: &EmbassySpool,
    press_count: u32,
    batt_mv: Option<u32>,
) -> String {
    let uptime_s = Instant::now().as_secs();
    let mins = uptime_s / 60;
    let secs = uptime_s % 60;

    let heap_used = esp_alloc::HEAP.used();
    let heap_free = esp_alloc::HEAP.free();
    let sp = spool.stats();
    let (ltp_tx, ltp_rx) = health.active_ltp_sessions();
    let user_led = health.user_led_mode();
    let d1_led = health.d1_led_mode();

    let mut out = String::with_capacity(256);
    let _ = writeln!(
        out,
        "[esp32c5] Button B press #{press_count} (up {mins}m{secs:02}s)"
    );

    match batt_mv {
        None => {
            let _ = writeln!(out, "Battery: n/a");
        }
        Some(mv) if mv < 2_500 => {
            let _ = writeln!(
                out,
                "Battery: {}.{:03}V (no LiPo / USB?)",
                mv / 1_000,
                mv % 1_000
            );
        }
        Some(mv) => {
            let pct = lipo_percent(mv);
            let _ = writeln!(out, "Battery: {}.{:03}V ({pct}%)", mv / 1_000, mv % 1_000);
        }
    }

    let _ = writeln!(
        out,
        "Heap: {heap_used}B used / {heap_free}B free | Spool: {}/{} ({}/{}B)",
        sp.bundles, sp.max_bundles, sp.used_bytes, sp.max_bytes
    );

    let _ = write!(
        out,
        "Radio: {BAND_LABEL} ch{DEFAULT_CHANNEL} {PHY_RATE_LABEL} {}.{:02}dBm | rssi=",
        MAX_TX_POWER_QDBM / 4,
        (MAX_TX_POWER_QDBM % 4) * 25,
    );
    match health.last_rssi() {
        Some(rssi) => {
            let _ = write!(out, "{rssi}dBm");
        }
        None => {
            let _ = write!(out, "n/a");
        }
    }
    let _ = writeln!(out, " rx={} tx={}", health.rx_frames(), health.tx_frames());

    let _ = write!(
        out,
        "LTP: tx={ltp_tx} rx={ltp_rx} | LEDs: user={user_led} d1={d1_led}"
    );
    out
}

/// Wait for active-low Button B presses (`GPIO28`), debounce, sample battery, and send health report.
pub async fn button_b_task<'d>(
    spool: &EmbassySpool,
    health: &HealthState,
    mut button: Input<'d>,
    battery: &Mutex<CriticalSectionRawMutex, BatteryMonitor<'d>>,
    src_eid: Eid,
    dest_eid: Eid,
) -> ! {
    let mut press_count: u32 = 0;

    loop {
        button.wait_for_falling_edge().await;
        Timer::after(DEBOUNCE).await;
        if !button.is_low() {
            continue;
        }

        press_count = press_count.saturating_add(1);
        let batt_mv = battery.lock().await.read_mv().await;
        let report = format_health_report(health, spool, press_count, batt_mv);
        let ts = spool.allocate_creation_timestamp();
        let builder =
            Builder::new(src_eid.clone(), dest_eid.clone()).with_lifetime(DEFAULT_BUNDLE_LIFETIME);

        match FullBundle::from_builder(builder, ts, report.as_bytes()) {
            Ok(bundle) => {
                println!(
                    "Button B #{press_count}: queuing {} B health bundle to {dest_eid}",
                    bundle.serialized().len()
                );
                if let Err(err) = spool.put(bundle).await {
                    println!("Button B: spool put error: {err}");
                }
            }
            Err(err) => {
                println!("Button B: failed to build health bundle: {err}");
            }
        }

        while button.is_low() {
            button.wait_for_rising_edge().await;
            Timer::after(DEBOUNCE).await;
        }
    }
}
