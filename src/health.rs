//! Shared node health and radio/LTP/LED telemetry state.

use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicI8, AtomicU8, AtomicU32, Ordering};

use critical_section::Mutex;

use crate::led::LedMode;

/// Thread-safe telemetry snapshot updated by the LTP driver and LED endpoints.
pub struct HealthState {
    has_rx: AtomicBool,
    last_rssi: AtomicI8,
    rx_frames: AtomicU32,
    tx_frames: AtomicU32,
    active_ltp_tx: AtomicU8,
    active_ltp_rx: AtomicU8,
    user_led: Mutex<Cell<LedMode>>,
    d1_led: Mutex<Cell<LedMode>>,
}

impl HealthState {
    /// Create a zero-initialized [`HealthState`].
    pub const fn new() -> Self {
        Self {
            has_rx: AtomicBool::new(false),
            last_rssi: AtomicI8::new(0),
            rx_frames: AtomicU32::new(0),
            tx_frames: AtomicU32::new(0),
            active_ltp_tx: AtomicU8::new(0),
            active_ltp_rx: AtomicU8::new(0),
            user_led: Mutex::new(Cell::new(LedMode::Off)),
            d1_led: Mutex::new(Cell::new(LedMode::Off)),
        }
    }

    /// Record a valid received ESP-NOW frame and its RSSI in dBm.
    pub fn record_rx(&self, rssi: i8) {
        self.rx_frames.fetch_add(1, Ordering::Relaxed);
        self.last_rssi.store(rssi, Ordering::Relaxed);
        self.has_rx.store(true, Ordering::Release);
    }

    /// Record a successfully transmitted ESP-NOW frame.
    pub fn record_tx(&self) {
        self.tx_frames.fetch_add(1, Ordering::Relaxed);
    }

    /// Update active LTP send/receive session counts.
    pub fn set_ltp_sessions(&self, tx: usize, rx: usize) {
        self.active_ltp_tx
            .store(u8::try_from(tx).unwrap_or(u8::MAX), Ordering::Relaxed);
        self.active_ltp_rx
            .store(u8::try_from(rx).unwrap_or(u8::MAX), Ordering::Relaxed);
    }

    /// Last observed ESP-NOW RX RSSI in dBm, if at least one frame was received.
    pub fn last_rssi(&self) -> Option<i8> {
        self.has_rx
            .load(Ordering::Acquire)
            .then(|| self.last_rssi.load(Ordering::Relaxed))
    }

    /// Total ESP-NOW frames received.
    pub fn rx_frames(&self) -> u32 {
        self.rx_frames.load(Ordering::Relaxed)
    }

    /// Total ESP-NOW frames transmitted.
    pub fn tx_frames(&self) -> u32 {
        self.tx_frames.load(Ordering::Relaxed)
    }

    /// Current active `(tx, rx)` LTP session counts.
    pub fn active_ltp_sessions(&self) -> (u8, u8) {
        (
            self.active_ltp_tx.load(Ordering::Relaxed),
            self.active_ltp_rx.load(Ordering::Relaxed),
        )
    }

    /// Access the `user-led` mode slot.
    pub fn user_led_slot(&self) -> &Mutex<Cell<LedMode>> {
        &self.user_led
    }

    /// Access the `d1-led` mode slot.
    pub fn d1_led_slot(&self) -> &Mutex<Cell<LedMode>> {
        &self.d1_led
    }

    /// Read the current `user-led` mode.
    pub fn user_led_mode(&self) -> LedMode {
        critical_section::with(|cs| self.user_led.borrow(cs).get())
    }

    /// Read the current `d1-led` mode.
    pub fn d1_led_mode(&self) -> LedMode {
        critical_section::with(|cs| self.d1_led.borrow(cs).get())
    }
}
