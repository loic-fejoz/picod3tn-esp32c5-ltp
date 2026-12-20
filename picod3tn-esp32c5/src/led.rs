//! Reusable Phase 4 LED actuator endpoint (`ipn:` + `dtn://`) with blink timer and ACK replies.

use alloc::string::String;
use core::cell::Cell;
use core::fmt;
use core::future::pending;

use critical_section::Mutex;

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Timer};
use esp_hal::gpio::{Level, Output};
use esp_println::println;
use libpicod3tn::exports::bpv7::bpsec::key::KeySet;
use libpicod3tn::exports::bpv7::builder::Builder;
use libpicod3tn::exports::bpv7::eid::Eid;
use libpicod3tn::spool::FullBundle;

use crate::bpa::DEFAULT_BUNDLE_LIFETIME;
use crate::spool::{EmbassySpool, eid_matches};

/// IPN service number for GPIO27 (USER LED): `20 + 27 = 47`.
pub const USER_LED_SERVICE_NUMBER: u32 = 47;
/// DTN service name for GPIO27 (USER LED).
pub const USER_LED_SERVICE_NAME: &str = "user-led";

/// IPN service number for GPIO0 (D1 LED): `20 + 0 = 20`.
pub const D1_LED_SERVICE_NUMBER: u32 = 20;
/// DTN service name for GPIO0 (D1 LED).
pub const D1_LED_SERVICE_NAME: &str = "d1-led";

/// Minimum supported blink period in milliseconds.
pub const MIN_BLINK_PERIOD_MS: u32 = 50;
/// Maximum supported blink period in milliseconds.
pub const MAX_BLINK_PERIOD_MS: u32 = 60_000;

/// Electrical polarity of an LED output pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Polarity {
    ActiveHigh,
    ActiveLow,
}

impl Polarity {
    /// Return the GPIO [`Level`] that keeps the LED turned off.
    pub const fn off_level(self) -> Level {
        match self {
            Self::ActiveHigh => Level::Low,
            Self::ActiveLow => Level::High,
        }
    }
}

/// Operating mode of an LED endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LedMode {
    Off,
    On,
    Blink { period_ms: u32 },
}

impl fmt::Display for LedMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Off => f.write_str("off"),
            Self::On => f.write_str("on"),
            Self::Blink { period_ms } => write!(f, "blink {period_ms}ms"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LedCommand {
    Set(LedMode),
    Status,
}

fn apply_level(pin: &mut Output<'_>, lit: bool, polarity: Polarity) {
    let high = match polarity {
        Polarity::ActiveHigh => lit,
        Polarity::ActiveLow => !lit,
    };
    if high {
        pin.set_high();
    } else {
        pin.set_low();
    }
}

fn half_period(period_ms: u32) -> Duration {
    Duration::from_millis(u64::from(period_ms) / 2)
}

fn strip_ms_suffix(arg: &str) -> &str {
    if arg.len() >= 2 && arg[arg.len() - 2..].eq_ignore_ascii_case("ms") {
        &arg[..arg.len() - 2]
    } else {
        arg
    }
}

fn parse_command(text: &str) -> Result<LedCommand, &'static str> {
    let mut parts = text.split_whitespace();
    match (parts.next(), parts.next(), parts.next()) {
        (None, _, _) => Err("empty command"),
        (Some(cmd), None, _) if cmd.eq_ignore_ascii_case("on") => Ok(LedCommand::Set(LedMode::On)),
        (Some(cmd), None, _) if cmd.eq_ignore_ascii_case("off") => {
            Ok(LedCommand::Set(LedMode::Off))
        }
        (Some(cmd), None, _) if cmd.eq_ignore_ascii_case("status") => Ok(LedCommand::Status),
        (Some(cmd), Some(_), _)
            if cmd.eq_ignore_ascii_case("on")
                || cmd.eq_ignore_ascii_case("off")
                || cmd.eq_ignore_ascii_case("status") =>
        {
            Err("unexpected arguments")
        }
        (Some(cmd), None, _) if cmd.eq_ignore_ascii_case("blink") => Err("missing blink period_ms"),
        (Some(cmd), Some(_), Some(_)) if cmd.eq_ignore_ascii_case("blink") => {
            Err("unexpected arguments")
        }
        (Some(cmd), Some(arg), None) if cmd.eq_ignore_ascii_case("blink") => {
            let Ok(period_ms) = strip_ms_suffix(arg).parse::<u32>() else {
                return Err("invalid blink period");
            };
            if !(MIN_BLINK_PERIOD_MS..=MAX_BLINK_PERIOD_MS).contains(&period_ms) {
                return Err("period_ms must be 50..=60000");
            }
            Ok(LedCommand::Set(LedMode::Blink { period_ms }))
        }
        _ => Err("unknown command (expected on|off|blink <ms>|status)"),
    }
}

fn format_mode(mode: LedMode) -> String {
    match mode {
        LedMode::Off => String::from("OK off"),
        LedMode::On => String::from("OK on"),
        LedMode::Blink { period_ms } => alloc::format!("OK blink {period_ms}"),
    }
}

/// Run an LED actuator DTN endpoint listening on `eids` and replying with an ACK bundle.
pub async fn led_endpoint<'d>(
    spool: &EmbassySpool,
    eids: &[Eid],
    mut pin: Output<'d>,
    polarity: Polarity,
    name: &'static str,
    mode_slot: &Mutex<Cell<LedMode>>,
) -> ! {
    let mut mode = LedMode::Off;
    let mut lit = false;
    let mut next_toggle = Instant::now();
    apply_level(&mut pin, lit, polarity);
    critical_section::with(|cs| mode_slot.borrow(cs).set(mode));

    loop {
        let blink_fut = async {
            match mode {
                LedMode::Blink { .. } => Timer::at(next_toggle).await,
                LedMode::Off | LedMode::On => pending::<()>().await,
            }
        };

        match select(spool.receive_any(eids), blink_fut).await {
            Either::First(handle) => {
                let src = handle.header().src.clone();
                let reply_src = handle.header().dest.clone();
                let bundle = handle.bundle();

                let ack_text =
                    match bundle
                        .metadata()
                        .block_data(1, bundle.serialized(), &KeySet::EMPTY)
                    {
                        Ok(payload) => match core::str::from_utf8(payload.as_ref()) {
                            Ok(text) => match parse_command(text) {
                                Ok(LedCommand::Set(new_mode)) => {
                                    mode = new_mode;
                                    critical_section::with(|cs| mode_slot.borrow(cs).set(mode));
                                    match mode {
                                        LedMode::Off => {
                                            lit = false;
                                            apply_level(&mut pin, lit, polarity);
                                        }
                                        LedMode::On => {
                                            lit = true;
                                            apply_level(&mut pin, lit, polarity);
                                        }
                                        LedMode::Blink { period_ms } => {
                                            lit = true;
                                            apply_level(&mut pin, lit, polarity);
                                            next_toggle = Instant::now() + half_period(period_ms);
                                        }
                                    }
                                    let msg = format_mode(mode);
                                    println!("LED[{name}]: {msg} (from {src})");
                                    msg
                                }
                                Ok(LedCommand::Status) => {
                                    let msg = format_mode(mode);
                                    println!("LED[{name}]: status -> {msg} (from {src})");
                                    msg
                                }
                                Err(reason) => {
                                    println!("LED[{name}]: command error ({reason}) from {src}");
                                    alloc::format!("ERR {reason}")
                                }
                            },
                            Err(_) => {
                                println!("LED[{name}]: non-UTF-8 payload from {src}");
                                String::from("ERR non-utf8 payload")
                            }
                        },
                        Err(err) => {
                            println!("LED[{name}]: payload read error: {err}");
                            String::from("ERR missing payload")
                        }
                    };

                let ack_bundle = if src != Eid::Null && !eids.iter().any(|e| eid_matches(e, &src)) {
                    let ts = spool.allocate_creation_timestamp();
                    let builder =
                        Builder::new(reply_src, src.clone()).with_lifetime(DEFAULT_BUNDLE_LIFETIME);
                    match FullBundle::from_builder(builder, ts, ack_text.as_bytes()) {
                        Ok(ack) => Some(ack),
                        Err(err) => {
                            println!("LED[{name}]: failed to build ACK bundle: {err}");
                            None
                        }
                    }
                } else {
                    None
                };

                // Release the incoming bundle's spool slot before calling `put(ack)`
                // to avoid a spool-full deadlock when the spool is at capacity.
                handle.processed();

                if let Some(ack) = ack_bundle
                    && let Err(err) = spool.put(ack).await
                {
                    println!("LED[{name}]: failed to enqueue ACK: {err}");
                }
            }
            Either::Second(()) => {
                if let LedMode::Blink { period_ms } = mode {
                    lit = !lit;
                    apply_level(&mut pin, lit, polarity);
                    next_toggle = Instant::now() + half_period(period_ms);
                }
            }
        }
    }
}
