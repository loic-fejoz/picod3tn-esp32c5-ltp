//! Periodic RFC 8428 SenML CBOR telemetry endpoint (`dtn://esp32c5/senml` -> `dtn://f4jxq-2/senml`).

use alloc::vec::Vec;
use core::time::Duration as CoreDuration;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant, Timer};
use esp_println::println;
use libpicod3tn::exports::bpv7::builder::Builder;
use libpicod3tn::exports::bpv7::eid::Eid;
use libpicod3tn::exports::cbor::encode::{Sequence, emit_array};
use libpicod3tn::spool::FullBundle;

use crate::bpa::LOCAL_DTN_NODE_NAME;
use crate::button::BatteryMonitor;
use crate::health::HealthState;
use crate::spool::EmbassySpool;

// --- Easy-to-configure SenML telemetry parameters ---

/// Local source service name (`dtn://esp32c5/senml`).
pub const SENML_SRC_SERVICE_NAME: &str = "senml";

/// Destination node name (`dtn://f4jxq-2/senml`).
pub const SENML_DEST_NODE_NAME: &str = "f4jxq-2";

/// Destination service name.
pub const SENML_DEST_SERVICE_NAME: &str = "senml";

/// SenML base name (`bn`, key `-2`), defaulting to [`LOCAL_DTN_NODE_NAME`].
pub const SENML_BASE_NAME: &str = LOCAL_DTN_NODE_NAME;

/// Sampling and transmission period (initial 20s).
pub const SENML_PERIOD: Duration = Duration::from_secs(20);

/// Initial delay after boot before sending the first SenML bundle.
pub const SENML_INITIAL_DELAY: Duration = Duration::from_secs(2);

/// Include engineering units (`u`, key `1`) on the first bundle and every Nth bundle thereafter.
pub const SENML_UNITS_EVERY: u32 = 10;

/// Maximum number of unsent SenML bundles kept in the spool (oldest evicted when full).
pub const SENML_MAX_STORED_BUNDLES: usize = 2;

/// Bundle lifetime for SenML telemetry bundles (300s).
pub const SENML_BUNDLE_LIFETIME: CoreDuration = CoreDuration::from_secs(300);

const _: () = assert!(SENML_UNITS_EVERY > 0);
const _: () = assert!(SENML_MAX_STORED_BUNDLES > 0);

// RFC 8428 §6 SenML CBOR integer labels.
const KEY_BN: i8 = -2;
const KEY_N: i8 = 0;
const KEY_U: i8 = 1;
const KEY_V: i8 = 2;

fn emit_record(
    arr: &mut Sequence<'_, 1>,
    first: &mut bool,
    name: &str,
    unit: Option<&str>,
    emit_val: impl FnOnce(&mut Sequence<'_, 2>),
) {
    let is_first = *first;
    *first = false;
    let pairs = 2 + usize::from(is_first) + usize::from(unit.is_some());
    arr.emit_map(Some(pairs), |map| {
        if is_first {
            map.emit(&KEY_BN);
            map.emit(SENML_BASE_NAME);
        }
        map.emit(&KEY_N);
        map.emit(name);
        if let Some(u) = unit {
            map.emit(&KEY_U);
            map.emit(u);
        }
        map.emit(&KEY_V);
        emit_val(map);
    });
}

fn encode_senml_cbor(
    batt_mv: Option<u32>,
    rssi: Option<i8>,
    heap_used: usize,
    include_units: bool,
) -> Vec<u8> {
    let record_count = 1 + usize::from(batt_mv.is_some()) + usize::from(rssi.is_some());
    emit_array(Some(record_count), |arr| {
        let mut first = true;

        if let Some(mv) = batt_mv {
            let volts = mv as f32 / 1_000.0;
            emit_record(
                arr,
                &mut first,
                ":batt",
                include_units.then_some("V"),
                |m| {
                    m.emit(&volts);
                },
            );
        }

        if let Some(dbm) = rssi {
            emit_record(
                arr,
                &mut first,
                ":rssi",
                include_units.then_some("dBm"),
                |m| m.emit(&dbm),
            );
        }

        let heap_bytes = heap_used as u64;
        emit_record(
            arr,
            &mut first,
            ":heap",
            include_units.then_some("B"),
            |m| {
                m.emit(&heap_bytes);
            },
        );
    })
}

/// Periodically sample battery, RSSI, and used heap, encode as RFC 8428 SenML CBOR,
/// and enqueue into the spool's dedicated SenML slots.
pub async fn senml_task<'d>(
    spool: &EmbassySpool,
    health: &HealthState,
    battery: &Mutex<CriticalSectionRawMutex, BatteryMonitor<'d>>,
    src_eid: Eid,
    dest_eid: Eid,
) -> ! {
    let mut next_tick = Instant::now() + SENML_INITIAL_DELAY;
    let mut sample_idx: u32 = 0;

    loop {
        Timer::at(next_tick).await;
        next_tick = Instant::now() + SENML_PERIOD;

        let include_units = sample_idx.is_multiple_of(SENML_UNITS_EVERY);
        sample_idx = sample_idx.wrapping_add(1);

        let batt_mv = battery.lock().await.read_mv().await;
        let rssi = health.last_rssi();
        let heap_used = esp_alloc::HEAP.used();

        let cbor = encode_senml_cbor(batt_mv, rssi, heap_used, include_units);
        let cbor_len = cbor.len();
        let ts = spool.allocate_creation_timestamp();
        let builder =
            Builder::new(src_eid.clone(), dest_eid.clone()).with_lifetime(SENML_BUNDLE_LIFETIME);

        match FullBundle::from_builder(builder, ts, &cbor) {
            Ok(bundle) => {
                println!(
                    "SenML #{sample_idx}: {cbor_len}B CBOR ({}B bundle, units={include_units}) -> {dest_eid}",
                    bundle.serialized().len()
                );
                if let Err(err) =
                    spool.put_replacing_oldest(bundle, &src_eid, SENML_MAX_STORED_BUNDLES)
                {
                    println!("SenML: spool put error: {err}");
                }
            }
            Err(err) => {
                println!("SenML: failed to build bundle: {err}");
            }
        }
    }
}
