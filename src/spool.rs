//! Bounded `no_std` Embassy bundle spool and RFC 9171 §4.2.7 unknown clock.
//!
//! `EmbassySpool` mirrors the `libpicod3tn::spool::Spool` API (`put`, `dispatch`,
//! `route`, `forward`, `transmit`, `receive`, `allocate_timestamp`) and can
//! implement `libpicod3tn::spool::Spool` directly once `libpicod3tn::spool::BundleHeader`
//! exposes a public constructor upstream.

use alloc::borrow::Cow;
use alloc::collections::BTreeMap;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::fmt;
use core::ops::Deref;
use core::sync::atomic::{AtomicU32, Ordering};

use critical_section::Mutex;
use embassy_futures::select::select;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Instant, Timer};
use libpicod3tn::exports::bpv7::creation_timestamp::CreationTimestamp;
use libpicod3tn::exports::bpv7::eid::Eid;
use libpicod3tn::spool::{ClaId, FullBundle, PutError, StatusReason};
use libpicod3tn::time::{DtnClock, DtnTime, Duration};

type InternalId = usize;

/// Compare two EIDs, treating `Eid::Ipn` and `Eid::LegacyIpn` with the same
/// `(fqnn, service_number)` as equivalent.
pub fn eid_matches(a: &Eid, b: &Eid) -> bool {
    match (a, b) {
        (
            Eid::Ipn {
                fqnn: f1,
                service_number: s1,
            }
            | Eid::LegacyIpn {
                fqnn: f1,
                service_number: s1,
            },
            Eid::Ipn {
                fqnn: f2,
                service_number: s2,
            }
            | Eid::LegacyIpn {
                fqnn: f2,
                service_number: s2,
            },
        ) => f1 == f2 && s1 == s2,
        _ => a == b,
    }
}

/// Bundle header view matching `libpicod3tn::spool::BundleHeader`.
#[derive(Debug)]
pub struct BundleHeader<'x> {
    pub dest: &'x Eid,
    pub src: &'x Eid,
}

/// BPv7 clock representing an unsynchronized / unknown wall clock (RFC 9171 §4.2.7).
///
/// Outbound bundles created on-device use `CreationTimestamp::from_parts(None, seq)`
/// (DTN time `0` + monotonic sequence number).
#[allow(dead_code)]
pub struct UnknownClock;

impl DtnClock for UnknownClock {
    fn now(&self) -> DtnTime {
        DtnTime::MIN
    }
}

struct Record {
    refcount: usize,
    size_bytes: usize,
    is_reserved: bool,
    bundle: Arc<FullBundle>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Destination {
    Dispatch,
    Route,
    Forward(Eid),
    Transmit(ClaId<'static>, Option<Cow<'static, str>>),
    Local(Eid),
}

#[derive(Debug, Clone)]
struct Action {
    dest: Destination,
    deferred_until: Option<Instant>,
    bundle: InternalId,
}

struct SpoolInner {
    next_id: InternalId,
    used_bytes: usize,
    general_bundles: usize,
    bundles: BTreeMap<InternalId, Record>,
    queue: Vec<Action>,
}

impl SpoolInner {
    fn new() -> Self {
        Self {
            next_id: 1,
            used_bytes: 0,
            general_bundles: 0,
            bundles: BTreeMap::new(),
            queue: Vec::new(),
        }
    }

    fn alloc_id(&mut self) -> InternalId {
        loop {
            let id = self.next_id;
            self.next_id = self.next_id.wrapping_add(1).max(1);
            if !self.bundles.contains_key(&id) {
                return id;
            }
        }
    }
}

/// Snapshot of current spool occupancy.
#[derive(Debug, Clone, Copy)]
pub struct SpoolStats {
    pub bundles: usize,
    pub max_bundles: usize,
    pub used_bytes: usize,
    pub max_bytes: usize,
}

/// Minimum byte budget reserved per dedicated telemetry slot so regular traffic
/// cannot starve reserved SenML slots of memory.
const RESERVED_BYTES_PER_SLOT: usize = 256;

/// Bounded `no_std` in-memory bundle spool backed by `critical_section` and Embassy `Watch`.
pub struct EmbassySpool {
    max_general_bundles: usize,
    reserved_bundles: usize,
    max_bytes: usize,
    reserved_bytes: usize,
    inner: Mutex<RefCell<SpoolInner>>,
    seq: Mutex<Cell<u64>>,
    wake_gen: AtomicU32,
    waker: Watch<CriticalSectionRawMutex, u32, 16>,
}

impl EmbassySpool {
    /// Create a new bounded spool with strict bundle count and byte limits.
    #[allow(dead_code)]
    pub fn new(max_bundles: usize, max_bytes: usize) -> Self {
        Self::new_with_reserved(max_bundles, 0, max_bytes, 0)
    }

    /// Create a bounded spool with `reserved_bundles` dedicated slots that regular
    /// `put()` traffic cannot consume.
    ///
    /// `initial_seq` seeds the monotonic RFC 9171 §4.2.7 `CreationTimestamp` sequence
    /// counter when `creation_time == 0` to prevent `BundleId` collisions across reboots.
    pub fn new_with_reserved(
        max_general_bundles: usize,
        reserved_bundles: usize,
        max_bytes: usize,
        initial_seq: u64,
    ) -> Self {
        let reserved_bytes = reserved_bundles
            .saturating_mul(RESERVED_BYTES_PER_SLOT)
            .min(max_bytes / 2);
        Self {
            max_general_bundles,
            reserved_bundles,
            max_bytes,
            reserved_bytes,
            inner: Mutex::new(RefCell::new(SpoolInner::new())),
            seq: Mutex::new(Cell::new(initial_seq)),
            wake_gen: AtomicU32::new(0),
            waker: Watch::new(),
        }
    }

    /// Allocate a BPv7 creation timestamp with DTN time `0` (unknown clock) and
    /// a strictly monotonic sequence number (RFC 9171 §4.2.7).
    pub fn allocate_creation_timestamp(&self) -> CreationTimestamp {
        let seq = critical_section::with(|cs| {
            let cell = self.seq.borrow(cs);
            let next = cell.get().wrapping_add(1);
            cell.set(next);
            next
        });
        CreationTimestamp::from_parts(None, seq)
    }

    /// Allocate a `(DtnTime, seq)` pair matching `libpicod3tn::spool::Spool::allocate_timestamp`.
    #[allow(dead_code)]
    pub fn allocate_timestamp(&self) -> (DtnTime, u64) {
        let ts = self.allocate_creation_timestamp();
        (DtnTime::MIN, ts.sequence_number())
    }

    /// Return current spool occupancy and configured bounds.
    pub fn stats(&self) -> SpoolStats {
        critical_section::with(|cs| {
            let inner = self.inner.borrow_ref(cs);
            SpoolStats {
                bundles: inner.bundles.len(),
                max_bundles: self.max_general_bundles + self.reserved_bundles,
                used_bytes: inner.used_bytes,
                max_bytes: self.max_bytes,
            }
        })
    }

    fn notify(&self) {
        let next = self.wake_gen.fetch_add(1, Ordering::AcqRel).wrapping_add(1);
        self.waker.sender().send(next);
    }

    /// Insert a new bundle into the spool, blocking if capacity is temporarily full.
    #[allow(clippy::result_large_err)]
    pub async fn put(&self, bundle: FullBundle) -> Result<(), PutError> {
        let size = bundle.serialized().len();
        let max_general_bytes = self.max_bytes.saturating_sub(self.reserved_bytes);
        if size > max_general_bytes || self.max_general_bundles == 0 {
            return Err(PutError::TooLarge(bundle));
        }

        let bundle = Arc::new(bundle);
        let mut rx = self.waker.receiver().expect("EmbassySpool waker exhausted");

        loop {
            let inserted = critical_section::with(|cs| {
                let mut inner = self.inner.borrow_ref_mut(cs);
                let general_bytes = inner
                    .bundles
                    .values()
                    .filter(|r| !r.is_reserved)
                    .map(|r| r.size_bytes)
                    .sum::<usize>();
                if inner.general_bundles < self.max_general_bundles
                    && general_bytes.saturating_add(size) <= max_general_bytes
                    && inner.used_bytes.saturating_add(size) <= self.max_bytes
                {
                    let id = inner.alloc_id();
                    inner.used_bytes = inner.used_bytes.saturating_add(size);
                    inner.general_bundles += 1;
                    inner.bundles.insert(
                        id,
                        Record {
                            refcount: 1,
                            size_bytes: size,
                            is_reserved: false,
                            bundle: bundle.clone(),
                        },
                    );
                    inner.queue.push(Action {
                        dest: Destination::Dispatch,
                        deferred_until: None,
                        bundle: id,
                    });
                    true
                } else {
                    false
                }
            });

            if inserted {
                self.notify();
                return Ok(());
            }

            let _ = rx.changed().await;
        }
    }

    /// Non-blocking insert for periodic telemetry: keeps at most `max_for_source`
    /// bundles from `source_eid`, evicting the oldest queued bundle from that source
    /// when backlogged. Never blocks or evicts bundles from other sources.
    #[allow(clippy::result_large_err)]
    pub fn put_replacing_oldest(
        &self,
        bundle: FullBundle,
        source_eid: &Eid,
        max_for_source: usize,
    ) -> Result<(), PutError> {
        let size = bundle.serialized().len();
        let cap = max_for_source.min(self.reserved_bundles);
        if size > self.max_bytes || cap == 0 {
            return Err(PutError::TooLarge(bundle));
        }

        let bundle = Arc::new(bundle);
        let inserted = critical_section::with(|cs| {
            let mut inner = self.inner.borrow_ref_mut(cs);

            loop {
                let matching_count = inner
                    .bundles
                    .values()
                    .filter(|r| eid_matches(&r.bundle.metadata().id.source, source_eid))
                    .count();
                let need_evict =
                    matching_count >= cap || inner.used_bytes.saturating_add(size) > self.max_bytes;

                if !need_evict {
                    break;
                }

                // Evict the oldest (lowest InternalId) bundle from `source_eid`
                // only when all of its references are queued (none extracted/in-flight).
                let evict_id = inner
                    .bundles
                    .iter()
                    .find(|(id, rec)| {
                        eid_matches(&rec.bundle.metadata().id.source, source_eid)
                            && rec.refcount > 0
                            && rec.refcount
                                == inner.queue.iter().filter(|a| a.bundle == **id).count()
                    })
                    .map(|(id, _)| *id);

                let Some(evict_id) = evict_id else {
                    return false;
                };

                inner.queue.retain(|a| a.bundle != evict_id);
                if let Some(removed) = inner.bundles.remove(&evict_id) {
                    inner.used_bytes = inner.used_bytes.saturating_sub(removed.size_bytes);
                    if !removed.is_reserved {
                        inner.general_bundles = inner.general_bundles.saturating_sub(1);
                    }
                }
            }

            let id = inner.alloc_id();
            inner.used_bytes = inner.used_bytes.saturating_add(size);
            inner.bundles.insert(
                id,
                Record {
                    refcount: 1,
                    size_bytes: size,
                    is_reserved: true,
                    bundle: bundle.clone(),
                },
            );
            inner.queue.push(Action {
                dest: Destination::Dispatch,
                deferred_until: None,
                bundle: id,
            });
            true
        });

        if inserted {
            self.notify();
        } else {
            esp_println::println!("Spool: telemetry slot busy in-flight, dropping sample");
        }
        Ok(())
    }

    /// Return a bundle ready for dispatching.
    pub async fn dispatch(&self) -> DispatchHandle<'_> {
        let (action, bundle) = self
            .take_matching(|dest| matches!(dest, Destination::Dispatch))
            .await;
        DispatchHandle { action, bundle }
    }

    /// Return a bundle ready for routing.
    pub async fn route(&self) -> RouteHandle<'_> {
        let (action, bundle) = self
            .take_matching(|dest| matches!(dest, Destination::Route))
            .await;
        RouteHandle { action, bundle }
    }

    /// Return a bundle ready for forwarding (CLA selection).
    pub async fn forward(&self) -> ForwardHandle<'_> {
        let (action, _bundle) = self
            .take_matching(|dest| matches!(dest, Destination::Forward(_)))
            .await;
        ForwardHandle { action }
    }

    /// Return a bundle ready for transmission through `cla`.
    pub async fn transmit(&self, cla: &str) -> TransmitHandle<'_> {
        let (action, bundle) = self
            .take_matching(|dest| matches!(dest, Destination::Transmit(c, _) if *c == *cla))
            .await;
        TransmitHandle { action, bundle }
    }

    /// Return a bundle addressed to the local endpoint `eid`.
    #[allow(dead_code)]
    pub async fn receive(&self, eid: &Eid) -> LocalHandle<'_> {
        self.receive_any(core::slice::from_ref(eid)).await
    }

    /// Return a bundle addressed to any of the local endpoints in `eids`.
    pub async fn receive_any(&self, eids: &[Eid]) -> LocalHandle<'_> {
        let (action, bundle) = self
            .take_matching(|dest| {
                matches!(dest, Destination::Local(e) if eids.iter().any(|target| eid_matches(target, e)))
            })
            .await;
        LocalHandle { action, bundle }
    }

    async fn take_matching(
        &self,
        mut pred: impl FnMut(&Destination) -> bool,
    ) -> (ExtractedAction<'_>, Arc<FullBundle>) {
        let mut rx = self.waker.receiver().expect("EmbassySpool waker exhausted");

        loop {
            let attempt = critical_section::with(|cs| {
                let mut inner = self.inner.borrow_ref_mut(cs);
                let now = Instant::now();
                let mut earliest_deferred: Option<Instant> = None;
                let mut ready_idx: Option<usize> = None;

                for (idx, action) in inner.queue.iter().enumerate() {
                    if !pred(&action.dest) {
                        continue;
                    }
                    match action.deferred_until {
                        Some(until) if until > now => {
                            earliest_deferred = Some(match earliest_deferred {
                                Some(prev) => prev.min(until),
                                None => until,
                            });
                        }
                        _ => {
                            ready_idx = Some(idx);
                            break;
                        }
                    }
                }

                if let Some(idx) = ready_idx {
                    let action = inner.queue.remove(idx);
                    let bundle = inner
                        .bundles
                        .get(&action.bundle)
                        .expect("action refers to missing bundle")
                        .bundle
                        .clone();
                    Ok((ExtractedAction::new(self, action), bundle))
                } else {
                    Err(earliest_deferred)
                }
            });

            match attempt {
                Ok(found) => return found,
                Err(Some(until)) => {
                    let _ = select(rx.changed(), Timer::at(until)).await;
                }
                Err(None) => {
                    let _ = rx.changed().await;
                }
            }
        }
    }
}

struct ExtractedAction<'x> {
    spool: &'x EmbassySpool,
    action: Option<Action>,
}

impl fmt::Debug for ExtractedAction<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&self.action, f)
    }
}

impl<'x> ExtractedAction<'x> {
    fn new(spool: &'x EmbassySpool, action: Action) -> Self {
        Self {
            spool,
            action: Some(action),
        }
    }

    #[allow(dead_code)]
    fn defer(mut self, defer_for: Duration) {
        let deadline = Instant::now() + embassy_time::Duration::from_millis(defer_for.as_millis());
        if let Some(mut action) = self.action.take() {
            action.deferred_until = Some(deadline);
            critical_section::with(|cs| {
                self.spool.inner.borrow_ref_mut(cs).queue.push(action);
            });
            self.spool.notify();
        }
    }

    fn finish<T>(mut self, f: impl FnOnce(&mut SpoolInner, Action) -> T) -> T {
        let action = self.action.take().expect("action already consumed");
        let result = critical_section::with(|cs| {
            let mut inner = self.spool.inner.borrow_ref_mut(cs);
            let id = action.bundle;
            let result = f(&mut inner, action);

            let remove_size = match inner.bundles.get_mut(&id) {
                None => None,
                Some(rec) => {
                    rec.refcount = rec.refcount.saturating_sub(1);
                    if rec.refcount == 0 {
                        Some(rec.size_bytes)
                    } else {
                        None
                    }
                }
            };
            if let Some(sz) = remove_size
                && let Some(removed) = inner.bundles.remove(&id)
            {
                inner.used_bytes = inner.used_bytes.saturating_sub(sz);
                if !removed.is_reserved {
                    inner.general_bundles = inner.general_bundles.saturating_sub(1);
                }
            }
            result
        });
        self.spool.notify();
        result
    }

    fn transition(self, next_dest: Destination) {
        self.finish(|inner, action| {
            if let Some(rec) = inner.bundles.get_mut(&action.bundle) {
                rec.refcount += 1;
            }
            inner.queue.push(Action {
                dest: next_dest,
                deferred_until: None,
                bundle: action.bundle,
            });
        });
    }
}

fn bundle_header(bundle: &FullBundle) -> BundleHeader<'_> {
    BundleHeader {
        dest: &bundle.metadata().destination,
        src: &bundle.metadata().id.source,
    }
}

impl Deref for ExtractedAction<'_> {
    type Target = Action;

    fn deref(&self) -> &Self::Target {
        self.action.as_ref().expect("action already consumed")
    }
}

impl Drop for ExtractedAction<'_> {
    fn drop(&mut self) {
        if let Some(action) = self.action.take() {
            critical_section::with(|cs| {
                self.spool.inner.borrow_ref_mut(cs).queue.push(action);
            });
            self.spool.notify();
        }
    }
}

/// Handle for a bundle being dispatched.
pub struct DispatchHandle<'x> {
    action: ExtractedAction<'x>,
    bundle: Arc<FullBundle>,
}

impl<'x> DispatchHandle<'x> {
    pub fn header(&self) -> BundleHeader<'_> {
        bundle_header(&self.bundle)
    }

    pub fn deliver(self) {
        let dest = self.bundle.metadata().destination.clone();
        self.action.transition(Destination::Local(dest));
    }

    pub fn forward(self) {
        self.action.transition(Destination::Route);
    }

    #[allow(dead_code)]
    pub fn defer(self, defer_for: Duration) {
        self.action.defer(defer_for);
    }

    pub fn delete(self, _reason: StatusReason) {
        self.action.finish(|_, _| ());
    }
}

/// Handle for a bundle being routed.
pub struct RouteHandle<'x> {
    action: ExtractedAction<'x>,
    bundle: Arc<FullBundle>,
}

impl<'x> RouteHandle<'x> {
    pub fn header(&self) -> BundleHeader<'_> {
        bundle_header(&self.bundle)
    }

    pub fn route_to(self, nexthops: Vec<Eid>) {
        self.action.finish(|inner, action| {
            let count = nexthops.len();
            if count == 0 {
                return;
            }
            if let Some(rec) = inner.bundles.get_mut(&action.bundle) {
                rec.refcount += count;
            }
            for nh in nexthops {
                inner.queue.push(Action {
                    dest: Destination::Forward(nh),
                    deferred_until: None,
                    bundle: action.bundle,
                });
            }
        });
    }

    #[allow(dead_code)]
    pub fn defer(self, defer_for: Duration) {
        self.action.defer(defer_for);
    }

    #[allow(dead_code)]
    pub fn delete(self, _reason: StatusReason) {
        self.action.finish(|_, _| ());
    }
}

/// Handle for a bundle being forwarded (CLA selection).
pub struct ForwardHandle<'x> {
    action: ExtractedAction<'x>,
}

impl<'x> ForwardHandle<'x> {
    pub fn nexthop_eid(&self) -> &Eid {
        match self.action.dest {
            Destination::Forward(ref eid) => eid,
            _ => unreachable!("ForwardHandle must hold Destination::Forward"),
        }
    }

    pub fn forward_via(self, cla: ClaId<'static>, addr: Option<Cow<'static, str>>) {
        self.action.transition(Destination::Transmit(cla, addr));
    }

    #[allow(dead_code)]
    pub fn defer(self, defer_for: Duration) {
        self.action.defer(defer_for);
    }
}

/// Handle for a bundle being transmitted via a CLA.
pub struct TransmitHandle<'x> {
    action: ExtractedAction<'x>,
    bundle: Arc<FullBundle>,
}

impl<'x> TransmitHandle<'x> {
    pub fn bundle(&self) -> &FullBundle {
        &self.bundle
    }

    pub fn addr(&self) -> Option<&Cow<'static, str>> {
        match self.action.dest {
            Destination::Transmit(_, ref addr) => addr.as_ref(),
            _ => unreachable!("TransmitHandle must hold Destination::Transmit"),
        }
    }

    pub fn forwarded(self) {
        self.action.finish(|_, _| ());
    }

    #[allow(dead_code)]
    pub fn defer(self, defer_for: Duration) {
        self.action.defer(defer_for);
    }
}

/// Handle for a bundle delivered to a local endpoint.
pub struct LocalHandle<'x> {
    action: ExtractedAction<'x>,
    bundle: Arc<FullBundle>,
}

impl<'x> LocalHandle<'x> {
    pub fn header(&self) -> BundleHeader<'_> {
        bundle_header(&self.bundle)
    }

    pub fn bundle(&self) -> &FullBundle {
        &self.bundle
    }

    pub fn processed(self) {
        self.action.finish(|_, _| ());
    }

    #[allow(dead_code)]
    pub fn defer(self, defer_for: Duration) {
        self.action.defer(defer_for);
    }
}
