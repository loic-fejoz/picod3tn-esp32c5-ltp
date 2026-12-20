//! Minimal `no_std` edge BPA tasks (dispatcher, static router/forwarder, LTP CLA bridge, echo).

use alloc::borrow::Cow;
use alloc::vec;
use core::time::Duration as CoreDuration;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use esp_println::println;
use hardy_ltp::types::EngineId;
use libpicod3tn::exports::bpv7::bpsec::key::KeySet;
use libpicod3tn::exports::bpv7::builder::Builder;
use libpicod3tn::exports::bpv7::eid::{DtnNodeId, Eid, IpnNodeId};
use libpicod3tn::spool::{ClaId, FullBundle, StatusReason};

use crate::ltp::{InboundBlock, LTP_CLIENT_SERVICE_BPV7, OutboundBlock};
use crate::spool::{EmbassySpool, eid_matches};

/// Local BPv7 IPN node number for this ESP32-C5 node.
pub const LOCAL_NODE_NUMBER: u32 = 2;

/// Local BPv7 `dtn://` node name for this ESP32-C5 node.
pub const LOCAL_DTN_NODE_NAME: &str = "esp32c5";

/// Echo service number (`ipn:<node>.7`, RFC 9171 / standard DTN echo).
pub const ECHO_SERVICE_NUMBER: u32 = 7;

/// Echo service name (`dtn://<node>/echo`, matching `dtnpm`).
pub const ECHO_SERVICE_NAME: &str = "echo";

/// Desktop peer BPv7 IPN node number.
pub const DESKTOP_NODE_NUMBER: u32 = 1;

/// Desktop peer LTP engine ID.
pub const DESKTOP_ENGINE_ID: u64 = 1;

/// Desktop peer LTP engine address string for static forwarding.
pub const DESKTOP_ENGINE_ADDR: &str = "1";

/// Identifier of the LTP-over-ESP-NOW CLA inside the spool.
pub const LTP_CLA_ID: &str = "ltp";

/// Default lifetime for locally originated reply bundles.
pub const DEFAULT_BUNDLE_LIFETIME: CoreDuration = CoreDuration::from_secs(60);

/// Construct an IPN EID (`ipn:<node_number>.<service_number>`).
pub fn ipn_eid(node_number: u32, service_number: u32) -> Eid {
    Eid::Ipn {
        fqnn: IpnNodeId {
            allocator_id: 0,
            node_number,
        },
        service_number,
    }
}

/// Construct a DTN EID (`dtn://<node_name>/<service_name>`).
pub fn dtn_eid(node_name: &str, service_name: &str) -> Eid {
    Eid::Dtn {
        node_name: DtnNodeId {
            node_name: node_name.into(),
        },
        service_name: service_name.into(),
    }
}

fn is_on_node(node: &Eid, eid: &Eid) -> bool {
    match eid {
        Eid::Null => false,
        Eid::LocalNode(_) => matches!(node, Eid::Ipn { .. } | Eid::LegacyIpn { .. }),
        Eid::Ipn { fqnn, .. } | Eid::LegacyIpn { fqnn, .. } => match node {
            Eid::Ipn { fqnn: my_fqnn, .. } | Eid::LegacyIpn { fqnn: my_fqnn, .. } => {
                my_fqnn == fqnn
            }
            _ => false,
        },
        Eid::Dtn { node_name, .. } => match node {
            Eid::Dtn {
                node_name: my_name, ..
            } => my_name == node_name,
            _ => false,
        },
        Eid::Unknown { .. } => false,
    }
}

/// Continuously dispatch bundles for local delivery or forwarding.
///
/// Supports both `ipn:` and `dtn://` node identities in `local_nodes`.
/// Bundles addressed to an unregistered local service are deleted immediately
/// with `StatusReason::DestinationUnavailable` so they cannot leak spool slots.
pub async fn dispatcher(spool: &EmbassySpool, local_nodes: &[Eid], local_endpoints: &[Eid]) -> ! {
    loop {
        let handle = spool.dispatch().await;
        let dest = handle.header().dest;
        if local_nodes.iter().any(|node| is_on_node(node, dest)) {
            if local_endpoints.iter().any(|e| eid_matches(e, dest)) {
                println!("BPA dispatch: local delivery for {dest}");
                handle.deliver();
            } else {
                println!("BPA dispatch: dropping unregistered local endpoint {dest}");
                handle.delete(StatusReason::DestinationUnavailable);
            }
        } else {
            println!("BPA dispatch: forward for {dest}");
            handle.forward();
        }
    }
}

/// Route all non-local bundles to a single static default next-hop EID.
pub async fn static_router(spool: &EmbassySpool, default_nexthop: Eid) -> ! {
    loop {
        let handle = spool.route().await;
        println!("BPA route: {} -> {default_nexthop}", handle.header().dest);
        handle.route_to(vec![default_nexthop.clone()]);
    }
}

/// Forward all routed bundles via the single static LTP CLA + peer engine ID.
pub async fn static_forwarder(
    spool: &EmbassySpool,
    cla_id: &'static str,
    default_peer_addr: &'static str,
) -> ! {
    loop {
        let handle = spool.forward().await;
        println!(
            "BPA forward: {} via cla={cla_id} addr={default_peer_addr}",
            handle.nexthop_eid()
        );
        handle.forward_via(ClaId::from(cla_id), Some(Cow::Borrowed(default_peer_addr)));
    }
}

/// Receive LTP red/green blocks from the CLA driver, parse as BPv7 bundles, and put into `spool`.
pub async fn ltp_cla_rx<const N_IN: usize>(
    spool: &EmbassySpool,
    inbound: &Channel<CriticalSectionRawMutex, InboundBlock, N_IN>,
) -> ! {
    loop {
        let block = inbound.receive().await;
        if block.client_service != LTP_CLIENT_SERVICE_BPV7 {
            println!(
                "BPA CLA RX: ignoring unsupported LTP client service {}",
                block.client_service
            );
            continue;
        }
        match FullBundle::parse::<KeySet>(block.data, None) {
            Ok(bundle) => {
                println!(
                    "BPA CLA RX: parsed bundle from={} to={} ({} B)",
                    bundle.metadata().id.source,
                    bundle.metadata().destination,
                    bundle.serialized().len()
                );
                if let Err(err) = spool.put(bundle).await {
                    println!("BPA CLA RX: spool put error: {err}");
                }
            }
            Err(err) => {
                println!(
                    "BPA CLA RX: invalid BPv7 bundle from engine {}: {err}",
                    block.source.0
                );
            }
        }
    }
}

/// Pull bundles queued for the LTP CLA from `spool` and send them to the LTP driver.
pub async fn ltp_cla_tx<const N_OUT: usize>(
    spool: &EmbassySpool,
    outbound: &Channel<CriticalSectionRawMutex, OutboundBlock, N_OUT>,
    default_engine_id: u64,
) -> ! {
    loop {
        let handle = spool.transmit(LTP_CLA_ID).await;
        let dest_engine = handle
            .addr()
            .and_then(|s| s.parse::<u64>().ok())
            .unwrap_or(default_engine_id);
        let data = handle.bundle().serialized().to_vec();
        println!(
            "BPA CLA TX: sending {} B to LTP engine {dest_engine}",
            data.len()
        );
        outbound
            .send(OutboundBlock {
                destination: EngineId(dest_engine),
                client_service: LTP_CLIENT_SERVICE_BPV7,
                data,
            })
            .await;
        handle.forwarded();
    }
}

/// BPv7 echo endpoint (`ipn:<node>.7` and `dtn://<node>/echo`): reflects received payloads
/// back to the source EID using the matching local destination EID as reply source.
pub async fn echo_endpoint(spool: &EmbassySpool, echo_eids: &[Eid]) -> ! {
    loop {
        let handle = spool.receive_any(echo_eids).await;
        let src = handle.header().src.clone();
        let reply_src = handle.header().dest.clone();
        if src == Eid::Null || echo_eids.iter().any(|e| eid_matches(e, &src)) {
            println!("BPA echo: ignoring bundle from {src}");
            handle.processed();
            continue;
        }

        let bundle = handle.bundle();
        let reply = match bundle
            .metadata()
            .block_data(1, bundle.serialized(), &KeySet::EMPTY)
        {
            Ok(payload) => {
                let ts = spool.allocate_creation_timestamp();
                let seq = ts.sequence_number();
                let builder = Builder::new(reply_src.clone(), src.clone())
                    .with_lifetime(DEFAULT_BUNDLE_LIFETIME);
                let payload_len = payload.as_ref().len();
                match FullBundle::from_builder(builder, ts, payload.as_ref()) {
                    Ok(reply) => {
                        println!(
                            "BPA echo: replying {payload_len} B from {reply_src} to {src} (seq={seq})"
                        );
                        Some(reply)
                    }
                    Err(err) => {
                        println!("BPA echo: failed to build reply bundle: {err}");
                        None
                    }
                }
            }
            Err(err) => {
                println!("BPA echo: failed to read payload block: {err}");
                None
            }
        };

        // Release the incoming bundle's spool slot before calling `put(reply)`
        // to avoid a spool-full deadlock when the spool is at capacity.
        handle.processed();

        if let Some(reply) = reply
            && let Err(err) = spool.put(reply).await
        {
            println!("BPA echo: spool put reply failed: {err}");
        }
    }
}
