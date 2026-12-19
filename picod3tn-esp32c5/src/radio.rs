//! ESP32-C5 Wi-Fi and ESP-NOW radio initialization (2.4 GHz or 5.6 GHz).

use esp_hal::peripherals::WIFI;
use esp_radio::esp_now::{
    BROADCAST_ADDRESS, EspNowError, EspNowManager, EspNowReceiver, EspNowSender,
    EspNowWifiInterface, PeerInfo, PhyMode, RateConfig, WifiPhyRate,
};
use esp_radio::wifi::{
    BandMode, Config as WifiConfig, ControllerConfig, CountryInfo, Protocol, Protocols,
    WifiController,
};

#[cfg(not(any(feature = "band-2g", feature = "band-5g")))]
compile_error!("Select exactly one band feature: `band-2g` or `band-5g`.");

#[cfg(all(feature = "band-2g", feature = "band-5g"))]
compile_error!("Band features `band-2g` and `band-5g` are mutually exclusive.");

/// Maximum ESP-NOW payload length in bytes (matches `esp-pdu-protocol`).
pub const MAX_ESPNOW_PDU_LEN: usize = 250;

/// Maximum ESP32-C5 Wi-Fi TX power in quarter-dBm units (20.0 dBm).
pub const MAX_TX_POWER_QDBM: i8 = 80;

#[cfg(feature = "band-2g")]
pub const DEFAULT_CHANNEL: u8 = 1;
#[cfg(feature = "band-2g")]
pub const BAND_LABEL: &str = "2.4 GHz";
#[cfg(feature = "band-2g")]
pub const PHY_MODE: PhyMode = PhyMode::_11b;
#[cfg(feature = "band-2g")]
pub const PHY_RATE: WifiPhyRate = WifiPhyRate::Rate1mL;
#[cfg(feature = "band-2g")]
pub const PHY_RATE_LABEL: &str = "1m";

#[cfg(feature = "band-5g")]
pub const DEFAULT_CHANNEL: u8 = 149;
#[cfg(feature = "band-5g")]
pub const BAND_LABEL: &str = "5.6 GHz";
#[cfg(feature = "band-5g")]
pub const PHY_MODE: PhyMode = PhyMode::_11a;
#[cfg(feature = "band-5g")]
pub const PHY_RATE: WifiPhyRate = WifiPhyRate::Rate6m;
#[cfg(feature = "band-5g")]
pub const PHY_RATE_LABEL: &str = "6m";

/// Initialized ESP-NOW radio handles.
///
/// `_wifi_controller` must remain alive for the lifetime of the radio stack.
pub struct EspNowRadio<'d> {
    _wifi_controller: WifiController<'d>,
    #[allow(dead_code)]
    pub manager: EspNowManager,
    pub sender: EspNowSender,
    pub receiver: EspNowReceiver,
}

const fn default_rate_config() -> RateConfig {
    RateConfig {
        phy_mode: PHY_MODE,
        rate: PHY_RATE,
        ersu: false,
        dcm: false,
    }
}

/// Initialize Wi-Fi in Station mode (FR regulatory domain) and split ESP-NOW handles.
pub fn init_esp_now<'d>(wifi: WIFI<'d>) -> EspNowRadio<'d> {
    // Always set the French (FR / ETSI / IARU Region 1) regulatory domain explicitly;
    // esp-radio defaults to "CN" if omitted.
    let controller_config = ControllerConfig::default()
        .with_country_info(CountryInfo::from(*b"FR"))
        .with_initial_config(WifiConfig::Station(Default::default()));
    let mut wifi_controller = WifiController::new(wifi, controller_config)
        .expect("failed to initialize Wi-Fi controller");

    #[cfg(feature = "band-2g")]
    {
        wifi_controller
            .set_band_mode(BandMode::_2_4G)
            .expect("failed to set 2.4 GHz band mode");
        wifi_controller
            .set_protocols(Protocols::default().with_2_4(Protocol::B | Protocol::G | Protocol::N))
            .expect("failed to set 2.4 GHz protocols");
    }

    #[cfg(feature = "band-5g")]
    {
        wifi_controller
            .set_band_mode(BandMode::_5G)
            .expect("failed to set 5 GHz band mode");
        wifi_controller
            .set_protocols(Protocols::default().with_5(Protocol::A | Protocol::AC | Protocol::AX))
            .expect("failed to set 5 GHz protocols");
    }

    wifi_controller
        .set_max_tx_power(MAX_TX_POWER_QDBM)
        .expect("failed to set max TX power");

    let esp_now = wifi_controller.esp_now();
    let (manager, sender, receiver) = esp_now.split();

    manager
        .set_channel(DEFAULT_CHANNEL)
        .expect("failed to set default ESP-NOW channel");
    manager
        .set_peer_rate(&BROADCAST_ADDRESS, default_rate_config())
        .expect("failed to set broadcast peer PHY rate");

    EspNowRadio {
        _wifi_controller: wifi_controller,
        manager,
        sender,
        receiver,
    }
}

/// Register a unicast ESP-NOW peer (if not already present) and configure its PHY rate.
#[allow(dead_code)]
pub fn add_unicast_peer(
    manager: &EspNowManager,
    peer_address: [u8; 6],
    channel: u8,
) -> Result<(), EspNowError> {
    if !manager.peer_exists(&peer_address) {
        manager.add_peer(PeerInfo {
            interface: EspNowWifiInterface::Station,
            peer_address,
            lmk: None,
            channel: Some(channel),
            encrypt: false,
        })?;
    }
    manager.set_peer_rate(&peer_address, default_rate_config())
}
