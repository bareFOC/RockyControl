//! Platform-agnostic nearby robot discovery and BLE→Wi-Fi pairing traits (`rk-link`).
//!
//! Keeps `rk-ui` completely free of Android/JNI, `btleplug`, and `tokio` dependencies:
//! platform backends push updates behind a [`DiscoveryProvider`] polled once per frame.

/// Target Rocky MCU board family inferred from advertised device names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BoardKind {
    Esp32S3,
    Esp32P4C6,
    Rp2350,
    Unknown,
}

impl BoardKind {
    /// Infers the board family from a BLE/USB advertised name prefix.
    pub fn from_name(name: &str) -> Self {
        let upper = name.to_ascii_uppercase();
        if upper.starts_with("ROCKY-ESP32S3") || upper.contains("ESP32-S3") {
            Self::Esp32S3
        } else if upper.starts_with("ROCKY-ESP32P4") || upper.contains("ESP32-P4") {
            Self::Esp32P4C6
        } else if upper.starts_with("ROCKY-RP2350") || upper.contains("RP2350") {
            Self::Rp2350
        } else {
            Self::Unknown
        }
    }

    pub const fn badge_label(self) -> &'static str {
        match self {
            Self::Esp32S3 => "ESP32-S3",
            Self::Esp32P4C6 => "P4+C6",
            Self::Rp2350 => "RP2350",
            Self::Unknown => "MCU",
        }
    }
}

/// Transport medium over which a nearby robot was discovered.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LinkMedium {
    Ble,
    WifiUdp,
    UsbNetUdp,
    UsbSerial,
}

impl LinkMedium {
    pub const fn pill_label(self) -> &'static str {
        match self {
            Self::Ble => "BLE",
            Self::WifiUdp => "Wi-Fi",
            Self::UsbNetUdp => "USB-Net",
            Self::UsbSerial => "USB",
        }
    }
}

/// Operator Wi-Fi mode preference passed into BLE provisioning.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum WifiHint {
    #[default]
    Auto,
    Ap,
    Sta,
}

impl WifiHint {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Auto => "Auto",
            Self::Ap => "AP Hotspot",
            Self::Sta => "Router STA",
        }
    }
}

/// A single nearby Rocky robot surfaced by a [`DiscoveryProvider`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiscoveredDevice {
    /// Stable identifier (BLE MAC, `ip:port`, or USB serial path).
    pub id: String,
    /// Human-readable advertised name (e.g., `"ROCKY-ESP32S3-001"`).
    pub name: String,
    pub board: BoardKind,
    pub medium: LinkMedium,
    pub rssi_dbm: Option<i8>,
    pub ipv4: Option<[u8; 4]>,
    pub ctrl_port: u16,
    pub last_seen_ms: u64,
    pub remembered: bool,
}

impl DiscoveredDevice {
    /// Maps RSSI (dBm) to a 0..=4 bar strength meter.
    ///
    /// - `> -60 dBm` -> 4 bars
    /// - `-60..=-70 dBm` -> 3 bars
    /// - `-71..=-80 dBm` -> 2 bars
    /// - `< -80 dBm` -> 1 bar
    /// - `None` (wired USB) -> 4 bars
    pub fn rssi_bars(&self) -> u8 {
        match self.rssi_dbm {
            None => 4,
            Some(r) if r > -60 => 4,
            Some(r) if r >= -70 => 3,
            Some(r) if r >= -80 => 2,
            Some(_) => 1,
        }
    }

    /// Formats `ip:port` if an IPv4 address is already known.
    pub fn udp_addr(&self) -> Option<String> {
        let ip = self.ipv4?;
        Some(format!("{}.{}.{}.{}:{}", ip[0], ip[1], ip[2], ip[3], self.ctrl_port))
    }
}

/// Current state of the non-blocking BLE -> Wi-Fi pairing state machine.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum PairState {
    #[default]
    Idle,
    Scanning,
    PairingBle {
        device_name: String,
    },
    NegotiatingWifi {
        device_name: String,
        mode: WifiHint,
    },
    JoiningHotspot {
        ssid: String,
    },
    Ready {
        device_name: String,
        addr: String,
        mode: String,
    },
    Failed {
        reason: String,
        fallback_hint: Option<String>,
    },
}

impl PairState {
    pub fn is_busy(&self) -> bool {
        matches!(
            self,
            Self::PairingBle { .. } | Self::NegotiatingWifi { .. } | Self::JoiningHotspot { .. }
        )
    }

    pub fn is_active_strip(&self) -> bool {
        !matches!(self, Self::Idle | Self::Scanning)
    }
}

/// Sorts discovered devices in-place: remembered first, then strongest RSSI, then name.
pub fn sort_discovered_devices(devices: &mut [DiscoveredDevice]) {
    devices.sort_by(|a, b| {
        b.remembered
            .cmp(&a.remembered)
            .then_with(|| {
                let ra = a.rssi_dbm.unwrap_or(0);
                let rb = b.rssi_dbm.unwrap_or(0);
                rb.cmp(&ra)
            })
            .then_with(|| a.name.cmp(&b.name))
    });
}

/// Removes devices not seen within `max_age_ms` of `now_ms`.
pub fn evict_stale_devices(devices: &mut Vec<DiscoveredDevice>, now_ms: u64, max_age_ms: u64) {
    devices.retain(|d| now_ms.saturating_sub(d.last_seen_ms) <= max_age_ms);
}

/// Default staleness window for nearby BLE/mDNS discovery entries (10 s).
pub const DEFAULT_DEVICE_STALE_MS: u64 = 10_000;

/// Platform-agnostic discovery and provisioning provider polled by `rk-ui`.
pub trait DiscoveryProvider: Send {
    fn start_scan(&mut self);
    fn stop_scan(&mut self);
    fn is_scanning(&self) -> bool;
    fn devices(&self) -> &[DiscoveredDevice];
    fn pair_state(&self) -> &PairState;
    fn request_pair(
        &mut self,
        device_id: &str,
        hint: WifiHint,
        sta_ssid: Option<&str>,
        sta_pass: Option<&str>,
    );
    fn cancel_pair(&mut self);
    fn poll(&mut self, now_ms: u64);
    /// Optional human-readable hint when OS permissions or Bluetooth radio are unavailable.
    fn permission_hint(&self) -> Option<&'static str> {
        None
    }
}

/// Default no-op provider for Web WASM and headless builds without BLE/USB discovery.
#[derive(Default)]
pub struct NullDiscoveryProvider {
    pair_state: PairState,
}

impl DiscoveryProvider for NullDiscoveryProvider {
    fn start_scan(&mut self) {}
    fn stop_scan(&mut self) {}
    fn is_scanning(&self) -> bool {
        false
    }
    fn devices(&self) -> &[DiscoveredDevice] {
        &[]
    }
    fn pair_state(&self) -> &PairState {
        &self.pair_state
    }
    fn request_pair(
        &mut self,
        _device_id: &str,
        _hint: WifiHint,
        _sta_ssid: Option<&str>,
        _sta_pass: Option<&str>,
    ) {
        self.pair_state = PairState::Failed {
            reason: "Automatic discovery is not available on this platform.".to_string(),
            fallback_hint: Some("Use Manual IP / Settings or Simulated Rocky.".to_string()),
        };
    }
    fn cancel_pair(&mut self) {
        self.pair_state = PairState::Idle;
    }
    fn poll(&mut self, _now_ms: u64) {}
}

/// Deterministic fixture provider for unit tests, headless UI checks, and demos.
pub struct MockDiscoveryProvider {
    scanning: bool,
    devices: Vec<DiscoveredDevice>,
    pair_state: PairState,
    permission_hint: Option<&'static str>,
    pair_started_ms: Option<u64>,
    pair_target_name: String,
    pair_hint: WifiHint,
}

impl MockDiscoveryProvider {
    pub fn with_default_fixtures() -> Self {
        let mut devices = vec![
            DiscoveredDevice {
                id: "53:4B:43:4F:52:C0".to_string(),
                name: "ROCKY-ESP32S3-001".to_string(),
                board: BoardKind::Esp32S3,
                medium: LinkMedium::Ble,
                rssi_dbm: Some(-68),
                ipv4: None,
                ctrl_port: 7777,
                last_seen_ms: 0,
                remembered: true,
            },
            DiscoveredDevice {
                id: "/dev/serial/by-id/ROCKY-RP2350-001".to_string(),
                name: "ROCKY-RP2350-001".to_string(),
                board: BoardKind::Rp2350,
                medium: LinkMedium::UsbNetUdp,
                rssi_dbm: None,
                ipv4: Some([10, 42, 0, 2]),
                ctrl_port: 7777,
                last_seen_ms: 0,
                remembered: false,
            },
        ];
        sort_discovered_devices(&mut devices);
        Self {
            scanning: false,
            devices,
            pair_state: PairState::Idle,
            permission_hint: None,
            pair_started_ms: None,
            pair_target_name: String::new(),
            pair_hint: WifiHint::Auto,
        }
    }

    pub fn empty() -> Self {
        Self {
            scanning: false,
            devices: Vec::new(),
            pair_state: PairState::Idle,
            permission_hint: None,
            pair_started_ms: None,
            pair_target_name: String::new(),
            pair_hint: WifiHint::Auto,
        }
    }

    pub fn set_permission_hint(&mut self, hint: Option<&'static str>) {
        self.permission_hint = hint;
    }

    pub fn set_pair_state(&mut self, state: PairState) {
        self.pair_state = state;
        self.pair_started_ms = None;
    }
}

impl DiscoveryProvider for MockDiscoveryProvider {
    fn start_scan(&mut self) {
        self.scanning = true;
        if matches!(self.pair_state, PairState::Idle) {
            self.pair_state = PairState::Scanning;
        }
    }

    fn stop_scan(&mut self) {
        self.scanning = false;
        if matches!(self.pair_state, PairState::Scanning) {
            self.pair_state = PairState::Idle;
        }
    }

    fn is_scanning(&self) -> bool {
        self.scanning
    }

    fn devices(&self) -> &[DiscoveredDevice] {
        &self.devices
    }

    fn pair_state(&self) -> &PairState {
        &self.pair_state
    }

    fn request_pair(
        &mut self,
        device_id: &str,
        hint: WifiHint,
        _sta_ssid: Option<&str>,
        _sta_pass: Option<&str>,
    ) {
        let name = self
            .devices
            .iter()
            .find(|d| d.id == device_id)
            .map(|d| d.name.clone())
            .unwrap_or_else(|| device_id.to_string());
        self.scanning = false;
        self.pair_target_name = name.clone();
        self.pair_hint = hint;
        self.pair_started_ms = Some(0);
        self.pair_state = PairState::PairingBle { device_name: name };
    }

    fn cancel_pair(&mut self) {
        self.pair_started_ms = None;
        self.pair_state = PairState::Idle;
    }

    fn poll(&mut self, now_ms: u64) {
        let Some(started) = self.pair_started_ms else {
            return;
        };
        let elapsed = if started == 0 {
            self.pair_started_ms = Some(now_ms.max(1));
            0
        } else {
            now_ms.saturating_sub(started)
        };
        if elapsed >= 900 {
            self.pair_state = PairState::Ready {
                device_name: self.pair_target_name.clone(),
                addr: "192.168.4.1:7777".to_string(),
                mode: match self.pair_hint {
                    WifiHint::Sta => "STA".to_string(),
                    WifiHint::Ap | WifiHint::Auto => "AP".to_string(),
                },
            };
            self.pair_started_ms = None;
        } else if elapsed >= 600 {
            self.pair_state = PairState::JoiningHotspot {
                ssid: "Rocky-ESP32S3".to_string(),
            };
        } else if elapsed >= 300 {
            self.pair_state = PairState::NegotiatingWifi {
                device_name: self.pair_target_name.clone(),
                mode: self.pair_hint,
            };
        }
    }

    fn permission_hint(&self) -> Option<&'static str> {
        self.permission_hint
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn board_kind_infers_from_prefix() {
        assert_eq!(BoardKind::from_name("ROCKY-ESP32S3-001"), BoardKind::Esp32S3);
        assert_eq!(BoardKind::from_name("ROCKY-ESP32P4-002"), BoardKind::Esp32P4C6);
        assert_eq!(BoardKind::from_name("ROCKY-RP2350-001"), BoardKind::Rp2350);
        assert_eq!(BoardKind::from_name("SomeOtherBoard"), BoardKind::Unknown);
    }

    #[test]
    fn rssi_bars_match_spec() {
        let mk = |rssi_dbm| DiscoveredDevice {
            id: "x".into(),
            name: "ROCKY-ESP32S3-001".into(),
            board: BoardKind::Esp32S3,
            medium: LinkMedium::Ble,
            rssi_dbm,
            ipv4: None,
            ctrl_port: 7777,
            last_seen_ms: 0,
            remembered: false,
        };
        assert_eq!(mk(None).rssi_bars(), 4);
        assert_eq!(mk(Some(-55)).rssi_bars(), 4);
        assert_eq!(mk(Some(-68)).rssi_bars(), 3);
        assert_eq!(mk(Some(-75)).rssi_bars(), 2);
        assert_eq!(mk(Some(-89)).rssi_bars(), 1);
    }

    #[test]
    fn sorting_puts_remembered_first_then_rssi() {
        let mut devs = vec![
            DiscoveredDevice {
                id: "1".into(),
                name: "ROCKY-ESP32S3-A".into(),
                board: BoardKind::Esp32S3,
                medium: LinkMedium::Ble,
                rssi_dbm: Some(-55),
                ipv4: None,
                ctrl_port: 7777,
                last_seen_ms: 100,
                remembered: false,
            },
            DiscoveredDevice {
                id: "2".into(),
                name: "ROCKY-ESP32S3-B".into(),
                board: BoardKind::Esp32S3,
                medium: LinkMedium::Ble,
                rssi_dbm: Some(-78),
                ipv4: None,
                ctrl_port: 7777,
                last_seen_ms: 100,
                remembered: true,
            },
            DiscoveredDevice {
                id: "3".into(),
                name: "ROCKY-ESP32S3-C".into(),
                board: BoardKind::Esp32S3,
                medium: LinkMedium::Ble,
                rssi_dbm: Some(-62),
                ipv4: None,
                ctrl_port: 7777,
                last_seen_ms: 100,
                remembered: false,
            },
        ];
        sort_discovered_devices(&mut devs);
        assert_eq!(devs[0].id, "2");
        assert_eq!(devs[1].id, "1");
        assert_eq!(devs[2].id, "3");
    }

    #[test]
    fn stale_eviction_drops_old_entries() {
        let mut devs = vec![
            DiscoveredDevice {
                id: "old".into(),
                name: "OLD".into(),
                board: BoardKind::Esp32S3,
                medium: LinkMedium::Ble,
                rssi_dbm: Some(-70),
                ipv4: None,
                ctrl_port: 7777,
                last_seen_ms: 1_000,
                remembered: false,
            },
            DiscoveredDevice {
                id: "fresh".into(),
                name: "FRESH".into(),
                board: BoardKind::Esp32S3,
                medium: LinkMedium::Ble,
                rssi_dbm: Some(-70),
                ipv4: None,
                ctrl_port: 7777,
                last_seen_ms: 8_000,
                remembered: false,
            },
        ];
        evict_stale_devices(&mut devs, 12_000, DEFAULT_DEVICE_STALE_MS);
        assert_eq!(devs.len(), 1);
        assert_eq!(devs[0].id, "fresh");
    }

    #[test]
    fn mock_provider_advances_pair_state() {
        let mut mock = MockDiscoveryProvider::with_default_fixtures();
        mock.start_scan();
        assert!(mock.is_scanning());
        mock.request_pair("53:4B:43:4F:52:C0", WifiHint::Auto, None, None);
        assert!(matches!(mock.pair_state(), PairState::PairingBle { .. }));
        mock.poll(100);
        mock.poll(450);
        assert!(matches!(mock.pair_state(), PairState::NegotiatingWifi { .. }));
        mock.poll(750);
        assert!(matches!(mock.pair_state(), PairState::JoiningHotspot { .. }));
        mock.poll(1_050);
        assert!(matches!(mock.pair_state(), PairState::Ready { .. }));
    }
}
