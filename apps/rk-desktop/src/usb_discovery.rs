//! Desktop USB CDC-ACM discovery provider for Rocky Mk1 (`rk-desktop`).
//!
//! Scans `/dev/serial/by-id/` so plugged-in `ROCKY-ESP32S3` / `ROCKY-ESP32P4` boards
//! show up immediately in the Home `Connect` modal instead of being disabled.

use rk_link::{BoardKind, DiscoveredDevice, DiscoveryProvider, LinkMedium, PairState, WifiHint};

pub struct DesktopUsbDiscovery {
    scanning: bool,
    devices: Vec<DiscoveredDevice>,
    pair_state: PairState,
    last_poll_ms: u64,
}

impl Default for DesktopUsbDiscovery {
    fn default() -> Self {
        let mut s = Self {
            scanning: false,
            devices: Vec::new(),
            pair_state: PairState::Idle,
            last_poll_ms: 0,
        };
        s.refresh(0);
        s
    }
}

impl DesktopUsbDiscovery {
    fn refresh(&mut self, now_ms: u64) {
        self.devices.clear();
        let ports = rk_link::hardware_setup::detect_passthrough_serial_ports();
        if let Some(port) = ports.into_iter().find(|p| p.contains("ROCKY")) {
            let name = if port.contains("ESP32P4") {
                "ROCKY-ESP32P4-001"
            } else {
                "ROCKY-ESP32S3-001"
            };
            let board = BoardKind::Esp32S3;
            self.devices.push(DiscoveredDevice {
                id: port,
                name: name.to_string(),
                board,
                medium: LinkMedium::UsbSerial,
                rssi_dbm: None,
                ipv4: None,
                ctrl_port: 0,
                last_seen_ms: now_ms,
                remembered: true,
            });
        }
    }
}

impl DiscoveryProvider for DesktopUsbDiscovery {
    fn start_scan(&mut self) {
        self.scanning = true;
        self.refresh(self.last_poll_ms);
    }

    fn stop_scan(&mut self) {
        self.scanning = false;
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
        _device_id: &str,
        _hint: WifiHint,
        _sta_ssid: Option<&str>,
        _sta_pass: Option<&str>,
    ) {
    }

    fn cancel_pair(&mut self) {
        self.pair_state = PairState::Idle;
    }

    fn poll(&mut self, now_ms: u64) {
        if now_ms.saturating_sub(self.last_poll_ms) >= 1000 {
            self.last_poll_ms = now_ms;
            self.refresh(now_ms);
        }
    }
}
