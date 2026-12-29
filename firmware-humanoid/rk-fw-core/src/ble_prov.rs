//! Shared `#![no_std]` BLE → Wi-Fi provisioning wire contract for Rocky MCUs.
//!
//! Designed for DJI Action/Pocket-style onboarding over BLE GATT, then handing off
//! high-rate control/telemetry (`UDP :7777`) and passthrough (`UDP :7779`) to Wi-Fi:
//! - **`rk-esp32s3`**: on-chip `esp-radio` (`wifi` + `ble` + `coex`)
//! - **`rk-esp32p4` + ESP32-C6**: companion ESP32-C6 over SDIO (`esp-hosted`)
//! - **Host (`rk-link` / Python `bleak`)**: single onboarding flow for both boards.
//!
//! All integers are little-endian. No heap allocation.

/// Default UDP ports exposed once Wi-Fi (AP or STA) is up.
pub const WIFI_CTRL_UDP_PORT: u16 = 7777;
pub const WIFI_PASSTHROUGH_UDP_PORT: u16 = 7779;

/// Default AP IPv4 address (`192.168.4.1/24`) when running in hotspot mode.
pub const WIFI_AP_DEFAULT_IPV4: [u8; 4] = [192, 168, 4, 1];
pub const WIFI_AP_DEFAULT_PREFIX_LEN: u8 = 24;
pub const WIFI_AP_DEFAULT_CHANNEL: u8 = 6;
pub const WIFI_MAX_SSID_LEN: usize = 32;
pub const WIFI_MAX_PASS_LEN: usize = 64;

/// Custom 128-bit GATT UUIDs (standard base: `524B5333-xxxx-4D43-5501-524F434B5900`,
/// ASCII prefix `"RKS3"..."MCU\x01ROCKY\0"`).
pub const ROCKY_PROV_SERVICE_UUID: &str = "524b5333-0001-4d43-5501-524f434b5900";
pub const ROCKY_PROV_STATUS_CHAR_UUID: &str = "524b5333-0002-4d43-5501-524f434b5900";
pub const ROCKY_PROV_CMD_CHAR_UUID: &str = "524b5333-0003-4d43-5501-524f434b5900";

/// Little-endian 16-byte UUID bytes for `trouble-host` / embedded GATT tables.
pub const ROCKY_PROV_SERVICE_UUID_BYTES: [u8; 16] = [
    0x00, 0x59, 0x4b, 0x43, 0x4f, 0x52, 0x01, 0x55,
    0x43, 0x4d, 0x01, 0x00, 0x33, 0x53, 0x4b, 0x52,
];
pub const ROCKY_PROV_STATUS_CHAR_UUID_BYTES: [u8; 16] = [
    0x00, 0x59, 0x4b, 0x43, 0x4f, 0x52, 0x01, 0x55,
    0x43, 0x4d, 0x02, 0x00, 0x33, 0x53, 0x4b, 0x52,
];
pub const ROCKY_PROV_CMD_CHAR_UUID_BYTES: [u8; 16] = [
    0x00, 0x59, 0x4b, 0x43, 0x4f, 0x52, 0x01, 0x55,
    0x43, 0x4d, 0x03, 0x00, 0x33, 0x53, 0x4b, 0x52,
];

/// Current Wi-Fi operating mode.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WifiMode {
    Off = 0,
    Ap = 1,
    Sta = 2,
}

impl WifiMode {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Off),
            1 => Some(Self::Ap),
            2 => Some(Self::Sta),
            _ => None,
        }
    }
}

/// Current Wi-Fi connection lifecycle state.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WifiState {
    Idle = 0,
    Starting = 1,
    Connecting = 2,
    Connected = 3,
    Failed = 4,
}

impl WifiState {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Idle),
            1 => Some(Self::Starting),
            2 => Some(Self::Connecting),
            3 => Some(Self::Connected),
            4 => Some(Self::Failed),
            _ => None,
        }
    }
}

/// Compact command written to `ROCKY_PROV_CMD_CHAR_UUID`.
///
/// Wire format:
/// - `[0x01]` — `GetStatus`
/// - `[0x02, channel, ssid_len, pass_len, ssid..., pass...]` — `StartAp`
/// - `[0x03, save_flag, ssid_len, pass_len, ssid..., pass...]` — `ConnectSta`
/// - `[0x04]` — `StopWifi`
/// - `[0x05, 0x07, 0xB0, 0xAD, 0xDE]` — `RebootDownload` (`0xDEAD_B007` LE)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProvCommand {
    GetStatus,
    StartAp {
        channel: u8,
        ssid_len: u8,
        pass_len: u8,
        ssid: [u8; WIFI_MAX_SSID_LEN],
        password: [u8; WIFI_MAX_PASS_LEN],
    },
    ConnectSta {
        save_to_flash: bool,
        ssid_len: u8,
        pass_len: u8,
        ssid: [u8; WIFI_MAX_SSID_LEN],
        password: [u8; WIFI_MAX_PASS_LEN],
    },
    StopWifi,
    RebootDownload,
}

pub const PROV_CMD_MAX_BYTES: usize = 4 + WIFI_MAX_SSID_LEN + WIFI_MAX_PASS_LEN;

impl ProvCommand {
    /// Encodes a provisioning command into `out`, returning bytes written.
    pub fn encode(&self, out: &mut [u8; PROV_CMD_MAX_BYTES]) -> usize {
        match *self {
            Self::GetStatus => {
                out[0] = 0x01;
                1
            }
            Self::StartAp {
                channel,
                ssid_len,
                pass_len,
                ssid,
                password,
            } => {
                let slen = (ssid_len as usize).min(WIFI_MAX_SSID_LEN);
                let plen = (pass_len as usize).min(WIFI_MAX_PASS_LEN);
                out[0] = 0x02;
                out[1] = channel;
                out[2] = slen as u8;
                out[3] = plen as u8;
                out[4..4 + slen].copy_from_slice(&ssid[..slen]);
                out[4 + slen..4 + slen + plen].copy_from_slice(&password[..plen]);
                4 + slen + plen
            }
            Self::ConnectSta {
                save_to_flash,
                ssid_len,
                pass_len,
                ssid,
                password,
            } => {
                let slen = (ssid_len as usize).min(WIFI_MAX_SSID_LEN);
                let plen = (pass_len as usize).min(WIFI_MAX_PASS_LEN);
                out[0] = 0x03;
                out[1] = if save_to_flash { 1 } else { 0 };
                out[2] = slen as u8;
                out[3] = plen as u8;
                out[4..4 + slen].copy_from_slice(&ssid[..slen]);
                out[4 + slen..4 + slen + plen].copy_from_slice(&password[..plen]);
                4 + slen + plen
            }
            Self::StopWifi => {
                out[0] = 0x04;
                1
            }
            Self::RebootDownload => {
                out[0] = 0x05;
                out[1..5].copy_from_slice(&0xDEAD_B007u32.to_le_bytes());
                5
            }
        }
    }

    pub fn decode(bytes: &[u8]) -> Option<Self> {
        let &op = bytes.first()?;
        match op {
            0x01 => Some(Self::GetStatus),
            0x02 | 0x03 => {
                if bytes.len() < 4 {
                    return None;
                }
                let arg = bytes[1];
                let slen = bytes[2] as usize;
                let plen = bytes[3] as usize;
                if slen == 0 || slen > WIFI_MAX_SSID_LEN || plen > WIFI_MAX_PASS_LEN {
                    return None;
                }
                if bytes.len() < 4 + slen + plen {
                    return None;
                }
                let mut ssid = [0u8; WIFI_MAX_SSID_LEN];
                let mut password = [0u8; WIFI_MAX_PASS_LEN];
                ssid[..slen].copy_from_slice(&bytes[4..4 + slen]);
                password[..plen].copy_from_slice(&bytes[4 + slen..4 + slen + plen]);
                if op == 0x02 {
                    let ch = if (1..=13).contains(&arg) {
                        arg
                    } else {
                        WIFI_AP_DEFAULT_CHANNEL
                    };
                    Some(Self::StartAp {
                        channel: ch,
                        ssid_len: slen as u8,
                        pass_len: plen as u8,
                        ssid,
                        password,
                    })
                } else {
                    Some(Self::ConnectSta {
                        save_to_flash: arg != 0,
                        ssid_len: slen as u8,
                        pass_len: plen as u8,
                        ssid,
                        password,
                    })
                }
            }
            0x04 => Some(Self::StopWifi),
            0x05 => {
                if bytes.len() >= 5 && &bytes[1..5] == &0xDEAD_B007u32.to_le_bytes() {
                    Some(Self::RebootDownload)
                } else {
                    None
                }
            }
            _ => None,
        }
    }
}

/// Fixed-header status payload read/notified from `ROCKY_PROV_STATUS_CHAR_UUID`.
///
/// Wire format (12-byte header + `ssid_len` bytes, max 44 bytes):
/// - `[0]`: `version` (`1`)
/// - `[1]`: `WifiMode`
/// - `[2]`: `WifiState`
/// - `[3]`: `rssi` (`i8` as `u8`, `0` when unknown/AP)
/// - `[4..8]`: `ipv4` (4 octets)
/// - `[8..10]`: `ctrl_port` (`u16` LE, `7777`)
/// - `[10..12]`: `pt_port` (`u16` LE, `7779`)
/// - `[12]`: `ssid_len`
/// - `[13..13+ssid_len]`: active SSID UTF-8 bytes
pub const PROV_STATUS_MAX_BYTES: usize = 13 + WIFI_MAX_SSID_LEN;
pub const PROV_PROTOCOL_VERSION: u8 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProvStatus {
    pub mode: WifiMode,
    pub state: WifiState,
    pub rssi: i8,
    pub ipv4: [u8; 4],
    pub ctrl_port: u16,
    pub pt_port: u16,
    pub ssid_len: u8,
    pub ssid: [u8; WIFI_MAX_SSID_LEN],
}

impl ProvStatus {
    pub const fn new_idle() -> Self {
        Self {
            mode: WifiMode::Off,
            state: WifiState::Idle,
            rssi: 0,
            ipv4: [0; 4],
            ctrl_port: WIFI_CTRL_UDP_PORT,
            pt_port: WIFI_PASSTHROUGH_UDP_PORT,
            ssid_len: 0,
            ssid: [0; WIFI_MAX_SSID_LEN],
        }
    }

    pub fn set_ssid(&mut self, s: &str) {
        let b = s.as_bytes();
        let n = b.len().min(WIFI_MAX_SSID_LEN);
        self.ssid.fill(0);
        self.ssid[..n].copy_from_slice(&b[..n]);
        self.ssid_len = n as u8;
    }

    pub fn encode(&self, out: &mut [u8; PROV_STATUS_MAX_BYTES]) -> usize {
        let n = (self.ssid_len as usize).min(WIFI_MAX_SSID_LEN);
        out[0] = PROV_PROTOCOL_VERSION;
        out[1] = self.mode as u8;
        out[2] = self.state as u8;
        out[3] = self.rssi as u8;
        out[4..8].copy_from_slice(&self.ipv4);
        out[8..10].copy_from_slice(&self.ctrl_port.to_le_bytes());
        out[10..12].copy_from_slice(&self.pt_port.to_le_bytes());
        out[12] = n as u8;
        out[13..13 + n].copy_from_slice(&self.ssid[..n]);
        13 + n
    }

    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < 13 || bytes[0] != PROV_PROTOCOL_VERSION {
            return None;
        }
        let mode = WifiMode::from_u8(bytes[1])?;
        let state = WifiState::from_u8(bytes[2])?;
        let rssi = bytes[3] as i8;
        let ipv4 = [bytes[4], bytes[5], bytes[6], bytes[7]];
        let ctrl_port = u16::from_le_bytes([bytes[8], bytes[9]]);
        let pt_port = u16::from_le_bytes([bytes[10], bytes[11]]);
        let slen = bytes[12] as usize;
        if slen > WIFI_MAX_SSID_LEN || bytes.len() < 13 + slen {
            return None;
        }
        let mut ssid = [0u8; WIFI_MAX_SSID_LEN];
        ssid[..slen].copy_from_slice(&bytes[13..13 + slen]);
        Some(Self {
            mode,
            state,
            rssi,
            ipv4,
            ctrl_port,
            pt_port,
            ssid_len: slen as u8,
            ssid,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prov_status_roundtrip() {
        let mut st = ProvStatus::new_idle();
        st.mode = WifiMode::Ap;
        st.state = WifiState::Connected;
        st.rssi = -67;
        st.ipv4 = [192, 168, 4, 1];
        st.set_ssid("Rocky-ESP32S3");
        let mut buf = [0u8; PROV_STATUS_MAX_BYTES];
        let n = st.encode(&mut buf);
        assert_eq!(ProvStatus::decode(&buf[..n]), Some(st));
    }

    #[test]
    fn prov_cmd_roundtrip() {
        let mut ssid = [0u8; WIFI_MAX_SSID_LEN];
        ssid[..4].copy_from_slice(b"Leap");
        let mut password = [0u8; WIFI_MAX_PASS_LEN];
        password[..8].copy_from_slice(b"secret12");
        let cmd = ProvCommand::ConnectSta {
            save_to_flash: true,
            ssid_len: 4,
            pass_len: 8,
            ssid,
            password,
        };
        let mut buf = [0u8; PROV_CMD_MAX_BYTES];
        let n = cmd.encode(&mut buf);
        assert_eq!(ProvCommand::decode(&buf[..n]), Some(cmd));
    }
}
