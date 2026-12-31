//! Hardware commissioning & sensor discovery client over `bareboot-passthrough` v2.
//!
//! Talks to both:
//! - USB composite CDC-ACM passthrough (`if02`, e.g. `/dev/serial/by-id/usb-...-if02` or `/dev/ttyACM1`)
//! - Wi-Fi / USB-Net UDP passthrough (`udp://<ip>:7779`)
//!
//! Uses only `std` (zero extra crate dependencies) so `rk-link` builds cleanly
//! on Desktop, Android (`aarch64-linux-android`), and Web (`wasm32`, graceful stub).

use std::collections::VecDeque;

/// Default UDP port for BareBoot passthrough on `rk-esp32s3` / `rk-esp32p4`.
pub const DEFAULT_PASSTHROUGH_UDP_PORT: u16 = 7779;
/// Default SoftAP Wi-Fi passthrough endpoint.
pub const DEFAULT_PASSTHROUGH_UDP_ENDPOINT: &str = "udp://192.168.4.1:7779";

/// Pinned MultiBus register addresses (single source of truth matching `barefoc-multibus`).
pub const REG_BOARD_NAME: u16 = 0x0328; // 16 B ASCII
pub const REG_JOINT0_NAME: u16 = 0x0338; // 12 B ASCII
pub const REG_JOINT1_NAME: u16 = 0x0344; // 12 B ASCII
pub const REG_JOINT2_NAME: u16 = 0x0350; // 12 B ASCII
pub const REG_JOINT3_NAME: u16 = 0x035C; // 12 B ASCII
pub const REG_SENSOR_ANGLE_PLANES: u16 = 0x0368; // 4 B [S0..S3]
pub const REG_SAVE_CONFIG: u16 = 0x0370; // u8 trigger
pub const REG_COUPLING_MASK_OFFSET: u16 = 0x0374; // u8
pub const REG_SENSOR_MAP: u16 = 0x0378; // 4 B [u8; 4]
pub const REG_SCHEMA_HASH: u16 = 0x037C; // u32 LE
pub const REG_MAG_SLOT0: u16 = 0x0380; // 16 B [Bx, By, Bz, |B|] f32 LE (mT)
pub const REG_MAG_SLOT1: u16 = 0x0390;
pub const REG_MAG_SLOT2: u16 = 0x03A0;
pub const REG_MAG_SLOT3: u16 = 0x03B0;
pub const REG_REBOOT_APP: u16 = 0x03D0; // write 0xA5
pub const CMD_REBOOT_APP: u8 = 0xA5;

/// `bareboot-passthrough` v2 wire constants (9-byte header with 2-byte LE length).
pub const PT_SYNC: u8 = 0xA5;
pub const PT_VERSION: u8 = 0x02;
pub const PT_HEADER_LEN: usize = 9;
pub const OP_PING: u8 = 0x01;
pub const OP_ENTER: u8 = 0x02;
pub const OP_EXIT: u8 = 0x03;
pub const OP_GET_INFO: u8 = 0x04;
pub const OP_READ: u8 = 0x10;
pub const OP_WRITE: u8 = 0x11;
pub const OP_SCAN_BUS: u8 = 0x20;
pub const BUS_LOCAL: u8 = 0xF0;

/// Sidebar pages in the `Hardware` screen (mirroring `bareConfig`'s workbench layout).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum HardwareTab {
    #[default]
    BoardsSensors,
    JointsZero,
    HealthPower,
    FirmwareOta,
}

impl HardwareTab {
    pub const ALL: [Self; 4] = [
        Self::BoardsSensors,
        Self::JointsZero,
        Self::HealthPower,
        Self::FirmwareOta,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::BoardsSensors => "Boards & Sensors",
            Self::JointsZero => "Joints & Zero",
            Self::HealthPower => "Health & Power",
            Self::FirmwareOta => "Firmware (OTA)",
        }
    }
}

/// Transport type for passthrough hardware commissioning.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum HardwareEndpointKind {
    #[default]
    UsbSerial,
    WifiUdp,
}

/// Reading from one 3D Hall magnetometer slot (`S0..S3`, `0x0380..=0x03B0`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MagSlotReading {
    pub bx_mt: f32,
    pub by_mt: f32,
    pub bz_mt: f32,
    pub norm_mt: f32,
    pub active: bool,
}

/// One scanned BareFOC actuator node and its connected sensor summary.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BoardSensorRow {
    pub addr: u8,
    pub board_name: String,
    pub joint_names: [String; 4],
    pub sensor_map: Option<[u8; 4]>,
    pub mag_slots: [MagSlotReading; 4],
    pub active_sensor_count: u8,
    pub status_note: String,
}

/// Diagnostic snapshot for one board (or the local bridge MCU `BUS_LOCAL`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BridgeHealthSnapshot {
    pub fw_version: u32,
    pub reset_reason: u32,
    pub boot_failures: u32,
    pub control_ticks: u32,
    pub max_step_us: u32,
    pub crash_len: u32,
}

/// Background worker commands.
#[derive(Clone, Debug)]
pub enum HardwareCommand {
    ScanBoards { endpoint: String, bus_id: u8 },
    ReadBridgeHealth { endpoint: String },
    SetJointName { endpoint: String, bus_id: u8, addr: u8, slot: u8, name: String },
    SetSensorMap { endpoint: String, bus_id: u8, addr: u8, map: [u8; 4] },
    SaveConfigNvm { endpoint: String, bus_id: u8, addr: u8 },
    RebootApp { endpoint: String, bus_id: u8, addr: u8 },
    RebootBridgeDownload { endpoint: String },
}

/// Results emitted by the non-blocking hardware worker.
#[derive(Clone, Debug)]
pub enum HardwareEvent {
    Status(String),
    Error(String),
    BoardsScanned { endpoint: String, bus_id: u8, rows: Vec<BoardSensorRow> },
    BridgeHealth(BridgeHealthSnapshot),
    ActionOk(String),
}

/// CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`, no reflection).
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Encodes one `bareboot-passthrough` v2 frame (`sync, ver, op, bus, node, hi, lo, len_lo, len_hi`).
pub fn encode_pt_frame(op: u8, bus: u8, node: u8, hi: u8, lo: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(PT_HEADER_LEN + payload.len() + 2);
    let len_bytes = (payload.len() as u16).to_le_bytes();
    out.push(PT_SYNC);
    out.push(PT_VERSION);
    out.push(op);
    out.push(bus);
    out.push(node);
    out.push(hi);
    out.push(lo);
    out.push(len_bytes[0]);
    out.push(len_bytes[1]);
    out.extend_from_slice(payload);
    let crc = crc16_ccitt(&out);
    out.extend_from_slice(&crc.to_le_bytes());
    out
}

/// Decodes the first valid `bareboot-passthrough` v2 frame from `buf`, returning
/// `(opcode, status, flags, payload, consumed_bytes)`.
pub fn try_decode_pt_frame(buf: &[u8]) -> Option<(u8, u8, u8, Vec<u8>, usize)> {
    let mut start = 0usize;
    while start < buf.len() {
        let Some(rel) = buf[start..].iter().position(|&b| b == PT_SYNC) else {
            return None;
        };
        let idx = start + rel;
        if buf.len() < idx + PT_HEADER_LEN {
            return None;
        }
        let plen = u16::from_le_bytes([buf[idx + 7], buf[idx + 8]]) as usize;
        let total = idx + PT_HEADER_LEN + plen + 2;
        if buf.len() < total {
            return None;
        }
        let frame = &buf[idx..total];
        let got_crc = u16::from_le_bytes([frame[frame.len() - 2], frame[frame.len() - 1]]);
        if crc16_ccitt(&frame[..frame.len() - 2]) == got_crc {
            return Some((
                frame[2],
                frame[5],
                frame[6],
                frame[PT_HEADER_LEN..PT_HEADER_LEN + plen].to_vec(),
                total,
            ));
        }
        start = idx + 1;
    }
    None
}

/// Decodes an `OP_SCAN_BUS` 16-byte bitmap into sorted 7-bit I2C addresses (`0x08..=0x77`).
pub fn decode_scan_bitmap(bitmap: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    for (byte_i, &b) in bitmap.iter().enumerate() {
        for bit_i in 0..8 {
            if (b >> bit_i) & 1 != 0 {
                let addr = (byte_i * 8 + bit_i) as u32;
                if (0x08..=0x77).contains(&addr) {
                    out.push(addr as u8);
                }
            }
        }
    }
    out
}

/// Normalizes a user endpoint string (e.g. `"192.168.4.1"` -> `"udp://192.168.4.1:7779"`).
pub fn normalize_passthrough_endpoint(input: &str) -> String {
    let trimmed = input.trim();
    if trimmed.is_empty() {
        return DEFAULT_PASSTHROUGH_UDP_ENDPOINT.to_string();
    }
    if trimmed.starts_with('/') || trimmed.starts_with("serial://") {
        return trimmed.to_string();
    }
    let body = trimmed
        .strip_prefix("udp://")
        .or_else(|| trimmed.strip_prefix("UDP://"))
        .unwrap_or(trimmed);
    if body.contains(':') {
        format!("udp://{body}")
    } else {
        format!("udp://{body}:{DEFAULT_PASSTHROUGH_UDP_PORT}")
    }
}

/// Auto-detects likely USB passthrough serial endpoints (`if02` first).
pub fn detect_passthrough_serial_ports() -> Vec<String> {
    #[cfg(target_os = "linux")]
    {
        let mut preferred = Vec::new();
        let mut fallback = Vec::new();
        if let Ok(entries) = std::fs::read_dir("/dev/serial/by-id") {
            for ent in entries.flatten() {
                let name = ent.file_name().to_string_lossy().to_string();
                let full = ent.path().to_string_lossy().to_string();
                if name.contains("ROCKY") && name.ends_with("if02") {
                    preferred.push(full);
                } else if name.ends_with("if02") {
                    fallback.push(full);
                }
            }
        }
        preferred.sort();
        fallback.sort();
        preferred.extend(fallback);
        if preferred.is_empty() {
            for candidate in ["/dev/ttyACM1", "/dev/ttyACM0", "/dev/ttyUSB0"] {
                if std::path::Path::new(candidate).exists() {
                    preferred.push(candidate.to_string());
                }
            }
        }
        preferred
    }
    #[cfg(not(target_os = "linux"))]
    {
        Vec::new()
    }
}

/// UI-side state & non-blocking command queue for the `Hardware` screen.
#[derive(Debug)]
pub struct HardwareSetupState {
    pub active_tab: HardwareTab,
    pub endpoint_kind: HardwareEndpointKind,
    pub endpoint: String,
    pub bus_id: u8,
    pub selected_node: Option<u8>,
    pub busy: bool,
    pub status_message: String,
    pub last_error: Option<String>,
    pub boards: Vec<BoardSensorRow>,
    pub bridge_health: Option<BridgeHealthSnapshot>,
    pub detected_ports: Vec<String>,
    pub edit_joint_slot: u8,
    pub edit_joint_name: String,
    pub edit_sensor_map: [u8; 4],
    pub firmware_path: String,
    pub events: VecDeque<HardwareEvent>,
    #[cfg(not(target_arch = "wasm32"))]
    rx: Option<std::sync::mpsc::Receiver<HardwareEvent>>,
}

impl Default for HardwareSetupState {
    fn default() -> Self {
        let detected_ports = detect_passthrough_serial_ports();
        let (endpoint_kind, endpoint) = if let Some(first) = detected_ports.first() {
            (HardwareEndpointKind::UsbSerial, first.clone())
        } else {
            (
                HardwareEndpointKind::WifiUdp,
                DEFAULT_PASSTHROUGH_UDP_ENDPOINT.to_string(),
            )
        };
        Self {
            active_tab: HardwareTab::BoardsSensors,
            endpoint_kind,
            endpoint,
            bus_id: 0,
            selected_node: None,
            busy: false,
            status_message: "Ready — click Scan Bus to inspect connected boards & sensors."
                .to_string(),
            last_error: None,
            boards: Vec::new(),
            bridge_health: None,
            detected_ports,
            edit_joint_slot: 0,
            edit_joint_name: String::new(),
            edit_sensor_map: [0, 1, 2, 3],
            firmware_path: String::new(),
            events: VecDeque::new(),
            #[cfg(not(target_arch = "wasm32"))]
            rx: None,
        }
    }
}

impl HardwareSetupState {
    pub fn refresh_ports(&mut self) {
        self.detected_ports = detect_passthrough_serial_ports();
    }

    pub fn select_node(&mut self, addr: u8) {
        self.selected_node = Some(addr);
        if let Some(row) = self.boards.iter().find(|r| r.addr == addr) {
            if let Some(smap) = row.sensor_map {
                self.edit_sensor_map = smap;
            }
            let slot = (self.edit_joint_slot as usize).min(3);
            self.edit_joint_name = row.joint_names[slot].clone();
        }
    }

    /// Dispatches a background passthrough command without blocking the UI thread.
    pub fn dispatch(&mut self, cmd: HardwareCommand) {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = cmd;
            self.last_error = Some(
                "Hardware passthrough requires Desktop or Android (not available in browser)."
                    .to_string(),
            );
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            if self.busy {
                return;
            }
            self.busy = true;
            self.last_error = None;
            self.status_message = match &cmd {
                HardwareCommand::ScanBoards { endpoint, bus_id } => {
                    format!("Scanning bus {bus_id} via {endpoint}…")
                }
                HardwareCommand::ReadBridgeHealth { endpoint } => {
                    format!("Reading bridge health via {endpoint}…")
                }
                HardwareCommand::SetJointName { addr, slot, .. } => {
                    format!("Writing joint {slot} name on 0x{addr:02X}…")
                }
                HardwareCommand::SetSensorMap { addr, .. } => {
                    format!("Writing sensor map on 0x{addr:02X}…")
                }
                HardwareCommand::SaveConfigNvm { addr, .. } => {
                    format!("Saving config to NVM on 0x{addr:02X}…")
                }
                HardwareCommand::RebootApp { addr, .. } => {
                    format!("Rebooting node 0x{addr:02X}…")
                }
                HardwareCommand::RebootBridgeDownload { .. } => {
                    "Requesting bridge download mode…".to_string()
                }
            };
            let (tx, rx) = std::sync::mpsc::channel();
            self.rx = Some(rx);
            std::thread::spawn(move || {
                let ev = execute_command(cmd);
                let _ = tx.send(ev);
            });
        }
    }

    /// Polls any completed background worker events (safe to call every frame).
    pub fn poll(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let mut drained = Vec::new();
            if let Some(rx) = &self.rx {
                while let Ok(ev) = rx.try_recv() {
                    drained.push(ev);
                }
            }
            let finished = !drained.is_empty();
            for ev in drained {
                match ev {
                    HardwareEvent::BoardsScanned {
                        endpoint,
                        bus_id,
                        rows,
                    } => {
                        let count = rows.len();
                        let total_sensors: usize =
                            rows.iter().map(|r| r.active_sensor_count as usize).sum();
                        self.boards = rows;
                        if self.selected_node.is_none() {
                            if let Some(first) = self.boards.first() {
                                let addr = first.addr;
                                self.select_node(addr);
                            }
                        }
                        self.status_message = format!(
                            "Found {count} board(s), {total_sensors} active Hall sensor(s) on bus {bus_id} ({endpoint})."
                        );
                    }
                    HardwareEvent::BridgeHealth(snap) => {
                        self.status_message = format!(
                            "Bridge health updated (ticks={}, max_step={} µs, crashes={}).",
                            snap.control_ticks, snap.max_step_us, snap.boot_failures
                        );
                        self.bridge_health = Some(snap);
                    }
                    HardwareEvent::ActionOk(msg) => {
                        self.status_message = msg;
                    }
                    HardwareEvent::Status(msg) => {
                        self.status_message = msg;
                    }
                    HardwareEvent::Error(err) => {
                        self.last_error = Some(err.clone());
                        self.status_message = err;
                    }
                }
            }
            if finished {
                self.busy = false;
                self.rx = None;
            }
        }
    }
}

/// Synchronous blocking helper for MCP tools (`hw_scan_bus`) and the background worker.
#[cfg(not(target_arch = "wasm32"))]
pub fn scan_boards_blocking(endpoint: &str, bus_id: u8) -> Result<Vec<BoardSensorRow>, String> {
    let mut link = PtLink::open(endpoint)?;
    let _ = link.xfer(OP_ENTER, bus_id, 0, 0, 0, &[], 500);
    std::thread::sleep(std::time::Duration::from_millis(30));
    let scan_res = link
        .xfer(OP_SCAN_BUS, bus_id, 0, 0, 0, &[], 1500)
        .map_err(|e| format!("OP_SCAN_BUS failed: {e}"))?;
    let addrs = if scan_res.1 == 0 {
        decode_scan_bitmap(&scan_res.3)
    } else {
        let _ = link.xfer(OP_EXIT, bus_id, 0, 0, 0, &[], 300);
        return Err(format!("OP_SCAN_BUS status=0x{:02X}", scan_res.1));
    };

    let mut rows = Vec::with_capacity(addrs.len());
    for addr in addrs {
        let board_name = read_ascii_reg(&mut link, bus_id, addr, REG_BOARD_NAME, 16);
        let joint_names = [
            read_ascii_reg(&mut link, bus_id, addr, REG_JOINT0_NAME, 12),
            read_ascii_reg(&mut link, bus_id, addr, REG_JOINT1_NAME, 12),
            read_ascii_reg(&mut link, bus_id, addr, REG_JOINT2_NAME, 12),
            read_ascii_reg(&mut link, bus_id, addr, REG_JOINT3_NAME, 12),
        ];
        let sensor_map = link
            .read_reg(bus_id, addr, REG_SENSOR_MAP, 4)
            .ok()
            .and_then(|b| {
                if b.len() == 4 {
                    Some([b[0], b[1], b[2], b[3]])
                } else {
                    None
                }
            });
        let mut mag_slots = [MagSlotReading::default(); 4];
        let mut active_sensor_count = 0u8;
        let mut read_errors = 0u8;
        for (i, reg) in [REG_MAG_SLOT0, REG_MAG_SLOT1, REG_MAG_SLOT2, REG_MAG_SLOT3]
            .into_iter()
            .enumerate()
        {
            match link.read_reg(bus_id, addr, reg, 16) {
                Ok(mb) if mb.len() == 16 => {
                    let bx = f32::from_le_bytes([mb[0], mb[1], mb[2], mb[3]]);
                    let by = f32::from_le_bytes([mb[4], mb[5], mb[6], mb[7]]);
                    let bz = f32::from_le_bytes([mb[8], mb[9], mb[10], mb[11]]);
                    let norm_mt = f32::from_le_bytes([mb[12], mb[13], mb[14], mb[15]]);
                    let active = norm_mt.is_finite() && norm_mt > 0.001 && norm_mt < 10_000.0;
                    if active {
                        active_sensor_count += 1;
                    }
                    mag_slots[i] = MagSlotReading {
                        bx_mt: bx,
                        by_mt: by,
                        bz_mt: bz,
                        norm_mt,
                        active,
                    };
                }
                _ => {
                    read_errors += 1;
                }
            }
        }
        let status_note = if read_errors == 0 {
            "OK".to_string()
        } else {
            format!("{read_errors} slot read err")
        };
        rows.push(BoardSensorRow {
            addr,
            board_name,
            joint_names,
            sensor_map,
            mag_slots,
            active_sensor_count,
            status_note,
        });
    }
    let _ = link.xfer(OP_EXIT, bus_id, 0, 0, 0, &[], 300);
    Ok(rows)
}

#[cfg(not(target_arch = "wasm32"))]
pub fn read_bridge_health_blocking(endpoint: &str) -> Result<BridgeHealthSnapshot, String> {
    let mut link = PtLink::open(endpoint)?;
    let read_u32 = |l: &mut PtLink, reg: u16| -> u32 {
        l.read_reg(BUS_LOCAL, 0, reg, 4)
            .ok()
            .and_then(|b| {
                if b.len() >= 4 {
                    Some(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                } else {
                    None
                }
            })
            .unwrap_or(0)
    };
    let fw_version = link
        .xfer(OP_GET_INFO, 0, 0, 0, 0, &[], 400)
        .ok()
        .and_then(|(_, st, _, pl)| {
            if st == 0 && pl.len() >= 11 {
                Some(u32::from_le_bytes([pl[7], pl[8], pl[9], pl[10]]))
            } else {
                None
            }
        })
        .unwrap_or(0);
    Ok(BridgeHealthSnapshot {
        fw_version,
        reset_reason: read_u32(&mut link, 0x0040),
        boot_failures: read_u32(&mut link, 0x0041),
        control_ticks: read_u32(&mut link, 0x0042),
        max_step_us: read_u32(&mut link, 0x0043),
        crash_len: read_u32(&mut link, 0x0044),
    })
}

#[cfg(not(target_arch = "wasm32"))]
fn read_ascii_reg(link: &mut PtLink, bus_id: u8, addr: u8, reg: u16, len: u8) -> String {
    match link.read_reg(bus_id, addr, reg, len) {
        Ok(bytes) => {
            let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
            let clean: String = bytes[..end]
                .iter()
                .copied()
                .filter(|&b| (0x20..=0x7E).contains(&b))
                .map(|b| b as char)
                .collect();
            clean.trim().to_string()
        }
        Err(_) => String::new(),
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn execute_command(cmd: HardwareCommand) -> HardwareEvent {
    match cmd {
        HardwareCommand::ScanBoards { endpoint, bus_id } => {
            match scan_boards_blocking(&endpoint, bus_id) {
                Ok(rows) => HardwareEvent::BoardsScanned {
                    endpoint,
                    bus_id,
                    rows,
                },
                Err(e) => HardwareEvent::Error(e),
            }
        }
        HardwareCommand::ReadBridgeHealth { endpoint } => {
            match read_bridge_health_blocking(&endpoint) {
                Ok(snap) => HardwareEvent::BridgeHealth(snap),
                Err(e) => HardwareEvent::Error(e),
            }
        }
        HardwareCommand::SetJointName {
            endpoint,
            bus_id,
            addr,
            slot,
            name,
        } => {
            let reg = match slot {
                0 => REG_JOINT0_NAME,
                1 => REG_JOINT1_NAME,
                2 => REG_JOINT2_NAME,
                _ => REG_JOINT3_NAME,
            };
            let mut buf = [0u8; 12];
            let src = name.as_bytes();
            let n = src.len().min(11);
            buf[..n].copy_from_slice(&src[..n]);
            match write_node_reg(&endpoint, bus_id, addr, reg, &buf) {
                Ok(()) => HardwareEvent::ActionOk(format!(
                    "Set joint {slot} name on 0x{addr:02X} to '{name}'."
                )),
                Err(e) => HardwareEvent::Error(e),
            }
        }
        HardwareCommand::SetSensorMap {
            endpoint,
            bus_id,
            addr,
            map,
        } => match write_node_reg(&endpoint, bus_id, addr, REG_SENSOR_MAP, &map) {
            Ok(()) => HardwareEvent::ActionOk(format!(
                "Updated sensor map on 0x{addr:02X} to {map:?}."
            )),
            Err(e) => HardwareEvent::Error(e),
        },
        HardwareCommand::SaveConfigNvm {
            endpoint,
            bus_id,
            addr,
        } => match write_node_reg(&endpoint, bus_id, addr, REG_SAVE_CONFIG, &[1]) {
            Ok(()) => {
                HardwareEvent::ActionOk(format!("Saved config to NVM on 0x{addr:02X}."))
            }
            Err(e) => HardwareEvent::Error(e),
        },
        HardwareCommand::RebootApp {
            endpoint,
            bus_id,
            addr,
        } => match write_node_reg(&endpoint, bus_id, addr, REG_REBOOT_APP, &[CMD_REBOOT_APP]) {
            Ok(()) => HardwareEvent::ActionOk(format!("Sent reboot-app to 0x{addr:02X}.")),
            Err(e) => HardwareEvent::Error(e),
        },
        HardwareCommand::RebootBridgeDownload { endpoint } => {
            let magic = 0xDEAD_B007u32.to_le_bytes();
            match write_node_reg(&endpoint, BUS_LOCAL, 0, 0x0045, &magic) {
                Ok(()) => HardwareEvent::ActionOk(
                    "Sent reboot-to-download command to bridge MCU.".to_string(),
                ),
                Err(e) => HardwareEvent::Error(e),
            }
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn write_node_reg(endpoint: &str, bus: u8, node: u8, reg: u16, data: &[u8]) -> Result<(), String> {
    let mut link = PtLink::open(endpoint)?;
    if bus != BUS_LOCAL {
        let _ = link.xfer(OP_ENTER, bus, 0, 0, 0, &[], 400);
    }
    let res = link.xfer(
        OP_WRITE,
        bus,
        node,
        ((reg >> 8) & 0xFF) as u8,
        (reg & 0xFF) as u8,
        data,
        600,
    );
    if bus != BUS_LOCAL {
        let _ = link.xfer(OP_EXIT, bus, 0, 0, 0, &[], 300);
    }
    match res {
        Ok((_, 0, _, _)) => Ok(()),
        Ok((_, st, _, _)) => Err(format!("OP_WRITE reg=0x{reg:04X} status=0x{st:02X}")),
        Err(e) => Err(e),
    }
}

#[cfg(not(target_arch = "wasm32"))]
enum PtLink {
    Serial(std::fs::File),
    Udp(std::net::UdpSocket),
}

#[cfg(not(target_arch = "wasm32"))]
impl PtLink {
    fn open(endpoint: &str) -> Result<Self, String> {
        let norm = normalize_passthrough_endpoint(endpoint);
        if let Some(rest) = norm.strip_prefix("udp://") {
            let sock = std::net::UdpSocket::bind("0.0.0.0:0")
                .map_err(|e| format!("UDP bind failed: {e}"))?;
            sock.connect(rest)
                .map_err(|e| format!("UDP connect {rest} failed: {e}"))?;
            sock.set_read_timeout(Some(std::time::Duration::from_millis(250)))
                .map_err(|e| format!("UDP timeout failed: {e}"))?;
            Ok(Self::Udp(sock))
        } else {
            let path = norm.strip_prefix("serial://").unwrap_or(&norm);
            let f = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(path)
                .map_err(|e| format!("open {path} failed: {e}"))?;
            Ok(Self::Serial(f))
        }
    }

    fn read_reg(&mut self, bus: u8, node: u8, reg: u16, len: u8) -> Result<Vec<u8>, String> {
        let req = vec![0u8; len as usize];
        let mut last_err = String::new();
        for attempt in 0..3 {
            match self.xfer(
                OP_READ,
                bus,
                node,
                ((reg >> 8) & 0xFF) as u8,
                (reg & 0xFF) as u8,
                &req,
                350,
            ) {
                Ok((_, 0, _, pl)) if pl.len() == len as usize => return Ok(pl),
                Ok((_, st, _, _)) => {
                    last_err = format!("OP_READ reg=0x{reg:04X} status=0x{st:02X}");
                }
                Err(e) => {
                    last_err = e;
                }
            }
            if attempt < 2 {
                std::thread::sleep(std::time::Duration::from_millis(12));
            }
        }
        Err(last_err)
    }

    fn xfer(
        &mut self,
        op: u8,
        bus: u8,
        node: u8,
        hi: u8,
        lo: u8,
        payload: &[u8],
        timeout_ms: u64,
    ) -> Result<(u8, u8, u8, Vec<u8>), String> {
        use std::io::{Read, Write};
        let frame = encode_pt_frame(op, bus, node, hi, lo, payload);
        match self {
            Self::Udp(sock) => {
                sock.send(&frame)
                    .map_err(|e| format!("UDP send failed: {e}"))?;
                let mut buf = [0u8; 512];
                let deadline =
                    std::time::Instant::now() + std::time::Duration::from_millis(timeout_ms);
                while std::time::Instant::now() < deadline {
                    if let Ok(n) = sock.recv(&mut buf) {
                        if let Some((rop, st, fl, pl, _)) = try_decode_pt_frame(&buf[..n]) {
                            return Ok((rop, st, fl, pl));
                        }
                    }
                }
                Err("UDP response timeout".to_string())
            }
            Self::Serial(file) => {
                file.write_all(&frame)
                    .map_err(|e| format!("serial write failed: {e}"))?;
                let _ = file.flush();
                let mut acc = Vec::new();
                let mut chunk = [0u8; 256];
                let deadline =
                    std::time::Instant::now() + std::time::Duration::from_millis(timeout_ms);
                while std::time::Instant::now() < deadline {
                    match file.read(&mut chunk) {
                        Ok(n) if n > 0 => {
                            acc.extend_from_slice(&chunk[..n]);
                            if let Some((rop, st, fl, pl, _)) = try_decode_pt_frame(&acc) {
                                return Ok((rop, st, fl, pl));
                            }
                        }
                        _ => std::thread::sleep(std::time::Duration::from_millis(2)),
                    }
                }
                Err("serial response timeout".to_string())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pt_frame_roundtrip_and_crc() {
        let frame = encode_pt_frame(OP_READ, 0, 0x20, 0x03, 0x28, &[16]);
        let (op, hi, lo, pl, consumed) = try_decode_pt_frame(&frame).expect("decode");
        assert_eq!(op, OP_READ);
        assert_eq!((hi, lo), (0x03, 0x28));
        assert_eq!(pl, vec![16]);
        assert_eq!(consumed, frame.len());
    }

    #[test]
    fn scan_bitmap_decodes_nine_boards_0x20_to_0x28() {
        let mut bitmap = [0u8; 16];
        bitmap[4] = 0xFF; // 0x20..=0x27
        bitmap[5] = 0x01; // 0x28
        let nodes = decode_scan_bitmap(&bitmap);
        assert_eq!(nodes, vec![0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28]);
    }

    #[test]
    fn normalize_udp_endpoint_adds_scheme_and_port() {
        assert_eq!(
            normalize_passthrough_endpoint("192.168.4.1"),
            "udp://192.168.4.1:7779"
        );
        assert_eq!(
            normalize_passthrough_endpoint("udp://10.0.0.5:9000"),
            "udp://10.0.0.5:9000"
        );
        assert_eq!(
            normalize_passthrough_endpoint("/dev/ttyACM1"),
            "/dev/ttyACM1"
        );
    }
}
