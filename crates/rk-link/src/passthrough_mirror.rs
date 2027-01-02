//! Passive real-time digital-clone mirroring transport over `bareboot-passthrough` v2 (`if02`).
//!
//! Reads the **independent, un-multiplexed 3D Hall magnetometer slots** (`REG_MAG_SLOT0..3`,
//! `0x0380..=0x03B0`) on Rocky Mk1's 9 multi-channel FishyServo boards (`0x20..=0x28`), using
//! each board's `REG_SENSOR_ANGLE_PLANES` (`0x0368`) and `REG_SENSOR_MAP` (`0x0378`) read once
//! at connect time.
//!
//! Why direct `REG_MAG_SLOT0..3` instead of `MB_MOTOR_SELECT` + `MB_ANGLE`?
//! - Zero `MB_MOTOR_SELECT` switching latency (~2x faster sweep rate).
//! - Eliminates multi-channel echoing observed when reading `MB_ANGLE` right after `MB_MOTOR_SELECT`.
//! - Gives 21 genuinely independent physical magnetic encoder channels across all 9 boards.
//!
//! **Safety:** Strictly read-only passive mirroring — never writes `MB_ENABLE` or `MB_TARGET`.

#[cfg(not(target_arch = "wasm32"))]
use std::io::{Read, Write};
#[cfg(not(target_arch = "wasm32"))]
use std::sync::atomic::{AtomicBool, Ordering};
#[cfg(not(target_arch = "wasm32"))]
use std::sync::mpsc::{self, Receiver};
#[cfg(not(target_arch = "wasm32"))]
use std::sync::Arc;
#[cfg(not(target_arch = "wasm32"))]
use std::time::{Duration, Instant};

use rk_proto::{ControlMode, HostToMcu, MAX_JOINTS, McuToHost};

use crate::auto_sweep::MB_PRESENT_BUS_VOLTAGE;
use crate::hardware_setup::{
    OP_ENTER, OP_EXIT, OP_READ, PT_HEADER_LEN, PT_SYNC, REG_MAG_SLOT0, REG_SENSOR_ANGLE_PLANES,
    REG_SENSOR_MAP, detect_passthrough_serial_ports, encode_pt_frame,
};
use crate::{RobotTransport, TransportKind};

/// Single `(board_addr, motor_ch) -> urdf_joint_index` mapping entry.
#[derive(Clone, Copy, Debug)]
pub struct MirrorJointMap {
    pub joint_idx: usize,
    pub node_addr: u8,
    pub motor_ch: u8,
    /// Optional verified 3D Hall slot override (`0..=3`) when NVM `MB_SENSOR_MAP` is stale.
    pub slot_override: Option<u8>,
    pub sign: f32,
    pub zero_offset_rad: f32,
}

/// Verified Rocky Mk1 9-board multi-channel bus map (`0x20..=0x28` on I2C bus 0).
/// `slot_override` locks in physical 3D Hall slots verified via active single-joint sweeps
/// (`task-2071`), eliminating stale NVM `MB_SENSOR_MAP` swaps.
/// Excluded from auto-actuation: `0x26` (Abdomen — broken linkage) and `0x21`/`0x27` (2DOF ankles).
pub const DEFAULT_ROCKY_MIRROR_MAP: &[MirrorJointMap] = &[
    MirrorJointMap { joint_idx: 0,  node_addr: 0x23, motor_ch: 0, slot_override: Some(2), sign:  1.0, zero_offset_rad:  0.000 }, // waist_yaw (dB=8.5mT dAng=+8.7 deg)
    MirrorJointMap { joint_idx: 1,  node_addr: 0x23, motor_ch: 1, slot_override: None,    sign:  1.0, zero_offset_rad:  0.000 }, // r_hip_pitch
    MirrorJointMap { joint_idx: 2,  node_addr: 0x20, motor_ch: 0, slot_override: Some(0), sign:  1.0, zero_offset_rad: -0.261 }, // r_hip_roll (dB=12.2mT; -15.0 deg ref)
    MirrorJointMap { joint_idx: 3,  node_addr: 0x20, motor_ch: 2, slot_override: None,    sign:  1.0, zero_offset_rad:  0.000 }, // r_hip_yaw
    MirrorJointMap { joint_idx: 4,  node_addr: 0x20, motor_ch: 1, slot_override: Some(2), sign:  1.0, zero_offset_rad:  0.000 }, // r_knee_upper (dB=12.9mT dAng=+19.4 deg; fixed S1->S2!)
    MirrorJointMap { joint_idx: 9,  node_addr: 0x24, motor_ch: 0, slot_override: Some(0), sign:  1.0, zero_offset_rad:  0.777 }, // l_hip_roll (dB=6.2mT; +44.5 deg ref)
    MirrorJointMap { joint_idx: 10, node_addr: 0x24, motor_ch: 1, slot_override: Some(2), sign:  1.0, zero_offset_rad:  0.000 }, // l_hip_yaw (dB=7.3mT)
    MirrorJointMap { joint_idx: 11, node_addr: 0x24, motor_ch: 2, slot_override: None,    sign:  1.0, zero_offset_rad:  0.000 }, // l_knee_upper
    MirrorJointMap { joint_idx: 20, node_addr: 0x22, motor_ch: 1, slot_override: Some(0), sign:  1.0, zero_offset_rad:  0.000 }, // r_shoulder_pitch (dB=10.8mT; fixed S1->S0!)
    MirrorJointMap { joint_idx: 21, node_addr: 0x25, motor_ch: 0, slot_override: Some(0), sign: -1.0, zero_offset_rad: -1.307 }, // r_shoulder_roll (dB=16.3mT dAng=+8.5 deg; -74.9 deg ref)
    MirrorJointMap { joint_idx: 22, node_addr: 0x25, motor_ch: 1, slot_override: None,    sign:  1.0, zero_offset_rad:  0.000 }, // r_shoulder_yaw
    MirrorJointMap { joint_idx: 23, node_addr: 0x25, motor_ch: 2, slot_override: None,    sign:  1.0, zero_offset_rad:  0.000 }, // r_elbow_upper
    MirrorJointMap { joint_idx: 25, node_addr: 0x28, motor_ch: 1, slot_override: Some(0), sign: -1.0, zero_offset_rad:  0.772 }, // l_shoulder_roll (dB=21.4mT dAng=-25.3 deg; inverted sign verified!)
    MirrorJointMap { joint_idx: 26, node_addr: 0x28, motor_ch: 0, slot_override: Some(2), sign:  1.0, zero_offset_rad:  0.000 }, // l_shoulder_yaw (side dB=31.0mT dAng=+71.1 deg)
    MirrorJointMap { joint_idx: 27, node_addr: 0x28, motor_ch: 2, slot_override: None,    sign:  1.0, zero_offset_rad:  0.000 }, // l_elbow_upper
];

/// Wraps an angle in radians into `(-PI, PI]`.
#[inline]
pub fn wrap_angle_rad(rad: f32) -> f32 {
    if !rad.is_finite() {
        return 0.0;
    }
    let tau = core::f32::consts::TAU;
    let mut x = (rad + core::f32::consts::PI).rem_euclid(tau) - core::f32::consts::PI;
    if x <= -core::f32::consts::PI {
        x += tau;
    }
    x
}

/// Computes planar angle (radians) from a 3D Hall magnetometer vector using `plane` (0=XY, 1=XZ, 2=YZ).
#[inline]
pub fn mag_vector_angle_rad(bx: f32, by: f32, bz: f32, plane: u8) -> f32 {
    match plane {
        1 => bz.atan2(bx),
        2 => bz.atan2(by),
        _ => by.atan2(bx),
    }
}

#[cfg(not(target_arch = "wasm32"))]
struct RawPtSerial {
    file: std::fs::File,
    rx_buf: Vec<u8>,
}

#[cfg(not(target_arch = "wasm32"))]
impl RawPtSerial {
    fn open(path: &str) -> std::io::Result<Self> {
        #[cfg(target_os = "linux")]
        {
            let status = std::process::Command::new("stty")
                .args([
                    "-F", path, "115200", "raw", "-echo", "-echoe", "-echok", "-crtscts", "min",
                    "0", "time", "0",
                ])
                .status()?;
            if !status.success() {
                return Err(std::io::Error::other(format!("stty failed for {path}")));
            }
        }
        let file = std::fs::OpenOptions::new().read(true).write(true).open(path)?;
        Ok(Self {
            file,
            rx_buf: Vec::with_capacity(256),
        })
    }

    fn xfer(
        &mut self,
        op: u8,
        bus: u8,
        node: u8,
        reg: u16,
        payload: &[u8],
        timeout: Duration,
    ) -> Option<(u8, u8, Vec<u8>)> {
        let frame = encode_pt_frame(
            op,
            bus,
            node,
            ((reg >> 8) & 0xFF) as u8,
            (reg & 0xFF) as u8,
            payload,
        );
        self.file.write_all(&frame).ok()?;
        let _ = self.file.flush();
        self.rx_buf.clear();

        let mut chunk = [0u8; 128];
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            match self.file.read(&mut chunk) {
                Ok(0) => std::thread::sleep(Duration::from_micros(300)),
                Ok(n) => {
                    self.rx_buf.extend_from_slice(&chunk[..n]);
                    if let Some((rop, rstatus, _rflags, rpl, _consumed)) =
                        crate::hardware_setup::try_decode_pt_frame(&self.rx_buf)
                    {
                        if self.rx_buf.len() >= PT_HEADER_LEN {
                            return Some((rop, rstatus, rpl));
                        }
                    }
                    if let Some(pos) = self.rx_buf.iter().position(|&b| b == PT_SYNC) {
                        if pos > 0 {
                            self.rx_buf.drain(..pos);
                        }
                    } else {
                        self.rx_buf.clear();
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_micros(300));
                }
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(_) => return None,
            }
        }
        None
    }

    fn read_bytes(&mut self, node: u8, reg: u16, len: usize) -> Option<Vec<u8>> {
        let req = vec![0u8; len];
        for _ in 0..2 {
            if let Some((_, 0, pl)) = self.xfer(OP_READ, 0, node, reg, &req, Duration::from_millis(60))
            {
                if pl.len() == len {
                    return Some(pl);
                }
            }
        }
        None
    }

    fn read_f32(&mut self, node: u8, reg: u16) -> Option<f32> {
        let pl = self.read_bytes(node, reg, 4)?;
        let v = f32::from_le_bytes([pl[0], pl[1], pl[2], pl[3]]);
        v.is_finite().then_some(v)
    }

    /// Reads one 16-byte `[Bx, By, Bz, |B|]` f32 LE magnetometer slot.
    fn read_mag_slot(&mut self, node: u8, slot: u8) -> Option<(f32, f32, f32, f32)> {
        if slot >= 4 {
            return None;
        }
        let reg = REG_MAG_SLOT0 + (slot as u16) * 16;
        let pl = self.read_bytes(node, reg, 16)?;
        let bx = f32::from_le_bytes([pl[0], pl[1], pl[2], pl[3]]);
        let by = f32::from_le_bytes([pl[4], pl[5], pl[6], pl[7]]);
        let bz = f32::from_le_bytes([pl[8], pl[9], pl[10], pl[11]]);
        let norm = f32::from_le_bytes([pl[12], pl[13], pl[14], pl[15]]);
        if bx.is_finite() && by.is_finite() && bz.is_finite() && norm.is_finite() && norm >= 2.0 {
            Some((bx, by, bz, norm))
        } else {
            None
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
struct ResolvedSensor {
    joint_idx: usize,
    node_addr: u8,
    slot: u8,
    plane: u8,
    sign: f32,
    base_rad: f32,
    zero_rad: Option<f32>,
}

/// Passive live-mirroring `RobotTransport` powered directly by `if02` passthrough
/// reading the independent 3D Hall magnetometer slots (`0x0380..=0x03B0`).
#[cfg(not(target_arch = "wasm32"))]
pub struct PassthroughMirrorTransport {
    port_path: String,
    rx_telem: Receiver<McuToHost>,
    stop: Arc<AtomicBool>,
    worker: Option<std::thread::JoinHandle<()>>,
    rate_hz_smooth: f32,
    last_rx_ok: bool,
    last_telem: Option<McuToHost>,
    link_errors: u32,
}

#[cfg(not(target_arch = "wasm32"))]
impl PassthroughMirrorTransport {
    pub fn connect_auto() -> std::io::Result<Self> {
        let port = detect_passthrough_serial_ports()
            .into_iter()
            .find(|p| p.contains("ROCKY") && p.ends_with("if02"))
            .or_else(|| detect_passthrough_serial_ports().into_iter().next())
            .ok_or_else(|| {
                std::io::Error::new(
                    std::io::ErrorKind::NotFound,
                    "No Rocky USB passthrough port (if02) found.",
                )
            })?;
        Self::connect(&port)
    }

    pub fn connect(port_path: &str) -> std::io::Result<Self> {
        let mut ser = RawPtSerial::open(port_path)?;
        if ser.xfer(OP_ENTER, 0, 0, 0, &[], Duration::from_millis(300)).is_none() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                format!("No passthrough response on {port_path}"),
            ));
        }

        let (tx, rx_telem) = mpsc::channel::<McuToHost>();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let base_map: Vec<MirrorJointMap> = DEFAULT_ROCKY_MIRROR_MAP.to_vec();

        let worker = std::thread::Builder::new()
            .name("rk-pt-mirror".to_string())
            .spawn(move || {
                // Discover per-board sensor maps & angle planes once at connect.
                let mut smap_cache: std::collections::HashMap<u8, [u8; 4]> =
                    std::collections::HashMap::new();
                let mut plane_cache: std::collections::HashMap<u8, [u8; 4]> =
                    std::collections::HashMap::new();
                for addr in 0x20u8..=0x28u8 {
                    if let Some(sm) = ser.read_bytes(addr, REG_SENSOR_MAP, 4) {
                        smap_cache.insert(addr, [sm[0], sm[1], sm[2], sm[3]]);
                    }
                    if let Some(pl) = ser.read_bytes(addr, REG_SENSOR_ANGLE_PLANES, 4) {
                        plane_cache.insert(addr, [pl[0], pl[1], pl[2], pl[3]]);
                    }
                }

                let mut sensors: Vec<ResolvedSensor> = base_map
                    .into_iter()
                    .filter_map(|m| {
                        let slot = match m.slot_override {
                            Some(s) => s,
                            None => smap_cache
                                .get(&m.node_addr)?
                                .get(m.motor_ch as usize)
                                .copied()
                                .unwrap_or(255),
                        };
                        if slot >= 4 {
                            return None;
                        }
                        let plane = plane_cache
                            .get(&m.node_addr)
                            .and_then(|p| p.get(slot as usize).copied())
                            .unwrap_or(0);
                        Some(ResolvedSensor {
                            joint_idx: m.joint_idx,
                            node_addr: m.node_addr,
                            slot,
                            plane,
                            sign: m.sign,
                            base_rad: m.zero_offset_rad,
                            zero_rad: None, // Captured cleanly from first valid reading on connect.
                        })
                    })
                    .collect();

                let start = Instant::now();
                let mut telem = McuToHost::default();
                telem.active_mode = ControlMode::Teach;
                let mut seq: u32 = 0;
                let mut last_vbus_read = Instant::now() - Duration::from_secs(5);
                let mut last_measured = [0.0_f32; MAX_JOINTS];

                while !stop_bg.load(Ordering::Relaxed) {
                    if last_vbus_read.elapsed() >= Duration::from_secs(1) {
                        if let Some(v) = ser.read_f32(0x20, MB_PRESENT_BUS_VOLTAGE) {
                            if (0.5..30.0).contains(&v) {
                                telem.bus_voltage_mv = (v * 1000.0).round() as u16;
                            }
                        }
                        last_vbus_read = Instant::now();
                    }

                    let mut online_mask: u64 = 0;
                    for s in &mut sensors {
                        if stop_bg.load(Ordering::Relaxed) {
                            break;
                        }
                        if s.joint_idx >= MAX_JOINTS {
                            continue;
                        }
                        if let Some((bx, by, bz, _norm)) = ser.read_mag_slot(s.node_addr, s.slot) {
                            let raw_rad = mag_vector_angle_rad(bx, by, bz, s.plane);
                            let zero = *s.zero_rad.get_or_insert(raw_rad);
                            let delta = wrap_angle_rad(s.base_rad + (raw_rad - zero) * s.sign);
                            last_measured[s.joint_idx] = delta;
                            online_mask |= 1u64 << s.joint_idx;
                        }
                    }

                    seq = seq.wrapping_add(1);
                    telem.seq_ack = seq;
                    telem.uptime_ms = start.elapsed().as_millis() as u32;
                    telem.active_mode = ControlMode::Teach;
                    telem.online_mask = online_mask;
                    telem.measured_rad = last_measured;
                    telem.applied_target_rad = last_measured;
                    telem.torque_state_mask = 0;

                    if tx.send(telem.clone()).is_err() {
                        break;
                    }
                }

                let _ = ser.xfer(OP_EXIT, 0, 0, 0, &[], Duration::from_millis(200));
            })?;

        Ok(Self {
            port_path: port_path.to_string(),
            rx_telem,
            stop,
            worker: Some(worker),
            rate_hz_smooth: 0.0,
            last_rx_ok: false,
            last_telem: None,
            link_errors: 0,
        })
    }

    pub fn port_path(&self) -> &str {
        &self.port_path
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl Drop for PassthroughMirrorTransport {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl RobotTransport for PassthroughMirrorTransport {
    fn kind(&self) -> TransportKind {
        TransportKind::UsbSerialStage2
    }

    fn step_exchange(&mut self, dt_sec: f32, _host_pkt: &HostToMcu) -> Option<McuToHost> {
        let mut latest = None;
        while let Ok(t) = self.rx_telem.try_recv() {
            latest = Some(t);
        }
        if let Some(t) = latest {
            let inst_hz = 1.0 / dt_sec.max(0.001);
            self.rate_hz_smooth = 0.9 * self.rate_hz_smooth + 0.1 * inst_hz;
            self.last_rx_ok = true;
            self.last_telem = Some(t.clone());
            return Some(t);
        }
        self.last_rx_ok = false;
        self.last_telem.clone()
    }

    fn stats(&self) -> crate::LinkStats {
        crate::LinkStats {
            connected: self.last_telem.is_some(),
            packet_rate_hz: self.rate_hz_smooth,
            rtt_ms: if self.last_rx_ok { 35.0 } else { 0.0 },
            link_errors: self.link_errors as u64,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrap_angle_stays_in_pi_bounds() {
        let a = wrap_angle_rad(core::f32::consts::TAU + 0.25);
        assert!((a - 0.25).abs() < 1e-4);
        let b = wrap_angle_rad(-core::f32::consts::TAU - 0.5);
        assert!((b + 0.5).abs() < 1e-4);
    }

    #[test]
    fn mag_vector_angle_planes() {
        assert!((mag_vector_angle_rad(0.0, 1.0, 0.0, 0) - core::f32::consts::FRAC_PI_2).abs() < 1e-4);
        assert!((mag_vector_angle_rad(0.0, 0.0, 1.0, 1) - core::f32::consts::FRAC_PI_2).abs() < 1e-4);
        assert!((mag_vector_angle_rad(0.0, 0.0, 1.0, 2) - core::f32::consts::FRAC_PI_2).abs() < 1e-4);
    }
}
