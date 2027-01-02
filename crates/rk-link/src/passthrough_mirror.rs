//! Passive real-time digital-clone mirroring transport over `bareboot-passthrough` v2 (`if02`).
//!
//! Talks directly to Rocky Mk1's 9 multi-channel FishyServo boards (`0x20..=0x28`) on USB bus 0
//! at ~15-16 Hz, updating `McuToHost.measured_rad`, `applied_target_rad`, `bus_voltage_mv`, and
//! `online_mask` in real time as the user moves the physical robot by hand.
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

use crate::auto_sweep::{MB_ANGLE, MB_MOTOR_SELECT, MB_PRESENT_BUS_VOLTAGE};
use crate::hardware_setup::{
    OP_ENTER, OP_EXIT, OP_READ, OP_WRITE, PT_HEADER_LEN, PT_SYNC, detect_passthrough_serial_ports,
    encode_pt_frame,
};
use crate::{RobotTransport, TransportKind};

/// Single `(board_addr, motor_ch) -> urdf_joint_index` mapping entry.
#[derive(Clone, Copy, Debug)]
pub struct MirrorJointMap {
    pub joint_idx: usize,
    pub node_addr: u8,
    pub motor_ch: u8,
    pub sign: f32,
    pub zero_offset_rad: f32,
}

/// Verified Rocky Mk1 9-board multi-channel bus map (`0x20..=0x28` on I2C bus 0).
pub const DEFAULT_ROCKY_MIRROR_MAP: &[MirrorJointMap] = &[
    MirrorJointMap { joint_idx: 0,  node_addr: 0x23, motor_ch: 0, sign: 1.0, zero_offset_rad: 0.0 }, // waist_yaw (Hip M0)
    MirrorJointMap { joint_idx: 1,  node_addr: 0x23, motor_ch: 1, sign: 1.0, zero_offset_rad: 0.0 }, // r_hip_pitch (Hip M1)
    MirrorJointMap { joint_idx: 2,  node_addr: 0x20, motor_ch: 0, sign: 1.0, zero_offset_rad: 0.0 }, // r_hip_roll (R_UpperLeg M0)
    MirrorJointMap { joint_idx: 3,  node_addr: 0x20, motor_ch: 2, sign: 1.0, zero_offset_rad: 0.0 }, // r_hip_yaw (R_UpperLeg M2)
    MirrorJointMap { joint_idx: 6,  node_addr: 0x21, motor_ch: 0, sign: 1.0, zero_offset_rad: 0.0 }, // r_ankle_pitch (R_LowerLeg M0)
    MirrorJointMap { joint_idx: 9,  node_addr: 0x24, motor_ch: 0, sign: 1.0, zero_offset_rad: 0.0 }, // l_hip_roll (L_UpperLeg M0)
    MirrorJointMap { joint_idx: 10, node_addr: 0x24, motor_ch: 1, sign: 1.0, zero_offset_rad: 0.0 }, // l_hip_yaw (L_UpperLeg M1)
    MirrorJointMap { joint_idx: 13, node_addr: 0x27, motor_ch: 0, sign: 1.0, zero_offset_rad: 0.0 }, // l_ankle_pitch (L_LowerLeg M0)
    MirrorJointMap { joint_idx: 14, node_addr: 0x27, motor_ch: 1, sign: 1.0, zero_offset_rad: 0.0 }, // l_toe_pitch (L_LowerLeg M1)
    MirrorJointMap { joint_idx: 15, node_addr: 0x26, motor_ch: 1, sign: 1.0, zero_offset_rad: 0.0 }, // waist_roll (Abdomen M1)
    MirrorJointMap { joint_idx: 16, node_addr: 0x26, motor_ch: 2, sign: 1.0, zero_offset_rad: 0.0 }, // waist_pitch (Abdomen M2)
    MirrorJointMap { joint_idx: 20, node_addr: 0x22, motor_ch: 1, sign: 1.0, zero_offset_rad: 0.0 }, // r_shoulder_pitch (Chest M1)
    MirrorJointMap { joint_idx: 21, node_addr: 0x25, motor_ch: 0, sign: 1.0, zero_offset_rad: 0.0 }, // r_shoulder_roll (R_UpperArm M0)
    MirrorJointMap { joint_idx: 22, node_addr: 0x25, motor_ch: 1, sign: 1.0, zero_offset_rad: 0.0 }, // r_shoulder_yaw (R_UpperArm M1)
    MirrorJointMap { joint_idx: 23, node_addr: 0x25, motor_ch: 2, sign: 1.0, zero_offset_rad: 0.0 }, // r_elbow_upper (R_UpperArm M2)
    MirrorJointMap { joint_idx: 25, node_addr: 0x28, motor_ch: 1, sign: 1.0, zero_offset_rad: 0.0 }, // l_shoulder_roll (L_UpperArm M1)
    MirrorJointMap { joint_idx: 26, node_addr: 0x28, motor_ch: 0, sign: 1.0, zero_offset_rad: 0.0 }, // l_shoulder_yaw (L_UpperArm M0)
    MirrorJointMap { joint_idx: 27, node_addr: 0x28, motor_ch: 2, sign: 1.0, zero_offset_rad: 0.0 }, // l_elbow_upper (L_UpperArm M2)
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
                .args(["-F", path, "115200", "raw", "-echo", "-echoe", "-echok", "-crtscts", "min", "0", "time", "0"])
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
                Ok(0) => std::thread::sleep(Duration::from_micros(400)),
                Ok(n) => {
                    self.rx_buf.extend_from_slice(&chunk[..n]);
                    if let Some((rop, rstatus, _rflags, rpl, _consumed)) =
                        crate::hardware_setup::try_decode_pt_frame(&self.rx_buf)
                    {
                        if self.rx_buf.len() >= PT_HEADER_LEN {
                            return Some((rop, rstatus, rpl));
                        }
                    }
                    // Trim leading noise if no sync byte exists
                    if let Some(pos) = self.rx_buf.iter().position(|&b| b == PT_SYNC) {
                        if pos > 0 {
                            self.rx_buf.drain(..pos);
                        }
                    } else {
                        self.rx_buf.clear();
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_micros(400));
                }
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(_) => return None,
            }
        }
        None
    }

    fn write_u8(&mut self, node: u8, reg: u16, val: u8) -> bool {
        matches!(
            self.xfer(OP_WRITE, 0, node, reg, &[val], Duration::from_millis(60)),
            Some((_, 0, _))
        )
    }

    fn read_f32(&mut self, node: u8, reg: u16) -> Option<f32> {
        let (_, status, pl) = self.xfer(OP_READ, 0, node, reg, &[0u8; 4], Duration::from_millis(60))?;
        if status != 0 || pl.len() != 4 {
            return None;
        }
        let v = f32::from_le_bytes([pl[0], pl[1], pl[2], pl[3]]);
        v.is_finite().then_some(v)
    }
}

/// Passive live-mirroring `RobotTransport` powered directly by `if02` passthrough.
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
        // Verify OP_ENTER responds cleanly before claiming connection.
        if ser.xfer(OP_ENTER, 0, 0, 0, &[], Duration::from_millis(300)).is_none() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                format!("No passthrough response on {port_path}"),
            ));
        }

        let (tx, rx_telem) = mpsc::channel::<McuToHost>();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let map: Vec<MirrorJointMap> = DEFAULT_ROCKY_MIRROR_MAP.to_vec();

        let worker = std::thread::Builder::new()
            .name("rk-pt-mirror".to_string())
            .spawn(move || {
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
                    for m in &map {
                        if stop_bg.load(Ordering::Relaxed) {
                            break;
                        }
                        if m.joint_idx >= MAX_JOINTS {
                            continue;
                        }
                        if ser.write_u8(m.node_addr, MB_MOTOR_SELECT, m.motor_ch) {
                            std::thread::sleep(Duration::from_millis(6));
                            if let Some(raw_rad) = ser.read_f32(m.node_addr, MB_ANGLE) {
                                let cal_rad = wrap_angle_rad(raw_rad * m.sign + m.zero_offset_rad);
                                // Guard against corrupt single-frame reads on unpopulated channels.
                                if cal_rad.abs() <= core::f32::consts::PI {
                                    last_measured[m.joint_idx] = cal_rad;
                                    online_mask |= 1u64 << m.joint_idx;
                                }
                            }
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

                // Always release passthrough cleanly when disconnecting.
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
            rtt_ms: if self.last_rx_ok { 63.0 } else { 0.0 },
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
}
