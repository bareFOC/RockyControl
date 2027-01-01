//! Pure, mock-testable per-channel board auto-sweep state machine.
//!
//! Register offsets are pinned to `HardwareConfig.md` and
//! `bareConfig/crates/core/src/engine/registers.rs`. Never write a
//! `CommandBlock` to `0x012C` (`MB_ZERO_OFFSET`).

/// Number of motor/sensor slots addressed by `MB_SENSOR_MAP: [u8; 4]`.
pub const MAX_BOARD_MOTORS: usize = 4;
/// Minimum safe supply bus voltage (V) required before energizing a channel.
pub const MIN_SAFE_SWEEP_VBUS_V: f32 = 6.5;
/// Minimum Euclidean magnetometer delta (mT) required to claim a sensor slot.
pub const MIN_MAG_DELTA_MT: f32 = 1.5;

/// Verified FishyServo MultiBus register offsets.
pub const MB_TARGET: u16 = 0x0004; // f32 RW
pub const MB_ENABLE: u16 = 0x000C; // u8 RW
pub const MB_ANGLE: u16 = 0x001C; // f32 RO
pub const MB_PRESENT_BUS_VOLTAGE: u16 = 0x0118; // f32 RO
pub const MB_MOTOR_SELECT: u16 = 0x0158; // u8 RW, slot 0..3
pub const MB_CALIB_PROBE_LIMIT: u16 = 0x020C; // f32 RW
pub const MB_SAVE_CONFIG: u16 = 0x0370; // u8 WO, write 0x55
pub const MB_SENSOR_MAP: u16 = 0x0378; // [u8; 4] RW
pub const MB_MAG_SLOT0_BASE: u16 = 0x0380; // [f32; 4] RO per slot: [Bx, By, Bz, |B|] mT
pub const MB_MAG_SLOT_STRIDE: u16 = 16; // bytes between slots: 0x0380, 0x0390, 0x03A0, 0x03B0

/// Synchronous register-level bus abstraction for auto-sweep and unit tests.
pub trait SweepBus {
    fn read_f32(&mut self, addr: u8, reg: u16) -> Result<f32, String>;
    fn write_f32(&mut self, addr: u8, reg: u16, val: f32) -> Result<(), String>;
    fn write_u8(&mut self, addr: u8, reg: u16, val: u8) -> Result<(), String>;

    /// Reads `[Bx, By, Bz, |B|]` (mT) for all 4 magnetometer slots (`0x0380..=0x03BC`).
    fn read_mag_slots(&mut self, addr: u8) -> Result<[[f32; 4]; 4], String> {
        let mut out = [[0.0_f32; 4]; 4];
        for (slot, dst) in out.iter_mut().enumerate() {
            let base = MB_MAG_SLOT0_BASE + (slot as u16) * MB_MAG_SLOT_STRIDE;
            for (axis, val) in dst.iter_mut().enumerate() {
                *val = self.read_f32(addr, base + (axis as u16) * 4)?;
            }
        }
        Ok(out)
    }
}

/// Configuration for sweeping one motor channel on a FishyServo node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelSweepConfig {
    pub node_addr: u8,
    pub motor_ch: u8,
    pub delta_rad: f32,
    pub probe_limit: f32,
    pub min_vbus_v: f32,
}

impl Default for ChannelSweepConfig {
    fn default() -> Self {
        Self {
            node_addr: 0x20,
            motor_ch: 0,
            delta_rad: 0.15,
            probe_limit: 0.25,
            min_vbus_v: MIN_SAFE_SWEEP_VBUS_V,
        }
    }
}

/// Observed telemetry from one nudged channel sweep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelSweepSample {
    pub node_addr: u8,
    pub motor_ch: u8,
    pub baseline_angle_rad: f32,
    pub nudged_angle_rad: f32,
    pub sensor_slot: Option<u8>,
    pub max_mag_delta_mt: f32,
    pub mag_deltas_mt: [f32; 4],
    pub bus_voltage_v: f32,
}

/// Computes Euclidean `|ΔB|` across `[Bx, By, Bz]` for each slot `0..4` and
/// returns `(best_slot, max_delta_mt, all_deltas_mt)`.
///
/// Non-finite slot readings contribute `0.0`. `best_slot` is `Some(i)` only
/// when `max_delta_mt >= min_delta_mt`.
pub fn select_best_sensor_slot(
    before: &[[f32; 4]; 4],
    after: &[[f32; 4]; 4],
    min_delta_mt: f32,
) -> (Option<u8>, f32, [f32; 4]) {
    let mut deltas = [0.0_f32; 4];
    let mut best_idx: Option<u8> = None;
    let mut best_val = 0.0_f32;

    for slot in 0..4 {
        let dx = after[slot][0] - before[slot][0];
        let dy = after[slot][1] - before[slot][1];
        let dz = after[slot][2] - before[slot][2];
        let norm_sq = dx * dx + dy * dy + dz * dz;
        let delta = if norm_sq.is_finite() {
            norm_sq.sqrt()
        } else {
            0.0
        };
        deltas[slot] = delta;
        if delta > best_val {
            best_val = delta;
            best_idx = Some(slot as u8);
        }
    }

    let selected = if min_delta_mt.is_finite() && best_val >= min_delta_mt {
        best_idx
    } else {
        None
    };

    (selected, best_val, deltas)
}

/// Executes a safe, bounded nudge sweep on a single motor channel.
///
/// Safety guarantees:
/// - Rejects immediately if `!is_teach_mode` (zero bus writes).
/// - Rejects if `MB_PRESENT_BUS_VOLTAGE` is non-finite or `< cfg.min_vbus_v`
///   (zero enable/target writes).
/// - Always restores `MB_TARGET` to the baseline angle and writes
///   `MB_ENABLE = 0` on every exit path after energizing or targeting,
///   including errors.
pub fn run_channel_sweep<B: SweepBus, F>(
    bus: &mut B,
    cfg: &ChannelSweepConfig,
    is_teach_mode: bool,
    mut on_nudge_settled: F,
) -> Result<ChannelSweepSample, String>
where
    F: FnMut(&ChannelSweepSample),
{
    if !is_teach_mode {
        return Err("auto-sweep requires Teach mode".to_string());
    }
    if (cfg.motor_ch as usize) >= MAX_BOARD_MOTORS {
        return Err(format!(
            "motor channel {} out of range (0..{})",
            cfg.motor_ch, MAX_BOARD_MOTORS
        ));
    }

    let bus_voltage_v = bus.read_f32(cfg.node_addr, MB_PRESENT_BUS_VOLTAGE)?;
    if !bus_voltage_v.is_finite() || bus_voltage_v < cfg.min_vbus_v {
        return Err(format!(
            "unsafe bus voltage on 0x{:02X}: {bus_voltage_v:.2} V < {:.2} V",
            cfg.node_addr, cfg.min_vbus_v
        ));
    }

    bus.write_u8(cfg.node_addr, MB_MOTOR_SELECT, cfg.motor_ch)?;
    let baseline_angle_rad = bus.read_f32(cfg.node_addr, MB_ANGLE)?;
    let before_mag = bus.read_mag_slots(cfg.node_addr)?;

    let mut targeted = false;
    let mut enabled = false;

    let result = (|| -> Result<ChannelSweepSample, String> {
        bus.write_f32(cfg.node_addr, MB_CALIB_PROBE_LIMIT, cfg.probe_limit)?;
        bus.write_f32(
            cfg.node_addr,
            MB_TARGET,
            baseline_angle_rad + cfg.delta_rad,
        )?;
        targeted = true;
        bus.write_u8(cfg.node_addr, MB_ENABLE, 1)?;
        enabled = true;

        let nudged_angle_rad = bus.read_f32(cfg.node_addr, MB_ANGLE)?;
        let after_mag = bus.read_mag_slots(cfg.node_addr)?;
        let (sensor_slot, max_mag_delta_mt, mag_deltas_mt) =
            select_best_sensor_slot(&before_mag, &after_mag, MIN_MAG_DELTA_MT);

        let sample = ChannelSweepSample {
            node_addr: cfg.node_addr,
            motor_ch: cfg.motor_ch,
            baseline_angle_rad,
            nudged_angle_rad,
            sensor_slot,
            max_mag_delta_mt,
            mag_deltas_mt,
            bus_voltage_v,
        };
        on_nudge_settled(&sample);
        Ok(sample)
    })();

    // Always restore target and disarm MB_ENABLE = 0 on every exit path.
    let mut cleanup_err: Option<String> = None;
    if targeted {
        if let Err(e) = bus.write_f32(cfg.node_addr, MB_TARGET, baseline_angle_rad) {
            cleanup_err = Some(e);
        }
    }
    if enabled || targeted {
        if let Err(e) = bus.write_u8(cfg.node_addr, MB_ENABLE, 0) {
            if cleanup_err.is_none() {
                cleanup_err = Some(e);
            }
        }
    }

    match result {
        Ok(sample) => {
            if let Some(err) = cleanup_err {
                Err(format!("sweep cleanup failed: {err}"))
            } else {
                Ok(sample)
            }
        }
        Err(err) => Err(err),
    }
}

/// Formats a verified sweep sample as a Markdown table row for `HardwareConfig.md`.
pub fn format_hardware_config_row(sample: &ChannelSweepSample, joint_name: &str, sign: i8) -> String {
    let slot = match sample.sensor_slot {
        Some(s) => format!("`S{s}`"),
        None => "`—`".to_string(),
    };
    let sign_str = if sign < 0 { "-1" } else { "+1" };
    let angle_delta = sample.nudged_angle_rad - sample.baseline_angle_rad;
    format!(
        "| `0x{:02X}` | `M{}` | {slot} | `{joint_name}` | `{sign_str}` | `{:.2} mT` (`Δθ={:+.3} rad`, `Vbus={:.2} V`) |",
        sample.node_addr, sample.motor_ch, sample.max_mag_delta_mt, angle_delta, sample.bus_voltage_v
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, PartialEq)]
    enum BusOp {
        ReadF32(u8, u16),
        WriteF32(u8, u16, f32),
        WriteU8(u8, u16, u8),
        ReadMagSlots(u8),
    }

    struct MockSweepBus {
        vbus_v: f32,
        baseline_angle: f32,
        nudged_angle: f32,
        before_mag: [[f32; 4]; 4],
        after_mag: [[f32; 4]; 4],
        enabled: bool,
        mag_reads: usize,
        angle_reads: usize,
        fail_on_second_angle_read: bool,
        fail_on_second_mag_read: bool,
        ops: Vec<BusOp>,
    }

    impl MockSweepBus {
        fn new(vbus_v: f32) -> Self {
            Self {
                vbus_v,
                baseline_angle: 0.25,
                nudged_angle: 0.40,
                before_mag: [
                    [10.0, 0.0, 0.0, 10.0],
                    [20.0, 0.0, 0.0, 20.0],
                    [30.0, 0.0, 0.0, 30.0],
                    [0.0, 0.0, 0.0, 0.0],
                ],
                after_mag: [
                    [10.2, 0.1, 0.0, 10.2],
                    [20.1, 0.0, 0.0, 20.1],
                    [30.0, 12.0, 9.0, 33.5], // Euclidean delta = sqrt(0 + 144 + 81) = 15.0 mT
                    [0.0, 0.0, 0.0, 0.0],
                ],
                enabled: false,
                mag_reads: 0,
                angle_reads: 0,
                fail_on_second_angle_read: false,
                fail_on_second_mag_read: false,
                ops: Vec::new(),
            }
        }

        fn write_count(&self) -> usize {
            self.ops
                .iter()
                .filter(|op| matches!(op, BusOp::WriteF32(..) | BusOp::WriteU8(..)))
                .count()
        }

        fn last_enable_write(&self) -> Option<u8> {
            self.ops.iter().rev().find_map(|op| match *op {
                BusOp::WriteU8(_, MB_ENABLE, v) => Some(v),
                _ => None,
            })
        }
    }

    impl SweepBus for MockSweepBus {
        fn read_f32(&mut self, addr: u8, reg: u16) -> Result<f32, String> {
            self.ops.push(BusOp::ReadF32(addr, reg));
            match reg {
                MB_PRESENT_BUS_VOLTAGE => Ok(self.vbus_v),
                MB_ANGLE => {
                    self.angle_reads += 1;
                    if self.angle_reads == 1 {
                        Ok(self.baseline_angle)
                    } else if self.fail_on_second_angle_read {
                        Err("injected angle read timeout".to_string())
                    } else {
                        Ok(self.nudged_angle)
                    }
                }
                _ => Err(format!("unexpected read_f32 reg 0x{reg:04X}")),
            }
        }

        fn write_f32(&mut self, addr: u8, reg: u16, val: f32) -> Result<(), String> {
            self.ops.push(BusOp::WriteF32(addr, reg, val));
            Ok(())
        }

        fn write_u8(&mut self, addr: u8, reg: u16, val: u8) -> Result<(), String> {
            self.ops.push(BusOp::WriteU8(addr, reg, val));
            if reg == MB_ENABLE {
                self.enabled = val != 0;
            }
            Ok(())
        }

        fn read_mag_slots(&mut self, addr: u8) -> Result<[[f32; 4]; 4], String> {
            self.ops.push(BusOp::ReadMagSlots(addr));
            self.mag_reads += 1;
            if self.mag_reads == 1 {
                Ok(self.before_mag)
            } else if self.fail_on_second_mag_read {
                Err("injected mag read timeout".to_string())
            } else {
                Ok(self.after_mag)
            }
        }
    }

    #[test]
    fn rejects_non_teach_mode_with_zero_writes() {
        let mut bus = MockSweepBus::new(8.9);
        let cfg = ChannelSweepConfig {
            node_addr: 0x24,
            motor_ch: 2,
            ..Default::default()
        };
        let mut callback_called = false;
        let err = run_channel_sweep(&mut bus, &cfg, false, |_| {
            callback_called = true;
        })
        .unwrap_err();

        assert_eq!(err, "auto-sweep requires Teach mode");
        assert_eq!(bus.write_count(), 0);
        assert!(bus.ops.is_empty());
        assert!(!callback_called);
    }

    #[test]
    fn rejects_under_voltage_with_zero_enable_writes() {
        let mut bus = MockSweepBus::new(5.8);
        let cfg = ChannelSweepConfig {
            node_addr: 0x23,
            motor_ch: 1,
            min_vbus_v: MIN_SAFE_SWEEP_VBUS_V,
            ..Default::default()
        };
        let err = run_channel_sweep(&mut bus, &cfg, true, |_| {}).unwrap_err();

        assert!(err.contains("5.80 V"));
        assert_eq!(bus.write_count(), 0);
        assert_eq!(bus.last_enable_write(), None);
        assert!(!bus.enabled);
    }

    #[test]
    fn rejects_non_finite_bus_voltage() {
        let mut bus = MockSweepBus::new(f32::NAN);
        let cfg = ChannelSweepConfig::default();
        assert!(run_channel_sweep(&mut bus, &cfg, true, |_| {}).is_err());
        assert_eq!(bus.write_count(), 0);
    }

    #[test]
    fn happy_path_selects_motor_identifies_best_slot_and_disarms() {
        let mut bus = MockSweepBus::new(8.92);
        let cfg = ChannelSweepConfig {
            node_addr: 0x25,
            motor_ch: 1,
            delta_rad: 0.15,
            probe_limit: 0.30,
            min_vbus_v: MIN_SAFE_SWEEP_VBUS_V,
        };
        let mut settled_slot = None;
        let sample = run_channel_sweep(&mut bus, &cfg, true, |s| {
            settled_slot = s.sensor_slot;
        })
        .expect("happy path sweep");

        assert_eq!(sample.node_addr, 0x25);
        assert_eq!(sample.motor_ch, 1);
        assert_eq!(sample.sensor_slot, Some(2));
        assert_eq!(settled_slot, Some(2));
        assert!((sample.max_mag_delta_mt - 15.0).abs() < 1e-4);
        assert!((sample.baseline_angle_rad - 0.25).abs() < 1e-6);
        assert!((sample.nudged_angle_rad - 0.40).abs() < 1e-6);

        assert!(bus.ops.contains(&BusOp::WriteU8(0x25, MB_MOTOR_SELECT, 1)));
        assert!(
            bus.ops
                .contains(&BusOp::WriteF32(0x25, MB_CALIB_PROBE_LIMIT, 0.30))
        );
        assert!(
            bus.ops
                .contains(&BusOp::WriteF32(0x25, MB_TARGET, 0.25 + 0.15))
        );
        // Cleanup restores baseline target and ends with MB_ENABLE = 0.
        let restore_pos = bus
            .ops
            .iter()
            .rposition(|op| matches!(op, BusOp::WriteF32(0x25, MB_TARGET, v) if (*v - 0.25).abs() < 1e-6))
            .expect("target restored to baseline");
        let disarm_pos = bus
            .ops
            .iter()
            .rposition(|op| matches!(op, BusOp::WriteU8(0x25, MB_ENABLE, 0)))
            .expect("MB_ENABLE disarmed");
        assert!(disarm_pos > restore_pos);
        assert_eq!(bus.last_enable_write(), Some(0));
        assert!(!bus.enabled);

        let row = format_hardware_config_row(&sample, "R_arm_yaw", -1);
        assert!(row.contains("`0x25`"));
        assert!(row.contains("`M1`"));
        assert!(row.contains("`S2`"));
        assert!(row.contains("`R_arm_yaw`"));
        assert!(row.contains("`-1`"));
        assert!(row.contains("15.00 mT"));
    }

    #[test]
    fn error_during_nudged_read_still_disarms_and_restores_target() {
        let mut bus = MockSweepBus::new(8.9);
        bus.fail_on_second_angle_read = true;
        let cfg = ChannelSweepConfig {
            node_addr: 0x22,
            motor_ch: 0,
            ..Default::default()
        };
        let err = run_channel_sweep(&mut bus, &cfg, true, |_| {}).unwrap_err();
        assert!(err.contains("angle read timeout"));
        assert_eq!(bus.last_enable_write(), Some(0));
        assert!(!bus.enabled);
        assert!(bus
            .ops
            .iter()
            .any(|op| matches!(op, BusOp::WriteF32(0x22, MB_TARGET, v) if (*v - 0.25).abs() < 1e-6)));

        let mut bus2 = MockSweepBus::new(8.9);
        bus2.fail_on_second_mag_read = true;
        let err2 = run_channel_sweep(&mut bus2, &cfg, true, |_| {}).unwrap_err();
        assert!(err2.contains("mag read timeout"));
        assert_eq!(bus2.last_enable_write(), Some(0));
        assert!(!bus2.enabled);
    }

    #[test]
    fn select_best_sensor_slot_ignores_below_threshold_and_non_finite() {
        let before = [[0.0; 4]; 4];
        let after = [
            [0.5, 0.5, 0.0, 0.7],
            [f32::NAN, 10.0, 0.0, 10.0],
            [0.0, 1.0, 0.0, 1.0],
            [0.0, 0.0, 0.0, 0.0],
        ];
        let (slot, max_delta, deltas) = select_best_sensor_slot(&before, &after, MIN_MAG_DELTA_MT);
        assert_eq!(slot, None);
        assert!((max_delta - 1.0).abs() < 1e-5);
        assert_eq!(deltas[1], 0.0);
    }
}
