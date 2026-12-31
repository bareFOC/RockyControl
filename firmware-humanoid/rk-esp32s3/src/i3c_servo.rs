//! ESP32-S3 BareFOC multibus servo adapter (`--features i2c-servo-bus`).
//!
//! Mirrors `rk-esp32p4`'s `i3c_servo` adapter using the shared
//! `rk-multibus` / `barefoc-master` client (`CommandBlock` at `0x12C` via
//! `ShadowWriter`, 14-byte feedback burst read at `0x142`), registering into
//! `SERVO_BUS_SLOT` so ESP32-S3, ESP32-P4, and RP2350 share identical servo
//! wire encoding.

#![cfg(feature = "i2c-servo-bus")]

use core::cell::RefCell;
#[cfg(feature = "passthrough")]
use core::sync::atomic::{AtomicBool, Ordering};

use critical_section::Mutex;
use rk_control::{RawServoCommand, RawServoFeedback};
use rk_fw_core::servo_bus::{SERVO_BUS_SLOT, ServoBusHooks};
use rk_multibus::{
    JointFeedback, MAX_SERVO_JOINTS, MultibusBusTracker, PioError, PioI3c, ShadowWriter,
};

/// Maximum number of independent servo buses supported by the ESP32-S3 adapter.
pub const MAX_I3C_BUSES: usize = 4;

/// Watchdog heartbeat refresh interval in 200 Hz control ticks (50 ms).
const SHADOW_HEARTBEAT_TICKS: u32 = 10;

#[cfg(feature = "passthrough")]
static PASSTHROUGH_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "passthrough")]
pub fn is_fc_armed() -> bool {
    critical_section::with(|cs| I3C_STATE.borrow_ref(cs).last_cmd.torque_mask != 0)
}

#[cfg(feature = "passthrough")]
pub fn set_passthrough_active(active: bool) {
    PASSTHROUGH_ACTIVE.store(active, Ordering::Release);
    if !active {
        critical_section::with(|cs| {
            if let Some(shadow) = I3C_STATE.borrow_ref_mut(cs).shadow.as_mut() {
                shadow.invalidate_all();
            }
        });
    }
}

#[cfg(feature = "passthrough")]
pub fn with_passthrough_buses<R>(
    f: impl FnOnce(&mut [Option<&mut dyn PioI3c>; MAX_I3C_BUSES]) -> R,
) -> R {
    let mut taken_transports = critical_section::with(|cs| {
        let mut st = I3C_STATE.borrow_ref_mut(cs);
        [
            st.transports[0].take(),
            st.transports[1].take(),
            st.transports[2].take(),
            st.transports[3].take(),
        ]
    });

    let [t0, t1, t2, t3] = &mut taken_transports;
    let mut borrowed: [Option<&mut dyn PioI3c>; MAX_I3C_BUSES] = [
        t0.as_deref_mut().map(|t| t as &mut dyn PioI3c),
        t1.as_deref_mut().map(|t| t as &mut dyn PioI3c),
        t2.as_deref_mut().map(|t| t as &mut dyn PioI3c),
        t3.as_deref_mut().map(|t| t as &mut dyn PioI3c),
    ];
    let result = f(&mut borrowed);

    critical_section::with(|cs| {
        let mut st = I3C_STATE.borrow_ref_mut(cs);
        for (slot, taken) in st.transports.iter_mut().zip(taken_transports.into_iter()) {
            if let Some(t) = taken {
                if slot.is_none() {
                    *slot = Some(t);
                }
            }
        }
    });
    result
}

const JOINT_COUNT: usize = {
    let profile_joints = rk_profile_humanoid::PROFILE.joint_count;
    let width = if profile_joints < rk_proto::MAX_JOINTS {
        profile_joints
    } else {
        rk_proto::MAX_JOINTS
    };
    if width < MAX_SERVO_JOINTS {
        width
    } else {
        MAX_SERVO_JOINTS
    }
};

struct NoHardwareTransport;

impl PioI3c for NoHardwareTransport {
    fn transaction(&mut self, _address: u8, _tx: &[u8], _rx: &mut [u8]) -> Result<(), PioError> {
        Err(PioError::NoAcknowledge)
    }
}

struct I3cState {
    tracker: MultibusBusTracker,
    shadow: Option<ShadowWriter<MAX_SERVO_JOINTS>>,
    transports: [Option<&'static mut (dyn PioI3c + Send + 'static)>; MAX_I3C_BUSES],
    last_cmd: RawServoCommand,
    last_feedback: RawServoFeedback,
}

static I3C_STATE: Mutex<RefCell<I3cState>> = Mutex::new(RefCell::new(I3cState {
    tracker: MultibusBusTracker::new(JOINT_COUNT),
    shadow: Some(ShadowWriter::new(SHADOW_HEARTBEAT_TICKS)),
    transports: [None, None, None, None],
    last_cmd: RawServoCommand {
        torque_mask: 0,
        raw_target_rad: [0.0_f32; rk_proto::MAX_JOINTS],
        command_mode: [rk_proto::JointCommandMode::Position.to_wire(); rk_proto::MAX_JOINTS],
        raw_velocity_rad_s: [0.0_f32; rk_proto::MAX_JOINTS],
        torque_nm: [rk_control::DEFAULT_MAX_TORQUE_NM; rk_proto::MAX_JOINTS],
    },
    last_feedback: RawServoFeedback {
        raw_angle_rad: [0.0_f32; rk_proto::MAX_JOINTS],
        velocity_rad_s: [0.0_f32; rk_proto::MAX_JOINTS],
        current_ma: [0u16; rk_proto::MAX_JOINTS],
        temp_c: [28u8; rk_proto::MAX_JOINTS],
        bus_voltage_mv: 12_200,
        bus_error: false,
        imu: rk_proto::ImuState {
            available: false,
            pitch_rad: 0.0,
            roll_rad: 0.0,
            yaw_rad: 0.0,
            pitch_rate_rad_s: 0.0,
            roll_rate_rad_s: 0.0,
            yaw_rate_rad_s: 0.0,
            gravity: [0.0, -9.81, 0.0],
        },
        i3c_timeout_count: 0,
        imu_source_mask: 0,
        contact_mask: 0,
        grf_n: [0.0; 2],
        contact_valid_mask: 0,
    },
}));

/// Registers an external ESP32-S3 I2C bus master for `bus_id` (`0..MAX_I3C_BUSES`).
#[allow(dead_code)]
pub fn set_i3c_bus_transport(
    bus_id: usize,
    transport: &'static mut (dyn PioI3c + Send + 'static),
) {
    if bus_id >= MAX_I3C_BUSES {
        return;
    }
    critical_section::with(|cs| {
        I3C_STATE.borrow_ref_mut(cs).transports[bus_id] = Some(transport);
    });
}

/// Verified FishyServo MultiBus register offsets (single source: `HardwareConfig.md`
/// and `bareConfig/crates/core/src/engine/registers.rs`).
///
/// NOTE: Do NOT write `CommandBlock` to `0x012C` — on flashed FishyServo firmware,
/// `0x012C` is `MB_ZERO_OFFSET` (mechanical zero calibration).
const MB_TARGET: u16 = 0x0004;
const MB_ENABLE: u16 = 0x000C;
const MB_ANGLE: u16 = 0x001C;
const MB_VELOCITY: u16 = 0x0028;
const MB_CURRENT_Q: u16 = 0x0068;
const MB_PRESENT_BUS_VOLTAGE: u16 = 0x0118;
const MB_PRESENT_TEMPERATURE: u16 = 0x011C;
const MB_MOTOR_SELECT: u16 = 0x0158;

/// Live bitmask of joints that responded cleanly on the most recent scan.
static ONLINE_MASK_LO: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static ONLINE_MASK_HI: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Returns the latest 64-bit mask of online joints (`0..MAX_JOINTS`).
pub fn online_mask() -> u64 {
    let lo = ONLINE_MASK_LO.load(core::sync::atomic::Ordering::Relaxed) as u64;
    let hi = ONLINE_MASK_HI.load(core::sync::atomic::Ordering::Relaxed) as u64;
    lo | (hi << 32)
}

fn mb_write_u8(bus: &mut dyn PioI3c, addr: u8, reg: u16, val: u8) -> Result<(), PioError> {
    let reg_be = reg.to_be_bytes();
    let frame = [reg_be[0], reg_be[1], val];
    bus.transaction(addr, &frame, &mut [])
}

fn mb_write_f32(bus: &mut dyn PioI3c, addr: u8, reg: u16, val: f32) -> Result<(), PioError> {
    let reg_be = reg.to_be_bytes();
    let v = val.to_le_bytes();
    let frame = [reg_be[0], reg_be[1], v[0], v[1], v[2], v[3]];
    bus.transaction(addr, &frame, &mut [])
}

fn mb_read_f32(bus: &mut dyn PioI3c, addr: u8, reg: u16) -> Result<f32, PioError> {
    let reg_be = reg.to_be_bytes();
    let mut rx = [0u8; 4];
    bus.transaction(addr, &reg_be, &mut rx)?;
    Ok(f32::from_le_bytes(rx))
}

/// Grouped-by-`node_addr` FishyServo MultiBus exchange.
///
/// Mirrors **all mapped joints** in both `Teach` (torque off) and `Drive` (torque on):
/// - Skips unmapped joints (`node_addr == 0`) silently.
/// - Switches `MB_MOTOR_SELECT` (`0x0158`) per channel on each board.
/// - Writes `MB_ENABLE` (0 in `Teach`, 1 in `Drive`) and `MB_TARGET` in `Drive`.
/// - Reads `MB_ANGLE`, `MB_VELOCITY`, and `MB_CURRENT_Q` (mA) into `tracker`.
/// - Tracks and returns `(replied_count, online_mask)`.
fn exchange_joints(
    buses: &mut [&mut dyn PioI3c; MAX_I3C_BUSES],
    cmd: &RawServoCommand,
    tracker: &mut MultibusBusTracker,
    _shadow: &mut ShadowWriter<MAX_SERVO_JOINTS>,
    profile: &rk_robot_profile::RobotProfile,
) -> (u32, u64) {
    let mut replied_count = 0u32;
    let mut online_mask = 0u64;

    // Group transactions by (bus_idx, node_addr) so we touch each board cleanly.
    let mut visited_nodes = [(0u8, 0u8); MAX_SERVO_JOINTS];
    let mut visited_len = 0usize;

    for first_j in 0..JOINT_COUNT {
        let ep0 = profile.servo_endpoints[first_j];
        if !ep0.is_mapped() {
            continue;
        }
        let bus_idx = (ep0.bus_id as usize).min(MAX_I3C_BUSES - 1);
        let node_addr = ep0.node_addr;
        let key = (bus_idx as u8, node_addr);
        if visited_nodes[..visited_len].contains(&key) {
            continue;
        }
        if visited_len < visited_nodes.len() {
            visited_nodes[visited_len] = key;
            visited_len += 1;
        }

        let bus = &mut *buses[bus_idx];
        let mut node_failed = false;

        // Read board-level bus voltage once per board if online.
        let _bus_v = mb_read_f32(bus, node_addr, MB_PRESENT_BUS_VOLTAGE);
        if _bus_v.is_err() {
            node_failed = true;
        }

        for joint in first_j..JOINT_COUNT {
            let ep = profile.servo_endpoints[joint];
            if !ep.is_mapped()
                || (ep.bus_id as usize).min(MAX_I3C_BUSES - 1) != bus_idx
                || ep.node_addr != node_addr
            {
                continue;
            }
            if node_failed {
                tracker.record_timeout(joint);
                continue;
            }

            let _seq = tracker.next_seq();
            if mb_write_u8(bus, node_addr, MB_MOTOR_SELECT, ep.motor_ch).is_err() {
                node_failed = true;
                tracker.record_timeout(joint);
                continue;
            }

            let torque_on = ((cmd.torque_mask >> joint) & 1) != 0;
            if torque_on {
                let _ = mb_write_f32(bus, node_addr, MB_TARGET, cmd.raw_target_rad[joint]);
                let _ = mb_write_u8(bus, node_addr, MB_ENABLE, 1);
            } else {
                let _ = mb_write_u8(bus, node_addr, MB_ENABLE, 0);
            }

            let angle = match mb_read_f32(bus, node_addr, MB_ANGLE) {
                Ok(v) if v.is_finite() => v,
                _ => {
                    tracker.record_timeout(joint);
                    continue;
                }
            };
            let velocity = mb_read_f32(bus, node_addr, MB_VELOCITY).unwrap_or(0.0);
            let current_ma = mb_read_f32(bus, node_addr, MB_CURRENT_Q).unwrap_or(0.0);
            let temp_c = mb_read_f32(bus, node_addr, MB_PRESENT_TEMPERATURE).unwrap_or(28.0);

            replied_count += 1;
            online_mask |= 1u64 << joint;
            tracker.record_reply(
                joint,
                JointFeedback {
                    position_rad: angle,
                    velocity_rad_s: velocity,
                    current_amps: current_ma * 0.001_f32,
                    temperature_c: temp_c,
                },
            );
        }
    }

    (replied_count, online_mask)
}

fn i3c_write_command(cmd: &RawServoCommand) {
    #[cfg(feature = "passthrough")]
    if PASSTHROUGH_ACTIVE.load(Ordering::Acquire) {
        critical_section::with(|cs| {
            I3C_STATE.borrow_ref_mut(cs).last_cmd = *cmd;
        });
        return;
    }

    // Adaptive Teach-mode polling for smooth digital-clone pose mirroring:
    // - Wait 2 s (400 ticks) after boot so USB-OTG enumeration finishes cleanly.
    // - If servos are online, poll at 50 Hz (every 4 ticks) for fluid pose mirroring.
    // - If no servos replied on the last scan, back off to 1 Hz (every 200 ticks)
    //   so floating/unplugged I2C pins never starve the executor or trip the WDT.
    static LAST_ONLINE_COUNT: core::sync::atomic::AtomicU32 =
        core::sync::atomic::AtomicU32::new(0);
    let skip_poll = {
        use core::sync::atomic::{AtomicU32, Ordering as Ord};
        static IDLE_SKIP_TICKS: AtomicU32 = AtomicU32::new(0);
        if cmd.torque_mask == 0 {
            let t = IDLE_SKIP_TICKS.fetch_add(1, Ord::Relaxed);
            let stride = if LAST_ONLINE_COUNT.load(Ord::Relaxed) > 0 {
                4 // 50 Hz live digital-clone mirroring
            } else {
                200 // 1 Hz gentle probe when no servos are attached
            };
            t < 400 || (t % stride != 0)
        } else {
            false
        }
    };
    if skip_poll {
        critical_section::with(|cs| {
            I3C_STATE.borrow_ref_mut(cs).last_cmd = *cmd;
        });
        return;
    }

    let (mut tracker, mut shadow, mut taken_transports) = critical_section::with(|cs| {
        let mut st = I3C_STATE.borrow_ref_mut(cs);
        st.last_cmd = *cmd;
        let shadow = st
            .shadow
            .take()
            .unwrap_or_else(|| ShadowWriter::new(SHADOW_HEARTBEAT_TICKS));
        let transports = [
            st.transports[0].take(),
            st.transports[1].take(),
            st.transports[2].take(),
            st.transports[3].take(),
        ];
        (st.tracker.clone(), shadow, transports)
    });

    let mut stubs = [
        NoHardwareTransport,
        NoHardwareTransport,
        NoHardwareTransport,
        NoHardwareTransport,
    ];
    let [t0, t1, t2, t3] = &mut taken_transports;
    let [s0, s1, s2, s3] = &mut stubs;
    let mut buses: [&mut dyn PioI3c; MAX_I3C_BUSES] = [
        t0.as_deref_mut().map_or(s0 as &mut dyn PioI3c, |t| t),
        t1.as_deref_mut().map_or(s1 as &mut dyn PioI3c, |t| t),
        t2.as_deref_mut().map_or(s2 as &mut dyn PioI3c, |t| t),
        t3.as_deref_mut().map_or(s3 as &mut dyn PioI3c, |t| t),
    ];
    let (online_count, mask) = exchange_joints(
        &mut buses,
        cmd,
        &mut tracker,
        &mut shadow,
        rk_profile_humanoid::PROFILE,
    );
    LAST_ONLINE_COUNT.store(online_count, core::sync::atomic::Ordering::Relaxed);
    ONLINE_MASK_LO.store(mask as u32, core::sync::atomic::Ordering::Relaxed);
    ONLINE_MASK_HI.store((mask >> 32) as u32, core::sync::atomic::Ordering::Relaxed);

    let fb = tracker.snapshot();

    critical_section::with(|cs| {
        let mut st = I3C_STATE.borrow_ref_mut(cs);
        for (slot, taken) in st.transports.iter_mut().zip(taken_transports.into_iter()) {
            if let Some(t) = taken {
                if slot.is_none() {
                    *slot = Some(t);
                }
            }
        }
        st.shadow = Some(shadow);
        st.tracker = tracker;
        st.last_feedback = fb;
    });
}

fn i3c_read_feedback(_dt_sec: f32) -> RawServoFeedback {
    critical_section::with(|cs| I3C_STATE.borrow_ref(cs).last_feedback)
}

/// Initializes the BareFOC multibus servo adapter and registers its board hooks.
pub fn init_i3c_servo_bus() {
    SERVO_BUS_SLOT.register_hooks(ServoBusHooks {
        read_feedback: i3c_read_feedback,
        write_command: i3c_write_command,
    });
}
