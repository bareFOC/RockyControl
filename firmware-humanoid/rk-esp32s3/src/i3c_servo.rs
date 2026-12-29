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
    ControlTableClient, I2cTransport, JOINT_NODE_BASE, JointFeedback, MAX_I2C_WRITE_FRAME,
    MAX_SERVO_JOINTS, MultibusBusTracker, PioError, PioI3c, PioI3cBus, ShadowWriter,
    read_joint_feedback, write_joint_command_shadow,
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

struct PioRef<'a, P: PioI3c + ?Sized>(&'a mut P);

impl<P: PioI3c + ?Sized> PioI3c for PioRef<'_, P> {
    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        self.0.transaction(address, tx, rx)
    }
}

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

/// Pipelined per-bus ordering: all writes on a bus, then all feedback reads.
fn exchange_joints(
    buses: &mut [&mut dyn PioI3c; MAX_I3C_BUSES],
    cmd: &RawServoCommand,
    tracker: &mut MultibusBusTracker,
    shadow: &mut ShadowWriter<MAX_SERVO_JOINTS>,
    profile: &rk_robot_profile::RobotProfile,
) {
    let mut write_failed = 0u64;

    for bus_idx in 0..MAX_I3C_BUSES {
        let mut active = [false; MAX_SERVO_JOINTS];

        // Phase 1: write every command on this bus
        for joint in 0..JOINT_COUNT {
            let ep = profile.servo_endpoints[joint];
            if (ep.bus_id as usize).min(MAX_I3C_BUSES - 1) != bus_idx {
                continue;
            }
            active[joint] = true;
            let _seq = tracker.next_seq();
            let node_addr = if ep.node_addr != 0 {
                ep.node_addr
            } else {
                JOINT_NODE_BASE.saturating_add(joint as u8)
            };
            let mut bus = PioI3cBus::new(PioRef(buses[bus_idx]));
            let mut client = ControlTableClient::new(
                node_addr,
                I2cTransport::<_, MAX_I2C_WRITE_FRAME>::new(&mut bus),
            );
            let write_result =
                write_joint_command_shadow(shadow, &mut client, joint, cmd, &profile.torque_constants);
            drop(client);
            if write_result.is_err() {
                write_failed |= 1u64 << joint;
                // Bail out of this bus immediately on an error when disarmed so a
                // disconnected/floating bus cannot block all 21 joints and trip WDT.
                if cmd.torque_mask == 0 {
                    for j in joint..JOINT_COUNT {
                        let ep_j = profile.servo_endpoints[j];
                        if (ep_j.bus_id as usize).min(MAX_I3C_BUSES - 1) == bus_idx {
                            active[j] = false;
                            tracker.record_timeout(j);
                        }
                    }
                    break;
                }
            }
        }

        // Phase 2: read every feedback frame on this bus
        for joint in 0..JOINT_COUNT {
            if !active[joint] {
                continue;
            }
            let ep = profile.servo_endpoints[joint];
            let node_addr = if ep.node_addr != 0 {
                ep.node_addr
            } else {
                JOINT_NODE_BASE.saturating_add(joint as u8)
            };
            let mut bus = PioI3cBus::new(PioRef(buses[bus_idx]));
            let mut client = ControlTableClient::new(
                node_addr,
                I2cTransport::<_, MAX_I2C_WRITE_FRAME>::new(&mut bus),
            );
            let mut decoded = RawServoFeedback::default();
            let read_result = read_joint_feedback(&mut client, joint, &mut decoded);
            drop(client);

            if (write_failed & (1u64 << joint)) != 0 || read_result.is_err() {
                tracker.record_timeout(joint);
            } else {
                tracker.record_reply(
                    joint,
                    JointFeedback {
                        position_rad: decoded.raw_angle_rad[joint],
                        velocity_rad_s: decoded.velocity_rad_s[joint],
                        current_amps: (decoded.current_ma[joint] as f32) * 0.001_f32,
                        temperature_c: decoded.temp_c[joint] as f32,
                    },
                );
            }
        }
    }
}

fn i3c_write_command(cmd: &RawServoCommand) {
    #[cfg(feature = "passthrough")]
    if PASSTHROUGH_ACTIVE.load(Ordering::Acquire) {
        critical_section::with(|cs| {
            I3C_STATE.borrow_ref_mut(cs).last_cmd = *cmd;
        });
        return;
    }

    // When disarmed with no hardware servos responding on floating I2C pins,
    // back off polling so blocked I2C recovery cycles never starve the
    // single-threaded Embassy executor / USB-OTG enumeration or trip the WDT.
    let skip_poll = {
        use core::sync::atomic::{AtomicU32, Ordering as Ord};
        static IDLE_SKIP_TICKS: AtomicU32 = AtomicU32::new(0);
        if cmd.torque_mask == 0 {
            let t = IDLE_SKIP_TICKS.fetch_add(1, Ord::Relaxed);
            // Skip the first 2 seconds (400 ticks) completely so USB-OTG
            // enumeration finishes uninterrupted, then probe once per second.
            t < 400 || (t % 200 != 0)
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
    exchange_joints(
        &mut buses,
        cmd,
        &mut tracker,
        &mut shadow,
        rk_profile_humanoid::PROFILE,
    );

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
