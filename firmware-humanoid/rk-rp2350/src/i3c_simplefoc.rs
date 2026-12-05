//! RP2350 BareFOC multibus servo adapter (`--features i3c-servo-bus`).
//!
//! The RP2350 has **no native I3C peripheral**. This module deliberately does
//! **not** reimplement a PIO I3C master: that work lives outside this repo.
//! Instead it adapts the external driver to the board-agnostic
//! [`ServoBusHooks`] slot via the [`rk_multibus::PioI3c`] boundary. The external
//! PIO driver only has to implement `transaction()` and call
//! [`set_i3c_transport`] once at startup; register encoding/decoding,
//! per-joint timeout accounting and degraded-transition logging all use the
//! shared `rk-multibus` code path (the same one the simulator exercises).
//!
//! Servo commands are written as a single 16-byte BareFOC [`CommandBlock`]
//! burst at `REG_COMMAND_BLOCK` (`0x12C`: torque enable, operating mode,
//! goal position/velocity/current), deduplicated via [`ShadowWriter`] with
//! periodic watchdog heartbeat refresh, one node per joint at `0x20 + joint`.
//! Feedback is a single 14-byte burst read from `0x142` (temperature +
//! position + velocity + current).
//!
//! Until a transport is registered the adapter uses a safe no-hardware stub
//! that reports a failed transaction for each joint. The control loop keeps
//! running (each joint is isolated, watchdog still fed) — no panic, no hang.
//!
//! # Embassy guideline compliance (critical-section boundary)
//!
//! The write hook is split into three phases so no hardware I/O ever happens
//! with interrupts disabled:
//!
//! 1. **Short critical section** — snapshot the command, clone the tracker and
//!    *take* the transport pointer out of the shared state.
//! 2. **Interrupts enabled** — all 21 joints' register transactions (command
//!    writes + feedback burst reads), accounting and the edge-triggered
//!    `degraded` warning run on the local copies.
//! 3. **Short critical section** — put the transport back, commit the tracker
//!    and publish the feedback snapshot.
//!
//! No `embassy_sync` channel/`i3c_io` task is needed: [`PioI3c`] is a
//! synchronous trait and the hook itself is a plain `fn`, not an async task,
//! so there is no await point to hand off. The external PIO driver can remain
//! synchronous (poll/DMA-complete) as long as it does not disable interrupts;
//! if a future driver requires an await, the channel handoff and task must be
//! wired from `main.rs` (outside this module's ownership) — see the report
//! accompanying the `embassy-guidelines` change.

#![cfg(any(feature = "i3c-servo-bus", feature = "i2c-servo-bus"))]

use core::cell::RefCell;
use core::sync::atomic::Ordering;
#[cfg(feature = "passthrough")]
use core::sync::atomic::AtomicBool;

use critical_section::Mutex;
use defmt::{info, warn};
use rk_control::{RawServoCommand, RawServoFeedback};
use rk_fw_core::imu::IMU_SLOT;
use rk_fw_core::servo_bus::{SERVO_BUS_SLOT, ServoBusHooks};
use rk_multibus::{
    ControlTableClient, I2cTransport, JOINT_NODE_BASE, JointFeedback, MAX_I2C_WRITE_FRAME,
    MAX_SERVO_JOINTS, MultibusBusTracker, PioError, PioI3c, PioI3cBus, ShadowWriter,
    read_joint_feedback, write_joint_command_shadow,
};

/// Maximum number of independent I3C buses supported by the RP2350 adapter.
pub const MAX_I3C_BUSES: usize = 4;

/// Watchdog heartbeat refresh interval in 200 Hz control ticks (50 ms).
const SHADOW_HEARTBEAT_TICKS: u32 = 10;

#[cfg(feature = "passthrough")]
static PASSTHROUGH_ACTIVE: AtomicBool = AtomicBool::new(false);

/// Returns true while BareFOC bus passthrough owns the servo buses.
#[cfg(feature = "passthrough")]
#[allow(dead_code)]
pub fn is_passthrough_active() -> bool {
    PASSTHROUGH_ACTIVE.load(Ordering::Acquire)
}

/// Returns true if the main controller currently commands any joint torque.
#[cfg(feature = "passthrough")]
pub fn is_fc_armed() -> bool {
    critical_section::with(|cs| I3C_STATE.borrow_ref(cs).last_cmd.torque_mask != 0)
}

/// Suspends or resumes normal 200 Hz servo polling for bus passthrough.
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

/// Temporarily borrows the registered PIO I3C transports outside any critical
/// section for `barefoc-passthrough` transactions.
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

/// Reconfigure the clock frequency (in Hz) of one bus (`Some(idx)`) or all registered buses (`None`).
#[cfg(feature = "passthrough")]
pub fn set_bus_frequency_hz(bus: Option<u8>, freq_hz: u32) -> Result<u32, PioError> {
    with_passthrough_buses(|buses| match bus {
        Some(idx) => {
            let slot = buses
                .get_mut(idx as usize)
                .and_then(|s| s.as_deref_mut())
                .ok_or(PioError::Bus)?;
            slot.set_frequency_hz(freq_hz)
        }
        None => {
            let mut applied = None;
            for t in buses.iter_mut().flatten() {
                applied = Some(t.set_frequency_hz(freq_hz)?);
            }
            applied.ok_or(PioError::Bus)
        }
    })
}

/// Query the current clock frequency (in Hz) of a registered bus.
#[cfg(feature = "passthrough")]
pub fn bus_frequency_hz(bus: u8) -> Result<u32, PioError> {
    with_passthrough_buses(|buses| {
        let slot = buses
            .get(bus as usize)
            .and_then(|s| s.as_deref())
            .ok_or(PioError::Bus)?;
        Ok(slot.frequency_hz())
    })
}

/// Active joint count from the compile-time robot profile.
const JOINT_COUNT: usize = {
    let profile_joints = crate::active_profile().joint_count;
    let width = if profile_joints < rk_proto::MAX_JOINTS {
        profile_joints
    } else {
        rk_proto::MAX_JOINTS
    };
    if width < rk_multibus::MAX_SERVO_JOINTS {
        width
    } else {
        rk_multibus::MAX_SERVO_JOINTS
    }
};

/// Adapts the registered `&mut dyn PioI3c` to the owned-transport form expected
/// by [`PioI3cBus`]. The bus keeps the register-pointer latch alive across the
/// two HAL transactions of a burst read, exactly as on hardware.
struct PioRef<'a, P: PioI3c + ?Sized>(&'a mut P);

impl<P: PioI3c + ?Sized> PioI3c for PioRef<'_, P> {
    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        self.0.transaction(address, tx, rx)
    }
}

/// Safe fallback used before the external PIO driver registers itself.
struct NoHardwareTransport;

impl PioI3c for NoHardwareTransport {
    fn transaction(&mut self, _address: u8, _tx: &[u8], _rx: &mut [u8]) -> Result<(), PioError> {
        Err(PioError::NoAcknowledge)
    }
}

struct I3cState {
    tracker: MultibusBusTracker,
    shadow: Option<ShadowWriter<MAX_SERVO_JOINTS>>,
    /// Up to 4 independent PIO I3C bus masters (`bus_id` 0..4).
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

/// Registers an external RP2350 PIO I3C master for `bus_id` (`0..MAX_I3C_BUSES`).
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
    info!("External PIO I3C transport registered on bus {}", bus_id);
}

/// Registers the primary external RP2350 PIO I3C master (bus 0).
#[allow(dead_code)] // Public board-integration entry point: called by the external PIO I3C driver crate.
pub fn set_i3c_transport(transport: &'static mut (dyn PioI3c + Send + 'static)) {
    set_i3c_bus_transport(0, transport);
}

/// Performs all register transactions for one control tick across up to 4 servo buses.
///
/// Scheduling is pipelined **per bus**: every command write is issued first,
/// then every feedback burst is read. With 14 nodes on a bus this overlaps the
/// targets' ISR turnaround and keeps a 200 Hz tick inside 5 ms instead of
/// paying `N * turnaround` serially per joint.
fn exchange_joints(
    buses: &mut [&mut dyn PioI3c; MAX_I3C_BUSES],
    cmd: &RawServoCommand,
    tracker: &mut MultibusBusTracker,
    shadow: &mut ShadowWriter<MAX_SERVO_JOINTS>,
    profile: &rk_robot_profile::RobotProfile,
) {
    static POLL_TICK: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
    let tick = POLL_TICK.fetch_add(1, Ordering::Relaxed);

    // A failed write phase must not be masked by a successful read phase.
    let mut write_failed = 0u64;

    for bus_idx in 0..MAX_I3C_BUSES {
        let mut active = [false; MAX_SERVO_JOINTS];

        // ----- Phase 1: write every command on this bus ---------------------
        for joint in 0..JOINT_COUNT {
            let ep = profile.servo_endpoints[joint];
            if (ep.bus_id as usize).min(MAX_I3C_BUSES - 1) != bus_idx {
                continue;
            }
            let is_degraded = (tracker.degraded_mask() & (1u64 << joint)) != 0;
            if is_degraded && (tick.wrapping_add(joint as u32) % 200) != 0 {
                // 1 Hz offline backoff avoids spamming unpopulated I3C nodes.
                continue;
            }
            active[joint] = true;
            let _seq = tracker.next_seq();
            let node_addr = if ep.node_addr != 0 {
                ep.node_addr
            } else {
                JOINT_NODE_BASE.saturating_add(joint as u8)
            };

            #[cfg(feature = "i3c-servo-bus")]
            if is_degraded {
                // Hot-plug / brownout recovery for I3C targets: ENTDAA without
                // RSTDAA lets a newly-booted DAVAL=0 target join without
                // disturbing healthy peers. Static-I2C targets reappear at
                // their provisioned address and need no DAA at all.
                let _ = buses[bus_idx].transaction(0x7E, &[0x07, node_addr], &mut []);
            }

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
            }
        }

        // ----- Phase 2: read every feedback frame on this bus ---------------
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

            // `read_joint_feedback` is the single mapper from burst bytes into
            // `RawServoFeedback`. The tracker owns the published snapshot, so
            // copy this joint's decoded values back into a `JointFeedback`.
            let mut decoded = RawServoFeedback::default();
            let read_result = read_joint_feedback(&mut client, joint, &mut decoded);
            drop(client);

            let was_degraded = tracker.degraded_mask();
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

            // Log only the transition into degraded, not every transient timeout.
            if was_degraded == 0 && tracker.degraded_mask() != 0 {
                warn!(
                    "Servo bus degraded on joint {} (mask=0x{:08x}, timeouts={})",
                    joint,
                    tracker.degraded_mask(),
                    tracker.total_timeout_count()
                );
            }
        }
    }
}

/// Hook called by `SERVO_BUS_SLOT` every write phase.
fn i3c_write_command(cmd: &RawServoCommand) {
    #[cfg(feature = "passthrough")]
    if PASSTHROUGH_ACTIVE.load(Ordering::Acquire) {
        critical_section::with(|cs| {
            let mut st = I3C_STATE.borrow_ref_mut(cs);
            st.last_cmd = *cmd;
            if let Some(imu) = IMU_SLOT.latest() {
                st.last_feedback.imu = imu;
                st.last_feedback.imu_source_mask = IMU_SLOT.latest_source_mask();
            }
        });
        return;
    }

    // ----- Phase 1: short critical section — snapshot shared state ---------
    // Clone the tracker so accounting can run entirely outside the lock. Take
    // the transport out so the exclusive `&mut` is not held across any I/O.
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

    // ----- Phase 2: interrupts enabled — all hardware I/O and accounting ---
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
        crate::active_profile(),
    );

    // Merge the async IMU mailbox into the feedback returned to the host.
    // `IMU_SLOT` self-protects with its own critical section, so this can stay
    // outside the `I3C_STATE` lock.
    let mut fb = tracker.snapshot();
    if let Some(imu) = IMU_SLOT.latest() {
        fb.imu = imu;
        fb.imu_source_mask = IMU_SLOT.latest_source_mask();
    }

    // ----- Phase 3: short critical section — commit results ----------------
    critical_section::with(|cs| {
        let mut st = I3C_STATE.borrow_ref_mut(cs);
        // Put transports back, unless a new one was registered while in flight.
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

/// Hook called by `SERVO_BUS_SLOT` every read phase.
fn i3c_read_feedback(_dt_sec: f32) -> RawServoFeedback {
    critical_section::with(|cs| I3C_STATE.borrow_ref(cs).last_feedback)
}

/// Initializes the BareFOC multibus servo adapter and registers its board hooks.
///
/// Call from `main()` before starting the control loop. The hooks remain
/// active for the whole lifetime of the firmware; the external PIO driver can
/// be attached at any time via [`set_i3c_transport`].
pub fn init_i3c_servo_bus() {
    SERVO_BUS_SLOT.register_hooks(ServoBusHooks {
        read_feedback: i3c_read_feedback,
        write_command: i3c_write_command,
    });
    info!(
        "BareFOC multibus servo hooks registered ({} joints, node base 0x{:02x})",
        JOINT_COUNT, JOINT_NODE_BASE
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use rk_multibus::{
        CONTROL_TABLE_SIZE, FEEDBACK_BURST_LEN, FEEDBACK_BURST_REG, REG_GOAL_CURRENT,
        REG_GOAL_POSITION, REG_GOAL_VELOCITY, REG_OPERATING_MODE, REG_TORQUE_ENABLE,
        joint_map::operating_mode_for,
    };

    #[test]
    fn hooks_return_isolated_bus_errors_without_panicking() {
        // Registered fn pointers must be callable through the global slot.
        SERVO_BUS_SLOT.register_hooks(ServoBusHooks {
            read_feedback: i3c_read_feedback,
            write_command: i3c_write_command,
        });
        let mut cmd = RawServoCommand::default();
        cmd.torque_mask = 1;
        cmd.raw_target_rad[0] = 0.5;
        SERVO_BUS_SLOT.write_command(&cmd);
        let first = SERVO_BUS_SLOT.read_feedback(0.005);
        // With the no-hardware stub every joint times out, but faults are
        // isolated: a single miss does not yet degrade the bus.
        assert_eq!(first.i3c_timeout_count, JOINT_COUNT as u16);
        assert!(!first.bus_error);

        // Three consecutive misses degrade the joints, but the loop still
        // returns feedback without panicking.
        SERVO_BUS_SLOT.write_command(&cmd);
        SERVO_BUS_SLOT.write_command(&cmd);
        let degraded = SERVO_BUS_SLOT.read_feedback(0.005);
        assert_eq!(degraded.i3c_timeout_count, 3 * JOINT_COUNT as u16);
        assert!(degraded.bus_error);
    }

    #[test]
    fn no_hardware_stub_times_out_every_joint_but_stays_isolated() {
        let mut tracker = MultibusBusTracker::new(JOINT_COUNT);
        let mut shadow = ShadowWriter::new(SHADOW_HEARTBEAT_TICKS);
        let cmd = RawServoCommand::default();
        let profile = crate::active_profile();
        let mut stubs = [
            NoHardwareTransport,
            NoHardwareTransport,
            NoHardwareTransport,
            NoHardwareTransport,
        ];
        let [s0, s1, s2, s3] = &mut stubs;
        let mut buses: [&mut dyn PioI3c; MAX_I3C_BUSES] = [s0, s1, s2, s3];

        exchange_joints(&mut buses, &cmd, &mut tracker, &mut shadow, profile);
        assert_eq!(tracker.total_timeout_count(), JOINT_COUNT as u16);
        for joint in 0..JOINT_COUNT {
            assert_eq!(tracker.consecutive_timeouts(joint), 1);
        }
        assert_eq!(tracker.degraded_mask(), 0);
        assert_eq!(tracker.snapshot().i3c_timeout_count, JOINT_COUNT as u16);
        assert!(!tracker.snapshot().bus_error);

        for _ in 0..2 {
            exchange_joints(&mut buses, &cmd, &mut tracker, &mut shadow, profile);
        }
        assert_eq!(tracker.total_timeout_count(), 3 * JOINT_COUNT as u16);
        assert_eq!(tracker.degraded_mask(), (1u32 << JOINT_COUNT) - 1);
        assert!(tracker.snapshot().bus_error);
    }

    /// Minimal in-memory BareFOC register server: one 512-byte control table
    /// per static endpoint, pointer latch on writes, burst reply on reads —
    /// identical to the simulator's transport boundary.
    struct LoopbackPio {
        addrs: [u8; 14],
        banks: [[u8; CONTROL_TABLE_SIZE]; 14],
    }

    impl LoopbackPio {
        fn for_bus(profile: &rk_robot_profile::RobotProfile, bus_id: u8) -> Self {
            let mut addrs = [0u8; 14];
            let mut count = 0usize;
            for joint in 0..JOINT_COUNT {
                let addr = profile.servo_endpoints[joint].node_addr;
                if profile.servo_endpoints[joint].bus_id == bus_id
                    && !addrs[..count].contains(&addr)
                {
                    addrs[count] = addr;
                    count += 1;
                }
            }
            Self {
                addrs,
                banks: [[0u8; CONTROL_TABLE_SIZE]; 14],
            }
        }

        fn bank(&self, address: u8) -> Option<&[u8; CONTROL_TABLE_SIZE]> {
            let idx = self.addrs.iter().position(|&a| a == address)?;
            Some(&self.banks[idx])
        }

        fn bank_mut(&mut self, address: u8) -> Option<&mut [u8; CONTROL_TABLE_SIZE]> {
            let idx = self.addrs.iter().position(|&a| a == address)?;
            Some(&mut self.banks[idx])
        }
    }

    impl PioI3c for LoopbackPio {
        fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
            let regs = self.bank_mut(address).ok_or(PioError::NoAcknowledge)?;
            if tx.len() < 2 {
                return Err(PioError::Bus);
            }
            let reg = u16::from_be_bytes([tx[0], tx[1]]) as usize;
            if tx.len() > 2 {
                let end = reg.checked_add(tx.len() - 2).ok_or(PioError::Bus)?;
                if end > regs.len() {
                    return Err(PioError::Bus);
                }
                regs[reg..end].copy_from_slice(&tx[2..]);
            } else {
                let end = reg.checked_add(rx.len()).ok_or(PioError::Bus)?;
                if end > regs.len() {
                    return Err(PioError::Bus);
                }
                rx.copy_from_slice(&regs[reg..end]);
            }
            Ok(())
        }
    }

    #[test]
    fn wire_commands_reach_registers_and_burst_feedback_is_mapped() {
        let profile = crate::active_profile();
        let mut pio0 = LoopbackPio::for_bus(profile, 0);
        let mut pio1 = LoopbackPio::for_bus(profile, 1);
        let ep0 = profile.servo_endpoints[0];
        let ep4 = profile.servo_endpoints[4];
        assert_eq!((ep0.bus_id, ep0.node_addr), (1, 0x30));
        assert_eq!((ep4.bus_id, ep4.node_addr), (0, 0x13));

        let sample = JointFeedback {
            position_rad: -0.5,
            velocity_rad_s: 1.25,
            current_amps: 0.42,
            temperature_c: 39.0,
        };
        let burst_start = FEEDBACK_BURST_REG as usize;
        pio1.bank_mut(ep0.node_addr).unwrap()[burst_start..burst_start + FEEDBACK_BURST_LEN]
            .copy_from_slice(&sample.to_burst());

        let mut cmd = RawServoCommand::default();
        cmd.torque_mask = 1 << 4;
        cmd.command_mode[4] = rk_proto::JointCommandMode::Velocity.to_wire();
        cmd.raw_target_rad[4] = 0.75;
        cmd.raw_velocity_rad_s[4] = 2.5;
        cmd.torque_nm[4] = 0.5; // 2.0 A at 0.25 N·m/A

        let mut tracker = MultibusBusTracker::new(JOINT_COUNT);
        let mut shadow = ShadowWriter::new(SHADOW_HEARTBEAT_TICKS);
        let mut stub = NoHardwareTransport;
        let mut buses: [&mut dyn PioI3c; MAX_I3C_BUSES] =
            [&mut pio0, &mut pio1, &mut stub, &mut stub];
        exchange_joints(&mut buses, &cmd, &mut tracker, &mut shadow, profile);

        assert_eq!(tracker.total_timeout_count(), 0);
        assert!(!tracker.snapshot().bus_error);
        // Joint 4's node (Bus 0 / 0x13) received the commanded registers;
        // joint 0's node (Bus 1 / 0x30) kept its own table, proving per-bus,
        // per-node addressing on the wire.
        let bank4 = pio0.bank(ep4.node_addr).unwrap();
        let bank0 = pio1.bank(ep0.node_addr).unwrap();
        assert_eq!(bank4[REG_TORQUE_ENABLE as usize], 1);
        assert_eq!(bank0[REG_TORQUE_ENABLE as usize], 0);
        assert_eq!(
            bank4[REG_OPERATING_MODE as usize],
            operating_mode_for(rk_proto::JointCommandMode::Velocity) as u8
        );
        assert_eq!(
            &bank4[REG_GOAL_POSITION as usize..REG_GOAL_POSITION as usize + 4],
            &0.75_f32.to_le_bytes()
        );
        assert_eq!(
            &bank4[REG_GOAL_VELOCITY as usize..REG_GOAL_VELOCITY as usize + 4],
            &2.5_f32.to_le_bytes()
        );
        assert_eq!(
            &bank4[REG_GOAL_CURRENT as usize..REG_GOAL_CURRENT as usize + 4],
            &2.0_f32.to_le_bytes()
        );

        let fb = tracker.snapshot();
        assert!((fb.raw_angle_rad[0] + 0.5).abs() < 1e-6);
        assert!((fb.velocity_rad_s[0] - 1.25).abs() < 1e-6);
        assert_eq!(fb.current_ma[0], 420);
        assert_eq!(fb.temp_c[0], 39);
    }
}
