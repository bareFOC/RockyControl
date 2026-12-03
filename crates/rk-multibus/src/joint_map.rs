//! Mapping between Rocky servo commands/feedback and BareFOC control-table
//! registers, with all unit conversions in one place.
//!
//! One BareFOC node serves exactly one Rocky joint: node `0x20 + joint` for
//! joints `0..36`. `REG_JOINT_TARGET_BASE` / `FishyServoNode` axis slots are
//! deliberately **not** used — they overlap the canonical thermal registers at
//! `0x16A`/`0x16E`.
//!
//! Commands are written as a single 16-byte [`CommandBlock`] burst at
//! `REG_COMMAND_BLOCK` (`0x12C`). Feedback is a single 14-byte burst read at
//! [`FEEDBACK_BURST_REG`] (`0x142..=0x14F`: `u16` MOSFET temperature + `f32`
//! position, velocity, and current).

use barefoc_master::{
    ClientError, CommandBlock, ControlTableClient, OperatingMode, ShadowWriter, Transport,
    TransportError, REG_PRESENT_CURRENT, REG_PRESENT_POSITION, REG_PRESENT_TEMPERATURE,
    REG_PRESENT_VELOCITY,
};
use rk_control::{RawServoCommand, RawServoFeedback};
use rk_proto::{JointCommandMode, MAX_JOINTS};
use rk_robot_profile::{JOINT_NODE_BASE, TorqueConstants};

/// Maximum number of actuated servo joints supported on the bus.
pub const MAX_SERVO_JOINTS: usize = 36;

/// Register at which the contiguous feedback burst starts (`0x142`).
pub const FEEDBACK_BURST_REG: u16 = REG_PRESENT_TEMPERATURE;
/// `u16` temperature + `f32` position + `f32` velocity + `f32` current.
pub const FEEDBACK_BURST_LEN: usize = 14;

// The four feedback registers must stay contiguous for the single burst read.
const _: () = {
    assert!(REG_PRESENT_TEMPERATURE < REG_PRESENT_POSITION);
    assert!(REG_PRESENT_POSITION + 4 == REG_PRESENT_VELOCITY);
    assert!(REG_PRESENT_VELOCITY + 4 == REG_PRESENT_CURRENT);
    assert!(REG_PRESENT_CURRENT + 4 == FEEDBACK_BURST_REG + FEEDBACK_BURST_LEN as u16);
};

/// BareFOC node address for a joint, or `None` when the joint has no servo node.
pub const fn joint_node_addr(joint: usize) -> Option<u8> {
    if joint < MAX_SERVO_JOINTS {
        Some(JOINT_NODE_BASE + joint as u8)
    } else {
        None
    }
}

/// Bind a control-table client to the node serving `joint`.
pub fn bind_joint<T>(joint: usize, transport: T) -> Option<ControlTableClient<T>> {
    joint_node_addr(joint).map(|node| ControlTableClient::new(node, transport))
}

/// Rocky command mode → BareFOC operating mode register value.
pub const fn operating_mode_for(mode: JointCommandMode) -> OperatingMode {
    match mode {
        JointCommandMode::Position => OperatingMode::Position,
        JointCommandMode::Velocity => OperatingMode::Velocity,
        JointCommandMode::Torque => OperatingMode::Torque,
    }
}

/// One fully decoded joint goal, ready to be written to the control table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointCommand {
    pub torque_enable: bool,
    pub mode: JointCommandMode,
    pub operating_mode: OperatingMode,
    pub position_rad: f32,
    pub velocity_rad_s: f32,
    /// Goal current in amperes (BareFOC `REG_GOAL_CURRENT` unit).
    pub current_amps: f32,
}

/// Decode one joint of a `RawServoCommand` into register-ready values.
pub fn decode_joint_command(
    cmd: &RawServoCommand,
    joint: usize,
    constants: &TorqueConstants,
) -> JointCommand {
    let idx = joint.min(MAX_JOINTS - 1);
    let mode = JointCommandMode::from_wire(cmd.command_mode[idx]);
    JointCommand {
        torque_enable: ((cmd.torque_mask >> idx) & 1) != 0,
        mode,
        operating_mode: operating_mode_for(mode),
        position_rad: cmd.raw_target_rad[idx],
        velocity_rad_s: cmd.raw_velocity_rad_s[idx],
        current_amps: constants.nm_to_amps(idx, cmd.torque_nm[idx]),
    }
}

/// Build a 16-byte [`CommandBlock`] (`0x12C..=0x13B`) for one joint.
pub fn build_command_block(
    cmd: &RawServoCommand,
    joint: usize,
    constants: &TorqueConstants,
) -> CommandBlock {
    let goal = decode_joint_command(cmd, joint, constants);
    CommandBlock {
        torque_enable: goal.torque_enable,
        operating_mode: goal.operating_mode,
        goal_position: goal.position_rad,
        goal_velocity: goal.velocity_rad_s,
        goal_current: goal.current_amps,
    }
}

/// Write all goal registers for one joint as a single 16-byte [`CommandBlock`]
/// burst at `REG_COMMAND_BLOCK` (`0x12C`).
///
/// The client must be bound to [`joint_node_addr`]`(joint)`. Callers keep
/// ownership of the transport so firmware can reuse a single bus across joints.
pub fn write_joint_command<T: Transport>(
    client: &mut ControlTableClient<T>,
    joint: usize,
    cmd: &RawServoCommand,
    constants: &TorqueConstants,
) -> Result<(), ClientError<T::Error>> {
    let block = build_command_block(cmd, joint, constants);
    client.write_command_block(&block)
}

/// Write one joint's [`CommandBlock`] through a [`ShadowWriter`], skipping
/// redundant bus traffic when unchanged while refreshing within the watchdog
/// heartbeat interval.
pub fn write_joint_command_shadow<T: Transport, const N: usize>(
    shadow: &mut ShadowWriter<N>,
    client: &mut ControlTableClient<T>,
    joint: usize,
    cmd: &RawServoCommand,
    constants: &TorqueConstants,
) -> Result<bool, ClientError<T::Error>> {
    let block = build_command_block(cmd, joint, constants);
    shadow.write_if_changed(joint, client, &block)
}

/// One decoded joint feedback burst.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointFeedback {
    pub position_rad: f32,
    pub velocity_rad_s: f32,
    pub current_amps: f32,
    pub temperature_c: f32,
}

impl JointFeedback {
    /// Decode a 14-byte `0x142..=0x14F` burst (pointer + LE payload).
    pub fn from_burst(buf: &[u8]) -> Option<Self> {
        decode_feedback_burst(buf)
    }

    /// Encode the four registers as one contiguous LE burst for a register
    /// server (used by the simulator plant).
    pub fn to_burst(self) -> [u8; FEEDBACK_BURST_LEN] {
        encode_feedback_burst(&self)
    }
}

/// Convert raw amperes to Rocky's clamped `u16` milliampere unit.
pub fn amps_to_milliamps(current_amps: f32) -> u16 {
    if !current_amps.is_finite() || current_amps <= 0.0 {
        return 0;
    }
    // `as` saturates for out-of-range floats; adding 0.5 rounds to nearest.
    ((current_amps * 1000.0_f32) + 0.5_f32) as u16
}

/// Decode a contiguous feedback burst into typed values, rejecting NaN/Inf.
pub fn decode_feedback_burst(buf: &[u8]) -> Option<JointFeedback> {
    if buf.len() < FEEDBACK_BURST_LEN {
        return None;
    }
    let temperature_c = u16::from_le_bytes([buf[0], buf[1]]) as f32;
    let position_rad = f32::from_le_bytes([buf[2], buf[3], buf[4], buf[5]]);
    let velocity_rad_s = f32::from_le_bytes([buf[6], buf[7], buf[8], buf[9]]);
    let current_amps = f32::from_le_bytes([buf[10], buf[11], buf[12], buf[13]]);
    if !position_rad.is_finite() || !velocity_rad_s.is_finite() || !current_amps.is_finite() {
        return None;
    }
    Some(JointFeedback {
        position_rad,
        velocity_rad_s,
        current_amps,
        temperature_c,
    })
}

/// Encode typed feedback into the contiguous control-table burst.
pub fn encode_feedback_burst(feedback: &JointFeedback) -> [u8; FEEDBACK_BURST_LEN] {
    let mut out = [0u8; FEEDBACK_BURST_LEN];
    let temp = if feedback.temperature_c.is_finite() {
        (feedback.temperature_c + 0.5_f32) as u16
    } else {
        0
    };
    out[0..2].copy_from_slice(&temp.to_le_bytes());
    out[2..6].copy_from_slice(&feedback.position_rad.to_le_bytes());
    out[6..10].copy_from_slice(&feedback.velocity_rad_s.to_le_bytes());
    out[10..14].copy_from_slice(&feedback.current_amps.to_le_bytes());
    out
}

/// Burst-read present position/velocity/current plus temperature for one joint
/// and merge the decoded values into `feedback`.
///
/// The client must be bound to [`joint_node_addr`]`(joint)`.
pub fn read_joint_feedback<T: Transport>(
    client: &mut ControlTableClient<T>,
    joint: usize,
    feedback: &mut RawServoFeedback,
) -> Result<(), ClientError<T::Error>> {
    let mut buf = [0u8; FEEDBACK_BURST_LEN];
    client.read_bytes(FEEDBACK_BURST_REG, FEEDBACK_BURST_LEN, &mut buf)?;
    let sample = decode_feedback_burst(&buf)
        .ok_or(TransportError::Protocol("non-finite servo feedback burst"))?;
    if joint >= MAX_JOINTS {
        return Ok(());
    }
    feedback.raw_angle_rad[joint] = sample.position_rad;
    feedback.velocity_rad_s[joint] = sample.velocity_rad_s;
    feedback.current_ma[joint] = amps_to_milliamps(sample.current_amps);
    feedback.temp_c[joint] = if sample.temperature_c.is_finite() {
        (sample.temperature_c + 0.5_f32) as u8
    } else {
        0
    };
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use barefoc_master::I2cTransport;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTx};

    const NODE: u8 = 0x20;

    #[test]
    fn node_addressing_covers_one_node_per_joint() {
        assert_eq!(joint_node_addr(0), Some(0x20));
        assert_eq!(joint_node_addr(4), Some(0x24));
        assert_eq!(joint_node_addr(20), Some(0x34));
        assert_eq!(joint_node_addr(MAX_SERVO_JOINTS), None);
        assert_eq!(joint_node_addr(MAX_JOINTS), None);
    }

    #[test]
    fn mode_mapping_matches_barefoc_operating_modes() {
        assert_eq!(
            operating_mode_for(JointCommandMode::Position),
            OperatingMode::Position
        );
        assert_eq!(
            operating_mode_for(JointCommandMode::Velocity),
            OperatingMode::Velocity
        );
        assert_eq!(
            operating_mode_for(JointCommandMode::Torque),
            OperatingMode::Torque
        );
        let mode = JointCommandMode::from_wire(99);
        assert_eq!(operating_mode_for(mode), OperatingMode::Position);
    }

    #[test]
    fn torque_constants_convert_nm_and_ma() {
        let constants = TorqueConstants::default();
        assert!((constants.nm_to_amps(0, 1.8) - 2.0).abs() < 1e-6);
        assert_eq!(constants.nm_to_milliamps(0, 1.8), 2000);
        assert!((constants.milliamps_to_nm(0, 800) - 0.72).abs() < 1e-6);
        let custom = TorqueConstants::uniform(0.5);
        assert!((custom.nm_to_amps(3, 0.5) - 1.0).abs() < 1e-6);
        assert_eq!(amps_to_milliamps(-1.0), 0);
        assert_eq!(amps_to_milliamps(f32::NAN), 0);
        assert_eq!(amps_to_milliamps(100.0), u16::MAX);
    }

    #[test]
    fn feedback_burst_round_trip() {
        let sample = JointFeedback {
            position_rad: -1.25,
            velocity_rad_s: 2.5,
            current_amps: 0.62,
            temperature_c: 41.0,
        };
        let wire = encode_feedback_burst(&sample);
        assert_eq!(decode_feedback_burst(&wire), Some(sample));
        assert_eq!(decode_feedback_burst(&wire[..13]), None);
        let mut nan = wire;
        nan[2..6].copy_from_slice(&f32::NAN.to_le_bytes());
        assert_eq!(decode_feedback_burst(&nan), None);
    }

    fn register_frame(reg: u16, payload: &[u8]) -> std::vec::Vec<u8> {
        let mut frame = std::vec![(reg >> 8) as u8, reg as u8];
        frame.extend_from_slice(payload);
        frame
    }

    #[test]
    fn write_joint_command_emits_canonical_register_frames() {
        let block = CommandBlock {
            torque_enable: true,
            operating_mode: OperatingMode::Velocity,
            goal_position: 0.75,
            goal_velocity: 2.5,
            goal_current: 2.0,
        };
        let expectations = [I2cTx::write(
            NODE,
            register_frame(barefoc_master::REG_COMMAND_BLOCK, &block.to_bytes()),
        )];
        let mut bus = I2cMock::new(&expectations);
        {
            let mut client =
                ControlTableClient::new(NODE, I2cTransport::<_, 18>::new(&mut bus));
            let mut cmd = RawServoCommand::default();
            cmd.torque_mask = 1 << 4;
            cmd.command_mode[4] = JointCommandMode::Velocity.to_wire();
            cmd.raw_target_rad[4] = 0.75;
            cmd.raw_velocity_rad_s[4] = 2.5;
            cmd.torque_nm[4] = 1.8;
            write_joint_command(&mut client, 4, &cmd, &TorqueConstants::default()).unwrap();
            assert_eq!(client.node(), NODE);
        }
        bus.done();
    }

    #[test]
    fn shadow_writer_deduplicates_identical_joint_commands() {
        let block = CommandBlock {
            torque_enable: true,
            operating_mode: OperatingMode::Position,
            goal_position: 0.5,
            goal_velocity: 0.0,
            goal_current: 1.0,
        };
        let expectations = [
            I2cTx::write(
                NODE,
                register_frame(barefoc_master::REG_COMMAND_BLOCK, &block.to_bytes()),
            ),
            I2cTx::write(
                NODE,
                register_frame(barefoc_master::REG_COMMAND_BLOCK, &block.to_bytes()),
            ),
        ];
        let mut bus = I2cMock::new(&expectations);
        {
            let mut client =
                ControlTableClient::new(NODE, I2cTransport::<_, 18>::new(&mut bus));
            let mut shadow = ShadowWriter::<MAX_SERVO_JOINTS>::new(1);
            let mut cmd = RawServoCommand::default();
            cmd.torque_mask = 1;
            cmd.raw_target_rad[0] = 0.5;
            cmd.torque_nm[0] = 0.9;
            assert!(
                write_joint_command_shadow(&mut shadow, &mut client, 0, &cmd, &TorqueConstants::default())
                    .unwrap()
            );
            assert!(
                !write_joint_command_shadow(&mut shadow, &mut client, 0, &cmd, &TorqueConstants::default())
                    .unwrap()
            );
            assert!(
                write_joint_command_shadow(&mut shadow, &mut client, 0, &cmd, &TorqueConstants::default())
                    .unwrap()
            );
        }
        bus.done();
    }

    #[test]
    fn read_joint_feedback_burst_reads_and_maps_into_raw_feedback() {
        let sample = JointFeedback {
            position_rad: -0.5,
            velocity_rad_s: 1.25,
            current_amps: 0.42,
            temperature_c: 39.0,
        };
        let payload = encode_feedback_burst(&sample);
        let expectations = [I2cTx::write_read(
            NODE,
            std::vec![0x01, 0x42],
            std::vec::Vec::from(payload),
        )];
        let mut bus = I2cMock::new(&expectations);
        let mut feedback = RawServoFeedback::default();
        {
            let mut client =
                ControlTableClient::new(NODE, I2cTransport::<_, 18>::new(&mut bus));
            read_joint_feedback(&mut client, 0, &mut feedback).unwrap();
        }
        bus.done();
        assert!((feedback.raw_angle_rad[0] + 0.5).abs() < 1e-6);
        assert!((feedback.velocity_rad_s[0] - 1.25).abs() < 1e-6);
        assert_eq!(feedback.current_ma[0], 420);
        assert_eq!(feedback.temp_c[0], 39);
        assert_eq!(feedback.raw_angle_rad[1], 0.0, "other joints untouched");
    }

    #[test]
    fn bind_joint_rejects_unservoed_joints() {
        let transport = ();
        assert!(bind_joint(0, transport).is_some());
        assert!(bind_joint(MAX_SERVO_JOINTS, transport).is_none());
    }
}
