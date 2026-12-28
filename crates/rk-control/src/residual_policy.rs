//! Compact `#![no_std]` `f32` residual MLP policy runtime for Rocky Mk1.
//!
//! Layers a bounded, 50 Hz-decimated residual correction on top of the
//! deterministic `uvc` baseline joint targets without replacing safety checks:
//! - Default mode is [`ResidualPolicyMode::BaselineOnly`] so every existing
//!   replay, simulation, and firmware test remains byte-for-byte identical.
//! - Zero heap allocation, strictly single-precision `f32` (`libm::tanhf`).
//! - Observation layout (74 dims) and network topology (`74 -> 64 -> 64 -> 22`
//!   with `tanh` activations and baked observation normalization clamped to
//!   `[-5, 5]`) match `training/train_mjx_standup.py` and
//!   `training/export_policy_to_rust.py` verbatim.
//! - Residual outputs are applied strictly upstream of step-6 joint soft
//!   limits, slew-rate clamping, torque ceilings, and E-Stop protection.

use libm::{cosf, sinf, tanhf};
use rk_proto::{ImuState, MAX_JOINTS};
use rk_robot_profile::RobotProfile;

use crate::uvc::UvcPhase;

pub const RESIDUAL_OBS_DIM: usize = 74;
pub const RESIDUAL_HIDDEN_DIM: usize = 64;
pub const RESIDUAL_ACT_DIM: usize = 22;
/// 50 Hz policy inference over the 200 Hz control tick (linear interpolation hold).
pub const POLICY_DECIMATION_TICKS: u8 = 4;
pub const RESIDUAL_STANDUP_MAX_RAD: f32 = 0.35_f32;
pub const RESIDUAL_HOLD_MAX_RAD: f32 = 0.15_f32;
pub const OBS_NORM_CLIP: f32 = 5.0_f32;

/// Motor-shaft standing nominal targets for the 22 active residual joints.
/// Order matches `active_joint_indices` and `training/mujoco/humanoid_meta.json`.
pub const STANDING_NOMINAL_MOTOR_RAD: [f32; RESIDUAL_ACT_DIM] = [
    0.0_f32,    // 0: waist_roll
    0.0_f32,    // 1: waist_pitch
    -0.10_f32,  // 2: r_hip_pitch
    0.0_f32,    // 3: r_hip_roll
    0.0_f32,    // 4: r_hip_yaw
    0.10_f32,   // 5: r_knee_upper (0.5 * 0.20)
    0.0_f32,    // 6: r_ankle_roll
    -0.10_f32,  // 7: r_ankle_pitch
    -0.10_f32,  // 8: l_hip_pitch
    0.0_f32,    // 9: l_hip_roll
    0.0_f32,    // 10: l_hip_yaw
    0.10_f32,   // 11: l_knee_upper (0.5 * 0.20)
    0.0_f32,    // 12: l_ankle_roll
    -0.10_f32,  // 13: l_ankle_pitch
    0.0_f32,    // 14: r_shoulder_pitch
    -0.06_f32,  // 15: r_shoulder_roll
    0.0_f32,    // 16: r_shoulder_yaw
    -0.025_f32, // 17: r_elbow_upper (0.5 * -0.05)
    0.0_f32,    // 18: l_shoulder_pitch
    0.06_f32,   // 19: l_shoulder_roll
    0.0_f32,    // 20: l_shoulder_yaw
    -0.025_f32, // 21: l_elbow_upper (0.5 * -0.05)
];

/// Selects whether the residual policy overlay is active.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ResidualPolicyMode {
    /// Pure deterministic baseline (`rk-control::uvc`). Zero MLP overhead.
    #[default]
    BaselineOnly,
    /// Opt-in bounded RL residual layered over baseline stand-up / upright hold targets.
    HybridResidual,
}

/// Exported `74 -> 64 (tanh) -> 64 (tanh) -> 22 (tanh)` policy weights with baked
/// running observation normalization statistics (`10,538` `f32` values total).
#[derive(Clone, Debug)]
pub struct ResidualPolicyWeights {
    pub checksum: u32,
    pub max_residual_standup_rad: f32,
    pub max_residual_hold_rad: f32,
    pub obs_mean: [f32; RESIDUAL_OBS_DIM],
    pub obs_inv_std: [f32; RESIDUAL_OBS_DIM],
    pub w0: [f32; RESIDUAL_HIDDEN_DIM * RESIDUAL_OBS_DIM],
    pub b0: [f32; RESIDUAL_HIDDEN_DIM],
    pub w1: [f32; RESIDUAL_HIDDEN_DIM * RESIDUAL_HIDDEN_DIM],
    pub b1: [f32; RESIDUAL_HIDDEN_DIM],
    pub w2: [f32; RESIDUAL_ACT_DIM * RESIDUAL_HIDDEN_DIM],
    pub b2: [f32; RESIDUAL_ACT_DIM],
}

impl ResidualPolicyWeights {
    /// Returns `true` if every scalar parameter and residual bound is finite and valid.
    pub fn all_finite(&self) -> bool {
        self.max_residual_standup_rad.is_finite()
            && self.max_residual_hold_rad.is_finite()
            && self.max_residual_standup_rad >= 0.0_f32
            && self.max_residual_hold_rad >= 0.0_f32
            && self.obs_mean.iter().all(|v| v.is_finite())
            && self.obs_inv_std.iter().all(|v| v.is_finite())
            && self.w0.iter().all(|v| v.is_finite())
            && self.b0.iter().all(|v| v.is_finite())
            && self.w1.iter().all(|v| v.is_finite())
            && self.b1.iter().all(|v| v.is_finite())
            && self.w2.iter().all(|v| v.is_finite())
            && self.b2.iter().all(|v| v.is_finite())
    }

    /// Computes the FNV-1a 32-bit checksum over little-endian `f32` parameter bytes
    /// in the exact order emitted by `training/export_policy_to_rust.py`.
    pub fn fnv1a_checksum(&self) -> u32 {
        let mut h: u32 = 0x811C_9DC5;
        fn feed(h: &mut u32, slice: &[f32]) {
            for &v in slice {
                for b in v.to_le_bytes() {
                    *h ^= b as u32;
                    *h = h.wrapping_mul(0x0100_0193);
                }
            }
        }
        feed(&mut h, &self.obs_mean);
        feed(&mut h, &self.obs_inv_std);
        feed(&mut h, &self.w0);
        feed(&mut h, &self.b0);
        feed(&mut h, &self.w1);
        feed(&mut h, &self.b1);
        feed(&mut h, &self.w2);
        feed(&mut h, &self.b2);
        h
    }
}

/// Resolves the 22 active residual joint indices in the exact order used by
/// `training/convert_urdf_to_mjcf.py` and `training/mujoco/humanoid_meta.json`.
#[inline]
pub const fn active_joint_indices(profile: &RobotProfile) -> [Option<u8>; RESIDUAL_ACT_DIM] {
    let ji = &profile.joint_indices;
    [
        ji.waist_roll,
        ji.waist_pitch,
        ji.r_hip_pitch,
        ji.r_hip_roll,
        ji.r_hip_yaw,
        ji.r_knee_pitch,
        ji.r_ankle_roll,
        ji.r_ankle_pitch,
        ji.l_hip_pitch,
        ji.l_hip_roll,
        ji.l_hip_yaw,
        ji.l_knee_pitch,
        ji.l_ankle_roll,
        ji.l_ankle_pitch,
        ji.r_shoulder_pitch,
        ji.r_shoulder_roll,
        ji.r_shoulder_yaw,
        ji.r_elbow_pitch,
        ji.l_shoulder_pitch,
        ji.l_shoulder_roll,
        ji.l_shoulder_yaw,
        ji.l_elbow_pitch,
    ]
}

/// Unit gravity vector expressed in the IMU body frame (`R^T * [0, 0, -1]`).
/// Matches `quat_to_proj_gravity` in `training/train_mjx_standup.py`:
/// upright `(pitch=0, roll=0)` -> `[0, 0, -1]`,
/// supine `(pitch=-pi/2, roll=0)` -> `[-1, 0, 0]`,
/// prone `(pitch=+pi/2, roll=0)` -> `[+1, 0, 0]`.
#[inline]
pub fn projected_gravity_from_imu(imu: &ImuState) -> [f32; 3] {
    let pitch = if imu.pitch_rad.is_finite() {
        imu.pitch_rad
    } else {
        0.0_f32
    };
    let roll = if imu.roll_rad.is_finite() {
        imu.roll_rad
    } else {
        0.0_f32
    };
    let cp = cosf(pitch);
    let sp = sinf(pitch);
    let cr = cosf(roll);
    let sr = sinf(roll);
    [sp, -sr * cp, -cr * cp]
}

/// Builds the 74-element observation vector matching `RockyStandUpEnv._make_obs`.
pub fn build_observation(
    profile: &RobotProfile,
    imu: &ImuState,
    measured_rad: &[f32; MAX_JOINTS],
    measured_vel_rad_s: &[f32; MAX_JOINTS],
    prev_action: &[f32; RESIDUAL_ACT_DIM],
    standup_progress: f32,
    is_stand_mode: bool,
) -> [f32; RESIDUAL_OBS_DIM] {
    let mut obs = [0.0_f32; RESIDUAL_OBS_DIM];
    let grav = projected_gravity_from_imu(imu);
    obs[0] = grav[0];
    obs[1] = grav[1];
    obs[2] = grav[2];

    let wx = if imu.roll_rate_rad_s.is_finite() {
        imu.roll_rate_rad_s
    } else {
        0.0_f32
    };
    let wy = if imu.pitch_rate_rad_s.is_finite() {
        imu.pitch_rate_rad_s
    } else {
        0.0_f32
    };
    let wz = if imu.yaw_rate_rad_s.is_finite() {
        imu.yaw_rate_rad_s
    } else {
        0.0_f32
    };
    obs[3] = (wx / 5.0_f32).clamp(-3.0_f32, 3.0_f32);
    obs[4] = (wy / 5.0_f32).clamp(-3.0_f32, 3.0_f32);
    obs[5] = (wz / 5.0_f32).clamp(-3.0_f32, 3.0_f32);

    let active = active_joint_indices(profile);
    for k in 0..RESIDUAL_ACT_DIM {
        if let Some(j) = active[k] {
            let idx = j as usize;
            if idx < profile.joint_count {
                let ratio = profile.motor_to_joint_ratio[idx];
                let q_motor = measured_rad[idx] * ratio;
                let v_motor = measured_vel_rad_s[idx] * ratio;
                obs[6 + k] = q_motor - STANDING_NOMINAL_MOTOR_RAD[k];
                obs[28 + k] = (v_motor / 8.0_f32).clamp(-2.0_f32, 2.0_f32);
            }
        }
        obs[50 + k] = prev_action[k].clamp(-1.0_f32, 1.0_f32);
    }
    obs[72] = standup_progress.clamp(0.0_f32, 1.0_f32);
    obs[73] = if is_stand_mode { 1.0_f32 } else { 0.0_f32 };
    obs
}

/// Deterministic `no_std` `f32` forward pass matching
/// `training/export_policy_to_rust.py::forward_mlp_stdlib`.
pub fn forward_mlp(
    weights: &ResidualPolicyWeights,
    obs: &[f32; RESIDUAL_OBS_DIM],
) -> [f32; RESIDUAL_ACT_DIM] {
    let mut norm = [0.0_f32; RESIDUAL_OBS_DIM];
    for i in 0..RESIDUAL_OBS_DIM {
        norm[i] = ((obs[i] - weights.obs_mean[i]) * weights.obs_inv_std[i])
            .clamp(-OBS_NORM_CLIP, OBS_NORM_CLIP);
    }

    let mut h0 = [0.0_f32; RESIDUAL_HIDDEN_DIM];
    for r in 0..RESIDUAL_HIDDEN_DIM {
        let row = r * RESIDUAL_OBS_DIM;
        let mut acc = weights.b0[r];
        for c in 0..RESIDUAL_OBS_DIM {
            acc += weights.w0[row + c] * norm[c];
        }
        h0[r] = tanhf(acc);
    }

    let mut h1 = [0.0_f32; RESIDUAL_HIDDEN_DIM];
    for r in 0..RESIDUAL_HIDDEN_DIM {
        let row = r * RESIDUAL_HIDDEN_DIM;
        let mut acc = weights.b1[r];
        for c in 0..RESIDUAL_HIDDEN_DIM {
            acc += weights.w1[row + c] * h0[c];
        }
        h1[r] = tanhf(acc);
    }

    let mut out = [0.0_f32; RESIDUAL_ACT_DIM];
    for r in 0..RESIDUAL_ACT_DIM {
        let row = r * RESIDUAL_HIDDEN_DIM;
        let mut acc = weights.b2[r];
        for c in 0..RESIDUAL_HIDDEN_DIM {
            acc += weights.w2[row + c] * h1[c];
        }
        out[r] = tanhf(acc);
    }
    out
}

/// Stateful 50 Hz-decimated residual policy runner owned by `DirectServoKernel`.
#[derive(Clone, Debug)]
pub struct ResidualPolicyState {
    mode: ResidualPolicyMode,
    weights: Option<&'static ResidualPolicyWeights>,
    substep: u8,
    held_action: [f32; RESIDUAL_ACT_DIM],
    target_action: [f32; RESIDUAL_ACT_DIM],
    last_applied_action: [f32; RESIDUAL_ACT_DIM],
}

impl Default for ResidualPolicyState {
    fn default() -> Self {
        Self::new()
    }
}

impl ResidualPolicyState {
    pub const fn new() -> Self {
        Self {
            mode: ResidualPolicyMode::BaselineOnly,
            weights: None,
            substep: 0,
            held_action: [0.0_f32; RESIDUAL_ACT_DIM],
            target_action: [0.0_f32; RESIDUAL_ACT_DIM],
            last_applied_action: [0.0_f32; RESIDUAL_ACT_DIM],
        }
    }

    pub const fn mode(&self) -> ResidualPolicyMode {
        self.mode
    }

    pub fn set_mode(&mut self, mode: ResidualPolicyMode) {
        if self.mode != mode {
            self.mode = mode;
            self.reset();
        }
    }

    /// Installs static policy weights. Rejects non-finite weights cleanly.
    pub fn set_weights(&mut self, weights: Option<&'static ResidualPolicyWeights>) -> bool {
        match weights {
            Some(w) if w.all_finite() => {
                self.weights = Some(w);
                self.reset();
                true
            }
            Some(_) => false,
            None => {
                self.weights = None;
                self.reset();
                true
            }
        }
    }

    pub const fn has_weights(&self) -> bool {
        self.weights.is_some()
    }

    pub const fn weights_checksum(&self) -> Option<u32> {
        match self.weights {
            Some(w) => Some(w.checksum),
            None => None,
        }
    }

    pub const fn last_action(&self) -> &[f32; RESIDUAL_ACT_DIM] {
        &self.last_applied_action
    }

    pub fn reset(&mut self) {
        self.substep = 0;
        self.held_action = [0.0_f32; RESIDUAL_ACT_DIM];
        self.target_action = [0.0_f32; RESIDUAL_ACT_DIM];
        self.last_applied_action = [0.0_f32; RESIDUAL_ACT_DIM];
    }

    /// Applies bounded motor-shaft residual offsets to `desired_rad` (anatomical space)
    /// when `HybridResidual` is enabled, valid weights are installed, and the UVC phase
    /// is either executing stand-up or holding upright in `ReadyWatch`.
    #[allow(clippy::too_many_arguments)]
    pub fn step_and_apply(
        &mut self,
        profile: &RobotProfile,
        joint_count: usize,
        phase: UvcPhase,
        standup_progress: f32,
        imu: &ImuState,
        measured_rad: &[f32; MAX_JOINTS],
        measured_vel_rad_s: &[f32; MAX_JOINTS],
        desired_rad: &mut [f32; MAX_JOINTS],
    ) -> bool {
        if self.mode != ResidualPolicyMode::HybridResidual {
            return false;
        }
        let Some(weights) = self.weights else {
            return false;
        };
        let is_standup = phase.is_standup_phase();
        let is_hold = phase == UvcPhase::ReadyWatch;
        if !is_standup && !is_hold {
            self.reset();
            return false;
        }
        if !weights.all_finite() {
            self.reset();
            return false;
        }

        if self.substep == 0 {
            self.held_action = self.target_action;
            let obs = build_observation(
                profile,
                imu,
                measured_rad,
                measured_vel_rad_s,
                &self.target_action,
                if is_standup { standup_progress } else { 1.0_f32 },
                is_hold,
            );
            let raw = forward_mlp(weights, &obs);
            for k in 0..RESIDUAL_ACT_DIM {
                self.target_action[k] = if raw[k].is_finite() {
                    raw[k].clamp(-1.0_f32, 1.0_f32)
                } else {
                    0.0_f32
                };
            }
        }

        let alpha = ((self.substep + 1) as f32) / (POLICY_DECIMATION_TICKS as f32);
        let max_res = if is_standup {
            weights
                .max_residual_standup_rad
                .clamp(0.0_f32, RESIDUAL_STANDUP_MAX_RAD)
        } else {
            weights
                .max_residual_hold_rad
                .clamp(0.0_f32, RESIDUAL_HOLD_MAX_RAD)
        };

        let active = active_joint_indices(profile);
        for k in 0..RESIDUAL_ACT_DIM {
            let a = self.held_action[k] + (self.target_action[k] - self.held_action[k]) * alpha;
            let clamped = a.clamp(-1.0_f32, 1.0_f32);
            self.last_applied_action[k] = clamped;
            if let Some(j) = active[k] {
                let idx = j as usize;
                if idx < joint_count {
                    let ratio = profile.motor_to_joint_ratio[idx];
                    let inv_ratio = if ratio != 0.0_f32 {
                        1.0_f32 / ratio
                    } else {
                        1.0_f32
                    };
                    // Residual is bounded in motor-shaft radians, converted back to anatomical space.
                    desired_rad[idx] += (clamped * max_res) * inv_ratio;
                }
            }
        }

        self.substep = (self.substep + 1) % POLICY_DECIMATION_TICKS;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rk_robot_profile::generated;

    /// Generates the exact same deterministic synthetic weights as
    /// `training/export_policy_to_rust.py::generate_deterministic_parity_fixture`.
    fn synthetic_weights() -> (ResidualPolicyWeights, [f32; RESIDUAL_OBS_DIM]) {
        let det = |i: usize, scale: f64| -> f32 {
            (scale * libm::sin((i + 1) as f64 * 0.37123_f64)) as f32
        };
        let mut w = ResidualPolicyWeights {
            checksum: 0,
            max_residual_standup_rad: RESIDUAL_STANDUP_MAX_RAD,
            max_residual_hold_rad: RESIDUAL_HOLD_MAX_RAD,
            obs_mean: [0.0; RESIDUAL_OBS_DIM],
            obs_inv_std: [0.0; RESIDUAL_OBS_DIM],
            w0: [0.0; RESIDUAL_HIDDEN_DIM * RESIDUAL_OBS_DIM],
            b0: [0.0; RESIDUAL_HIDDEN_DIM],
            w1: [0.0; RESIDUAL_HIDDEN_DIM * RESIDUAL_HIDDEN_DIM],
            b1: [0.0; RESIDUAL_HIDDEN_DIM],
            w2: [0.0; RESIDUAL_ACT_DIM * RESIDUAL_HIDDEN_DIM],
            b2: [0.0; RESIDUAL_ACT_DIM],
        };
        for i in 0..RESIDUAL_OBS_DIM {
            w.obs_mean[i] = det(i, 0.12);
            w.obs_inv_std[i] = (0.75_f64 + 0.5_f64 * libm::sin((i + 18) as f64 * 0.37123_f64).abs()) as f32;
        }
        for i in 0..w.w0.len() {
            w.w0[i] = det(i, 0.08);
        }
        for i in 0..w.b0.len() {
            w.b0[i] = det(i + 3, 0.05);
        }
        for i in 0..w.w1.len() {
            w.w1[i] = det(i + 11, 0.07);
        }
        for i in 0..w.b1.len() {
            w.b1[i] = det(i + 5, 0.04);
        }
        for i in 0..w.w2.len() {
            w.w2[i] = det(i + 19, 0.09);
        }
        for i in 0..w.b2.len() {
            w.b2[i] = det(i + 7, 0.06);
        }
        w.checksum = w.fnv1a_checksum();

        let mut obs = [0.0_f32; RESIDUAL_OBS_DIM];
        for i in 0..RESIDUAL_OBS_DIM {
            obs[i] = det(i + 29, 0.95);
        }
        (w, obs)
    }

    #[test]
    fn python_rust_mlp_parity_matches_fixture() {
        let (w, obs) = synthetic_weights();
        let fixture_str = include_str!("../../../training/parity_fixture.json");
        let fixture: serde_json::Value =
            serde_json::from_str(fixture_str).expect("valid parity_fixture.json");

        let expected_checksum = u32::from_str_radix(
            fixture["checksum_hex"]
                .as_str()
                .expect("checksum_hex")
                .trim_start_matches("0x"),
            16,
        )
        .expect("hex checksum");
        assert_eq!(w.checksum, expected_checksum, "FNV-1a checksum must match Python exporter");

        let tol = fixture["tolerance"].as_f64().unwrap_or(1e-5) as f32;
        let expected_act = fixture["expected_action"]
            .as_array()
            .expect("expected_action array");
        assert_eq!(expected_act.len(), RESIDUAL_ACT_DIM);

        let actual = forward_mlp(&w, &obs);
        let mut max_err = 0.0_f32;
        for (i, exp_v) in expected_act.iter().enumerate() {
            let e = exp_v.as_f64().expect("float") as f32;
            let err = (actual[i] - e).abs();
            if err > max_err {
                max_err = err;
            }
        }
        assert!(
            max_err < tol,
            "max Python/Rust MLP parity error {max_err:.8e} >= tol {tol:.8e}"
        );
    }

    #[test]
    fn active_joints_match_humanoid_meta_exactly() {
        let profile = &generated::humanoid::PROFILE;
        let indices = active_joint_indices(profile);
        let meta_str = include_str!("../../../training/mujoco/humanoid_meta.json");
        let meta: serde_json::Value =
            serde_json::from_str(meta_str).expect("valid humanoid_meta.json");
        let meta_idx = meta["active_residual_indices"]
            .as_array()
            .expect("active_residual_indices");
        assert_eq!(meta_idx.len(), RESIDUAL_ACT_DIM);

        let mut seen = [false; MAX_JOINTS];
        for (k, entry) in meta_idx.iter().enumerate() {
            let idx = indices[k].expect("all 22 active humanoid joints must resolve");
            assert_eq!(idx as u64, entry.as_u64().expect("index u64"));
            assert!(!seen[idx as usize], "duplicate active joint index {idx}");
            seen[idx as usize] = true;
        }
    }

    #[test]
    fn projected_gravity_matches_mjx_convention() {
        let upright = ImuState {
            available: true,
            pitch_rad: 0.0,
            roll_rad: 0.0,
            ..Default::default()
        };
        let g_up = projected_gravity_from_imu(&upright);
        assert!((g_up[0]).abs() < 1e-6);
        assert!((g_up[1]).abs() < 1e-6);
        assert!((g_up[2] + 1.0).abs() < 1e-6);

        let supine = ImuState {
            available: true,
            pitch_rad: -core::f32::consts::FRAC_PI_2,
            roll_rad: 0.0,
            ..Default::default()
        };
        let g_sup = projected_gravity_from_imu(&supine);
        assert!((g_sup[0] + 1.0).abs() < 1e-5);
        assert!((g_sup[1]).abs() < 1e-5);
        assert!((g_sup[2]).abs() < 1e-5);
    }

    #[test]
    fn decimation_and_phase_bounds_are_enforced() {
        let mut weights = ResidualPolicyWeights {
            checksum: 0,
            max_residual_standup_rad: 0.99, // intentionally above cap to verify clamp
            max_residual_hold_rad: 0.99,
            obs_mean: [0.0; RESIDUAL_OBS_DIM],
            obs_inv_std: [1.0; RESIDUAL_OBS_DIM],
            w0: [0.0; RESIDUAL_HIDDEN_DIM * RESIDUAL_OBS_DIM],
            b0: [0.0; RESIDUAL_HIDDEN_DIM],
            w1: [0.0; RESIDUAL_HIDDEN_DIM * RESIDUAL_HIDDEN_DIM],
            b1: [0.0; RESIDUAL_HIDDEN_DIM],
            w2: [0.0; RESIDUAL_ACT_DIM * RESIDUAL_HIDDEN_DIM],
            b2: [10.0; RESIDUAL_ACT_DIM], // saturates tanh -> +1.0
        };
        weights.checksum = weights.fnv1a_checksum();
        let leaked: &'static ResidualPolicyWeights = Box::leak(Box::new(weights));

        let profile = &generated::humanoid::PROFILE;
        let imu = ImuState {
            available: true,
            ..Default::default()
        };
        let measured = [0.0_f32; MAX_JOINTS];
        let vel = [0.0_f32; MAX_JOINTS];

        // BaselineOnly never modifies desired_rad.
        let mut state = ResidualPolicyState::new();
        assert!(state.set_weights(Some(leaked)));
        let mut desired = [0.2_f32; MAX_JOINTS];
        assert!(!state.step_and_apply(
            profile,
            profile.joint_count,
            UvcPhase::StandUpSit,
            0.2,
            &imu,
            &measured,
            &vel,
            &mut desired,
        ));
        assert_eq!(desired, [0.2_f32; MAX_JOINTS]);

        // HybridResidual interpolates across 4 ticks (0.25, 0.50, 0.75, 1.00) and clamps to 0.35 rad.
        state.set_mode(ResidualPolicyMode::HybridResidual);
        let hip_idx = profile.joint_indices.r_hip_pitch.unwrap() as usize;
        let knee_idx = profile.joint_indices.r_knee_pitch.unwrap() as usize;
        let mut seen_hip = [0.0_f32; 4];
        for t in 0..4 {
            let mut d = [0.0_f32; MAX_JOINTS];
            assert!(state.step_and_apply(
                profile,
                profile.joint_count,
                UvcPhase::StandUpSquat,
                0.5,
                &imu,
                &measured,
                &vel,
                &mut d,
            ));
            seen_hip[t] = d[hip_idx];
            if t == 3 {
                assert!((d[hip_idx] - RESIDUAL_STANDUP_MAX_RAD).abs() < 1e-5);
                // Knee has motor_to_joint_ratio = 0.5 -> anatomical delta is 2x motor-shaft residual.
                assert!((d[knee_idx] - 2.0 * RESIDUAL_STANDUP_MAX_RAD).abs() < 1e-5);
            }
        }
        assert!((seen_hip[0] - 0.25 * RESIDUAL_STANDUP_MAX_RAD).abs() < 1e-5);
        assert!((seen_hip[1] - 0.50 * RESIDUAL_STANDUP_MAX_RAD).abs() < 1e-5);
        assert!((seen_hip[2] - 0.75 * RESIDUAL_STANDUP_MAX_RAD).abs() < 1e-5);

        // Upright hold clamps strictly to ±0.15 rad.
        state.reset();
        for _ in 0..4 {
            let mut d = [0.0_f32; MAX_JOINTS];
            assert!(state.step_and_apply(
                profile,
                profile.joint_count,
                UvcPhase::ReadyWatch,
                1.0,
                &imu,
                &measured,
                &vel,
                &mut d,
            ));
            if d[hip_idx] > 0.14 {
                assert!((d[hip_idx] - RESIDUAL_HOLD_MAX_RAD).abs() < 1e-5);
            }
        }

        // Non-stand phase (e.g., Crawling) resets and returns false.
        let mut d = [0.3_f32; MAX_JOINTS];
        assert!(!state.step_and_apply(
            profile,
            profile.joint_count,
            UvcPhase::Crawling,
            0.0,
            &imu,
            &measured,
            &vel,
            &mut d,
        ));
        assert_eq!(d[hip_idx], 0.3_f32);
    }

    #[test]
    fn non_finite_weights_are_rejected() {
        let mut bad = ResidualPolicyWeights {
            checksum: 0,
            max_residual_standup_rad: RESIDUAL_STANDUP_MAX_RAD,
            max_residual_hold_rad: RESIDUAL_HOLD_MAX_RAD,
            obs_mean: [0.0; RESIDUAL_OBS_DIM],
            obs_inv_std: [1.0; RESIDUAL_OBS_DIM],
            w0: [0.0; RESIDUAL_HIDDEN_DIM * RESIDUAL_OBS_DIM],
            b0: [0.0; RESIDUAL_HIDDEN_DIM],
            w1: [0.0; RESIDUAL_HIDDEN_DIM * RESIDUAL_HIDDEN_DIM],
            b1: [0.0; RESIDUAL_HIDDEN_DIM],
            w2: [0.0; RESIDUAL_ACT_DIM * RESIDUAL_HIDDEN_DIM],
            b2: [0.0; RESIDUAL_ACT_DIM],
        };
        bad.w1[17] = f32::NAN;
        let leaked: &'static ResidualPolicyWeights = Box::leak(Box::new(bad));
        let mut state = ResidualPolicyState::new();
        assert!(!state.set_weights(Some(leaked)));
        assert!(!state.has_weights());
    }
}
