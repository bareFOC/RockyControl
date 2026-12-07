//! Pure `#![no_std]` Geometric UVC (Upper Body Vertical Control) & Analytic 6-DoF Leg IK.
//!
//! Ported and generalized from Dr. Guero's ai2001 KHR UVC algorithm (`https://ai2001.ifdef.jp/`):
//! - Zero heap allocations, strictly single-precision `f32` via `libm` for RP2350 Cortex-M33F parity.
//! - Closed-form 6-DoF leg IK (`solve_leg_ik`) guaranteeing flat soles (`hip_pitch + knee_pitch + ankle_pitch == 0`
//!   and `hip_roll + ankle_roll == 0`).
//! - Full 6-stage UVC state machine (`CrouchInit` -> `CalibrateImu` -> `ReadyWatch` -> `ActiveCatchStep` ->
//!   `PostStepSettle` -> `ReturnToNeutral` -> `RecoverySettle`) plus protective `FallTuck` before cutoff.
//! - Rate-independent `dt` scaling normalized to the 100 Hz (`10 ms`) ai2001 reference tick so
//!   200 Hz RP2350 firmware and browser/desktop simulation share identical physical time constants.

use core::f32::consts::PI;

use libm::{acosf, asinf, atan2f, cosf, logf, sinf, sqrtf};
use rk_proto::{
    BalanceGains, EstimatorTelemetry, ImuState, LocomotionMode, UvcGaitConfig,
    WALK_SPEED_SCALE_M_S, WalkCmd, classify_fall, estimator_valid, fall_orientation, uvc_phase,
};
use rk_robot_profile::LegGeometry;

use crate::estimator::DcmSwingHint;

/// Reference tick duration of ai2001 `main.c` (`10 ms` = 100 Hz).
const REF_TICK_SEC: f32 = 0.010_f32;
/// Duration of protective servo tuck pose before torque drop (`40 ms`).
const FALL_TUCK_DURATION_SEC: f32 = 0.040_f32;
/// Maximum knee-triangle half-angle (`~75.6 deg`, unlocking up to `151 deg` of Rocky's
/// `170 deg` double-gated knee range for deep squats while staying safely inside limits).
const MAX_HALF_KNEE_RAD: f32 = 1.32_f32;
/// Minimum knee flexion floor (~8 deg) to prevent straight-leg Jacobian singularity during mid-stance vault.
const MIN_KNEE_FLEX_RAD: f32 = 0.14_f32;
/// Gravitational acceleration for the LIPM natural frequency `ω = sqrt(g / h_com)`.
const GRAVITY_M_S2: f32 = 9.81_f32;
/// Shortest/longest support half-cycle allowed by step-time adaptation (seconds).
/// The lower bound keeps the 200 Hz gait clock below one π boundary per tick;
/// the upper bound prevents a near-zero cadence from freezing the walk.
const STEP_DUR_MIN_SEC: f32 = 0.16_f32;
const STEP_DUR_MAX_SEC: f32 = 0.45_f32;
/// Maximum hip-height slew rate for smooth mechanical crouch/stand transitions (m/s).
const HEIGHT_SLEW_M_S: f32 = 0.22_f32;
/// Maximum half-amplitude whole-leg hip-yaw pivot angle per step (±16 deg = 32 deg scissor).
const MAX_TURN_STEP_HALF_RAD: f32 = 0.28_f32;
/// Excess tilt past deadband (~2.8 deg; ~5.2 deg total with 2.4 deg deadband) handled quietly
/// by planted ankle/waist stabilization before escalating to a discrete catch-step.
const STANDING_STEP_EXCESS_RAD: f32 = 0.048_f32;
/// Completely straight, relaxed resting elbow angle (`0.0 rad`) when standing upright.
const REST_ELBOW_FLEX_RAD: f32 = 0.0_f32;
/// Minimal resting shoulder abduction clearance (~1.7 deg) so stretched arms hang straight down.
const REST_SHOULDER_CLEAR_RAD: f32 = 0.03_f32;
/// Tilt deadband (~5 deg) below which reflexive balance arm flare remains quiet.
const ARM_BALANCE_DEADBAND_RAD: f32 = 0.087_f32;
/// Controlled 3-stage transition duration (seconds) between upright stance and prone low crawl:
/// Stage 1 Deep Squat (`0.00..0.35`), Stage 2 Hands-Down Kneel (`0.35..0.70`),
/// Stage 3 Extend Prone (`0.70..1.00`).
const CRAWL_TRANSITION_DURATION_SEC: f32 = 2.0_f32;
/// Stage boundary progress thresholds for the 3-stage safe Stand <-> Crawl sequence.
pub const CRAWL_STAGE1_END: f32 = 0.35_f32;
pub const CRAWL_STAGE2_END: f32 = 0.70_f32;

#[inline]
fn smoothstep01(x: f32) -> f32 {
    let t = x.clamp(0.0_f32, 1.0_f32);
    t * t * (3.0_f32 - 2.0_f32 * t)
}

#[inline]
fn lerp_f32(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

#[inline]
fn lerp_leg(a: LegIkAngles, b: LegIkAngles, t: f32) -> LegIkAngles {
    LegIkAngles {
        hip_yaw: lerp_f32(a.hip_yaw, b.hip_yaw, t),
        hip_roll: lerp_f32(a.hip_roll, b.hip_roll, t),
        hip_pitch: lerp_f32(a.hip_pitch, b.hip_pitch, t),
        knee_pitch: lerp_f32(a.knee_pitch, b.knee_pitch, t),
        ankle_pitch: lerp_f32(a.ankle_pitch, b.ankle_pitch, t),
        ankle_roll: lerp_f32(a.ankle_roll, b.ankle_roll, t),
        toe_pitch: lerp_f32(a.toe_pitch, b.toe_pitch, t),
        clamped_h: lerp_f32(a.clamped_h, b.clamped_h, t),
    }
}

/// Khadiv capture-error step-time adaptation, shared by the catch-step timer and
/// the walking gait clock so both advance from the same law:
/// `T = clamp(0.8 · ln(1 + margin / |ξ − p|) / ω, T_min, T_nom)`.
///
/// `nom` is the undisturbed half-cycle duration; without a capture breach it is
/// returned unchanged (clamped to the admissible range). A breach shortens the
/// half-cycle toward `T_min` so recovery/landing arrives sooner.
fn adapt_step_duration(
    capture_valid: bool,
    capture_error: f32,
    margin: f32,
    omega: f32,
    nom: f32,
) -> f32 {
    let nom = nom.clamp(STEP_DUR_MIN_SEC, STEP_DUR_MAX_SEC);
    if capture_valid && capture_error > margin {
        let ratio = margin / capture_error.max(1e-6_f32);
        (0.8_f32 * logf(1.0_f32 + ratio) / omega).clamp(STEP_DUR_MIN_SEC, nom)
    } else {
        nom
    }
}

/// Solved single-leg 6/7-DoF joint angles in URDF sign conventions (radians).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LegIkAngles {
    pub hip_yaw: f32,
    pub hip_roll: f32,
    pub hip_pitch: f32,
    pub knee_pitch: f32,
    pub ankle_pitch: f32,
    pub ankle_roll: f32,
    pub toe_pitch: f32,
    /// Clamped height if the requested `(x, y, h)` exceeded `max_reach`.
    pub clamped_h: f32,
}

/// Closed-form 6-DoF analytic leg IK (`footCont` from ai2001) with flat sole (`foot_pitch_rad == 0`).
pub fn solve_leg_ik(
    x: f32,
    y_out: f32,
    h: f32,
    hip_yaw: f32,
    is_left: bool,
    geom: &LegGeometry,
) -> LegIkAngles {
    solve_leg_ik_with_foot_pitch(x, y_out, h, hip_yaw, 0.0_f32, is_left, geom)
}

/// Pitch-aware closed-form 6-DoF analytic leg IK with knee singularity guard.
///
/// - `x`: foot sagittal offset relative to hip (`+x` = forward).
/// - `y_out`: foot lateral offset outward from pelvis centerline (`+y_out` = outward).
/// - `h`: vertical distance from hip-roll pivot to ankle-roll pivot.
/// - `foot_pitch_rad`: target sole pitch in URDF pitch convention (`< 0` = toe-up heel-strike
///   dorsiflexion, `> 0` = heel-up toe-off plantarflexion, `0` = strictly horizontal sole).
/// - `is_left`: `true` for Left leg, `false` for Right leg.
///
/// Guarantees:
/// - `hip_pitch + knee_pitch + ankle_pitch == foot_pitch_rad`.
/// - `hip_roll + ankle_roll == 0.0` (foot sole stays strictly flat in roll).
/// - `knee_pitch >= MIN_KNEE_FLEX_RAD` (avoids straight-leg Jacobian singularity).
pub fn solve_leg_ik_with_foot_pitch(
    x: f32,
    y_out: f32,
    h: f32,
    hip_yaw: f32,
    foot_pitch_rad: f32,
    is_left: bool,
    geom: &LegGeometry,
) -> LegIkAngles {
    let safe_h = h.max(geom.min_height * 0.5);
    let r_lat = sqrtf(y_out * y_out + safe_h * safe_h);
    let lateral_h = (r_lat - geom.hip_ankle_offset).max(0.02_f32);
    let roll_ang = atan2f(y_out, safe_h);

    let l1 = geom.thigh_len;
    let l2 = geom.shin_len;
    // Maximum hip-to-ankle distance that preserves at least `MIN_KNEE_FLEX_RAD` of knee bend.
    let singularity_reach = sqrtf(
        (l1 * l1 + l2 * l2 + 2.0_f32 * l1 * l2 * cosf(MIN_KNEE_FLEX_RAD)).max(0.0004_f32),
    );
    let effective_max_reach = geom
        .max_reach
        .min(singularity_reach)
        .min((l1 + l2 - 0.001_f32).max(0.02_f32));

    let mut d = sqrtf(x * x + lateral_h * lateral_h);
    let mut clamped_h = safe_h;
    if d > effective_max_reach {
        d = effective_max_reach;
        let rem_sq = (d * d - x * x).max(0.0004_f32);
        let max_lat_h = sqrtf(rem_sq) + geom.hip_ankle_offset;
        let h_sq = (max_lat_h * max_lat_h - y_out * y_out).max(0.0004_f32);
        clamped_h = sqrtf(h_sq).max(geom.min_height);
    }

    let d_safe = d.clamp(
        (l1 - l2).abs() + 0.01_f32,
        (l1 + l2 - 0.0005_f32).min(effective_max_reach),
    );

    let x_ang = asinf((x / d_safe).clamp(-0.999_f32, 0.999_f32));
    let cos_hip =
        ((l1 * l1 + d_safe * d_safe - l2 * l2) / (2.0_f32 * l1 * d_safe)).clamp(-1.0_f32, 1.0_f32);
    let cos_knee =
        ((l1 * l1 + l2 * l2 - d_safe * d_safe) / (2.0_f32 * l1 * l2)).clamp(-1.0_f32, 1.0_f32);

    let hip_bend = acosf(cos_hip).min(MAX_HALF_KNEE_RAD);
    let knee_bend = (PI - acosf(cos_knee)).clamp(0.0_f32, 2.0_f32 * MAX_HALF_KNEE_RAD);
    let ankle_bend = (knee_bend - hip_bend).max(0.0_f32);
    let sole_pitch = foot_pitch_rad.clamp(-0.45_f32, 0.45_f32);

    // Rocky URDF convention: hip_pitch < 0 forward, knee_pitch > 0 bend, ankle_pitch < 0 dorsiflexion
    let hip_pitch = -(hip_bend + x_ang);
    let knee_pitch = knee_bend;
    let ankle_pitch = -(ankle_bend - x_ang) + sole_pitch;

    let (hip_roll, ankle_roll) = if is_left {
        (roll_ang, -roll_ang)
    } else {
        (-roll_ang, roll_ang)
    };

    LegIkAngles {
        hip_yaw,
        hip_roll,
        hip_pitch,
        knee_pitch,
        ankle_pitch,
        ankle_roll,
        toe_pitch: 0.0,
        clamped_h,
    }
}

/// Active UVC state machine phase.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum UvcPhase {
    #[default]
    Idle,
    CrouchInit,
    CalibrateImu,
    ReadyWatch,
    Walking,
    ActiveCatchStep,
    PostStepSettle,
    ReturnToNeutral,
    RecoverySettle,
    FallTuck,
    Crawling,
    /// Stage 1 of Stand <-> Crawl safe transition: balanced deep squat over flat soles.
    CrawlSquat,
    /// Stage 2 of Stand <-> Crawl safe transition: 4-point hands-down kneel.
    CrawlKneel,
    /// Stage 3 of Stand <-> Crawl safe transition: extending into prone low crawl.
    CrawlExtend,
}

impl UvcPhase {
    pub const fn is_crawl_phase(self) -> bool {
        matches!(
            self,
            Self::Crawling | Self::CrawlSquat | Self::CrawlKneel | Self::CrawlExtend
        )
    }

    pub const fn to_wire(self) -> u8 {
        match self {
            Self::Idle => uvc_phase::IDLE,
            Self::CrouchInit => uvc_phase::CROUCH_INIT,
            Self::CalibrateImu => uvc_phase::CALIBRATE_IMU,
            Self::ReadyWatch => uvc_phase::READY_WATCH,
            Self::Walking => uvc_phase::WALKING,
            Self::ActiveCatchStep => uvc_phase::ACTIVE_CATCH_STEP,
            Self::PostStepSettle => uvc_phase::POST_STEP_SETTLE,
            Self::ReturnToNeutral => uvc_phase::RETURN_TO_NEUTRAL,
            Self::RecoverySettle => uvc_phase::RECOVERY_SETTLE,
            Self::FallTuck => uvc_phase::FALL_TUCK,
            Self::Crawling => uvc_phase::CRAWLING,
            Self::CrawlSquat => uvc_phase::CRAWL_SQUAT,
            Self::CrawlKneel => uvc_phase::CRAWL_KNEEL,
            Self::CrawlExtend => uvc_phase::CRAWL_EXTEND,
        }
    }
}

/// Output produced by a single deterministic tick of [`UvcController`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UvcStepOutput {
    pub left_leg: LegIkAngles,
    pub right_leg: LegIkAngles,
    pub waist_yaw: f32,
    pub waist_pitch: f32,
    pub waist_roll: f32,
    pub l_shoulder_pitch_delta: f32,
    pub l_shoulder_roll_delta: f32,
    pub l_shoulder_yaw_delta: f32,
    pub r_shoulder_pitch_delta: f32,
    pub r_shoulder_roll_delta: f32,
    pub r_shoulder_yaw_delta: f32,
    pub l_elbow_pitch_delta: f32,
    pub r_elbow_pitch_delta: f32,
    pub head_yaw: f32,
    pub head_pitch: f32,
    pub head_roll: f32,
    /// Equivalent pitch/roll correction signals (radians) for telemetry & ankle damping.
    pub pitch_corr_rad: f32,
    pub roll_corr_rad: f32,
    /// Continuous walk/step phase in `[0, TAU)` for UI/sim diagnostics.
    pub gait_phase_rad: f32,
    pub phase: UvcPhase,
    /// Support foot (`0 = Right`, `1 = Left`).
    pub support_foot: u8,
    /// Support foot sagittal offset (`dxi`, meters; `+` forward).
    pub foot_dx_m: f32,
    /// Signed lateral foot offset (meters; `+` right, `-` left).
    pub foot_dy_m: f32,
    /// Current hip-to-ankle height (`auto_h`, meters).
    pub hip_height_m: f32,
    /// True during protective tuck before torque drop.
    pub in_fall_tuck: bool,
    /// True once protective tuck duration completes -> caller must drop torque & latch `TILT_FALL_CUTOFF`.
    pub fall_cutoff_ready: bool,
    /// Orientation classified from the IMU when the protective tuck engaged
    /// (`fall_orientation::*` wire code), forwarded into telemetry on cutoff latch.
    pub fall_orientation: u8,
    pub walk_active: bool,
}

/// Pure `#![no_std]` geometric UVC controller mirroring Dr. Guero's ai2001 state machine.
#[derive(Clone, Debug)]
pub struct UvcController {
    geom: LegGeometry,
    gait: UvcGaitConfig,
    z_up: bool,
    phase: UvcPhase,
    phase_elapsed_sec: f32,
    /// `0 = Right` support foot, `1 = Left` support foot.
    support_foot: u8,
    /// Support foot sagittal offset (`dxi`, meters; `+` forward).
    dxi: f32,
    /// Support foot outward lateral offset (`dyi`, meters; `>= 0`).
    dyi: f32,
    /// Swing foot sagittal offset (`dxis`, meters).
    dxis: f32,
    /// Swing foot outward lateral offset (`dyis`, meters).
    dyis: f32,
    /// Active hip height (`autoH`, meters).
    auto_h: f32,
    /// Lateral pelvis sway (`sw`, meters).
    sway: f32,
    sway_max: f32,
    /// Waist/hip yaw coupling (`wt`, radians) and walk swing offset (`wk`, meters).
    waist_yaw: f32,
    wk: f32,
    /// Auto-zeroed IMU attitude bias (radians).
    pitch_bias: f32,
    roll_bias: f32,
    cal_sum_pitch: f32,
    cal_sum_roll: f32,
    cal_samples: u32,
    /// Filtered step progress phase for telemetry.
    gait_phase_rad: f32,
    /// Continuous gait clock in `[0, 2π)`. Advanced by `π/step_dur · dt`
    /// whenever `walk.walk_enabled`, where `step_dur` is the Khadiv-adapted
    /// support half-cycle (nominal `0.5/cadence` when undisturbed); its
    /// half-cycle selects the support foot (right in `[0, π)`, left in
    /// `[π, 2π)`). Phase-locked to the synthetic catch-step phase on
    /// `ActiveCatchStep` entry.
    phase_accum_rad: f32,
    /// Smoothly blends leg stance when UVC engages.
    initialized: bool,
    /// True while `UvcPhase::Walking` is in its initial double-support weight-transfer window.
    in_double_support: bool,
    /// Sign converting world-frame CCW (`+Z`) yaw into the left leg's URDF hip-yaw
    /// actuator angle (`-1.0` for Rocky Mk1's mirrored `-Z` left hip-yaw axis).
    l_hip_yaw_sign: f32,
    /// Additive spherical UVC balance offsets superposed onto the walking stance sweep.
    bal_dxi: f32,
    bal_dyi: f32,
    /// Sagittal stance/swing start snapshots captured at support swap for jump-free handoff.
    stance_start_x: f32,
    swing_start_x: f32,
    /// World-yaw (`+` = CCW / Left) start snapshots and active angles for whole-leg hip-yaw turning.
    stance_start_yaw: f32,
    swing_start_yaw: f32,
    sup_world_yaw: f32,
    swg_world_yaw: f32,
    /// Transient knee-compliance impact dip applied at catch-step touchdown (meters).
    landing_dip_m: f32,
    /// Exponentially damped upper-body arm target deltas (radians).
    arm_l_sh_p: f32,
    arm_l_sh_r: f32,
    arm_l_sh_y: f32,
    arm_r_sh_p: f32,
    arm_r_sh_r: f32,
    arm_r_sh_y: f32,
    arm_l_el_p: f32,
    arm_r_el_p: f32,
    /// Prone army crawl blend (`0.0` = upright, `1.0` = full low crawl) and phase clock `[0, 2π)`.
    crawl_blend: f32,
    crawl_phase_rad: f32,
    /// Snapshot of initial offsets when entering `ReturnToNeutral`.
    ret_start_dxi: f32,
    ret_start_dyi: f32,
    ret_start_dxis: f32,
    ret_start_dyis: f32,
    ret_start_h: f32,
    ret_start_wt: f32,
}

impl UvcController {
    pub const fn new(geom: LegGeometry) -> Self {
        Self::new_for_profile(geom, false)
    }

    pub const fn new_for_profile(geom: LegGeometry, z_up: bool) -> Self {
        Self {
            geom,
            gait: UvcGaitConfig {
                max_foot_lift: geom.max_foot_lift,
                max_sway: geom.max_sway,
                max_dx: geom.max_dx,
                max_dy: geom.max_dy,
                max_swing_dx: geom.max_swing_dx,
                max_swing_dy: geom.max_swing_dy,
                step_duration_s: 0.18,
                toe_push_off_gain: 0.18,
                waist_balance_gain: 0.25,
                arm_swing_gain: 1.25,
                double_support_ratio: 0.20,
                heel_strike_rad: 0.16,
                toe_off_rad: 0.22,
                vertical_vault_m: 0.004,
                elbow_swing_gain: 0.45,
                head_stabilize_gain: 0.65,
            },
            z_up,
            phase: UvcPhase::Idle,
            phase_elapsed_sec: 0.0,
            support_foot: 0,
            dxi: 0.0,
            dyi: 0.0,
            dxis: 0.0,
            dyis: 0.0,
            auto_h: geom.nominal_height,
            sway: 0.0,
            sway_max: 0.0,
            waist_yaw: 0.0,
            wk: 0.0,
            pitch_bias: 0.0,
            roll_bias: 0.0,
            cal_sum_pitch: 0.0,
            cal_sum_roll: 0.0,
            cal_samples: 0,
            gait_phase_rad: 0.0,
            phase_accum_rad: 0.0,
            initialized: false,
            in_double_support: false,
            l_hip_yaw_sign: if z_up { -1.0_f32 } else { 1.0_f32 },
            bal_dxi: 0.0,
            bal_dyi: 0.0,
            stance_start_x: 0.0,
            swing_start_x: 0.0,
            stance_start_yaw: 0.0,
            swing_start_yaw: 0.0,
            sup_world_yaw: 0.0,
            swg_world_yaw: 0.0,
            landing_dip_m: 0.0,
            arm_l_sh_p: 0.0,
            arm_l_sh_r: REST_SHOULDER_CLEAR_RAD,
            arm_l_sh_y: 0.0,
            arm_r_sh_p: 0.0,
            arm_r_sh_r: -REST_SHOULDER_CLEAR_RAD,
            arm_r_sh_y: 0.0,
            arm_l_el_p: REST_ELBOW_FLEX_RAD,
            arm_r_el_p: REST_ELBOW_FLEX_RAD,
            crawl_blend: 0.0,
            crawl_phase_rad: 0.0,
            ret_start_dxi: 0.0,
            ret_start_dyi: 0.0,
            ret_start_dxis: 0.0,
            ret_start_dyis: 0.0,
            ret_start_h: geom.nominal_height,
            ret_start_wt: 0.0,
        }
    }

    /// Safe tall-stance vertical height ceiling enforcing a 1 mm anti-knee-lock margin
    /// below full straight-leg extension (matching reference `footCont` singularity guard).
    pub fn tall_height(&self) -> f32 {
        tall_height_for_geom(&self.geom)
    }

    pub const fn geometry(&self) -> &LegGeometry {
        &self.geom
    }

    pub const fn gait_config(&self) -> UvcGaitConfig {
        self.gait
    }

    pub fn set_gait_config(&mut self, cfg: UvcGaitConfig) {
        self.gait = cfg.sanitized();
    }

    pub const fn phase(&self) -> UvcPhase {
        self.phase
    }

    /// True while the robot is crawling or smoothly executing the 3-stage stand<->crawl transition.
    pub fn is_crawl_active(&self) -> bool {
        self.phase.is_crawl_phase() || self.crawl_blend > 0.005_f32
    }

    /// Normalized 3-stage Stand <-> Crawl transition progress in `[0.0, 1.0]`:
    /// `0.0` = upright, `0.35` = deep squat, `0.70` = 4-point hands-down kneel, `1.0` = prone low crawl.
    pub const fn crawl_progress(&self) -> f32 {
        self.crawl_blend
    }

    /// Swing-foot landing target `(dxis, dyis)` in meters for the most recent tick.
    ///
    /// Exposed for deterministic replay/unit tests so the capture law can be inspected
    /// directly without inferring it through the leg IK. The stance hip is still reported
    /// by [`UvcStepOutput::foot_dx_m`] / [`UvcStepOutput::foot_dy_m`] and is never written
    /// by the capture law.
    pub const fn swing_targets(&self) -> (f32, f32) {
        (self.dxis, self.dyis)
    }

    /// Auto-zeroed sagittal IMU bias in radians (clamped to `[-0.08, 0.08]`).
    ///
    /// Exposed so the kernel can share the calibrated attitude with the estimator
    /// with a one-tick lag (the estimator runs before UVC in each control tick).
    pub const fn pitch_bias(&self) -> f32 {
        self.pitch_bias
    }

    /// Auto-zeroed lateral IMU bias in radians (clamped to `[-0.08, 0.08]`).
    pub const fn roll_bias(&self) -> f32 {
        self.roll_bias
    }

    /// Bias-compensated torso attitude `(pitch_rad, roll_rad)` derived from an
    /// IMU sample using the most recently calibrated bias.
    ///
    /// The estimator runs before UVC in each tick, so this reflects the bias
    /// computed on the previous tick — the intended 1-tick-lagged sharing from
    /// the P1 design. No state-machine refactor is required.
    pub fn bias_compensated_attitude(&self, imu: &ImuState) -> (f32, f32) {
        (
            imu.pitch_rad - self.pitch_bias,
            imu.roll_rad - self.roll_bias,
        )
    }

    /// Foot contact bitmask (`bit 0 = Right stance`, `bit 1 = Left stance`) for air-gating CoM velocity.
    pub const fn contact_mask(&self) -> u8 {
        match self.phase {
            UvcPhase::FallTuck => 0b00,
            UvcPhase::Walking => {
                if self.in_double_support {
                    0b11
                } else if self.support_foot == 0 {
                    0b01
                } else {
                    0b10
                }
            }
            UvcPhase::ActiveCatchStep | UvcPhase::ReturnToNeutral => {
                if self.in_double_support {
                    0b11
                } else if self.support_foot == 0 {
                    0b01
                } else {
                    0b10
                }
            }
            _ => 0b11,
        }
    }

    /// Resets UVC state cleanly on `Teach`, `EStop`, or `ClearFaults`.
    pub fn reset(&mut self) {
        self.phase = UvcPhase::Idle;
        self.phase_elapsed_sec = 0.0;
        self.support_foot = 0;
        self.dxi = 0.0;
        self.dyi = 0.0;
        self.dxis = 0.0;
        self.dyis = 0.0;
        self.auto_h = self.geom.nominal_height;
        self.sway = 0.0;
        self.sway_max = 0.0;
        self.waist_yaw = 0.0;
        self.wk = 0.0;
        self.cal_sum_pitch = 0.0;
        self.cal_sum_roll = 0.0;
        self.cal_samples = 0;
        self.gait_phase_rad = 0.0;
        self.phase_accum_rad = 0.0;
        self.initialized = false;
        self.in_double_support = false;
        self.bal_dxi = 0.0;
        self.bal_dyi = 0.0;
        self.stance_start_x = 0.0;
        self.swing_start_x = 0.0;
        self.stance_start_yaw = 0.0;
        self.swing_start_yaw = 0.0;
        self.sup_world_yaw = 0.0;
        self.swg_world_yaw = 0.0;
        self.landing_dip_m = 0.0;
        self.arm_l_sh_p = 0.0;
        self.arm_l_sh_r = REST_SHOULDER_CLEAR_RAD;
        self.arm_l_sh_y = 0.0;
        self.arm_r_sh_p = 0.0;
        self.arm_r_sh_r = -REST_SHOULDER_CLEAR_RAD;
        self.arm_r_sh_y = 0.0;
        self.arm_l_el_p = REST_ELBOW_FLEX_RAD;
        self.arm_r_el_p = REST_ELBOW_FLEX_RAD;
        self.crawl_blend = 0.0;
        self.crawl_phase_rad = 0.0;
    }

    /// Executes one deterministic `#![no_std]` UVC control cycle without external DCM modulation.
    pub fn step(
        &mut self,
        dt: f32,
        imu: ImuState,
        walk: WalkCmd,
        gains: BalanceGains,
    ) -> UvcStepOutput {
        self.step_with_dcm(
            dt,
            imu,
            walk,
            gains,
            DcmSwingHint::default(),
            EstimatorTelemetry::default(),
        )
    }

    /// Executes one deterministic `#![no_std]` UVC control cycle with P1a strict DOF partitioning:
    /// - Stance torso verticality -> UVC I-only (`dxi`/`dyi` spherical integration).
    /// - High-frequency vibration damping -> decoupled ankle rate-gyro P-term.
    /// - Capturability / stepping -> the estimator's capture point drives swing-foot landing
    ///   (`dxis`/`dyis`) ONLY; the stance hip is never touched by the capture law.
    ///
    /// `estimator` must carry a valid `estimator_valid::DCM` channel for the capture law to run;
    /// otherwise the legacy `DcmSwingHint` fallback is used. The lossy hint is deliberately
    /// never reverse-engineered back into a capture point.
    pub fn step_with_dcm(
        &mut self,
        dt: f32,
        imu: ImuState,
        walk: WalkCmd,
        gains: BalanceGains,
        dcm: DcmSwingHint,
        estimator: EstimatorTelemetry,
    ) -> UvcStepOutput {
        let dt = dt.clamp(0.0005_f32, 0.05_f32);
        let tick_scale = dt / REF_TICK_SEC;

        let mode = walk.locomotion_mode;
        let is_crawl_mode = mode == LocomotionMode::Crawl;

        let vx = walk.vx.clamp(-1.0_f32, 1.0_f32);
        let vy = walk.vy.clamp(-1.0_f32, 1.0_f32);
        let yaw_cmd = walk.yaw_rate.clamp(-1.0_f32, 1.0_f32);
        let walk_vel_mag = sqrtf(vx * vx + vy * vy + yaw_cmd * yaw_cmd);
        let speed_norm = walk_vel_mag.clamp(0.0_f32, 1.0_f32);
        let wants_walk = walk.walk_enabled && walk_vel_mag > 0.04_f32;

        // 1. Protective Fall-Tuck detection (ai2001 `detAng`) — safely bypassed in Crawl & transitions
        let crawl_guard =
            is_crawl_mode || self.crawl_blend > 0.005_f32 || self.phase.is_crawl_phase();

        // Speed-adaptive Walk-to-Jog blend: smoothly ramps from 0.0 at <=65% forward speed
        // up to 1.0 at 100% forward speed inside unified `LocomotionMode::Walk`.
        let jog_blend = if mode == LocomotionMode::Walk && wants_walk && !crawl_guard {
            smoothstep01((vx.abs() - 0.65_f32) / 0.35_f32)
        } else {
            0.0_f32
        };

        // Target hip height:
        // - `Walk`: upright nominal stance with mild speed-adaptive jog spring drop; left stick
        //   stretches up to `tall_h` (`+1`) or squats all the way down to `min_height` (`-1`).
        // - `Crouch`: enters a true deep squat immediately (~86% of full travel), and the left
        //   stick fine-tunes squat depth smoothly from bottom squat (`min_height`) to mid-squat.
        let tall_h = self.tall_height();
        let height_span = (self.geom.nominal_height - self.geom.min_height).max(0.01_f32);
        let h_cmd = if walk.height_offset.is_finite() {
            walk.height_offset.clamp(-1.0_f32, 1.0_f32)
        } else {
            0.0_f32
        };
        let stance_crouch = walk.stance_crouch.clamp(0.0_f32, 1.0_f32);
        let (_base_h, raw_target_h) = match mode {
            LocomotionMode::Crouch => {
                let crouch_base = (self.geom.min_height + 0.14_f32 * height_span)
                    .clamp(self.geom.min_height, tall_h);
                let crouch_upper = (self.geom.min_height + 0.62_f32 * height_span)
                    .clamp(crouch_base, tall_h);
                let target = if h_cmd >= 0.0_f32 {
                    crouch_base + h_cmd * (crouch_upper - crouch_base)
                } else {
                    crouch_base + h_cmd * (crouch_base - self.geom.min_height)
                };
                (crouch_base, target)
            }
            LocomotionMode::Walk | LocomotionMode::Crawl => {
                let walk_base = (self.geom.nominal_height
                    - stance_crouch * height_span * 0.20_f32
                    - 0.022_f32 * jog_blend)
                    .clamp(self.geom.min_height, tall_h);
                let target = if h_cmd >= 0.0_f32 {
                    walk_base + h_cmd * (tall_h - walk_base)
                } else {
                    walk_base + h_cmd * (walk_base - self.geom.min_height)
                };
                (walk_base, target)
            }
        };
        // Smooth recovery of transient catch-step touchdown compliance dip (`uvcSub` ~7/s).
        self.landing_dip_m *= (1.0_f32 - 7.0_f32 * dt).max(0.0_f32);
        let target_h = (raw_target_h - self.landing_dip_m).clamp(self.geom.min_height, tall_h);

        let fall_exceeded = !crawl_guard
            && (imu.pitch_rad.abs() >= gains.fall_cutoff_rad
                || imu.roll_rad.abs() >= gains.fall_cutoff_rad);
        if fall_exceeded && self.phase != UvcPhase::FallTuck {
            self.phase = UvcPhase::FallTuck;
            self.phase_elapsed_sec = 0.0;
        }

        if self.phase == UvcPhase::FallTuck {
            self.phase_elapsed_sec += dt;
            let tuck_leg = solve_leg_ik(0.0, 0.015, self.geom.min_height, 0.0, true, &self.geom);
            let tuck_leg_r = solve_leg_ik(0.0, 0.015, self.geom.min_height, 0.0, false, &self.geom);
            return UvcStepOutput {
                left_leg: tuck_leg,
                right_leg: tuck_leg_r,
                waist_yaw: 0.0,
                waist_pitch: 0.0,
                waist_roll: 0.0,
                l_shoulder_pitch_delta: -0.45,
                l_shoulder_roll_delta: -0.15,
                l_shoulder_yaw_delta: 0.0,
                r_shoulder_pitch_delta: -0.45,
                r_shoulder_roll_delta: 0.15,
                r_shoulder_yaw_delta: 0.0,
                l_elbow_pitch_delta: -0.35,
                r_elbow_pitch_delta: -0.35,
                head_yaw: 0.0,
                head_pitch: 0.20,
                head_roll: 0.0,
                pitch_corr_rad: 0.0,
                roll_corr_rad: 0.0,
                gait_phase_rad: self.gait_phase_rad,
                phase: UvcPhase::FallTuck,
                support_foot: self.support_foot,
                foot_dx_m: self.dxi,
                foot_dy_m: self.signed_dy(),
                hip_height_m: self.geom.min_height,
                in_fall_tuck: true,
                fall_cutoff_ready: self.phase_elapsed_sec >= FALL_TUCK_DURATION_SEC,
                fall_orientation: classify_fall(&imu).to_wire(),
                walk_active: false,
            };
        }

        // 2. Initialize state machine when entering Drive with balance or walk enabled
        if !self.initialized || self.phase == UvcPhase::Idle {
            self.initialized = true;
            self.auto_h = target_h;
            self.phase = UvcPhase::CrouchInit;
            self.phase_elapsed_sec = 0.0;
            self.cal_sum_pitch = 0.0;
            self.cal_sum_roll = 0.0;
            self.cal_samples = 0;
        }

        // 3. Bias-compensated tilt, radial deadband & human-style 3-tier balance trigger
        let raw_pitch = imu.pitch_rad - self.pitch_bias;
        let raw_roll = imu.roll_rad - self.roll_bias;
        let (pitch_eff, roll_eff) = apply_radial_deadband(
            raw_pitch,
            raw_roll,
            gains.tilt_deadband_rad.clamp(0.005_f32, 0.15_f32),
        );

        let dcm_step_trigger = walk.balance_enabled && dcm.margin_breached;
        // Tier 1-2 (Planted Ankle + Hip/Waist): absorb small tilts up to ~6 deg quietly
        // with both feet planted. Tier 3 (Stepping): escalate to a discrete catch-step only
        // on genuine shoves beyond the planted-ankle envelope or a real DCM breach.
        let tilt_trigger = walk.balance_enabled
            && (roll_eff.abs() > STANDING_STEP_EXCESS_RAD
                || pitch_eff.abs() > STANDING_STEP_EXCESS_RAD
                || dcm_step_trigger);

        // Capture-point landing law (swing foot only). ξ and ċ come straight from the
        // estimator's authoritative telemetry — never reconstructed from the lossy hint.
        //   p = ξ_rel + K_v * (v_des - v_com) / ω,  ω = sqrt(g / h_com),
        //   v_des = v_cmd * WALK_SPEED_SCALE_M_S (0.30 m/s matched to 1/4-scale stride).
        let h_com = if gains.h_com_m.is_finite() {
            gains.h_com_m.clamp(0.12_f32, 0.80_f32)
        } else {
            0.25_f32
        };
        let omega = sqrtf(GRAVITY_M_S2 / h_com);
        let capture_valid = estimator.valid_mask & estimator_valid::DCM != 0;
        let (capture_sag, capture_lat, capture_error) = if capture_valid {
            let k_v = gains.dcm_step_gain.clamp(0.0_f32, 1.5_f32);
            let xi_sag = estimator.dcm_xy_m[1];
            let xi_lat = estimator.dcm_xy_m[0];
            let (sag_vel_idx, lat_vel_idx) = if self.z_up { (0, 1) } else { (2, 0) };
            let p_sag = xi_sag
                + k_v * (vx * WALK_SPEED_SCALE_M_S - estimator.com_vel_m_s[sag_vel_idx]) / omega;
            let p_lat = xi_lat
                + k_v * (vy * WALK_SPEED_SCALE_M_S - estimator.com_vel_m_s[lat_vel_idx]) / omega;
            let err_sag = xi_sag - p_sag;
            let err_lat = xi_lat - p_lat;
            (p_sag, p_lat, sqrtf(err_sag * err_sag + err_lat * err_lat))
        } else {
            (0.0_f32, 0.0_f32, 0.0_f32)
        };

        let (cadence_mult, lift_mult, mode_stance_width_add, heel_mult, toe_mult) = match mode {
            LocomotionMode::Crouch => (0.82_f32, 0.65_f32, 0.014_f32, 0.0_f32, 0.25_f32),
            LocomotionMode::Walk | LocomotionMode::Crawl => (
                1.0_f32 + 0.28_f32 * jog_blend,
                1.0_f32 + 0.22_f32 * jog_blend,
                0.0_f32,
                1.0_f32 - 0.35_f32 * jog_blend,
                1.0_f32 + 0.15_f32 * jog_blend,
            ),
        };
        let step_h_scale =
            (walk.step_height.clamp(0.1_f32, 1.0_f32) * lift_mult).clamp(0.1_f32, 1.25_f32);
        let cadence =
            (walk.cadence_hz.clamp(0.6_f32, 2.8_f32) * cadence_mult).clamp(0.5_f32, 3.2_f32);
        // Gate the continuous gait clock strictly on active upright movement intent (`wants_walk`),
        // never merely on the armed `walk_enabled` toggle, so standing still never marches
        // or blocks discrete catch-step completion back to `ReadyWatch`.
        let walking_clock = wants_walk && !crawl_guard;
        // Nominal support half-cycle = one gait half-cycle at the commanded cadence.
        // The catch-step timer keeps its ai2001 18-tick @ 10 ms = 0.18 s duration,
        // while the walking clock always uses the cadence-derived duration even
        // if velocity is too small to actually walk.
        let walk_step_dur_nom = (0.5_f32 / cadence).clamp(STEP_DUR_MIN_SEC, STEP_DUR_MAX_SEC);
        let step_dur_nom = if wants_walk {
            walk_step_dur_nom
        } else {
            self.gait.step_duration_s.clamp(STEP_DUR_MIN_SEC, STEP_DUR_MAX_SEC)
        };
        // Khadiv step-time adaptation: a capture error beyond the usable foot
        // margin shortens both the timer-driven recovery step and the walking
        // half-cycle. The clock remains the single source of truth for walking
        // phase; `step_dur` scales how fast its π boundary arrives.
        //
        // During steady walking a non-zero Raibert velocity correction is
        // normal and must NOT saturate the clock at the minimum half-cycle
        // (that swaps support before the lagged actuator lands the swing foot,
        // producing flight). Walking therefore adapts only on a genuine
        // support-polygon breach signalled by the estimator; catch steps keep
        // the un-gated Khadiv response to their own capture error.
        let adapt_step = !walking_clock || dcm.margin_breached;
        let foot_half = gains.foot_half_length_m.clamp(0.015_f32, 0.12_f32);
        let margin = if gains.foot_margin_m.is_finite() {
            gains.foot_margin_m.clamp(0.010_f32, foot_half)
        } else {
            0.028_f32
        };
        let step_dur = if adapt_step {
            adapt_step_duration(capture_valid, capture_error, margin, omega, step_dur_nom)
        } else {
            step_dur_nom
        };
        let walk_step_dur = if adapt_step {
            // Even on a breach, keep at least 85% of the nominal half-cycle:
            // the lagged actuator needs that tail to plant the swing sole
            // before the π boundary swaps support.
            adapt_step_duration(capture_valid, capture_error, margin, omega, walk_step_dur_nom)
                .max(0.85_f32 * walk_step_dur_nom)
        } else {
            walk_step_dur_nom
        };

        // Gait clock: `π/step_dur · dt` advances exactly π per undisturbed
        // half-cycle (nominal cadence), and faster when a capture breach
        // shortens `step_dur`. The accumulator is the single source of truth
        // for walking phase and runs through every state while walking is
        // engaged. `dt ≤ 0.05` and `step_dur ≥ 0.16` bound one increment to
        // `< π`, so a single subtraction wraps into `[0, 2π)`.
        const TWO_PI: f32 = 2.0_f32 * PI;
        if walking_clock {
            self.phase_accum_rad += (PI / walk_step_dur) * dt;
            if self.phase_accum_rad >= TWO_PI {
                self.phase_accum_rad -= TWO_PI;
            }
        }

        let mut swing_lift_m = 0.0_f32;
        let mut stance_vault_m = 0.0_f32;
        let mut sup_foot_pitch = 0.0_f32;
        let mut swg_foot_pitch = 0.0_f32;
        self.in_double_support = false;

        // Genuine disturbance that must escalate steady Walking into flat-sole ActiveCatchStep.
        let disturbance_escalate = walk.balance_enabled
            && (dcm.margin_breached
                || pitch_eff.abs() > gains.tilt_deadband_rad * 2.4_f32
                || roll_eff.abs() > gains.tilt_deadband_rad * 2.4_f32);
        // 4. Safe 3-Stage Stand <-> Crawl Transition & Authentic Military Low-Crawl Generator
        // Stage 1 (0.00 -> 0.35): Balanced deep squat over flat soles with active backbone pitch.
        // Stage 2 (0.35 -> 0.70): 4-point hands-down kneel transferring weight safely without falling.
        // Stage 3 (0.70 -> 1.00): Extend legs back & widen elbows into belly-low prone forearm support.
        // Reverse (1.00 -> 0.00): Exact inverse choreography back to relaxed straight-arm standing.
        if is_crawl_mode && !self.phase.is_crawl_phase() {
            self.phase = UvcPhase::CrawlSquat;
            self.phase_elapsed_sec = 0.0;
        }
        if self.phase.is_crawl_phase() {
            let blend_step = dt / CRAWL_TRANSITION_DURATION_SEC;
            if is_crawl_mode {
                self.crawl_blend = (self.crawl_blend + blend_step).min(1.0_f32);
            } else {
                self.crawl_blend = (self.crawl_blend - blend_step).max(0.0_f32);
            }

            let p = self.crawl_blend.clamp(0.0_f32, 1.0_f32);
            let gait_gate = smoothstep01((p - 0.85_f32) / 0.15_f32);
            let crawl_moving = is_crawl_mode && walk_vel_mag > 0.04_f32 && gait_gate > 0.05_f32;
            let crawl_freq = (walk.cadence_hz * 0.68_f32).clamp(0.52_f32, 1.65_f32);
            let dir_sign = if vx < -0.05_f32 { -1.0_f32 } else { 1.0_f32 };
            if crawl_moving {
                self.crawl_phase_rad +=
                    TWO_PI * crawl_freq * speed_norm.clamp(0.35_f32, 1.0_f32) * dt * dir_sign;
                while self.crawl_phase_rad >= TWO_PI {
                    self.crawl_phase_rad -= TWO_PI;
                }
                while self.crawl_phase_rad < 0.0_f32 {
                    self.crawl_phase_rad += TWO_PI;
                }
            }
            self.gait_phase_rad = self.crawl_phase_rad;

            // Exit cleanly to upright ReadyWatch once Stage 1 finishes rising back up
            if !is_crawl_mode && p <= 0.005_f32 {
                self.crawl_blend = 0.0;
                self.auto_h = target_h;
                self.dxi = 0.0;
                self.dyi = 0.0;
                self.dxis = 0.0;
                self.dyis = 0.0;
                self.sway = 0.0;
                self.waist_yaw = 0.0;
                self.sup_world_yaw = 0.0;
                self.swg_world_yaw = 0.0;
                self.phase = UvcPhase::ReadyWatch;
                self.phase_elapsed_sec = 0.0;
            } else {
                let active_phase = if p < CRAWL_STAGE1_END {
                    UvcPhase::CrawlSquat
                } else if p < CRAWL_STAGE2_END {
                    UvcPhase::CrawlKneel
                } else if p < 0.98_f32 {
                    UvcPhase::CrawlExtend
                } else {
                    UvcPhase::Crawling
                };
                self.phase = active_phase;

                // --- Pose 0: Upright relaxed stance (p = 0.00) ---
                let p0_l = solve_leg_ik(0.0, 0.0, target_h, 0.0, true, &self.geom);
                let p0_r = solve_leg_ik(0.0, 0.0, target_h, 0.0, false, &self.geom);

                // --- Pose 1: Stage 1 Deep Balanced Squat (p = 0.35) ---
                // Pelvis sits back (+0.048 m foot offset) while Backbone_1 pitches forward (+26 deg),
                // keeping CoM over flat soles and ankles comfortably within ±45 deg.
                let p1_l = solve_leg_ik(0.048_f32, 0.018_f32, self.geom.min_height, 0.0, true, &self.geom);
                let p1_r = solve_leg_ik(0.048_f32, 0.018_f32, self.geom.min_height, 0.0, false, &self.geom);
                let p1_waist_p = 0.46_f32;
                let p1_head_p = -0.35_f32;
                let p1_sh_p = -0.95_f32;
                let p1_sh_r = 0.14_f32;
                let p1_sh_y = 0.15_f32;
                let p1_el_p = -0.22_f32;

                // --- Pose 2: Stage 2 4-Point Hands-Down Kneel (p = 0.70) ---
                // Arms braced forward-down onto mat ahead of shoulders while knees lower gently
                // to the ground with toes tucked behind (zero free-fall).
                let p2_l = LegIkAngles {
                    hip_yaw: 0.0,
                    hip_roll: 0.12_f32,
                    hip_pitch: -1.15_f32,
                    knee_pitch: 1.75_f32,
                    ankle_pitch: 0.42_f32,
                    ankle_roll: 0.0,
                    toe_pitch: -0.45_f32,
                    clamped_h: self.geom.min_height,
                };
                let p2_r = LegIkAngles {
                    hip_yaw: 0.0,
                    hip_roll: -0.12_f32,
                    hip_pitch: -1.15_f32,
                    knee_pitch: 1.75_f32,
                    ankle_pitch: 0.42_f32,
                    ankle_roll: 0.0,
                    toe_pitch: -0.45_f32,
                    clamped_h: self.geom.min_height,
                };
                let p2_waist_p = 0.18_f32;
                let p2_head_p = -0.52_f32;
                let p2_sh_p = -1.25_f32;
                let p2_sh_r = 0.20_f32;
                let p2_sh_y = 0.25_f32;
                let p2_el_p = -0.18_f32;

                // --- Pose 3: Stage 3 Military Low-Crawl Base + Contralateral Frog-Kick Gait (p = 1.00) ---
                let act = if crawl_moving {
                    speed_norm.clamp(0.28_f32, 1.0_f32) * gait_gate
                } else {
                    0.0_f32
                };
                let s = sinf(self.crawl_phase_rad);
                let c = cosf(self.crawl_phase_rad);
                let l_drive = (1.0_f32 - 0.45_f32 * yaw_cmd).clamp(0.35_f32, 1.35_f32);
                let r_drive = (1.0_f32 + 0.45_f32 * yaw_cmd).clamp(0.35_f32, 1.35_f32);

                // Contralateral military low crawl:
                // s > 0: Right arm reaches forward & plants to pull; Left leg frog-kicks wide along floor
                // s < 0: Left arm reaches forward & plants to pull; Right leg frog-kicks wide along floor
                let r_reach = s.max(0.0_f32) * act * r_drive;
                let r_pull = (-s).max(0.0_f32) * act * r_drive;
                let l_reach = (-s).max(0.0_f32) * act * l_drive;
                let l_pull = s.max(0.0_f32) * act * l_drive;

                // Both shoulders use positive yaw (`l_shoulder_yaw` is `-Z`, `r_shoulder_yaw` is `+Z`)
                // so elbows flare wide on the mat while forearms angle inward-forward ahead of the chest.
                let p3_r_sh_p = -2.20_f32 - 0.52_f32 * r_reach + 0.55_f32 * r_pull;
                let p3_l_sh_p = -2.20_f32 - 0.52_f32 * l_reach + 0.55_f32 * l_pull;
                let p3_r_sh_r = -0.58_f32 + 0.16_f32 * r_reach - 0.20_f32 * r_pull + 0.10_f32 * vy * gait_gate;
                let p3_l_sh_r = 0.58_f32 - 0.16_f32 * l_reach + 0.20_f32 * l_pull + 0.10_f32 * vy * gait_gate;
                let p3_r_sh_y = (1.05_f32 - 0.20_f32 * r_reach + 0.20_f32 * r_pull).clamp(0.55_f32, 1.40_f32);
                let p3_l_sh_y = (1.05_f32 - 0.20_f32 * l_reach + 0.20_f32 * l_pull).clamp(0.55_f32, 1.40_f32);
                let p3_r_el_p = (-1.50_f32 + 0.55_f32 * r_reach - 0.35_f32 * r_pull).clamp(-2.10_f32, -0.65_f32);
                let p3_l_el_p = (-1.50_f32 + 0.55_f32 * l_reach - 0.35_f32 * l_pull).clamp(-2.10_f32, -0.65_f32);

                // Frog-kick leg cycle:
                // External hip yaw (`-0.28 -> -1.25` on both mirrored Z-axes) rotates each knee outward
                // so the double-gated knee folds horizontally flat along the floor rather than lifting up!
                let l_frog = (0.5_f32 + 0.5_f32 * s) * act * l_drive;
                let r_frog = (0.5_f32 - 0.5_f32 * s) * act * r_drive;
                let p3_l = LegIkAngles {
                    hip_yaw: (-0.28_f32 - 0.97_f32 * l_frog).clamp(-1.40_f32, 0.0_f32),
                    hip_roll: (0.18_f32 + 0.87_f32 * l_frog).clamp(0.0_f32, 1.25_f32),
                    hip_pitch: -0.05_f32 - 0.20_f32 * l_frog,
                    knee_pitch: (0.22_f32 + 1.48_f32 * l_frog).clamp(0.0_f32, 2.20_f32),
                    ankle_pitch: (0.40_f32 - 0.55_f32 * l_frog).clamp(-0.60_f32, 0.65_f32),
                    ankle_roll: -0.22_f32 * l_frog,
                    toe_pitch: -0.25_f32 - 0.30_f32 * l_frog,
                    clamped_h: self.geom.min_height,
                };
                let p3_r = LegIkAngles {
                    hip_yaw: (-0.28_f32 - 0.97_f32 * r_frog).clamp(-1.40_f32, 0.0_f32),
                    hip_roll: (-0.18_f32 - 0.87_f32 * r_frog).clamp(-1.25_f32, 0.0_f32),
                    hip_pitch: -0.05_f32 - 0.20_f32 * r_frog,
                    knee_pitch: (0.22_f32 + 1.48_f32 * r_frog).clamp(0.0_f32, 2.20_f32),
                    ankle_pitch: (0.40_f32 - 0.55_f32 * r_frog).clamp(-0.60_f32, 0.65_f32),
                    ankle_roll: 0.22_f32 * r_frog,
                    toe_pitch: -0.25_f32 - 0.30_f32 * r_frog,
                    clamped_h: self.geom.min_height,
                };
                let p3_waist_y = ((0.26_f32 * s * act) + 0.22_f32 * yaw_cmd * gait_gate)
                    .clamp(-0.42_f32, 0.42_f32);
                let p3_waist_p = -0.22_f32 + 0.05_f32 * c * act;
                let p3_waist_r = (0.24_f32 * s * act).clamp(-0.34_f32, 0.34_f32);
                let p3_head_p = -0.62_f32;
                let p3_head_y = (-0.35_f32 * p3_waist_y + 0.25_f32 * yaw_cmd * gait_gate)
                    .clamp(-0.55_f32, 0.55_f32);
                let p3_head_r = -0.50_f32 * p3_waist_r;

                // Piecewise smoothstep interpolation across the 3 safe mechanical stages
                let (
                    crawl_l_leg,
                    crawl_r_leg,
                    waist_yaw,
                    waist_pitch,
                    waist_roll,
                    target_l_sh_p,
                    target_l_sh_r,
                    target_l_sh_y,
                    target_r_sh_p,
                    target_r_sh_r,
                    target_r_sh_y,
                    target_l_el_p,
                    target_r_el_p,
                    head_yaw,
                    head_pitch,
                    head_roll,
                    hip_h,
                ) = if p < CRAWL_STAGE1_END {
                    let u = smoothstep01((p - 0.12_f32) / (CRAWL_STAGE1_END - 0.12_f32));
                    (
                        lerp_leg(p0_l, p1_l, u),
                        lerp_leg(p0_r, p1_r, u),
                        0.0_f32,
                        lerp_f32(0.0_f32, p1_waist_p, u),
                        0.0_f32,
                        lerp_f32(0.0_f32, p1_sh_p, u),
                        lerp_f32(REST_SHOULDER_CLEAR_RAD, p1_sh_r, u),
                        lerp_f32(0.0_f32, p1_sh_y, u),
                        lerp_f32(0.0_f32, p1_sh_p, u),
                        lerp_f32(-REST_SHOULDER_CLEAR_RAD, -p1_sh_r, u),
                        lerp_f32(0.0_f32, p1_sh_y, u),
                        lerp_f32(REST_ELBOW_FLEX_RAD, p1_el_p, u),
                        lerp_f32(REST_ELBOW_FLEX_RAD, p1_el_p, u),
                        0.0_f32,
                        lerp_f32(0.0_f32, p1_head_p, u),
                        0.0_f32,
                        lerp_f32(target_h, self.geom.min_height, u),
                    )
                } else if p < CRAWL_STAGE2_END {
                    let u = smoothstep01((p - CRAWL_STAGE1_END) / (CRAWL_STAGE2_END - CRAWL_STAGE1_END));
                    (
                        lerp_leg(p1_l, p2_l, u),
                        lerp_leg(p1_r, p2_r, u),
                        0.0_f32,
                        lerp_f32(p1_waist_p, p2_waist_p, u),
                        0.0_f32,
                        lerp_f32(p1_sh_p, p2_sh_p, u),
                        lerp_f32(p1_sh_r, p2_sh_r, u),
                        lerp_f32(p1_sh_y, p2_sh_y, u),
                        lerp_f32(p1_sh_p, p2_sh_p, u),
                        lerp_f32(-p1_sh_r, -p2_sh_r, u),
                        lerp_f32(p1_sh_y, p2_sh_y, u),
                        lerp_f32(p1_el_p, p2_el_p, u),
                        lerp_f32(p1_el_p, p2_el_p, u),
                        0.0_f32,
                        lerp_f32(p1_head_p, p2_head_p, u),
                        0.0_f32,
                        self.geom.min_height,
                    )
                } else {
                    let u = smoothstep01((p - CRAWL_STAGE2_END) / (1.0_f32 - CRAWL_STAGE2_END));
                    (
                        lerp_leg(p2_l, p3_l, u),
                        lerp_leg(p2_r, p3_r, u),
                        lerp_f32(0.0_f32, p3_waist_y, u),
                        lerp_f32(p2_waist_p, p3_waist_p, u),
                        lerp_f32(0.0_f32, p3_waist_r, u),
                        lerp_f32(p2_sh_p, p3_l_sh_p, u),
                        lerp_f32(p2_sh_r, p3_l_sh_r, u),
                        lerp_f32(p2_sh_y, p3_l_sh_y, u),
                        lerp_f32(p2_sh_p, p3_r_sh_p, u),
                        lerp_f32(-p2_sh_r, p3_r_sh_r, u),
                        lerp_f32(p2_sh_y, p3_r_sh_y, u),
                        lerp_f32(p2_el_p, p3_l_el_p, u),
                        lerp_f32(p2_el_p, p3_r_el_p, u),
                        lerp_f32(0.0_f32, p3_head_y, u),
                        lerp_f32(p2_head_p, p3_head_p, u),
                        lerp_f32(0.0_f32, p3_head_r, u),
                        self.geom.min_height,
                    )
                };

                let arm_alpha = (dt * 14.0_f32).clamp(0.0_f32, 1.0_f32);
                self.arm_l_sh_p += (target_l_sh_p - self.arm_l_sh_p) * arm_alpha;
                self.arm_l_sh_r += (target_l_sh_r - self.arm_l_sh_r) * arm_alpha;
                self.arm_l_sh_y += (target_l_sh_y - self.arm_l_sh_y) * arm_alpha;
                self.arm_r_sh_p += (target_r_sh_p - self.arm_r_sh_p) * arm_alpha;
                self.arm_r_sh_r += (target_r_sh_r - self.arm_r_sh_r) * arm_alpha;
                self.arm_r_sh_y += (target_r_sh_y - self.arm_r_sh_y) * arm_alpha;
                self.arm_l_el_p += (target_l_el_p - self.arm_l_el_p) * arm_alpha;
                self.arm_r_el_p += (target_r_el_p - self.arm_r_el_p) * arm_alpha;
                self.waist_yaw = waist_yaw;
                self.auto_h = hip_h;

                return UvcStepOutput {
                    left_leg: crawl_l_leg,
                    right_leg: crawl_r_leg,
                    waist_yaw,
                    waist_pitch,
                    waist_roll,
                    l_shoulder_pitch_delta: self.arm_l_sh_p,
                    l_shoulder_roll_delta: self.arm_l_sh_r,
                    l_shoulder_yaw_delta: self.arm_l_sh_y,
                    r_shoulder_pitch_delta: self.arm_r_sh_p,
                    r_shoulder_roll_delta: self.arm_r_sh_r,
                    r_shoulder_yaw_delta: self.arm_r_sh_y,
                    l_elbow_pitch_delta: self.arm_l_el_p,
                    r_elbow_pitch_delta: self.arm_r_el_p,
                    head_yaw,
                    head_pitch,
                    head_roll,
                    pitch_corr_rad: 0.0,
                    roll_corr_rad: 0.0,
                    gait_phase_rad: self.gait_phase_rad,
                    phase: active_phase,
                    support_foot: if s >= 0.0_f32 { 0 } else { 1 },
                    foot_dx_m: 0.0,
                    foot_dy_m: 0.0,
                    hip_height_m: hip_h,
                    in_fall_tuck: false,
                    fall_cutoff_ready: false,
                    fall_orientation: fall_orientation::UNKNOWN,
                    walk_active: crawl_moving,
                };
            }
        }

        // 4b. Advance upgraded UVC + Natural Walking state machine
        self.phase_elapsed_sec += dt;
        match self.phase {
            UvcPhase::Idle => {
                self.phase = UvcPhase::CrouchInit;
                self.phase_elapsed_sec = 0.0;
            }
            UvcPhase::CrouchInit => {
                // Smoothly adopt nominal athletic stance height
                let alpha = (dt * 12.0_f32).clamp(0.0_f32, 1.0_f32);
                self.auto_h += (target_h - self.auto_h) * alpha;
                if wants_walk && !disturbance_escalate {
                    self.enter_walking(raw_roll, vy);
                } else if tilt_trigger || wants_walk {
                    self.enter_catch_step(raw_roll, vy, wants_walk);
                } else if self.phase_elapsed_sec >= 0.08_f32 {
                    self.phase = UvcPhase::CalibrateImu;
                    self.phase_elapsed_sec = 0.0;
                    self.cal_sum_pitch = 0.0;
                    self.cal_sum_roll = 0.0;
                    self.cal_samples = 0;
                }
            }
            UvcPhase::CalibrateImu => {
                // Auto-zero IMU bias when quiet (matching ai2001 mode 720)
                if wants_walk && !disturbance_escalate {
                    self.enter_walking(raw_roll, vy);
                } else if tilt_trigger || wants_walk {
                    self.enter_catch_step(raw_roll, vy, wants_walk);
                } else {
                    if imu.pitch_rad.abs() < 0.12_f32
                        && imu.roll_rad.abs() < 0.12_f32
                        && imu.pitch_rate_rad_s.abs() < 0.25_f32
                        && imu.roll_rate_rad_s.abs() < 0.25_f32
                    {
                        self.cal_sum_pitch += imu.pitch_rad;
                        self.cal_sum_roll += imu.roll_rad;
                        self.cal_samples = self.cal_samples.saturating_add(1);
                    }
                    if self.phase_elapsed_sec >= 0.12_f32 {
                        if self.cal_samples >= 4 {
                            let inv = 1.0_f32 / (self.cal_samples as f32);
                            self.pitch_bias = (self.cal_sum_pitch * inv).clamp(-0.08_f32, 0.08_f32);
                            self.roll_bias = (self.cal_sum_roll * inv).clamp(-0.08_f32, 0.08_f32);
                        }
                        self.phase = UvcPhase::ReadyWatch;
                        self.phase_elapsed_sec = 0.0;
                    }
                }
            }
            UvcPhase::ReadyWatch => {
                // Smoothly slew-limit standing height/crouch while keeping both soles planted
                let max_dh = HEIGHT_SLEW_M_S * dt;
                self.auto_h += (target_h - self.auto_h).clamp(-max_dh, max_dh);
                let relax = (1.0_f32 - 8.0_f32 * dt).max(0.0_f32);
                self.dxi *= relax;
                self.dyi *= relax;
                self.dxis *= relax;
                self.dyis *= relax;
                self.bal_dxi *= relax;
                self.bal_dyi *= relax;
                self.sway *= relax;
                self.waist_yaw *= relax;
                self.sup_world_yaw *= relax;
                self.swg_world_yaw *= relax;

                // Slow zero-drift tracking when strictly stationary inside deadband
                if h_cmd.abs() < 0.05_f32
                    && raw_pitch.abs() < gains.tilt_deadband_rad * 0.5_f32
                    && raw_roll.abs() < gains.tilt_deadband_rad * 0.5_f32
                    && imu.pitch_rate_rad_s.abs() < 0.08_f32
                    && imu.roll_rate_rad_s.abs() < 0.08_f32
                {
                    let drift = (0.04_f32 * dt).clamp(0.0_f32, 0.005_f32);
                    self.pitch_bias =
                        (self.pitch_bias + raw_pitch * drift).clamp(-0.08_f32, 0.08_f32);
                    self.roll_bias = (self.roll_bias + raw_roll * drift).clamp(-0.08_f32, 0.08_f32);
                }

                if wants_walk && !disturbance_escalate {
                    self.enter_walking(raw_roll, vy);
                } else if tilt_trigger || wants_walk {
                    self.enter_catch_step(raw_roll, vy, wants_walk);
                }
            }
            UvcPhase::Walking => {
                // Escalate immediately to flat-sole ActiveCatchStep on a real shove or DCM breach.
                if disturbance_escalate {
                    self.phase = UvcPhase::ActiveCatchStep;
                    self.phase_elapsed_sec = 0.0;
                } else if !wants_walk {
                    // Operator released walk command -> settle cleanly back to ReadyWatch
                    self.phase = UvcPhase::PostStepSettle;
                    self.phase_elapsed_sec = 0.0;
                } else {
                    let phase_support = if self.phase_accum_rad >= PI {
                        1_u8
                    } else {
                        0_u8
                    };
                    if phase_support != self.support_foot {
                        // Seamless C0 handoff: landed swing foot becomes the new stance foot
                        // and trailing stance foot becomes the new swing foot.
                        let prev_sup_x = self.dxi;
                        let prev_swg_x = self.dxis;
                        let prev_sup_yaw = self.sup_world_yaw;
                        let prev_swg_yaw = self.swg_world_yaw;
                        self.support_foot = phase_support;
                        self.phase_elapsed_sec = 0.0;
                        self.bal_dxi *= 0.65_f32;
                        self.bal_dyi *= 0.65_f32;
                        self.stance_start_x = prev_swg_x.clamp(-self.gait.max_dx, self.gait.max_dx);
                        self.swing_start_x =
                            prev_sup_x.clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                        self.stance_start_yaw = prev_swg_yaw
                            .clamp(-MAX_TURN_STEP_HALF_RAD, MAX_TURN_STEP_HALF_RAD);
                        self.swing_start_yaw = prev_sup_yaw
                            .clamp(-MAX_TURN_STEP_HALF_RAD, MAX_TURN_STEP_HALF_RAD);
                    }
                    let progress = if self.support_foot == 0 {
                        (self.phase_accum_rad / PI).clamp(0.0_f32, 1.0_f32)
                    } else {
                        ((self.phase_accum_rad - PI) / PI).clamp(0.0_f32, 1.0_f32)
                    };
                    self.gait_phase_rad = self.phase_accum_rad;

                    // Keep spherical UVC balance + slew-limited stance height active during walk
                    let max_dh = HEIGHT_SLEW_M_S * dt;
                    self.auto_h += (target_h - self.auto_h).clamp(-max_dh, max_dh);
                    if walk.balance_enabled {
                        // Integrate spherical balance into additive (bal_dxi, bal_dyi) so the
                        // planted stance foot's backward ground sweep is preserved cleanly.
                        let saved_dxi = self.dxi;
                        let saved_dyi = self.dyi;
                        self.dxi = self.bal_dxi;
                        self.dyi = self.bal_dyi;
                        self.integrate_uvc_spherical(
                            pitch_eff,
                            roll_eff,
                            imu.pitch_rate_rad_s,
                            imu.roll_rate_rad_s,
                            gains,
                            tick_scale,
                            dt,
                        );
                        self.bal_dxi = self.dxi;
                        self.bal_dyi = self.dyi;
                        self.dxi = saved_dxi;
                        self.dyi = saved_dyi;
                    } else {
                        let relax = (1.0_f32 - 6.0_f32 * dt).max(0.0_f32);
                        self.bal_dxi *= relax;
                        self.bal_dyi *= relax;
                    }

                    // Double-support weight transfer (0..ds) -> Single-support swing & vault (ds..1).
                    // During double support (0 <= progress < ds), both planted feet keep their exact
                    // locked relative spacing and yaw (sweep_t == 0) while pelvic sway transfers CoG
                    // onto the incoming support foot — eliminating opposing ground shear!
                    let ds = self.gait.double_support_ratio.clamp(0.05_f32, 0.35_f32);
                    let sweep_t = if progress < ds {
                        0.0_f32
                    } else {
                        ((progress - ds) / (1.0_f32 - ds)).clamp(0.0_f32, 1.0_f32)
                    };

                    // 1. Stance foot continuous backward ground sweep (+stride_half -> -stride_half)
                    let stride_half_x = vx * self.gait.max_dx;
                    let stance_end_x = -stride_half_x;
                    let stance_sweep_x =
                        self.stance_start_x + (stance_end_x - self.stance_start_x) * progress;
                    self.dxi = (stance_sweep_x + self.bal_dxi)
                        .clamp(-self.gait.max_dx, self.gait.max_dx);

                    let lat_sign = if self.support_foot == 0 {
                        -1.0_f32
                    } else {
                        1.0_f32
                    };
                    let strafe_y = vy * lat_sign * self.gait.max_dy * 0.62_f32;
                    let stance_sweep_y = if strafe_y >= 0.0_f32 {
                        strafe_y * (1.0_f32 - sweep_t)
                    } else {
                        (-strafe_y) * sweep_t
                    };
                    self.dyi = (stance_sweep_y + self.bal_dyi).clamp(0.0_f32, self.gait.max_dy);

                    // 2. Step-synchronized whole-leg hip-yaw pivoting (+yaw_cmd = Turn Left / CCW)
                    // Locked during double support; unwinds cleanly over single support once trailing foot unloads.
                    let half_turn = yaw_cmd * MAX_TURN_STEP_HALF_RAD;
                    let stance_end_yaw = -half_turn;
                    self.sup_world_yaw = self.stance_start_yaw
                        + (stance_end_yaw - self.stance_start_yaw) * sweep_t;

                    // 3. Swing-foot landing target (commanded stride + authoritative DCM capture)
                    let swing_lat_sign = if (self.support_foot == 0) ^ self.z_up {
                        -1.0_f32
                    } else {
                        1.0_f32
                    };
                    let (land_x, land_y) = if capture_valid {
                        let lx = (0.45_f32 * stride_half_x + 0.55_f32 * capture_sag)
                            .clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                        let ly = (capture_lat * swing_lat_sign)
                            .clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy);
                        (lx, ly)
                    } else {
                        let swg_lat = -lat_sign;
                        let base_swg_y = (vy * swg_lat * self.gait.max_swing_dy * 0.62_f32).max(0.0_f32);
                        let dcm_swing_y = dcm.swing_dy_m * swing_lat_sign;
                        let lx = (stride_half_x + dcm.swing_dx_m)
                            .clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                        let ly = (base_swg_y + dcm_swing_y)
                            .clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy);
                        (lx, ly)
                    };

                    // Smooth lateral pelvic sway shifting weight onto the stance hip (peaks early to unload trailing foot)
                    let sway_amp =
                        self.gait.max_sway * 0.56_f32 * speed_norm.max(0.35_f32);
                    self.sway = sway_amp * sinf(PI * progress);

                    // Forward speed factor for natural heel-strike & toe-off pitch rolling (flat-footed in Crouch)
                    let fwd_scale = vx.clamp(-1.0_f32, 1.0_f32);
                    let heel_rad =
                        self.gait.heel_strike_rad.clamp(0.0_f32, 0.30_f32) * heel_mult * fwd_scale;
                    let toe_rad =
                        self.gait.toe_off_rad.clamp(0.0_f32, 0.35_f32) * toe_mult * fwd_scale;

                    let ds_shift_x = stance_sweep_x - self.stance_start_x;
                    let swing_liftoff_x = (self.swing_start_x
                        + (stance_end_x - self.stance_start_x) * ds)
                        .clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);

                    if progress < ds {
                        self.in_double_support = true;
                        let ds_t = (progress / ds).clamp(0.0_f32, 1.0_f32);
                        // Both soles stay grounded and co-translate together with zero relative shear
                        self.dxis = (self.swing_start_x + ds_shift_x)
                            .clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                        self.dyis = self.dyi.min(self.gait.max_swing_dy);
                        self.swg_world_yaw = self.swing_start_yaw;
                        // Lead stance sole rolls smoothly from heel-strike to flat ground
                        sup_foot_pitch = -heel_rad * (1.0_f32 - ds_t);
                        // Trailing foot initiates heel-off while its toe stays flat on the floor
                        swg_foot_pitch = toe_rad * ds_t;
                        swing_lift_m = 0.0_f32;
                        stance_vault_m = 0.0_f32;
                    } else {
                        self.in_double_support = false;
                        let s_p = sweep_t;
                        // Lift-first, advance-second, descend-vertically: let the knee clear the floor
                        // before sweeping forward, and finish horizontal advance before touchdown so the
                        // sole descends vertically with zero forward scuffing or late knee lag.
                        let horiz_p = ((s_p - 0.14_f32) / 0.74_f32).clamp(0.0_f32, 1.0_f32);
                        let swing_s = 0.5_f32 - 0.5_f32 * cosf(PI * horiz_p);
                        self.dxis = (swing_liftoff_x + (land_x - swing_liftoff_x) * swing_s)
                            .clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                        self.dyis = (self.dyi * (1.0_f32 - swing_s) + land_y * swing_s)
                            .clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy);
                        self.swg_world_yaw = self.swing_start_yaw
                            + (half_turn - self.swing_start_yaw) * swing_s;

                        // Smooth C1 raised-cosine clearance arch completing cleanly by s_p = 0.90 so
                        // finite-bandwidth knees finish extending right at the step boundary (flat touchdown).
                        let lift_u = (s_p / 0.90_f32).clamp(0.0_f32, 1.0_f32);
                        let lift_env = 0.5_f32 - 0.5_f32 * cosf(TWO_PI * lift_u);
                        swing_lift_m = (self.gait.max_foot_lift * step_h_scale * lift_env)
                            .min(self.gait.max_foot_lift);
                        // Gentle inverted-pendulum mid-stance hip rise (natural knee straightening)
                        let vault_s = sinf(PI * s_p).max(0.0_f32);
                        stance_vault_m =
                            self.gait.vertical_vault_m.clamp(0.0_f32, 0.015_f32)
                                * speed_norm
                                * vault_s;

                        // Swing sole immediately dorsiflexes out of toe-off so toe clears the floor cleanly
                        if s_p < 0.12_f32 {
                            let release_t = (s_p / 0.12_f32).clamp(0.0_f32, 1.0_f32);
                            swg_foot_pitch = toe_rad * (1.0_f32 - release_t);
                        } else {
                            let prep_t = ((s_p - 0.12_f32) / 0.88_f32).clamp(0.0_f32, 1.0_f32);
                            swg_foot_pitch = -heel_rad * prep_t;
                        }

                        // Stance sole stays flat through mid-stance, rolling onto forefoot late in stance
                        if s_p > 0.72_f32 {
                            let late_t = ((s_p - 0.72_f32) / 0.28_f32).clamp(0.0_f32, 1.0_f32);
                            sup_foot_pitch = 0.45_f32 * toe_rad * late_t;
                        } else {
                            sup_foot_pitch = 0.0_f32;
                        }
                    }

                    let anti_collide = self.dyi + self.dyis;
                    if anti_collide < 0.0_f32 {
                        self.dyis -= anti_collide;
                    }

                    // Counter-rotating waist yaw canceling swing-leg angular momentum + turn anticipation
                    let leg_swing_l = -cosf(self.phase_accum_rad);
                    let counter_twist = -0.14_f32 * speed_norm * leg_swing_l;
                    self.waist_yaw =
                        (counter_twist + yaw_cmd * 0.18_f32).clamp(-0.42_f32, 0.42_f32);
                    self.wk = (self.dxi.abs() * 0.33_f32).min(self.gait.max_dx * 0.33_f32);
                }
            }
            UvcPhase::ActiveCatchStep => {
                let progress = if walking_clock {
                    // The free-running phase clock drives support swaps: which
                    // half of the cycle the accumulator occupies is the stance
                    // foot, and progress is the position within that half.
                    let phase_support = if self.phase_accum_rad >= PI {
                        1_u8
                    } else {
                        0_u8
                    };
                    if phase_support != self.support_foot {
                        // Half-cycle boundary crossed -> continuous foot handoff (`counterCont`)
                        // plus soft touchdown knee-compliance absorption (`uvcSub`).
                        let prev_dxi = self.dxi;
                        let prev_dyi = self.dyi;
                        let prev_dxis = self.dxis;
                        let prev_dyis = self.dyis;
                        let step_delta = (prev_dxis - prev_dxi).abs() + (prev_dyis - prev_dyi).abs();
                        self.landing_dip_m =
                            (self.landing_dip_m + step_delta * 0.12_f32).min(0.014_f32);
                        self.support_foot = phase_support;
                        self.phase_elapsed_sec = 0.0;
                        self.dxi = prev_dxis.clamp(-self.gait.max_dx, self.gait.max_dx);
                        self.dyi = prev_dyis.clamp(0.0_f32, self.gait.max_dy);
                        self.dxis = prev_dxi.clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                        self.dyis = prev_dyi.clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy);
                        // Return seamlessly to natural Walking once the disturbance has cleared.
                        if wants_walk
                            && !dcm.margin_breached
                            && pitch_eff.abs() < gains.tilt_deadband_rad * 1.4_f32
                            && roll_eff.abs() < gains.tilt_deadband_rad * 1.4_f32
                        {
                            self.phase = UvcPhase::Walking;
                        }
                    }
                    let p = if self.support_foot == 0 {
                        self.phase_accum_rad / PI
                    } else {
                        (self.phase_accum_rad - PI) / PI
                    };
                    p.clamp(0.0_f32, 1.0_f32)
                } else {
                    (self.phase_elapsed_sec / step_dur).clamp(0.0_f32, 1.0_f32)
                };
                self.gait_phase_rad = if walking_clock {
                    self.phase_accum_rad
                } else if self.support_foot == 0 {
                    progress * PI
                } else {
                    PI + progress * PI
                };

                // Core ai2001 geometric spherical UVC projection with Capture-Point rate lead
                if walk.balance_enabled {
                    self.integrate_uvc_spherical(
                        pitch_eff,
                        roll_eff,
                        imu.pitch_rate_rad_s,
                        imu.roll_rate_rad_s,
                        gains,
                        tick_scale,
                        dt,
                    );
                }

                // Superpose commanded walking stride (`WalkCmd`) onto UVC foot landing target
                if wants_walk {
                    let target_walk_x = vx * self.gait.max_dx * 0.68_f32;
                    let lat_sign = if self.support_foot == 0 {
                        -1.0_f32
                    } else {
                        1.0_f32
                    };
                    let target_walk_y = (vy * lat_sign * self.gait.max_dy * 0.55_f32).max(0.0_f32);
                    let walk_blend = (dt * 7.5_f32).clamp(0.0_f32, 1.0_f32);
                    self.dxi = (self.dxi + (target_walk_x - self.dxi) * walk_blend)
                        .clamp(-self.gait.max_dx, self.gait.max_dx);
                    self.dyi = (self.dyi + (target_walk_y - self.dyi) * walk_blend)
                        .clamp(0.0_f32, self.gait.max_dy);
                }

                // Swing-foot landing ONLY. With a valid DCM channel the capture target
                // (ξ + K_v·(v_des − v_com)/ω) is authoritative; the legacy hint is a fallback.
                // `dxi`/`dyi` (stance hip) are never written here — UVC remains I-only.
                let swing_lat_sign = if (self.support_foot == 0) ^ self.z_up {
                    -1.0_f32
                } else {
                    1.0_f32
                };
                if capture_valid {
                    self.dxis = capture_sag.clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                    self.dyis = (capture_lat * swing_lat_sign)
                        .clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy);
                } else {
                    let dcm_swing_y = dcm.swing_dy_m * swing_lat_sign;
                    self.dxis = (-self.dxi + dcm.swing_dx_m)
                        .clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                    self.dyis = (self.dyi + dcm_swing_y)
                        .clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy);
                }
                let anti_collide = self.dyi + self.dyis;
                if anti_collide < 0.0_f32 {
                    self.dyis -= anti_collide;
                }

                // Swing foot clearance envelope (flat soles during catch-step for maximum grip)
                let lift_scale = if wants_walk {
                    step_h_scale
                } else {
                    let offset_norm = (sqrtf(self.dxi * self.dxi + self.dyi * self.dyi)
                        / self.gait.max_dx.max(0.001_f32))
                        .clamp(0.28_f32, 1.0_f32);
                    step_h_scale * offset_norm
                };
                let lift_s = sinf(PI * progress);
                swing_lift_m = self.gait.max_foot_lift * lift_scale * lift_s * lift_s;

                // Pelvis waist/hip yaw twist
                let wt_geom = 0.35_f32 * atan2f(self.dxi, self.dyi + self.geom.half_hip_spacing);
                self.waist_yaw = (wt_geom + yaw_cmd * 0.24_f32).clamp(-0.45_f32, 0.45_f32);
                self.wk = (self.dxi.abs() * 0.33_f32).min(self.gait.max_dx * 0.33_f32);

                // Standing catch-step enters double-support touchdown on final 15% of step
                // so landing capturability is evaluated against the full two-foot polygon.
                if !walking_clock && progress >= 0.85_f32 {
                    self.in_double_support = true;
                }

                // Step landing -> continuous support/swing foot handoff (`counterCont`)
                // with soft touchdown knee-compliance absorption (`uvcSub`).
                if progress >= 1.0_f32 && !walking_clock {
                    let prev_dxi = self.dxi;
                    let prev_dyi = self.dyi;
                    let prev_dxis = self.dxis;
                    let prev_dyis = self.dyis;
                    let step_delta = (prev_dxis - prev_dxi).abs() + (prev_dyis - prev_dyi).abs();
                    self.landing_dip_m =
                        (self.landing_dip_m + step_delta * 0.12_f32).min(0.014_f32);
                    self.support_foot ^= 1;
                    self.dxi = prev_dxis.clamp(-self.gait.max_dx, self.gait.max_dx);
                    self.dyi = prev_dyis.clamp(0.0_f32, self.gait.max_dy);
                    self.dxis = prev_dxi.clamp(-self.gait.max_swing_dx, self.gait.max_swing_dx);
                    self.dyis = prev_dyi.clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy);

                    if wants_walk && !disturbance_escalate {
                        self.phase = UvcPhase::Walking;
                        self.phase_elapsed_sec = 0.0;
                    } else if wants_walk
                        || (walk.balance_enabled
                            && (pitch_eff.abs() > STANDING_STEP_EXCESS_RAD * 0.7_f32
                                || roll_eff.abs() > STANDING_STEP_EXCESS_RAD * 0.7_f32
                                || dcm_step_trigger))
                    {
                        self.phase = UvcPhase::ActiveCatchStep;
                        self.phase_elapsed_sec = 0.0;
                    } else {
                        self.phase = UvcPhase::PostStepSettle;
                        self.phase_elapsed_sec = 0.0;
                    }
                }
            }
            UvcPhase::PostStepSettle => {
                // Settle planted recovery stance (`mode 750`, ~0.22 s) while unwinding CoP cleanly
                let max_dh = HEIGHT_SLEW_M_S * dt;
                self.auto_h += (target_h - self.auto_h).clamp(-max_dh, max_dh);
                let relax = (1.0_f32 - 5.0_f32 * dt).max(0.0_f32);
                self.dxi *= relax;
                self.dyi *= relax;
                self.dxis *= relax;
                self.dyis *= relax;
                self.bal_dxi *= relax;
                self.bal_dyi *= relax;
                self.sway *= relax;
                self.sup_world_yaw *= relax;
                self.swg_world_yaw *= relax;
                if wants_walk && !disturbance_escalate {
                    self.enter_walking(raw_roll, vy);
                } else if wants_walk || tilt_trigger {
                    self.enter_catch_step(raw_roll, vy, wants_walk);
                } else if self.phase_elapsed_sec >= 0.22_f32 {
                    let resid = sqrtf(0.5_f32 * self.dxi * self.dxi + self.dyi * self.dyi);
                    self.sway_max = (resid * 0.65_f32).min(self.gait.max_sway);
                    self.ret_start_dxi = self.dxi;
                    self.ret_start_dyi = self.dyi;
                    self.ret_start_dxis = self.dxis;
                    self.ret_start_dyis = self.dyis;
                    self.ret_start_h = self.auto_h;
                    self.ret_start_wt = self.waist_yaw;
                    self.phase = UvcPhase::ReturnToNeutral;
                    self.phase_elapsed_sec = 0.0;
                }
            }
            UvcPhase::ReturnToNeutral => {
                // Smoothly pull feet back under hips (`mode 760`, ~0.42 s)
                let ret_dur = 0.42_f32;
                let p = (self.phase_elapsed_sec / ret_dur).clamp(0.0_f32, 1.0_f32);
                let remain = 1.0_f32 - p;
                self.dxi = self.ret_start_dxi * remain;
                self.dyi = self.ret_start_dyi * remain;
                self.dxis = self.ret_start_dxis * remain;
                self.dyis = self.ret_start_dyis * remain;
                self.auto_h = self.ret_start_h + (target_h - self.ret_start_h) * p;
                self.waist_yaw = self.ret_start_wt * remain;
                self.sup_world_yaw *= (1.0_f32 - 6.0_f32 * dt).max(0.0_f32);
                self.swg_world_yaw *= (1.0_f32 - 6.0_f32 * dt).max(0.0_f32);
                self.sway = self.sway_max * sinf(PI * p);
                // Only lift the returning foot if there is meaningful residual foot displacement.
                let ret_mag = sqrtf(
                    self.ret_start_dxi * self.ret_start_dxi
                        + self.ret_start_dyi * self.ret_start_dyi
                        + self.ret_start_dxis * self.ret_start_dxis
                        + self.ret_start_dyis * self.ret_start_dyis,
                );
                let lift_factor = (ret_mag / 0.025_f32).clamp(0.0_f32, 1.0_f32);
                swing_lift_m = self.gait.max_foot_lift * 0.35_f32 * lift_factor * sinf(PI * p);

                if wants_walk && !disturbance_escalate {
                    self.enter_walking(raw_roll, vy);
                } else if wants_walk
                    || (walk.balance_enabled
                        && (pitch_eff.abs() > STANDING_STEP_EXCESS_RAD
                            || roll_eff.abs() > STANDING_STEP_EXCESS_RAD))
                {
                    self.enter_catch_step(raw_roll, vy, wants_walk);
                } else if p >= 1.0_f32 {
                    self.dxi = 0.0;
                    self.dyi = 0.0;
                    self.dxis = 0.0;
                    self.dyis = 0.0;
                    self.bal_dxi = 0.0;
                    self.bal_dyi = 0.0;
                    self.sway = 0.0;
                    self.waist_yaw = 0.0;
                    self.sup_world_yaw = 0.0;
                    self.swg_world_yaw = 0.0;
                    self.phase = UvcPhase::RecoverySettle;
                    self.phase_elapsed_sec = 0.0;
                }
            }
            UvcPhase::RecoverySettle => {
                // Final post-return stabilization dwell (`mode 770`, ~0.20 s)
                let alpha = (dt * 10.0_f32).clamp(0.0_f32, 1.0_f32);
                self.auto_h += (target_h - self.auto_h) * alpha;
                if wants_walk && !disturbance_escalate {
                    self.enter_walking(raw_roll, vy);
                } else if wants_walk || tilt_trigger {
                    self.enter_catch_step(raw_roll, vy, wants_walk);
                } else if self.phase_elapsed_sec >= 0.20_f32 {
                    self.phase = UvcPhase::ReadyWatch;
                    self.phase_elapsed_sec = 0.0;
                }
            }
            UvcPhase::FallTuck
            | UvcPhase::Crawling
            | UvcPhase::CrawlSquat
            | UvcPhase::CrawlKneel
            | UvcPhase::CrawlExtend => {}
        }

        // Telemetry always exposes the continuous accumulator while walking,
        // even across transitions, so phase never jumps between states.
        if walking_clock {
            self.gait_phase_rad = self.phase_accum_rad;
        }

        // 5. Solve Pitch-Aware 6-DoF Analytic Leg IK for support and swing legs
        // During deep double-gated-knee squats (`auto_h < nominal_height`), sit the pelvis back
        // over the heels (+foot x up to 48 mm) while actively pitching Backbone_1 (`waist_pitch`)
        // forward up to +25 deg — keeping ankles within ±45 deg and CoM centered over flat soles.
        let squat_depth = if self.phase == UvcPhase::ActiveCatchStep {
            0.0_f32
        } else {
            ((self.geom.nominal_height - self.auto_h).max(0.0_f32) / height_span)
                .clamp(0.0_f32, 1.0_f32)
        };
        let squat_eff = ((squat_depth - 0.16_f32) / 0.84_f32).clamp(0.0_f32, 1.0_f32);
        let stance_width_add = mode_stance_width_add.max(0.016_f32 * squat_eff);
        let crouch_com_offset_x = 0.048_f32 * squat_eff;
        let sup_x = self.dxi + crouch_com_offset_x;
        let sup_y = (self.dyi + stance_width_add - self.sway).max(0.0_f32);
        let sup_h = (self.auto_h + stance_vault_m).clamp(self.geom.min_height, tall_h);

        let swg_x = self.dxis + crouch_com_offset_x;
        let swg_y = (self.dyis + stance_width_add + self.sway)
            .clamp(-self.gait.max_swing_dy, self.gait.max_swing_dy + stance_width_add);
        let swg_h = (self.auto_h - swing_lift_m).clamp(self.geom.min_height * 0.85_f32, tall_h);

        // Convert world-frame leg yaw (`+` = CCW / Left) into each actuator's URDF axis polarity
        // (`r_hip_yaw` is `+Z`; `l_hip_yaw` is `-Z` on Rocky Mk1, handled via `l_hip_yaw_sign`).
        let (left_world_yaw, right_world_yaw) = if self.support_foot == 1 {
            (self.sup_world_yaw, self.swg_world_yaw)
        } else {
            (self.swg_world_yaw, self.sup_world_yaw)
        };
        let left_hip_yaw = left_world_yaw * self.l_hip_yaw_sign;
        let right_hip_yaw = right_world_yaw;

        let (mut left_leg, mut right_leg) = if self.support_foot == 1 {
            // Left is support, Right is swing
            (
                solve_leg_ik_with_foot_pitch(
                    sup_x,
                    sup_y,
                    sup_h,
                    left_hip_yaw,
                    sup_foot_pitch,
                    true,
                    &self.geom,
                ),
                solve_leg_ik_with_foot_pitch(
                    swg_x,
                    swg_y,
                    swg_h,
                    right_hip_yaw,
                    swg_foot_pitch,
                    false,
                    &self.geom,
                ),
            )
        } else {
            // Right is support, Left is swing
            (
                solve_leg_ik_with_foot_pitch(
                    swg_x,
                    swg_y,
                    swg_h,
                    left_hip_yaw,
                    swg_foot_pitch,
                    true,
                    &self.geom,
                ),
                solve_leg_ik_with_foot_pitch(
                    sup_x,
                    sup_y,
                    sup_h,
                    right_hip_yaw,
                    sup_foot_pitch,
                    false,
                    &self.geom,
                ),
            )
        };

        // 6. Direct ankle gyro rate damping + quiet planted-stance stabilization
        let mut pitch_corr = 0.0_f32;
        let mut roll_corr = 0.0_f32;
        if walk.balance_enabled {
            let damp_p = (-gains.gyro_damp_pitch * imu.pitch_rate_rad_s - 1.15_f32 * raw_pitch)
                .clamp(-0.35_f32, 0.35_f32);
            let damp_r = (-gains.gyro_damp_roll * imu.roll_rate_rad_s - 1.15_f32 * raw_roll)
                .clamp(-0.30_f32, 0.30_f32);

            left_leg.ankle_pitch += damp_p;
            right_leg.ankle_pitch += damp_p;
            left_leg.ankle_roll += damp_r;
            right_leg.ankle_roll += damp_r;

            pitch_corr = damp_p;
            roll_corr = damp_r;
        }

        // Flat-to-ground actuated toe kinematics:
        // Keep grounded toe segments flush against the arena floor (`foot_pitch + toe_pitch == 0`)
        // during flat stance and heel-off roll, with strictly zero artificial toe curl.
        let sup_toe = -sup_foot_pitch.max(0.0_f32);
        let swg_toe = if self.in_double_support {
            -swg_foot_pitch.max(0.0_f32)
        } else {
            0.0_f32
        };
        if self.support_foot == 1 {
            left_leg.toe_pitch = sup_toe;
            right_leg.toe_pitch = swg_toe;
        } else {
            right_leg.toe_pitch = sup_toe;
            left_leg.toe_pitch = swg_toe;
        }

        // Active Backbone (`Backbone_1 -> Chest_1`) flexion + Tier-2 balance assist:
        // - Deep squat: counter-pitches chest forward up to +20 deg (+0.34 rad) over flat soles,
        //   balancing rearward pelvis + forward-shifted thighs/knees right over the midfoot CoM.
        // - Speed-adaptive jog (>65% stick): adds athletic forward trunk lean up to +9 deg (+0.16 rad).
        let backbone_squat_pitch = 0.34_f32 * squat_eff;
        let jog_waist_pitch = 0.16_f32 * jog_blend;
        let active_backbone_pitch = backbone_squat_pitch.max(jog_waist_pitch);
        let waist_pitch = (self.gait.waist_balance_gain * pitch_corr + active_backbone_pitch)
            .clamp(-0.48_f32, 0.48_f32);
        let sway_norm = (self.sway / self.gait.max_sway.max(0.01_f32)).clamp(-1.0_f32, 1.0_f32);
        let waist_roll = (self.gait.waist_balance_gain * roll_corr
            + 0.08_f32 * squat_eff * sway_norm)
            .clamp(-0.35_f32, 0.35_f32);

        // 7. Realistic Human Double-Pendulum Arm Kinematics
        // - Standing still upright: stretched completely straight (`elbow == 0.0`), relaxed down at sides
        // - Deep Squat: subtle forward counterweight reach proportional to `squat_eff`
        // - Walk -> Jog (>65% speed): smooth contralateral double-pendulum arm swing ramping into
        //   athletic bent-elbow pumping stride
        let arm_gain = (gains.arm_assist * self.gait.arm_swing_gain).clamp(0.0_f32, 3.0_f32);
        let (arm_pitch_err, arm_roll_err) =
            apply_radial_deadband(raw_pitch, raw_roll, ARM_BALANCE_DEADBAND_RAD);
        let catch_spread = if self.phase == UvcPhase::ActiveCatchStep {
            let lat_ratio =
                (self.dyis.abs() / self.gait.max_swing_dy.max(0.01_f32)).clamp(0.0_f32, 1.0_f32);
            0.22_f32 * lat_ratio
        } else {
            0.0_f32
        };
        let squat_clear_add = 0.07_f32 * squat_eff;
        let spread = REST_SHOULDER_CLEAR_RAD
            + squat_clear_add
            + arm_gain * (catch_spread + 0.28_f32 * arm_roll_err.abs());
        let sag_balance = arm_gain * (0.35_f32 * arm_pitch_err);

        let fwd_vel = if self.phase == UvcPhase::Walking {
            vx.clamp(-1.0_f32, 1.0_f32)
        } else {
            0.0_f32
        };
        let fwd_walk_mag = fwd_vel.abs();
        let mode_arm_scale = match mode {
            LocomotionMode::Crouch => 0.55_f32,
            LocomotionMode::Walk | LocomotionMode::Crawl => 1.0_f32 + 0.50_f32 * jog_blend,
        };
        let leg_swing_l = -cosf(self.gait_phase_rad);
        let arm_swing_amp =
            0.34_f32 * self.gait.arm_swing_gain.clamp(0.0_f32, 2.0_f32) * mode_arm_scale * fwd_vel;
        let l_arm_swing = arm_swing_amp * leg_swing_l;
        let r_arm_swing = -arm_swing_amp * leg_swing_l;

        // Forearm double-pendulum lags shoulder by ~0.42 rad (~24 deg):
        // completely straight at idle (`0.0`), gently flexing on forward swing during walk,
        // and smoothly entering athletic bent-elbow pump above 65% speed (`jog_blend`).
        let dir_sign = if fwd_vel >= 0.0_f32 { 1.0_f32 } else { -1.0_f32 };
        let lag_wave = -cosf(self.gait_phase_rad - 0.42_f32) * dir_sign;
        let l_fwd_phase = (-lag_wave).max(0.0_f32);
        let r_fwd_phase = lag_wave.max(0.0_f32);
        let walk_elbow_base = -0.06_f32 * fwd_walk_mag - 0.49_f32 * jog_blend;
        let squat_elbow_base = -0.22_f32 * squat_eff;
        let base_elbow = if mode == LocomotionMode::Crouch {
            squat_elbow_base
        } else {
            walk_elbow_base.min(squat_elbow_base)
        };
        let elbow_amp = match mode {
            LocomotionMode::Crouch => 0.22_f32,
            LocomotionMode::Walk | LocomotionMode::Crawl => 0.42_f32 + 0.10_f32 * jog_blend,
        } * (self.gait.elbow_swing_gain / 0.45_f32).clamp(0.0_f32, 1.5_f32)
            * fwd_walk_mag;

        let squat_arm_counterweight = -0.18_f32 * squat_eff;
        let target_l_sh_p = squat_arm_counterweight - sag_balance + l_arm_swing;
        let target_r_sh_p = squat_arm_counterweight - sag_balance + r_arm_swing;
        let target_l_sh_r = spread;
        let target_r_sh_r = -spread;
        let target_l_sh_y = -0.10_f32 * fwd_walk_mag * l_fwd_phase;
        let target_r_sh_y = 0.10_f32 * fwd_walk_mag * r_fwd_phase;
        let target_l_el_p = (base_elbow - elbow_amp * l_fwd_phase).clamp(-1.45_f32, 0.0_f32);
        let target_r_el_p = (base_elbow - elbow_amp * r_fwd_phase).clamp(-1.45_f32, 0.0_f32);

        let arm_alpha = (dt * 12.0_f32).clamp(0.0_f32, 1.0_f32);
        self.arm_l_sh_p += (target_l_sh_p - self.arm_l_sh_p) * arm_alpha;
        self.arm_l_sh_r += (target_l_sh_r - self.arm_l_sh_r) * arm_alpha;
        self.arm_l_sh_y += (target_l_sh_y - self.arm_l_sh_y) * arm_alpha;
        self.arm_r_sh_p += (target_r_sh_p - self.arm_r_sh_p) * arm_alpha;
        self.arm_r_sh_r += (target_r_sh_r - self.arm_r_sh_r) * arm_alpha;
        self.arm_r_sh_y += (target_r_sh_y - self.arm_r_sh_y) * arm_alpha;
        self.arm_l_el_p += (target_l_el_p - self.arm_l_el_p) * arm_alpha;
        self.arm_r_el_p += (target_r_el_p - self.arm_r_el_p) * arm_alpha;

        // 8. Active Head Gaze Stabilization (level horizon against IMU tilt + backbone squat counter-pitch + turn look-ahead)
        let hg = self.gait.head_stabilize_gain.clamp(0.0_f32, 1.0_f32);
        let imu_head_pitch = if walk.balance_enabled {
            -hg * raw_pitch
        } else {
            0.0_f32
        };
        let head_pitch = (imu_head_pitch - 0.78_f32 * active_backbone_pitch).clamp(-0.68_f32, 0.42_f32);
        let head_roll = if walk.balance_enabled {
            (-hg * raw_roll).clamp(-0.30_f32, 0.30_f32)
        } else {
            0.0_f32
        };
        let head_yaw = (-hg * self.waist_yaw + 0.22_f32 * yaw_cmd * hg).clamp(-0.55_f32, 0.55_f32);

        UvcStepOutput {
            left_leg,
            right_leg,
            waist_yaw: self.waist_yaw,
            waist_pitch,
            waist_roll,
            l_shoulder_pitch_delta: self.arm_l_sh_p,
            l_shoulder_roll_delta: self.arm_l_sh_r,
            l_shoulder_yaw_delta: self.arm_l_sh_y,
            r_shoulder_pitch_delta: self.arm_r_sh_p,
            r_shoulder_roll_delta: self.arm_r_sh_r,
            r_shoulder_yaw_delta: self.arm_r_sh_y,
            l_elbow_pitch_delta: self.arm_l_el_p,
            r_elbow_pitch_delta: self.arm_r_el_p,
            head_yaw,
            head_pitch,
            head_roll,
            pitch_corr_rad: pitch_corr,
            roll_corr_rad: roll_corr,
            gait_phase_rad: self.gait_phase_rad,
            phase: self.phase,
            support_foot: self.support_foot,
            foot_dx_m: self.dxi,
            foot_dy_m: self.signed_dy(),
            hip_height_m: sup_h,
            in_fall_tuck: false,
            fall_cutoff_ready: false,
            fall_orientation: fall_orientation::UNKNOWN,
            walk_active: wants_walk || self.phase == UvcPhase::Walking,
        }
    }

    fn enter_walking(&mut self, raw_roll: f32, vy: f32) {
        if vy.abs() > 0.05_f32 {
            self.support_foot = if vy > 0.0_f32 { 1 } else { 0 };
        } else if raw_roll.abs() > 0.01_f32 {
            self.support_foot = if raw_roll >= 0.0_f32 { 0 } else { 1 };
        }
        self.phase = UvcPhase::Walking;
        self.phase_elapsed_sec = 0.0;
        self.in_double_support = true;
        self.phase_accum_rad = if self.support_foot == 0 { 0.0_f32 } else { PI };
        self.stance_start_x = self.dxi;
        self.swing_start_x = self.dxis;
        self.stance_start_yaw = self.sup_world_yaw;
        self.swing_start_yaw = self.swg_world_yaw;
        self.bal_dxi = 0.0;
        self.bal_dyi = 0.0;
    }

    fn enter_catch_step(&mut self, raw_roll: f32, vy: f32, wants_walk: bool) {
        if raw_roll.abs() > 0.01_f32 {
            // Lean right (+roll) -> Right foot (0) catches outward right; Lean left (-roll) -> Left foot (1)
            self.support_foot = if raw_roll >= 0.0_f32 { 0 } else { 1 };
        } else if wants_walk && vy.abs() > 0.05_f32 {
            self.support_foot = if vy > 0.0_f32 { 1 } else { 0 };
        }
        self.phase = UvcPhase::ActiveCatchStep;
        self.phase_elapsed_sec = 0.0;
        self.in_double_support = false;
        self.phase_accum_rad = if self.support_foot == 0 { 0.0_f32 } else { PI };
    }

    /// Core ai2001 spherical-projection UVC integration (`uvc()` in `main.c`) with
    /// Capture-Point rate lead (LIPM phase-plane damping): `theta + k * theta_dot`.
    /// The rate lead arrests torso angular momentum so repeated catch-step support
    /// swaps cannot accumulate a growing lean; the ankle P-term handles high-frequency
    /// damping separately and DCM modulates the swing foot only.
    #[allow(clippy::too_many_arguments)]
    fn integrate_uvc_spherical(
        &mut self,
        pitch_eff: f32,
        roll_eff: f32,
        pitch_rate: f32,
        roll_rate: f32,
        gains: BalanceGains,
        tick_scale: f32,
        dt: f32,
    ) {
        let g_p = gains.uvc_gain_pitch.clamp(0.0_f32, 1.5_f32);
        let g_r = gains.uvc_gain_roll.clamp(0.0_f32, 1.5_f32);

        // Centering bleed prevents integrator windup and creates a smooth Capture-Point lag
        let bleed = (1.0_f32 - 4.5_f32 * dt).clamp(0.70_f32, 1.0_f32);
        self.dxi *= bleed;
        self.dyi *= bleed;

        // Capture-Point lead: arrests torso angular momentum without sagittal overshoot
        let pitch_lead = pitch_eff + 0.30_f32 * pitch_rate;
        let roll_lead = roll_eff + 0.26_f32 * roll_rate;

        // Positive roll_t grows `dyi` outward on the active support foot
        let signed_roll = if self.support_foot == 0 {
            roll_lead
        } else {
            -roll_lead
        };
        // Normalized to 10 ms ai2001 tick so BalanceGains::default() gives deadbeat CoP tracking
        let roll_t = (g_r * 0.28_f32 * signed_roll * tick_scale).clamp(-0.14_f32, 0.14_f32);
        let pitch_t = (g_p * 0.28_f32 * pitch_lead * tick_scale).clamp(-0.14_f32, 0.14_f32);

        // Lateral spherical projection: rotate (dyi - sway, auto_h) by roll_t
        let h_safe = self.auto_h.max(self.geom.min_height);
        let k_lat = atan2f(self.dyi - self.sway, h_safe);
        let cos_k_lat = cosf(k_lat).max(0.25_f32);
        let kl_lat = h_safe / cos_k_lat;
        let ks_lat = (k_lat + roll_t).clamp(-0.75_f32, 0.75_f32);
        self.dyi = (kl_lat * sinf(ks_lat) + self.sway).clamp(0.0_f32, self.gait.max_dy);
        let h_after_lat = (kl_lat * cosf(ks_lat)).max(self.geom.min_height);

        // Sagittal spherical projection: rotate (dxi, auto_h) by pitch_t
        let k_sag = atan2f(self.dxi, h_after_lat);
        let cos_k_sag = cosf(k_sag).max(0.25_f32);
        let kl_sag = h_after_lat / cos_k_sag;
        let ks_sag = (k_sag + pitch_t).clamp(-0.75_f32, 0.75_f32);
        self.dxi = (kl_sag * sinf(ks_sag)).clamp(-self.gait.max_dx, self.gait.max_dx);
        self.auto_h = (kl_sag * cosf(ks_sag)).clamp(self.geom.min_height, self.tall_height());
    }

    #[inline]
    fn signed_dy(&self) -> f32 {
        if self.support_foot == 0 {
            self.dyi
        } else {
            -self.dyi
        }
    }
}

/// Applies ai2001 radial deadband (`fw = sqrt(pitch^2 + roll^2) > deadband`).
#[inline]
pub fn apply_radial_deadband(pitch: f32, roll: f32, deadband: f32) -> (f32, f32) {
    let mag = sqrtf(pitch * pitch + roll * roll);
    if mag > deadband && mag > 1e-6_f32 {
        let scale = (mag - deadband) / mag;
        (pitch * scale, roll * scale)
    } else {
        (0.0_f32, 0.0_f32)
    }
}

/// Safe tall-stance vertical height ceiling enforcing a 1 mm anti-knee-lock margin
/// below full straight-leg extension.
#[inline]
pub fn tall_height_for_geom(geom: &LegGeometry) -> f32 {
    let anti_lock_h = (geom.thigh_len + geom.shin_len + geom.hip_ankle_offset - 0.001_f32)
        .min(geom.max_reach + geom.hip_ankle_offset);
    anti_lock_h.max(geom.nominal_height)
}

/// Commanded height delta in millimeters relative to nominal stance crouch for Rocky Mk1,
/// shared as a single source of truth between the control kernel and the Left Stick HUD readout.
pub fn humanoid_height_delta_mm(stance_crouch: f32, height_offset: f32) -> f32 {
    let geom = LegGeometry::humanoid();
    let tall_h = tall_height_for_geom(&geom);
    let crouch = if stance_crouch.is_finite() {
        stance_crouch.clamp(0.0_f32, 1.0_f32)
    } else {
        0.0_f32
    };
    let base_h = (geom.nominal_height
        - crouch * (geom.nominal_height - geom.min_height) * 0.20_f32)
        .clamp(geom.min_height, tall_h);
    let h_cmd = if height_offset.is_finite() {
        height_offset.clamp(-1.0_f32, 1.0_f32)
    } else {
        0.0_f32
    };
    if h_cmd >= 0.0_f32 {
        h_cmd * (tall_h - base_h) * 1000.0_f32
    } else {
        h_cmd * (base_h - geom.min_height) * 1000.0_f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Undisturbed gait-clock increment under the P3 law `π/step_dur · dt`.
    /// For cadences whose nominal half-cycle is inside `[0.16, 0.45]` this is
    /// exactly the historic `2π·cadence·dt` increment.
    fn nominal_walk_phase_inc(cadence: f32, dt: f32) -> f32 {
        (PI / (0.5_f32 / cadence).clamp(STEP_DUR_MIN_SEC, STEP_DUR_MAX_SEC)) * dt
    }

    fn test_biped_geom() -> LegGeometry {
        LegGeometry {
            thigh_len: 0.32,
            shin_len: 0.32,
            hip_ankle_offset: 0.06,
            half_hip_spacing: 0.095,
            nominal_height: 0.62,
            min_height: 0.46,
            max_reach: 0.635,
            max_dx: 0.16,
            max_dy: 0.15,
            max_swing_dx: 0.22,
            max_swing_dy: 0.22,
            max_foot_lift: 0.095,
            max_sway: 0.075,
        }
    }

    #[test]
    fn analytic_6dof_leg_ik_keeps_sole_strictly_parallel_on_khr_and_rocky() {
        for geom in [LegGeometry::khr_3hv(), LegGeometry::humanoid(), test_biped_geom()] {
            let xs = [
                -geom.max_dx,
                -geom.max_dx * 0.4,
                0.0,
                geom.max_dx * 0.5,
                geom.max_dx,
            ];
            let ys = [0.0, geom.max_dy * 0.5, geom.max_dy];
            let hs = [
                geom.min_height,
                (geom.min_height + geom.nominal_height) * 0.5,
                geom.nominal_height,
            ];
            for &x in &xs {
                for &y in &ys {
                    for &h in &hs {
                        for is_left in [true, false] {
                            let ik = solve_leg_ik(x, y, h, 0.12, is_left, &geom);
                            let pitch_sum = ik.hip_pitch + ik.knee_pitch + ik.ankle_pitch;
                            let roll_sum = ik.hip_roll + ik.ankle_roll;
                            assert!(
                                pitch_sum.abs() < 1e-4,
                                "sole pitch must stay parallel (sum={pitch_sum})"
                            );
                            assert!(
                                roll_sum.abs() < 1e-4,
                                "sole roll must stay flat (sum={roll_sum})"
                            );
                            assert!(ik.knee_pitch >= 0.0, "knee must never hyperextend");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn bias_compensated_attitude_subtracts_calibrated_bias() {
        let ctrl = UvcController::new(test_biped_geom());
        assert_eq!(ctrl.pitch_bias(), 0.0);
        assert_eq!(ctrl.roll_bias(), 0.0);
        let imu = ImuState {
            pitch_rad: 0.06,
            roll_rad: -0.04,
            ..Default::default()
        };
        assert_eq!(ctrl.bias_compensated_attitude(&imu), (0.06, -0.04));
    }

    #[test]
    fn radial_deadband_suppresses_small_imu_noise_and_passes_shoves() {
        let (p0, r0) = apply_radial_deadband(0.02, 0.02, 0.033);
        assert_eq!(p0, 0.0);
        assert_eq!(r0, 0.0);

        let (p1, r1) = apply_radial_deadband(0.10, 0.0, 0.033);
        assert!((p1 - 0.067).abs() < 1e-4);
        assert_eq!(r1, 0.0);
    }

    #[test]
    fn uvc_projects_foot_forward_under_forward_lean_and_triggers_fall_tuck() {
        let mut ctrl = UvcController::new(test_biped_geom());
        let gains = BalanceGains::default();
        let walk = WalkCmd::default();

        // Lean forward ~12 deg -> must enter ActiveCatchStep and step foot forward (+dxi)
        let imu_lean = ImuState {
            available: true,
            pitch_rad: 0.21,
            roll_rad: 0.09,
            yaw_rad: 0.0,
            pitch_rate_rad_s: 0.8,
            roll_rate_rad_s: 0.3,
            yaw_rate_rad_s: 0.0,
            gravity: [0.0, -9.81, 0.0],
        };
        let mut out = ctrl.step(0.005, imu_lean, walk, gains);
        for _ in 0..20 {
            out = ctrl.step(0.005, imu_lean, walk, gains);
        }
        assert_eq!(out.phase, UvcPhase::ActiveCatchStep);
        assert!(
            out.foot_dx_m > 0.02,
            "foot must project forward under forward lean"
        );
        assert!(
            out.foot_dy_m > 0.005,
            "right foot must project right under +roll lean"
        );
        assert!(!out.in_fall_tuck);

        // Exceed fall cutoff -> enters protective FallTuck for 40 ms before cutoff ready
        let imu_fall = ImuState {
            available: true,
            pitch_rad: 0.85,
            roll_rad: 0.0,
            yaw_rad: 0.0,
            pitch_rate_rad_s: 2.0,
            roll_rate_rad_s: 0.0,
            yaw_rate_rad_s: 0.0,
            gravity: [0.0, -9.81, 0.0],
        };
        let tuck0 = ctrl.step(0.01, imu_fall, walk, gains);
        assert_eq!(tuck0.phase, UvcPhase::FallTuck);
        assert!(tuck0.in_fall_tuck);
        assert!(!tuck0.fall_cutoff_ready);

        let mut tuck_end = tuck0;
        for _ in 0..6 {
            tuck_end = ctrl.step(0.01, imu_fall, walk, gains);
        }
        assert!(
            tuck_end.fall_cutoff_ready,
            "cutoff must fire after 40 ms tuck"
        );
    }

    /// Group 1 (P3): phase advances by exactly one fixed-dt increment every
    /// tick while walking, including across 2π wraps and support swaps. With
    /// no capture telemetry the Khadiv law falls back to nominal cadence.
    #[test]
    fn walking_gait_phase_advances_continuously() {
        let mut ctrl = UvcController::new(test_biped_geom());
        let dt = 0.005_f32;
        let cadence = 1.55_f32;
        let walk = WalkCmd {
            walk_enabled: true,
            vx: 0.5,
            cadence_hz: cadence,
            ..Default::default()
        };
        let imu = ImuState {
            available: true,
            ..Default::default()
        };
        let gains = BalanceGains::default();
        let expected_inc = nominal_walk_phase_inc(cadence, dt);
        assert!(
            (expected_inc - 2.0_f32 * PI * cadence * dt).abs() < 1e-6_f32,
            "undisturbed cadence must still advance at 2π·cadence·dt"
        );
        let mut prev: Option<f32> = None;
        let mut wraps = 0;
        for _ in 0..400 {
            let out = ctrl.step(dt, imu, walk, gains);
            assert!(out.walk_active);
            assert!(out.gait_phase_rad >= 0.0_f32 && out.gait_phase_rad < 2.0_f32 * PI);
            if let Some(p) = prev {
                let mut delta = out.gait_phase_rad - p;
                if delta < 0.0_f32 {
                    delta += 2.0_f32 * PI;
                    wraps += 1;
                }
                assert!(
                    (delta - expected_inc).abs() < 1e-4_f32,
                    "phase must advance by exactly one increment (delta={delta}, expected={expected_inc})"
                );
            }
            prev = Some(out.gait_phase_rad);
        }
        assert!(wraps > 0, "2 s at 1.55 Hz must wrap the accumulator");
    }

    /// Group 1 (P2): the accumulator half-cycle selects the support foot with
    /// a π offset, and support alternates as the clock crosses each boundary.
    #[test]
    fn support_foot_is_pi_offset_from_walking_phase() {
        let mut ctrl = UvcController::new(test_biped_geom());
        let dt = 0.005_f32;
        let walk = WalkCmd {
            walk_enabled: true,
            vx: 0.4,
            cadence_hz: 1.55,
            ..Default::default()
        };
        let imu = ImuState {
            available: true,
            ..Default::default()
        };
        let gains = BalanceGains::default();
        let mut swaps = 0;
        let mut prev_support = None;
        for _ in 0..400 {
            let out = ctrl.step(dt, imu, walk, gains);
            if matches!(out.phase, UvcPhase::Walking | UvcPhase::ActiveCatchStep) {
                if out.support_foot == 0 {
                    assert!(
                        out.gait_phase_rad < PI + 1e-4_f32,
                        "right support must occupy the [0, π) half, got {}",
                        out.gait_phase_rad
                    );
                } else {
                    assert!(
                        out.gait_phase_rad >= PI - 1e-4_f32,
                        "left support must occupy the [π, 2π) half, got {}",
                        out.gait_phase_rad
                    );
                }
                if let Some(p) = prev_support {
                    if p != out.support_foot {
                        swaps += 1;
                    }
                }
                prev_support = Some(out.support_foot);
            }
        }
        assert!(
            swaps >= 4,
            "support must alternate repeatedly at π offsets, got {swaps} swaps"
        );
    }

    /// P3: with `walk_enabled`, a capture-point breach shortens the gait
    /// half-cycle so the next support swap arrives earlier than nominal cadence.
    #[test]
    fn walking_capture_breach_shortens_step() {
        let dt = 0.005_f32;
        let cadence = 1.55_f32;
        let walk = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.5,
            cadence_hz: cadence,
            ..Default::default()
        };
        let imu = ImuState {
            available: true,
            ..Default::default()
        };
        let gains = BalanceGains::default();
        let omega = sqrtf(GRAVITY_M_S2 / gains.h_com_m);
        let v_des = walk.vx * WALK_SPEED_SCALE_M_S;

        // Same valid capture telemetry in both runs; the disturbance adds a
        // genuine support-polygon breach plus a large CoM velocity error.
        let nominal = capture_telemetry(v_des / omega, v_des, true);
        let breach = capture_telemetry(0.0, 2.0_f32, true);
        let calm_hint = DcmSwingHint::default();
        let breach_hint = DcmSwingHint {
            margin_breached: true,
            ..Default::default()
        };

        let first_left_support = |telem: EstimatorTelemetry, hint: DcmSwingHint| -> usize {
            let mut ctrl = UvcController::new(test_biped_geom());
            for tick in 1..=400 {
                let out = ctrl.step_with_dcm(dt, imu, walk, gains, hint, telem);
                if matches!(out.phase, UvcPhase::Walking | UvcPhase::ActiveCatchStep)
                    && out.support_foot == 1
                {
                    return tick;
                }
            }
            panic!("walking never swapped to left support");
        };

        let nominal_ticks = first_left_support(nominal, calm_hint);
        let breach_ticks = first_left_support(breach, breach_hint);
        eprintln!("support swap: nominal={nominal_ticks} ticks, breach={breach_ticks} ticks");
        assert!(
            breach_ticks + 8 < nominal_ticks,
            "capture breach must advance the support swap by >= 40 ms ({breach_ticks} vs {nominal_ticks})"
        );
        assert!(
            (nominal_ticks as f32 * nominal_walk_phase_inc(cadence, dt) - PI).abs()
                < 2.0_f32 * nominal_walk_phase_inc(cadence, dt),
            "undisturbed support swap must land at π, got tick {nominal_ticks}"
        );
        let shortened_dur =
            0.85_f32 * (0.5_f32 / cadence).clamp(STEP_DUR_MIN_SEC, STEP_DUR_MAX_SEC);
        let shortening_s = (nominal_ticks - breach_ticks) as f32 * dt;
        assert!(
            shortening_s > 0.0_f32 && shortening_s <= (0.5_f32 / cadence - shortened_dur) + dt,
            "breach shortening {shortening_s:.3}s must be early but no shorter than the walking settling floor"
        );
    }

    /// Group 1 (P2): entering walking or catch-step phase-locks the accumulator to
    /// the start of the selected support foot's half-cycle (0 or π) with no jump, and
    /// the very next tick continues advancing by exactly one increment.
    #[test]
    fn catch_step_entry_phase_locks_without_discontinuity() {
        let mut ctrl = UvcController::new(test_biped_geom());
        let dt = 0.005_f32;
        let cadence = 1.55_f32;
        let walk = WalkCmd {
            walk_enabled: true,
            vx: 0.3,
            cadence_hz: cadence,
            ..Default::default()
        };
        // Large +roll lean (> 2.4x deadband) escalates straight into ActiveCatchStep on right foot.
        let imu = ImuState {
            available: true,
            roll_rad: 0.16,
            ..Default::default()
        };
        let gains = BalanceGains::default();
        let mut entry = None;
        for _ in 0..40 {
            let out = ctrl.step(dt, imu, walk, gains);
            if out.phase == UvcPhase::ActiveCatchStep {
                entry = Some(out);
                break;
            }
        }
        let entry = entry.expect("disturbed walking must engage a catch step");
        assert_eq!(
            entry.support_foot, 0,
            "+roll lean must select right support"
        );
        let locked = if entry.support_foot == 0 { 0.0_f32 } else { PI };
        assert!(
            (entry.gait_phase_rad - locked).abs() < 1e-5,
            "catch-step entry must lock phase to synthetic progress 0 (got {}, expected {locked})",
            entry.gait_phase_rad
        );

        let next = ctrl.step(dt, imu, walk, gains);
        let expected_inc = nominal_walk_phase_inc(cadence, dt);
        let delta = if next.gait_phase_rad >= entry.gait_phase_rad {
            next.gait_phase_rad - entry.gait_phase_rad
        } else {
            next.gait_phase_rad + 2.0_f32 * PI - entry.gait_phase_rad
        };
        assert!(
            (delta - expected_inc).abs() < 1e-4_f32,
            "phase after entry must advance by one increment, not reset (delta={delta})"
        );
    }

    #[test]
    fn pitch_aware_leg_ik_hits_foot_pitch_and_respects_knee_floor() {
        let geom = LegGeometry::humanoid();
        for &pitch in &[-0.20_f32, -0.10, 0.0, 0.12, 0.22] {
            let ik = solve_leg_ik_with_foot_pitch(
                0.015,
                0.01,
                geom.nominal_height,
                0.0,
                pitch,
                true,
                &geom,
            );
            let sum = ik.hip_pitch + ik.knee_pitch + ik.ankle_pitch;
            assert!(
                (sum - pitch).abs() < 1e-4,
                "sole pitch sum {sum} must equal requested foot_pitch {pitch}"
            );
            assert!(
                ik.knee_pitch >= MIN_KNEE_FLEX_RAD - 1e-3,
                "knee flexion {:.3} must stay above singularity floor",
                ik.knee_pitch
            );
        }
    }

    #[test]
    fn natural_walking_enters_walking_phase_with_contralateral_arms_and_head_gaze() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let walk = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.65,
            yaw_rate: 0.3,
            ..Default::default()
        };
        let imu = ImuState {
            available: true,
            pitch_rad: 0.05,
            roll_rad: -0.03,
            ..Default::default()
        };
        let gains = BalanceGains::default();

        let mut saw_walking = false;
        let mut saw_double_support = false;
        let mut saw_contralateral_arms = false;
        let mut saw_elbow_flex = false;
        let mut saw_head_stabilize = false;
        let mut saw_foot_roll = false;

        for _ in 0..160 {
            let out = ctrl.step(0.005, imu, walk, gains);
            if out.phase == UvcPhase::Walking {
                saw_walking = true;
                if ctrl.contact_mask() == 0b11 {
                    saw_double_support = true;
                }
                if (out.l_shoulder_pitch_delta - out.r_shoulder_pitch_delta).abs() > 0.10 {
                    saw_contralateral_arms = true;
                }
                if out.l_elbow_pitch_delta < -0.05 || out.r_elbow_pitch_delta < -0.05 {
                    saw_elbow_flex = true;
                }
                if out.head_pitch < -0.01 && out.head_roll > 0.005 {
                    saw_head_stabilize = true;
                }
                let l_sum = out.left_leg.hip_pitch + out.left_leg.knee_pitch + out.left_leg.ankle_pitch;
                let r_sum = out.right_leg.hip_pitch + out.right_leg.knee_pitch + out.right_leg.ankle_pitch;
                if (l_sum - r_sum).abs() > 0.04 {
                    saw_foot_roll = true;
                }
            }
        }
        assert!(saw_walking, "steady forward walk must run in UvcPhase::Walking");
        assert!(saw_double_support, "natural walking must include double-support transfer");
        assert!(saw_contralateral_arms, "arms must swing contralaterally while walking");
        assert!(saw_elbow_flex, "elbows must flex naturally during forward arm swing");
        assert!(saw_head_stabilize, "head must counter-stabilize pelvis pitch and roll");
        assert!(saw_foot_roll, "feet must articulate heel-strike / toe-off pitch roll");
    }

    #[test]
    fn walking_stance_foot_sweeps_backward_and_hip_yaw_scissors_with_mirrored_polarity() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let walk = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.85,
            yaw_rate: 0.8,
            ..Default::default()
        };
        let imu = ImuState {
            available: true,
            ..Default::default()
        };
        let gains = BalanceGains::default();

        // Warm up past the first half-cycle so stance starts from a landed forward stride.
        for _ in 0..80 {
            ctrl.step(0.005, imu, walk, gains);
        }

        let mut max_dx = f32::NEG_INFINITY;
        let mut min_dx = f32::INFINITY;
        let mut saw_opposite_world_yaw = false;

        for _ in 0..160 {
            let out = ctrl.step(0.005, imu, walk, gains);
            assert_eq!(out.phase, UvcPhase::Walking);
            max_dx = max_dx.max(out.foot_dx_m);
            min_dx = min_dx.min(out.foot_dx_m);
            // Rocky Mk1 mirrors l_hip_yaw (-Z vs +Z on right), so world yaw is (-l_hip_yaw, +r_hip_yaw).
            let l_world = -out.left_leg.hip_yaw;
            let r_world = out.right_leg.hip_yaw;
            if (l_world - r_world).abs() > 0.12_f32 {
                saw_opposite_world_yaw = true;
            }
        }
        assert!(
            max_dx > 0.020 && min_dx < -0.020,
            "stance foot must sweep from forward (+{max_dx:.3}) to behind ({min_dx:.3}) during walk"
        );
        assert!(
            saw_opposite_world_yaw,
            "turning must scissor-pivot left and right whole-leg hip yaw in opposite world directions"
        );
    }

    #[test]
    fn spring_back_height_offset_crouches_and_stands_tall_smoothly() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        // Settle into ReadyWatch at nominal athletic height.
        let mut nominal = UvcStepOutput::default();
        for _ in 0..80 {
            nominal = ctrl.step(0.005, calm_imu, WalkCmd::default(), gains);
        }
        assert_eq!(nominal.phase, UvcPhase::ReadyWatch);

        // Pull Left Stick Down (-1.0) -> crouches smoothly down toward min_height while staying planted.
        let crouch_cmd = WalkCmd {
            balance_enabled: true,
            height_offset: -1.0,
            ..Default::default()
        };
        let mut crouched = nominal;
        for _ in 0..100 {
            crouched = ctrl.step(0.005, calm_imu, crouch_cmd, gains);
        }
        assert_eq!(crouched.phase, UvcPhase::ReadyWatch);
        assert!(
            crouched.hip_height_m < nominal.hip_height_m - 0.030,
            "crouch must drop hip height by >30 mm (nom={:.4}, crouch={:.4})",
            nominal.hip_height_m,
            crouched.hip_height_m
        );
        assert!(
            crouched.left_leg.knee_pitch > nominal.left_leg.knee_pitch + 0.45,
            "crouch must bend knees deeply"
        );

        // Push Left Stick Up (+1.0) -> stands taller up to anti-knee-lock ceiling without singularity.
        let tall_cmd = WalkCmd {
            balance_enabled: true,
            height_offset: 1.0,
            ..Default::default()
        };
        let mut tall = crouched;
        for _ in 0..120 {
            tall = ctrl.step(0.005, calm_imu, tall_cmd, gains);
        }
        assert_eq!(tall.phase, UvcPhase::ReadyWatch);
        assert!(
            tall.hip_height_m > nominal.hip_height_m + 0.002,
            "stand-tall must raise hip height above nominal crouch (nom={:.4}, tall={:.4})",
            nominal.hip_height_m,
            tall.hip_height_m
        );
        assert!(
            tall.left_leg.knee_pitch >= MIN_KNEE_FLEX_RAD - 0.01,
            "anti-knee-lock guard must preserve knee bend at full tall stance (got {:.3})",
            tall.left_leg.knee_pitch
        );

        // Release stick (0.0) -> springs smoothly back to nominal height.
        let mut released = tall;
        for _ in 0..100 {
            released = ctrl.step(0.005, calm_imu, WalkCmd::default(), gains);
        }
        assert!(
            (released.hip_height_m - nominal.hip_height_m).abs() < 0.002,
            "releasing height_offset must spring back to nominal height"
        );
    }

    #[test]
    fn standing_idle_with_walk_enabled_never_marches_or_pumps_toes() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        // Walk forward briefly, then release sticks while walk_enabled remains true.
        let walk_fwd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.6,
            ..Default::default()
        };
        for _ in 0..60 {
            ctrl.step(0.005, calm_imu, walk_fwd, gains);
        }
        let idle_armed = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.0,
            vy: 0.0,
            yaw_rate: 0.0,
            ..Default::default()
        };
        let mut out = UvcStepOutput::default();
        for _ in 0..250 {
            out = ctrl.step(0.005, calm_imu, idle_armed, gains);
        }
        assert_eq!(
            out.phase,
            UvcPhase::ReadyWatch,
            "releasing sticks while walk_enabled=true must settle cleanly to ReadyWatch"
        );
        // Hold idle for another second: zero stepping, zero toe pumping, identical left/right heights.
        let mut max_toe = 0.0_f32;
        for _ in 0..200 {
            let s = ctrl.step(0.005, calm_imu, idle_armed, gains);
            assert_eq!(s.phase, UvcPhase::ReadyWatch);
            assert!(!s.walk_active);
            max_toe = max_toe
                .max(s.left_leg.toe_pitch.abs())
                .max(s.right_leg.toe_pitch.abs());
        }
        assert!(
            max_toe < 1e-4_f32,
            "standing idle must not pump toes (got max_toe={max_toe:.4})"
        );
    }

    #[test]
    fn small_standing_sway_balances_quietly_without_stepping_and_large_shove_settles() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        for _ in 0..80 {
            ctrl.step(0.005, calm_imu, WalkCmd::default(), gains);
        }
        assert_eq!(ctrl.phase(), UvcPhase::ReadyWatch);

        // Mild 4 deg (~0.07 rad) sway: Tier 1-2 planted ankle/waist stabilizes without stepping.
        let mild_sway = ImuState {
            available: true,
            pitch_rad: 0.07,
            roll_rad: 0.05,
            ..Default::default()
        };
        let mut mild_out = UvcStepOutput::default();
        for _ in 0..40 {
            mild_out = ctrl.step(0.005, mild_sway, WalkCmd::default(), gains);
            assert_eq!(
                mild_out.phase,
                UvcPhase::ReadyWatch,
                "mild standing sway must stay planted without marching"
            );
        }
        assert!(
            mild_out.pitch_corr_rad.abs() > 0.03 && mild_out.roll_corr_rad.abs() > 0.02,
            "planted ankle strategy must actively counter mild standing sway"
        );

        // Large 12 deg shove (even with walk_enabled=true) triggers discrete catch-step,
        // then settles cleanly back to ReadyWatch once upright again.
        let armed_idle = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            ..Default::default()
        };
        let shove = ImuState {
            available: true,
            pitch_rad: 0.21,
            pitch_rate_rad_s: 0.6,
            ..Default::default()
        };
        let mut saw_catch = false;
        for _ in 0..20 {
            let s = ctrl.step(0.005, shove, armed_idle, gains);
            if s.phase == UvcPhase::ActiveCatchStep {
                saw_catch = true;
            }
        }
        assert!(saw_catch, "real shove must trigger discrete ActiveCatchStep");

        let mut settled = UvcStepOutput::default();
        for _ in 0..320 {
            settled = ctrl.step(0.005, calm_imu, armed_idle, gains);
        }
        assert_eq!(
            settled.phase,
            UvcPhase::ReadyWatch,
            "after shove clears, discrete catch-step must settle back to ReadyWatch even with walk_enabled=true"
        );
    }

    #[test]
    fn natural_human_arms_stay_calm_on_strafe_and_swing_only_on_forward_walk() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };

        // Pure lateral strafe (vx=0, vy=0.8): zero forward arm pumping and zero lateral wing-flap.
        let strafe_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.0,
            vy: 0.8,
            ..Default::default()
        };
        let mut max_strafe_pitch = 0.0_f32;
        let mut max_strafe_roll_dev = 0.0_f32;
        for _ in 0..160 {
            let s = ctrl.step(0.005, calm_imu, strafe_cmd, gains);
            max_strafe_pitch = max_strafe_pitch
                .max(s.l_shoulder_pitch_delta.abs())
                .max(s.r_shoulder_pitch_delta.abs());
            max_strafe_roll_dev = max_strafe_roll_dev
                .max((s.l_shoulder_roll_delta - REST_SHOULDER_CLEAR_RAD).abs())
                .max((s.r_shoulder_roll_delta + REST_SHOULDER_CLEAR_RAD).abs());
        }
        assert!(
            max_strafe_pitch < 0.01,
            "pure lateral strafe must keep arm pitch calm (got {max_strafe_pitch:.4})"
        );
        assert!(
            max_strafe_roll_dev < 0.01,
            "pure lateral strafe must not wing-flap shoulder roll (got {max_strafe_roll_dev:.4})"
        );

        // Forward walk (vx=0.8, vy=0): subtle contralateral pitch swing & relaxed elbow curve.
        let fwd_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.8,
            vy: 0.0,
            ..Default::default()
        };
        let mut max_fwd_swing = 0.0_f32;
        let mut min_elbow = 0.0_f32;
        for _ in 0..160 {
            let s = ctrl.step(0.005, calm_imu, fwd_cmd, gains);
            max_fwd_swing = max_fwd_swing.max((s.l_shoulder_pitch_delta - s.r_shoulder_pitch_delta).abs());
            min_elbow = min_elbow.min(s.l_elbow_pitch_delta).min(s.r_elbow_pitch_delta);
        }
        assert!(
            max_fwd_swing > 0.20,
            "forward walk must produce contralateral arm swing (got {max_fwd_swing:.3})"
        );
        assert!(
            min_elbow < REST_ELBOW_FLEX_RAD - 0.03,
            "forward walk must flex elbows smoothly beyond resting curve (got {min_elbow:.3})"
        );
    }

    #[test]
    fn walking_escalates_to_catch_step_on_breach_and_returns_to_walking() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let walk = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.5,
            ..Default::default()
        };
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };

        let mut out = UvcStepOutput::default();
        for _ in 0..10 {
            out = ctrl.step(0.005, calm_imu, walk, gains);
        }
        assert_eq!(out.phase, UvcPhase::Walking);

        // Inject DCM capture breach -> immediate escalation to ActiveCatchStep
        let breach_hint = DcmSwingHint {
            margin_breached: true,
            ..Default::default()
        };
        out = ctrl.step_with_dcm(
            0.005,
            calm_imu,
            walk,
            gains,
            breach_hint,
            EstimatorTelemetry::default(),
        );
        assert_eq!(out.phase, UvcPhase::ActiveCatchStep);

        // Once disturbance clears and half-cycle swaps, returns cleanly to Walking
        let mut returned = false;
        for _ in 0..120 {
            out = ctrl.step(0.005, calm_imu, walk, gains);
            if out.phase == UvcPhase::Walking {
                returned = true;
                break;
            }
        }
        assert!(returned, "cleared disturbance must resume UvcPhase::Walking");
    }

    // ---- P2 capture-law tests (valid `estimator_valid::DCM` telemetry required) ----

    fn capture_telemetry(xi_sag: f32, v_sag: f32, dcm_valid: bool) -> EstimatorTelemetry {
        EstimatorTelemetry {
            dcm_xy_m: [0.0, xi_sag],
            com_vel_m_s: [0.0, 0.0, v_sag],
            valid_mask: if dcm_valid {
                estimator_valid::COM | estimator_valid::DCM
            } else {
                estimator_valid::COM
            },
            ..Default::default()
        }
    }

    /// Enter `ActiveCatchStep` with a forward lean using *invalid* telemetry so the
    /// capture law cannot influence the setup phase.
    fn enter_catch(ctrl: &mut UvcController) -> (ImuState, WalkCmd, BalanceGains) {
        let imu = ImuState {
            available: true,
            pitch_rad: 0.20,
            ..Default::default()
        };
        let walk = WalkCmd {
            balance_enabled: true,
            vx: 0.5,
            ..Default::default()
        };
        let gains = BalanceGains::default();
        let out = ctrl.step_with_dcm(
            0.005,
            imu,
            walk,
            gains,
            DcmSwingHint::default(),
            EstimatorTelemetry::default(),
        );
        assert_eq!(out.phase, UvcPhase::ActiveCatchStep);
        (imu, walk, gains)
    }

    /// Speed tracking: at steady state (v_com == v_des == vx*WALK_SPEED_SCALE_M_S) the swing-foot
    /// landing target equals the capture point ξ = v_des/ω.
    #[test]
    fn capture_law_tracks_commanded_speed_via_swing_foot_only() {
        let mut ctrl = UvcController::new(test_biped_geom());
        let (imu, walk, gains) = enter_catch(&mut ctrl);

        let omega = sqrtf(GRAVITY_M_S2 / gains.h_com_m);
        let v_des = walk.vx.clamp(-1.0, 1.0) * WALK_SPEED_SCALE_M_S;
        let telem = capture_telemetry(v_des / omega, v_des, true);
        let out = ctrl.step_with_dcm(0.005, imu, walk, gains, DcmSwingHint::default(), telem);

        let (dxis, _) = ctrl.swing_targets();
        assert!(
            (dxis - v_des / omega).abs() < 1e-3_f32,
            "swing target must track v_des/ω={} (got {dxis})",
            v_des / omega
        );
        assert_eq!(out.phase, UvcPhase::ActiveCatchStep);
    }

    /// Disturbance recovery: a forward CoM velocity shove (ξ = v_com/ω) moves the
    /// landing target forward relative to steady state, but the K_v velocity term
    /// pulls it back toward the CoM instead of blindly following ξ.
    #[test]
    fn capture_law_recovers_from_forward_velocity_disturbance() {
        let omega = sqrtf(GRAVITY_M_S2 / BalanceGains::default().h_com_m);
        let v_des = 0.5_f32 * WALK_SPEED_SCALE_M_S;
        let shove_v = 1.0_f32;

        let mut steady = UvcController::new(test_biped_geom());
        let (imu, walk, gains) = enter_catch(&mut steady);
        steady.step_with_dcm(
            0.005,
            imu,
            walk,
            gains,
            DcmSwingHint::default(),
            capture_telemetry(v_des / omega, v_des, true),
        );
        let (steady_dxis, _) = steady.swing_targets();

        let mut pushed = UvcController::new(test_biped_geom());
        let (imu, walk, gains) = enter_catch(&mut pushed);
        pushed.step_with_dcm(
            0.005,
            imu,
            walk,
            gains,
            DcmSwingHint::default(),
            capture_telemetry(shove_v / omega, shove_v, true),
        );
        let (pushed_dxis, _) = pushed.swing_targets();

        assert!(
            pushed_dxis > steady_dxis,
            "forward shove must place the foot farther forward ({pushed_dxis} vs {steady_dxis})"
        );
        assert!(
            pushed_dxis < shove_v / omega,
            "velocity feedback must keep the landing target behind the disturbed ξ"
        );
        assert!(pushed_dxis <= pushed.geometry().max_swing_dx);
    }

    /// Khadiv timing: a capture error beyond the usable foot margin shortens the
    /// timer-driven step; the same clock must otherwise advance at the nominal rate.
    #[test]
    fn khadiv_timing_shortens_step_when_capture_error_exceeds_margin() {
        let advance_phase = |telem: EstimatorTelemetry| -> f32 {
            let mut ctrl = UvcController::new(test_biped_geom());
            let (imu, walk, gains) = enter_catch(&mut ctrl);
            let mut phase = UvcPhase::Idle;
            for _ in 0..12 {
                phase = ctrl
                    .step_with_dcm(0.005, imu, walk, gains, DcmSwingHint::default(), telem)
                    .phase;
            }
            assert_eq!(phase, UvcPhase::ActiveCatchStep);
            // Non-walking telemetry reports progress*π, so larger phase == shorter T.
            ctrl.gait_phase_rad
        };

        // ξ=0, v_com=v_des -> p=0, error < 0.028 m margin -> nominal T=0.18 s.
        let nominal_phase =
            advance_phase(capture_telemetry(0.0, 0.5_f32 * WALK_SPEED_SCALE_M_S, true));
        // ξ=0, v_com=2.0 -> large error > margin -> T clamps to T_min=0.16 s.
        let shortened_phase = advance_phase(capture_telemetry(0.0, 2.0, true));
        assert!(
            shortened_phase > nominal_phase + 0.02_f32,
            "large capture error must shorten the step (phase {shortened_phase} vs {nominal_phase})"
        );
    }

    /// Strict DOF partitioning: valid capture telemetry changes only the swing
    /// target; the stance hip integrator is bit-identical to the invalid-DCM case,
    /// and the capture law is gated off when `estimator_valid::DCM` is absent.
    #[test]
    fn capture_law_leaves_stance_hip_untouched_and_respects_dcm_validity_gate() {
        let mut valid = UvcController::new(test_biped_geom());
        let mut invalid = UvcController::new(test_biped_geom());
        let (imu, walk, gains) = enter_catch(&mut valid);
        let _ = enter_catch(&mut invalid);

        // v_com == v_des -> capture error 0, so step timing is identical too.
        let v_des = 0.5_f32 * WALK_SPEED_SCALE_M_S;
        let telem = capture_telemetry(0.0, v_des, true);
        let gated = capture_telemetry(0.0, v_des, false);
        let mut phase_valid = UvcPhase::Idle;
        let mut phase_invalid = UvcPhase::Idle;
        let mut out_valid = UvcStepOutput::default();
        let mut out_invalid = UvcStepOutput::default();
        for _ in 0..10 {
            out_valid =
                valid.step_with_dcm(0.005, imu, walk, gains, DcmSwingHint::default(), telem);
            out_invalid =
                invalid.step_with_dcm(0.005, imu, walk, gains, DcmSwingHint::default(), gated);
            phase_valid = out_valid.phase;
            phase_invalid = out_invalid.phase;
        }
        assert_eq!(phase_valid, UvcPhase::ActiveCatchStep);
        assert_eq!(phase_invalid, UvcPhase::ActiveCatchStep);

        assert_eq!(
            out_valid.foot_dx_m, out_invalid.foot_dx_m,
            "capture law must never write the stance sagittal hip"
        );
        assert_eq!(
            out_valid.foot_dy_m, out_invalid.foot_dy_m,
            "capture law must never write the stance lateral hip"
        );
        assert_ne!(
            valid.swing_targets().0,
            invalid.swing_targets().0,
            "DCM validity gate must switch the capture law on/off"
        );
    }

    #[test]
    fn flat_ground_toes_stay_flush_without_artificial_curl() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        let walk_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.75,
            ..Default::default()
        };

        for _ in 0..260 {
            let out = ctrl.step(0.005, calm_imu, walk_cmd, gains);
            if out.phase == UvcPhase::Walking {
                let sup = if out.support_foot == 1 {
                    out.left_leg
                } else {
                    out.right_leg
                };
                let sup_sole_pitch = sup.hip_pitch + sup.knee_pitch + sup.ankle_pitch;
                // Toe pitch must never curl positively downward into the floor, and must
                // exactly counter-rotate heel-off sole pitch so the toe remains flat on the floor.
                assert!(
                    sup.toe_pitch <= 1e-5_f32,
                    "stance toe must never curl down below sole (got {:.4})",
                    sup.toe_pitch
                );
                if sup_sole_pitch > 0.0_f32 {
                    assert!(
                        (sup_sole_pitch + sup.toe_pitch).abs() < 1e-3_f32,
                        "stance toe must counter-rotate heel-off sole pitch to stay flat (sole={sup_sole_pitch:.4}, toe={:.4})",
                        sup.toe_pitch
                    );
                } else {
                    assert!(
                        sup.toe_pitch.abs() < 1e-5_f32,
                        "flat mid-stance toe must be strictly 0.0 (got {:.4})",
                        sup.toe_pitch
                    );
                }
            }
        }
    }

    #[test]
    fn standing_elbows_are_relaxed_straight_and_walking_uses_double_pendulum_swing() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        let stand_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            ..Default::default()
        };
        let mut stand_out = UvcStepOutput::default();
        for _ in 0..80 {
            stand_out = ctrl.step(0.005, calm_imu, stand_cmd, gains);
        }
        assert!(
            stand_out.l_elbow_pitch_delta.abs() <= 0.08_f32
                && stand_out.r_elbow_pitch_delta.abs() <= 0.08_f32,
            "standing elbows must hang nearly straight (got L={:.3}, R={:.3})",
            stand_out.l_elbow_pitch_delta,
            stand_out.r_elbow_pitch_delta
        );

        let walk_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.9,
            ..Default::default()
        };
        let mut max_elbow_flex = 0.0_f32;
        let mut min_elbow_flex = 10.0_f32;
        let mut max_shoulder_span = 0.0_f32;
        for _ in 0..240 {
            let out = ctrl.step(0.005, calm_imu, walk_cmd, gains);
            max_elbow_flex = max_elbow_flex.max((-out.l_elbow_pitch_delta).max(-out.r_elbow_pitch_delta));
            min_elbow_flex = min_elbow_flex.min((-out.l_elbow_pitch_delta).min(-out.r_elbow_pitch_delta));
            max_shoulder_span = max_shoulder_span
                .max((out.l_shoulder_pitch_delta - out.r_shoulder_pitch_delta).abs());
        }
        assert!(
            max_shoulder_span > 0.50_f32,
            "walking must produce realistic contralateral shoulder swing (got {max_shoulder_span:.3})"
        );
        assert!(
            max_elbow_flex > 0.30_f32 && min_elbow_flex < 0.10_f32,
            "walking elbow must flex forward and extend on backswing (min={min_elbow_flex:.3}, max={max_elbow_flex:.3})"
        );
    }

    #[test]
    fn double_support_locks_relative_foot_spacing_and_yaw_for_zero_shear() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        let walk_turn = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.7,
            yaw_rate: 0.6,
            ..Default::default()
        };

        let mut prev_ds = false;
        let mut prev_sep_x = 0.0_f32;
        let mut prev_sep_yaw = 0.0_f32;
        let mut checked_ds_ticks = 0_usize;
        for _ in 0..320 {
            let out = ctrl.step(0.005, calm_imu, walk_turn, gains);
            if out.phase == UvcPhase::Walking && ctrl.in_double_support {
                let sep_x = ctrl.dxi - ctrl.dxis;
                let sep_yaw = ctrl.sup_world_yaw - ctrl.swg_world_yaw;
                if prev_ds {
                    assert!(
                        (sep_x - prev_sep_x).abs() < 1e-4_f32,
                        "double support must lock sagittal foot separation (delta={:.5})",
                        sep_x - prev_sep_x
                    );
                    assert!(
                        (sep_yaw - prev_sep_yaw).abs() < 1e-4_f32,
                        "double support must lock foot yaw separation (delta={:.5})",
                        sep_yaw - prev_sep_yaw
                    );
                    checked_ds_ticks += 1;
                }
                prev_ds = true;
                prev_sep_x = sep_x;
                prev_sep_yaw = sep_yaw;
            } else {
                prev_ds = false;
            }
        }
        assert!(
            checked_ds_ticks > 15,
            "must observe multi-tick double-support intervals during walking"
        );
    }

    #[test]
    fn crawl_mode_executes_safe_three_stage_transition_and_low_crawl_gait() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        // Prone IMU pitch (~80 deg) would trigger FallTuck in Walk mode, but must be safe in Crawl.
        let prone_imu = ImuState {
            available: true,
            pitch_rad: 1.40,
            ..Default::default()
        };
        let crawl_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.8,
            locomotion_mode: LocomotionMode::Crawl,
            ..Default::default()
        };
        let mut saw_squat = false;
        let mut saw_kneel = false;
        let mut saw_extend = false;
        let mut saw_crawling = false;
        let mut max_arm_diff = 0.0_f32;
        let mut max_knee_diff = 0.0_f32;
        let mut min_hip_yaw = 0.0_f32;
        let mut last = UvcStepOutput::default();
        // 650 ticks * 5 ms = 3.25 s (2.0 s 3-stage descent + 1.25 s active military low crawl)
        for _ in 0..650 {
            last = ctrl.step(0.005, prone_imu, crawl_cmd, gains);
            assert!(!last.in_fall_tuck && !last.fall_cutoff_ready);
            match last.phase {
                UvcPhase::CrawlSquat => saw_squat = true,
                UvcPhase::CrawlKneel => saw_kneel = true,
                UvcPhase::CrawlExtend => saw_extend = true,
                UvcPhase::Crawling => {
                    saw_crawling = true;
                    max_arm_diff = max_arm_diff
                        .max((last.l_shoulder_pitch_delta - last.r_shoulder_pitch_delta).abs());
                    max_knee_diff = max_knee_diff
                        .max((last.left_leg.knee_pitch - last.right_leg.knee_pitch).abs());
                    min_hip_yaw = min_hip_yaw.min(last.left_leg.hip_yaw).min(last.right_leg.hip_yaw);
                }
                other => panic!("unexpected phase during crawl transition: {other:?}"),
            }
        }
        assert!(saw_squat && saw_kneel && saw_extend && saw_crawling,
            "3-stage descent must pass through Squat -> Kneel -> Extend -> Crawling");
        assert!(last.head_pitch < -0.50_f32, "crawling head must pitch up to look forward");
        assert!(
            max_arm_diff > 0.35_f32 && max_knee_diff > 0.50_f32,
            "low crawl must produce contralateral elbow pull and frog-kick leg drive (arm={max_arm_diff:.2}, knee={max_knee_diff:.2})"
        );
        assert!(
            min_hip_yaw < -0.80_f32,
            "frog-kick must externally rotate hips so knees fold flat along floor (min_hip_yaw={min_hip_yaw:.2})"
        );

        // Reverse transition: Crawl -> Walk must unwind back to ReadyWatch cleanly
        let stand_cmd = WalkCmd {
            walk_enabled: false,
            balance_enabled: true,
            locomotion_mode: LocomotionMode::Walk,
            ..Default::default()
        };
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        for _ in 0..450 {
            last = ctrl.step(0.005, calm_imu, stand_cmd, gains);
        }
        assert_eq!(last.phase, UvcPhase::ReadyWatch, "must return smoothly to upright ReadyWatch");
    }

    #[test]
    fn standing_idle_arms_are_straight_and_relaxed_at_sides() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        let mut out = UvcStepOutput::default();
        for _ in 0..160 {
            out = ctrl.step(0.005, calm_imu, WalkCmd::default(), gains);
        }
        assert_eq!(out.phase, UvcPhase::ReadyWatch);
        assert!(
            out.l_elbow_pitch_delta.abs() < 0.01_f32 && out.r_elbow_pitch_delta.abs() < 0.01_f32,
            "standing idle elbows must be straight (got L={:.3}, R={:.3})",
            out.l_elbow_pitch_delta,
            out.r_elbow_pitch_delta
        );
        assert!(
            out.l_shoulder_pitch_delta.abs() < 0.01_f32 && out.r_shoulder_pitch_delta.abs() < 0.01_f32,
            "standing idle shoulders must hang straight down (got L={:.3}, R={:.3})",
            out.l_shoulder_pitch_delta,
            out.r_shoulder_pitch_delta
        );
        assert!(
            (out.l_shoulder_roll_delta - 0.03_f32).abs() < 0.01_f32
                && (out.r_shoulder_roll_delta + 0.03_f32).abs() < 0.01_f32,
            "standing shoulders must stay relaxed close to sides"
        );
    }

    #[test]
    fn deep_crouch_uses_double_gated_knees_and_active_backbone_within_urdf_limits() {
        let mut ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };
        let crouch_base = WalkCmd {
            balance_enabled: true,
            locomotion_mode: LocomotionMode::Crouch,
            ..Default::default()
        };
        let mut out = UvcStepOutput::default();
        for _ in 0..180 {
            out = ctrl.step(0.005, calm_imu, crouch_base, gains);
        }
        assert!(
            out.hip_height_m < 0.120_f32,
            "Crouch mode must perform a deep squat (got hip_h={:.4} m)",
            out.hip_height_m
        );
        assert!(
            out.left_leg.knee_pitch > 1.85_f32 && out.left_leg.knee_pitch < 2.95_f32,
            "Deep squat must use double-gated knee range (got {:.2} rad)",
            out.left_leg.knee_pitch
        );
        assert!(
            out.waist_pitch > 0.22_f32 && out.waist_pitch <= 0.50_f32,
            "Deep squat must actively engage Backbone_1 waist_pitch (got {:.2} rad)",
            out.waist_pitch
        );
        assert!(
            out.left_leg.ankle_pitch.abs() <= 0.785_f32 && out.right_leg.ankle_pitch.abs() <= 0.785_f32,
            "Deep squat ankles must stay inside ±45 deg URDF limit (got {:.3})",
            out.left_leg.ankle_pitch
        );

        // Left stick down (-1.0) fine-tunes even deeper to min_height (0.085 m)
        let deeper = WalkCmd {
            height_offset: -1.0,
            ..crouch_base
        };
        let mut deep_out = out;
        for _ in 0..100 {
            deep_out = ctrl.step(0.005, calm_imu, deeper, gains);
        }
        assert!(
            deep_out.hip_height_m < out.hip_height_m - 0.008_f32,
            "Left stick down in Crouch must fine-tune deeper (base={:.4}, deep={:.4})",
            out.hip_height_m,
            deep_out.hip_height_m
        );
        assert!(deep_out.left_leg.ankle_pitch.abs() <= 0.785_f32);
    }

    #[test]
    fn walk_mode_smoothly_blends_into_jog_above_65_percent_speed() {
        let gains = BalanceGains::default();
        let calm_imu = ImuState {
            available: true,
            ..Default::default()
        };

        let mut walk_ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let mut walk_out = UvcStepOutput::default();
        let mut walk_min_elbow = 0.0_f32;
        let walk_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 0.55,
            locomotion_mode: LocomotionMode::Walk,
            ..Default::default()
        };
        for _ in 0..240 {
            walk_out = walk_ctrl.step(0.005, calm_imu, walk_cmd, gains);
            walk_min_elbow = walk_min_elbow.min(walk_out.l_elbow_pitch_delta);
        }

        let mut jog_ctrl = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let mut jog_out = UvcStepOutput::default();
        let mut jog_min_elbow = 0.0_f32;
        let jog_cmd = WalkCmd {
            walk_enabled: true,
            balance_enabled: true,
            vx: 1.0,
            locomotion_mode: LocomotionMode::Walk,
            ..Default::default()
        };
        for _ in 0..240 {
            jog_out = jog_ctrl.step(0.005, calm_imu, jog_cmd, gains);
            jog_min_elbow = jog_min_elbow.min(jog_out.l_elbow_pitch_delta);
        }

        assert!(
            jog_out.waist_pitch > walk_out.waist_pitch + 0.10_f32,
            "Full-speed Walk (>65%) must engage athletic jog forward backbone lean (walk={:.3}, jog={:.3})",
            walk_out.waist_pitch,
            jog_out.waist_pitch
        );
        assert!(
            jog_min_elbow < walk_min_elbow - 0.25_f32,
            "Full-speed Walk (>65%) must bend elbows into athletic jog pump (walk={:.3}, jog={:.3})",
            walk_min_elbow,
            jog_min_elbow
        );
    }
}
