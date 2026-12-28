//! Pure `#![no_std]` capsule-vs-capsule self-collision avoidance shield.
//!
//! Runs strictly upstream of per-joint soft limits and the slew-rate clamp in
//! `DirectServoKernel`. Uses lightweight position-only FK (`com_fk::compute_capsule_points`)
//! and Ericson's closed-form segment-to-segment distance solver in single-precision `f32`
//! with zero heap allocation and deterministic O(1) runtime (8 curated limb pairs).
//!
//! For leg separation (`L_Foot <-> R_Foot`, `L_Shin <-> R_Shin`, `Foot <-> opp Shin`),
//! any outward `hip_roll` adjustment is paired with an equal-and-opposite `ankle_roll`
//! compensation (`delta_ankle_roll = -delta_hip_roll`) so the swing foot sole stays flat
//! for touchdown.

use libm::sqrtf;
use rk_proto::MAX_JOINTS;
use rk_robot_profile::RobotProfile;

use crate::com_fk::compute_capsule_points;
use crate::uvc::UvcPhase;

pub const PAIR_L_ARM_THIGH: u8 = 1 << 0;
pub const PAIR_R_ARM_THIGH: u8 = 1 << 1;
pub const PAIR_L_ARM_TORSO: u8 = 1 << 2;
pub const PAIR_R_ARM_TORSO: u8 = 1 << 3;
pub const PAIR_L_FOOT_R_FOOT: u8 = 1 << 4;
pub const PAIR_L_SHIN_R_SHIN: u8 = 1 << 5;
pub const PAIR_L_FOOT_R_SHIN: u8 = 1 << 6;
pub const PAIR_R_FOOT_L_SHIN: u8 = 1 << 7;

/// Single-source-of-truth capsule radii, margins, gains, and polarity signs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SelfCollisionConfig {
    pub enabled: bool,
    pub thigh_radius_m: f32,
    pub shin_radius_m: f32,
    pub foot_radius_m: f32,
    pub forearm_hand_radius_m: f32,
    pub torso_radius_m: f32,
    pub arm_margin_m: f32,
    pub leg_margin_m: f32,
    pub arm_gain_rad_per_m: f32,
    pub leg_gain_rad_per_m: f32,
    pub max_arm_roll_corr_rad: f32,
    pub max_leg_roll_corr_rad: f32,
    pub filter_rate_hz: f32,
    /// Joint-space sign that moves the left/right arm laterally outward (`d|y|/dq > 0`).
    pub l_shoulder_roll_out_sign: f32,
    pub r_shoulder_roll_out_sign: f32,
    /// Joint-space sign that moves the left/right leg laterally outward (`d|y|/dq > 0`).
    pub l_hip_roll_out_sign: f32,
    pub r_hip_roll_out_sign: f32,
    /// Equal-and-opposite ankle roll ratio relative to hip roll delta (`1.0` keeps sole level).
    pub ankle_roll_comp_ratio: f32,
}

impl Default for SelfCollisionConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            thigh_radius_m: 0.018_f32,
            shin_radius_m: 0.014_f32,
            foot_radius_m: 0.013_f32,
            forearm_hand_radius_m: 0.014_f32,
            torso_radius_m: 0.028_f32,
            arm_margin_m: 0.005_f32,
            leg_margin_m: 0.004_f32,
            arm_gain_rad_per_m: 6.5_f32,
            leg_gain_rad_per_m: 5.5_f32,
            max_arm_roll_corr_rad: 0.38_f32,
            max_leg_roll_corr_rad: 0.10_f32,
            filter_rate_hz: 14.0_f32,
            l_shoulder_roll_out_sign: 1.0_f32,
            r_shoulder_roll_out_sign: -1.0_f32,
            l_hip_roll_out_sign: 1.0_f32,
            r_hip_roll_out_sign: -1.0_f32,
            ankle_roll_comp_ratio: 1.0_f32,
        }
    }
}

/// Diagnostic snapshot returned on every shield evaluation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SelfCollisionReport {
    /// Minimum surface-to-surface clearance (excluding safety margin) across all checked pairs.
    pub min_clearance_m: f32,
    /// Bitmask of `PAIR_*` entries currently penetrating their safety margin.
    pub active_mask: u8,
    pub arm_l_corr: f32,
    pub arm_r_corr: f32,
    pub hip_l_corr: f32,
    pub hip_r_corr: f32,
    pub ankle_l_corr: f32,
    pub ankle_r_corr: f32,
}

impl Default for SelfCollisionReport {
    fn default() -> Self {
        Self {
            min_clearance_m: f32::INFINITY,
            active_mask: 0,
            arm_l_corr: 0.0,
            arm_r_corr: 0.0,
            hip_l_corr: 0.0,
            hip_r_corr: 0.0,
            ankle_l_corr: 0.0,
            ankle_r_corr: 0.0,
        }
    }
}

/// Explicit phase gate: bypass only during deliberate close-limb tuck/press-up/crawl phases
/// (never gated by IMU tilt alone).
#[inline]
pub const fn should_bypass_for_phase(phase: UvcPhase) -> bool {
    matches!(
        phase,
        UvcPhase::FallTuck
            | UvcPhase::Crawling
            | UvcPhase::CrawlSquat
            | UvcPhase::CrawlKneel
            | UvcPhase::CrawlExtend
            | UvcPhase::StandUpSit
            | UvcPhase::StandUpTuck
            | UvcPhase::StandUpSquat
            | UvcPhase::StandUpRise
    )
}

/// Stateful, smoothed `#![no_std]` self-collision avoidance shield.
#[derive(Clone, Copy, Debug)]
pub struct SelfCollisionShield {
    pub config: SelfCollisionConfig,
    arm_l_corr: f32,
    arm_r_corr: f32,
    hip_l_corr: f32,
    hip_r_corr: f32,
    last_report: SelfCollisionReport,
}

impl Default for SelfCollisionShield {
    fn default() -> Self {
        Self::new(SelfCollisionConfig::default())
    }
}

impl SelfCollisionShield {
    pub const fn new(config: SelfCollisionConfig) -> Self {
        Self {
            config,
            arm_l_corr: 0.0,
            arm_r_corr: 0.0,
            hip_l_corr: 0.0,
            hip_r_corr: 0.0,
            last_report: SelfCollisionReport {
                min_clearance_m: f32::INFINITY,
                active_mask: 0,
                arm_l_corr: 0.0,
                arm_r_corr: 0.0,
                hip_l_corr: 0.0,
                hip_r_corr: 0.0,
                ankle_l_corr: 0.0,
                ankle_r_corr: 0.0,
            },
        }
    }

    pub fn reset(&mut self) {
        self.arm_l_corr = 0.0;
        self.arm_r_corr = 0.0;
        self.hip_l_corr = 0.0;
        self.hip_r_corr = 0.0;
        self.last_report = SelfCollisionReport::default();
    }

    pub const fn last_report(&self) -> SelfCollisionReport {
        self.last_report
    }

    /// Evaluates capsule clearances on `desired_rad` and applies smoothed outward
    /// roll corrections (`shoulder_roll` for arms, `hip_roll` + equal-opposite `ankle_roll`
    /// for legs) directly into `desired_rad`.
    ///
    /// `support_foot`: `1` = left foot stance (bias separation to right),
    /// `2` = right foot stance (bias separation to left), otherwise split 50/50.
    pub fn step_and_apply(
        &mut self,
        profile: &RobotProfile,
        joint_count: usize,
        phase: UvcPhase,
        support_foot: u8,
        dt: f32,
        desired_rad: &mut [f32; MAX_JOINTS],
    ) -> SelfCollisionReport {
        if !self.config.enabled || should_bypass_for_phase(phase) || !dt.is_finite() || dt <= 0.0 {
            self.arm_l_corr = 0.0;
            self.arm_r_corr = 0.0;
            self.hip_l_corr = 0.0;
            self.hip_r_corr = 0.0;
            self.last_report = SelfCollisionReport::default();
            return self.last_report;
        }

        let cfg = self.config;
        let pts = compute_capsule_points(profile, desired_rad);

        let mut min_clearance = f32::INFINITY;
        let mut active_mask = 0u8;
        let mut target_arm_l = 0.0_f32;
        let mut target_arm_r = 0.0_f32;
        let mut target_hip_l = 0.0_f32;
        let mut target_hip_r = 0.0_f32;

        let check_pair = |a0: [f32; 3],
                          a1: [f32; 3],
                          b0: [f32; 3],
                          b1: [f32; 3],
                          r_sum: f32,
                          margin: f32,
                          bit: u8,
                          min_c: &mut f32,
                          mask: &mut u8|
         -> f32 {
            let dist_sq = segment_segment_dist_sq(a0, a1, b0, b1);
            if !dist_sq.is_finite() {
                return 0.0;
            }
            let dist = sqrtf(dist_sq.max(0.0));
            let clearance = dist - r_sum;
            if clearance < *min_c {
                *min_c = clearance;
            }
            let pen = (margin - clearance).max(0.0);
            if pen > 0.0 {
                *mask |= bit;
            }
            pen
        };

        // 1-2. Forearm/hand vs. same-side thigh
        if let (Some(l_el), Some(l_ha), Some(l_hip), Some(l_kn)) =
            (pts.left_elbow, pts.left_hand, pts.left_hip, pts.left_knee)
        {
            let pen = check_pair(
                l_el,
                l_ha,
                l_hip,
                l_kn,
                cfg.forearm_hand_radius_m + cfg.thigh_radius_m,
                cfg.arm_margin_m,
                PAIR_L_ARM_THIGH,
                &mut min_clearance,
                &mut active_mask,
            );
            target_arm_l = target_arm_l.max(pen * cfg.arm_gain_rad_per_m);
        }
        if let (Some(r_el), Some(r_ha), Some(r_hip), Some(r_kn)) =
            (pts.right_elbow, pts.right_hand, pts.right_hip, pts.right_knee)
        {
            let pen = check_pair(
                r_el,
                r_ha,
                r_hip,
                r_kn,
                cfg.forearm_hand_radius_m + cfg.thigh_radius_m,
                cfg.arm_margin_m,
                PAIR_R_ARM_THIGH,
                &mut min_clearance,
                &mut active_mask,
            );
            target_arm_r = target_arm_r.max(pen * cfg.arm_gain_rad_per_m);
        }

        // 3-4. Forearm/hand vs. torso
        if let Some(chest) = pts.chest {
            if let (Some(l_el), Some(l_ha)) = (pts.left_elbow, pts.left_hand) {
                let pen = check_pair(
                    l_el,
                    l_ha,
                    [0.0, 0.0, 0.0],
                    chest,
                    cfg.forearm_hand_radius_m + cfg.torso_radius_m,
                    cfg.arm_margin_m,
                    PAIR_L_ARM_TORSO,
                    &mut min_clearance,
                    &mut active_mask,
                );
                target_arm_l = target_arm_l.max(pen * cfg.arm_gain_rad_per_m);
            }
            if let (Some(r_el), Some(r_ha)) = (pts.right_elbow, pts.right_hand) {
                let pen = check_pair(
                    r_el,
                    r_ha,
                    [0.0, 0.0, 0.0],
                    chest,
                    cfg.forearm_hand_radius_m + cfg.torso_radius_m,
                    cfg.arm_margin_m,
                    PAIR_R_ARM_TORSO,
                    &mut min_clearance,
                    &mut active_mask,
                );
                target_arm_r = target_arm_r.max(pen * cfg.arm_gain_rad_per_m);
            }
        }

        // Swing-biased weights for bilateral leg separation (keep stance foot planted)
        let (w_left, w_right) = match support_foot {
            1 => (0.25_f32, 0.75_f32), // left stance -> bias right swing leg outward
            2 => (0.75_f32, 0.25_f32), // right stance -> bias left swing leg outward
            _ => (0.50_f32, 0.50_f32), // double support -> split evenly
        };

        let l_foot_end = pts.left_toe.unwrap_or(pts.left_foot);
        let r_foot_end = pts.right_toe.unwrap_or(pts.right_foot);

        // 5. Foot vs. foot
        {
            let pen = check_pair(
                pts.left_foot,
                l_foot_end,
                pts.right_foot,
                r_foot_end,
                cfg.foot_radius_m + cfg.foot_radius_m,
                cfg.leg_margin_m,
                PAIR_L_FOOT_R_FOOT,
                &mut min_clearance,
                &mut active_mask,
            );
            let total = pen * cfg.leg_gain_rad_per_m;
            target_hip_l = target_hip_l.max(total * w_left);
            target_hip_r = target_hip_r.max(total * w_right);
        }

        // 6. Shin vs. shin
        if let (Some(l_kn), Some(r_kn)) = (pts.left_knee, pts.right_knee) {
            let pen = check_pair(
                l_kn,
                pts.left_foot,
                r_kn,
                pts.right_foot,
                cfg.shin_radius_m + cfg.shin_radius_m,
                cfg.leg_margin_m,
                PAIR_L_SHIN_R_SHIN,
                &mut min_clearance,
                &mut active_mask,
            );
            let total = pen * cfg.leg_gain_rad_per_m;
            target_hip_l = target_hip_l.max(total * w_left);
            target_hip_r = target_hip_r.max(total * w_right);
        }

        // 7. Left foot vs. right shin
        if let Some(r_kn) = pts.right_knee {
            let pen = check_pair(
                pts.left_foot,
                l_foot_end,
                r_kn,
                pts.right_foot,
                cfg.foot_radius_m + cfg.shin_radius_m,
                cfg.leg_margin_m,
                PAIR_L_FOOT_R_SHIN,
                &mut min_clearance,
                &mut active_mask,
            );
            target_hip_l = target_hip_l.max(pen * cfg.leg_gain_rad_per_m);
        }

        // 8. Right foot vs. left shin
        if let Some(l_kn) = pts.left_knee {
            let pen = check_pair(
                pts.right_foot,
                r_foot_end,
                l_kn,
                pts.left_foot,
                cfg.foot_radius_m + cfg.shin_radius_m,
                cfg.leg_margin_m,
                PAIR_R_FOOT_L_SHIN,
                &mut min_clearance,
                &mut active_mask,
            );
            target_hip_r = target_hip_r.max(pen * cfg.leg_gain_rad_per_m);
        }

        // Clamp and first-order smooth to prevent chatter on hardware
        target_arm_l = target_arm_l.clamp(0.0, cfg.max_arm_roll_corr_rad);
        target_arm_r = target_arm_r.clamp(0.0, cfg.max_arm_roll_corr_rad);
        target_hip_l = target_hip_l.clamp(0.0, cfg.max_leg_roll_corr_rad);
        target_hip_r = target_hip_r.clamp(0.0, cfg.max_leg_roll_corr_rad);

        let alpha = (dt * cfg.filter_rate_hz).clamp(0.0, 1.0);
        self.arm_l_corr += (target_arm_l - self.arm_l_corr) * alpha;
        self.arm_r_corr += (target_arm_r - self.arm_r_corr) * alpha;
        self.hip_l_corr += (target_hip_l - self.hip_l_corr) * alpha;
        self.hip_r_corr += (target_hip_r - self.hip_r_corr) * alpha;

        let d_arm_l = cfg.l_shoulder_roll_out_sign * self.arm_l_corr;
        let d_arm_r = cfg.r_shoulder_roll_out_sign * self.arm_r_corr;
        let d_hip_l = cfg.l_hip_roll_out_sign * self.hip_l_corr;
        let d_hip_r = cfg.r_hip_roll_out_sign * self.hip_r_corr;
        let d_ank_l = -cfg.ankle_roll_comp_ratio * d_hip_l;
        let d_ank_r = -cfg.ankle_roll_comp_ratio * d_hip_r;

        let ji = &profile.joint_indices;
        add_delta(desired_rad, joint_count, ji.l_shoulder_roll, d_arm_l);
        add_delta(desired_rad, joint_count, ji.r_shoulder_roll, d_arm_r);
        add_delta(desired_rad, joint_count, ji.l_hip_roll, d_hip_l);
        add_delta(desired_rad, joint_count, ji.r_hip_roll, d_hip_r);
        add_delta(desired_rad, joint_count, ji.l_ankle_roll, d_ank_l);
        add_delta(desired_rad, joint_count, ji.r_ankle_roll, d_ank_r);

        let report = SelfCollisionReport {
            min_clearance_m: min_clearance,
            active_mask,
            arm_l_corr: d_arm_l,
            arm_r_corr: d_arm_r,
            hip_l_corr: d_hip_l,
            hip_r_corr: d_hip_r,
            ankle_l_corr: d_ank_l,
            ankle_r_corr: d_ank_r,
        };
        self.last_report = report;
        report
    }
}

#[inline]
fn add_delta(desired: &mut [f32; MAX_JOINTS], joint_count: usize, opt: Option<u8>, delta: f32) {
    if delta == 0.0 || !delta.is_finite() {
        return;
    }
    if let Some(idx) = opt {
        let i = idx as usize;
        if i < joint_count {
            desired[i] += delta;
        }
    }
}

#[inline]
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Closed-form squared minimum distance between 3D line segments `p1-q1` and `p2-q2`
/// (Christer Ericson, *Real-Time Collision Detection*, Sec. 5.1.9).
pub fn segment_segment_dist_sq(p1: [f32; 3], q1: [f32; 3], p2: [f32; 3], q2: [f32; 3]) -> f32 {
    const EPS: f32 = 1e-8_f32;
    let d1 = sub(q1, p1);
    let d2 = sub(q2, p2);
    let r = sub(p1, p2);
    let a = dot(d1, d1);
    let e = dot(d2, d2);
    let f = dot(d2, r);

    let (s, t) = if a <= EPS && e <= EPS {
        (0.0_f32, 0.0_f32)
    } else if a <= EPS {
        (0.0_f32, (f / e).clamp(0.0, 1.0))
    } else {
        let c = dot(d1, r);
        if e <= EPS {
            ((-c / a).clamp(0.0, 1.0), 0.0_f32)
        } else {
            let b = dot(d1, d2);
            let denom = a * e - b * b;
            let mut s = if denom != 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0_f32
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };

    let c1 = [p1[0] + d1[0] * s, p1[1] + d1[1] * s, p1[2] + d1[2] * s];
    let c2 = [p2[0] + d2[0] * t, p2[1] + d2[1] * t, p2[2] + d2[2] * t];
    let diff = sub(c1, c2);
    dot(diff, diff)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rk_robot_profile::generated::humanoid::PROFILE as HUMANOID_PROFILE;

    #[test]
    fn segment_distance_handles_canonical_cases() {
        // Parallel segments separated by 0.05 m in Y
        let d_par = sqrtf(segment_segment_dist_sq(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.05, 0.0],
            [0.0, 0.05, 1.0],
        ));
        assert!((d_par - 0.05).abs() < 1e-5, "parallel={d_par}");

        // Skew perpendicular segments separated by 0.03 m in Z
        let d_skew = sqrtf(segment_segment_dist_sq(
            [-1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, -1.0, 0.03],
            [0.0, 1.0, 0.03],
        ));
        assert!((d_skew - 0.03).abs() < 1e-5, "skew={d_skew}");

        // Crossing segments intersect (dist == 0)
        let d_cross = segment_segment_dist_sq(
            [-1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 1.0, 0.0],
        );
        assert!(d_cross < 1e-10, "cross={d_cross}");

        // Degenerate zero-length points
        let d_pt = sqrtf(segment_segment_dist_sq(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.03, 0.04, 0.0],
            [0.03, 0.04, 0.0],
        ));
        assert!((d_pt - 0.05).abs() < 1e-5, "point={d_pt}");
    }

    #[test]
    fn verify_pelvis_lateral_axis_and_outward_roll_polarities() {
        let cfg = SelfCollisionConfig::default();
        let ji = &HUMANOID_PROFILE.joint_indices;
        let zero = [0.0_f32; MAX_JOINTS];
        let p0 = compute_capsule_points(&HUMANOID_PROFILE, &zero);

        // Verify which axis is lateral in ComFkState pelvis frame:
        // Compare |left_hip[0] - right_hip[0]| vs |left_hip[1] - right_hip[1]|.
        let lh = p0.left_hip.expect("left hip");
        let rh = p0.right_hip.expect("right hip");
        let dx = (lh[0] - rh[0]).abs();
        let dy = (lh[1] - rh[1]).abs();
        let lateral_axis = if dy >= dx { 1 } else { 0 };
        assert_eq!(
            lateral_axis, 1,
            "expected Y to be lateral in pelvis frame, got left_hip={lh:?} right_hip={rh:?}"
        );

        let eps = 0.05_f32;
        let lat = |p: [f32; 3]| p[lateral_axis].abs();

        // Left shoulder roll outward polarity
        let mut q = zero;
        q[ji.l_shoulder_roll.unwrap() as usize] = eps * cfg.l_shoulder_roll_out_sign;
        let p_ls = compute_capsule_points(&HUMANOID_PROFILE, &q);
        assert!(
            lat(p_ls.left_hand.unwrap()) > lat(p0.left_hand.unwrap()),
            "l_shoulder_roll sign {} must move left hand outward (|y|: {} -> {})",
            cfg.l_shoulder_roll_out_sign,
            lat(p0.left_hand.unwrap()),
            lat(p_ls.left_hand.unwrap())
        );

        // Right shoulder roll outward polarity
        let mut q = zero;
        q[ji.r_shoulder_roll.unwrap() as usize] = eps * cfg.r_shoulder_roll_out_sign;
        let p_rs = compute_capsule_points(&HUMANOID_PROFILE, &q);
        assert!(
            lat(p_rs.right_hand.unwrap()) > lat(p0.right_hand.unwrap()),
            "r_shoulder_roll sign {} must move right hand outward (|y|: {} -> {})",
            cfg.r_shoulder_roll_out_sign,
            lat(p0.right_hand.unwrap()),
            lat(p_rs.right_hand.unwrap())
        );

        // Left hip roll outward polarity
        let mut q = zero;
        q[ji.l_hip_roll.unwrap() as usize] = eps * cfg.l_hip_roll_out_sign;
        let p_lh = compute_capsule_points(&HUMANOID_PROFILE, &q);
        assert!(
            lat(p_lh.left_foot) > lat(p0.left_foot),
            "l_hip_roll sign {} must move left foot outward (|y|: {} -> {})",
            cfg.l_hip_roll_out_sign,
            lat(p0.left_foot),
            lat(p_lh.left_foot)
        );

        // Right hip roll outward polarity
        let mut q = zero;
        q[ji.r_hip_roll.unwrap() as usize] = eps * cfg.r_hip_roll_out_sign;
        let p_rh = compute_capsule_points(&HUMANOID_PROFILE, &q);
        assert!(
            lat(p_rh.right_foot) > lat(p0.right_foot),
            "r_hip_roll sign {} must move right foot outward (|y|: {} -> {})",
            cfg.r_hip_roll_out_sign,
            lat(p0.right_foot),
            lat(p_rh.right_foot)
        );
    }

    #[test]
    fn leg_separation_biases_swing_leg_and_compensates_ankle_roll() {
        let mut shield = SelfCollisionShield::default();
        let ji = &HUMANOID_PROFILE.joint_indices;
        let jc = HUMANOID_PROFILE.joint_count;
        let mut q = [0.0_f32; MAX_JOINTS];
        // Pull both legs inward so feet overlap
        q[ji.l_hip_roll.unwrap() as usize] = -0.20 * shield.config.l_hip_roll_out_sign;
        q[ji.r_hip_roll.unwrap() as usize] = -0.20 * shield.config.r_hip_roll_out_sign;

        let report = shield.step_and_apply(
            &HUMANOID_PROFILE,
            jc,
            UvcPhase::Walking,
            1, // left foot stance -> right swing leg should get larger outward push
            0.05,
            &mut q,
        );
        assert!(report.active_mask & (PAIR_L_FOOT_R_FOOT | PAIR_L_SHIN_R_SHIN) != 0);
        assert!(report.hip_r_corr.abs() >= report.hip_l_corr.abs());
        assert!((report.ankle_l_corr + report.hip_l_corr).abs() < 1e-6);
        assert!((report.ankle_r_corr + report.hip_r_corr).abs() < 1e-6);
        assert!(report.hip_l_corr.abs() <= shield.config.max_leg_roll_corr_rad + 1e-6);
        assert!(report.hip_r_corr.abs() <= shield.config.max_leg_roll_corr_rad + 1e-6);
    }

    #[test]
    fn bypasses_explicit_standup_and_crawl_phases_and_survives_nan() {
        let mut shield = SelfCollisionShield::default();
        let jc = HUMANOID_PROFILE.joint_count;
        let mut q = [0.0_f32; MAX_JOINTS];

        for phase in [
            UvcPhase::FallTuck,
            UvcPhase::Crawling,
            UvcPhase::CrawlKneel,
            UvcPhase::StandUpSit,
            UvcPhase::StandUpTuck,
            UvcPhase::StandUpRise,
        ] {
            let r = shield.step_and_apply(&HUMANOID_PROFILE, jc, phase, 0, 0.005, &mut q);
            assert_eq!(r.active_mask, 0);
            assert_eq!(r.arm_l_corr, 0.0);
            assert_eq!(r.hip_l_corr, 0.0);
        }

        q[0] = f32::NAN;
        let r = shield.step_and_apply(&HUMANOID_PROFILE, jc, UvcPhase::Walking, 0, 0.005, &mut q);
        assert!(r.arm_l_corr.is_finite() && r.hip_l_corr.is_finite());
    }

    #[test]
    fn walk_cycle_sweep_keeps_clearance_bounded_and_smooth() {
        use crate::uvc::UvcController;
        use rk_proto::{BalanceGains, ImuState, LocomotionMode, WalkCmd};
        use rk_robot_profile::LegGeometry;

        let mut uvc = UvcController::new_for_profile(LegGeometry::humanoid(), true);
        let mut shield = SelfCollisionShield::default();
        let gains = BalanceGains::default();
        let imu = ImuState {
            available: true,
            ..Default::default()
        };
        let walk = WalkCmd {
            balance_enabled: true,
            locomotion_mode: LocomotionMode::Walk,
            vx: 1.0,
            ..Default::default()
        };
        let ji = &HUMANOID_PROFILE.joint_indices;
        let jc = HUMANOID_PROFILE.joint_count;
        let dt = 0.005_f32;

        // Warm up briefly to enter Walking phase
        for _ in 0..80 {
            let _ = uvc.step(dt, imu, walk, gains);
        }

        let mut worst_arm_corr = 0.0_f32;
        let mut worst_leg_corr = 0.0_f32;
        let mut prev_arm_l = 0.0_f32;
        let mut max_step_delta = 0.0_f32;

        for _ in 0..400 {
            let out = uvc.step(dt, imu, walk, gains);
            let mut q = [0.0_f32; MAX_JOINTS];
            let set = |dst: &mut [f32; MAX_JOINTS], opt: Option<u8>, v: f32| {
                if let Some(i) = opt {
                    dst[i as usize] = v;
                }
            };
            set(&mut q, ji.l_hip_yaw, out.left_leg.hip_yaw);
            set(&mut q, ji.l_hip_roll, out.left_leg.hip_roll);
            set(&mut q, ji.l_hip_pitch, out.left_leg.hip_pitch);
            set(&mut q, ji.l_knee_pitch, out.left_leg.knee_pitch);
            set(&mut q, ji.l_ankle_pitch, out.left_leg.ankle_pitch);
            set(&mut q, ji.l_ankle_roll, out.left_leg.ankle_roll);
            set(&mut q, ji.r_hip_yaw, out.right_leg.hip_yaw);
            set(&mut q, ji.r_hip_roll, out.right_leg.hip_roll);
            set(&mut q, ji.r_hip_pitch, out.right_leg.hip_pitch);
            set(&mut q, ji.r_knee_pitch, out.right_leg.knee_pitch);
            set(&mut q, ji.r_ankle_pitch, out.right_leg.ankle_pitch);
            set(&mut q, ji.r_ankle_roll, out.right_leg.ankle_roll);
            set(&mut q, ji.l_shoulder_pitch, out.l_shoulder_pitch_delta);
            set(&mut q, ji.l_shoulder_roll, out.l_shoulder_roll_delta);
            set(&mut q, ji.r_shoulder_pitch, out.r_shoulder_pitch_delta);
            set(&mut q, ji.r_shoulder_roll, out.r_shoulder_roll_delta);
            set(&mut q, ji.l_elbow_pitch, out.l_elbow_pitch_delta);
            set(&mut q, ji.r_elbow_pitch, out.r_elbow_pitch_delta);

            let r = shield.step_and_apply(
                &HUMANOID_PROFILE,
                jc,
                out.phase,
                out.support_foot,
                dt,
                &mut q,
            );
            worst_arm_corr = worst_arm_corr.max(r.arm_l_corr.abs()).max(r.arm_r_corr.abs());
            worst_leg_corr = worst_leg_corr.max(r.hip_l_corr.abs()).max(r.hip_r_corr.abs());
            max_step_delta = max_step_delta.max((r.arm_l_corr - prev_arm_l).abs());
            prev_arm_l = r.arm_l_corr;
        }

        assert!(worst_arm_corr <= shield.config.max_arm_roll_corr_rad + 1e-5);
        assert!(worst_leg_corr <= shield.config.max_leg_roll_corr_rad + 1e-5);
        assert!(
            max_step_delta < 0.05,
            "shield arm correction must be smoothly filtered (max step delta={max_step_delta})"
        );
    }
}
