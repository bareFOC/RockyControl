//! Zero-ML, pure-Rust Motion-Diff + URDF Forward-Projection Joint Matcher.
//!
//! Designed for hands-free commissioning / auto-mapping:
//! 1. Capture `before` and `after` frames while nudging a single unknown motor channel.
//! 2. Compute the binary motion-diff mask (`MotionMask`) from raw RGB/luma planes.
//! 3. Project each candidate joint's predicted 3D link sweep (`+delta` and `-delta`)
//!    through a [`PinholeCamera`].
//! 4. Rank candidates by IoU + centroid proximity to identify `(joint_index, sign)`
//!    with zero neural networks, zero training data, and zero C++ / OpenCV dependencies.

use serde::{Deserialize, Serialize};

/// Simple right-handed pinhole camera used to project 3D URDF link positions into 2D pixels.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PinholeCamera {
    pub position: [f32; 3],
    pub target: [f32; 3],
    pub up: [f32; 3],
    /// Vertical field of view in radians.
    pub fov_y_rad: f32,
    pub width: u32,
    pub height: u32,
}

impl PinholeCamera {
    /// Front-facing camera looking toward the origin along `-Y` (ROS Z-Up).
    pub fn front_view(distance_m: f32, center_z_m: f32, width: u32, height: u32) -> Self {
        Self {
            position: [0.0, distance_m, center_z_m],
            target: [0.0, 0.0, center_z_m],
            up: [0.0, 0.0, 1.0],
            fov_y_rad: 50.0_f32.to_radians(),
            width,
            height,
        }
    }

    /// Side-facing camera looking toward the origin along `-X` (ROS Z-Up).
    pub fn side_view(distance_m: f32, center_z_m: f32, width: u32, height: u32) -> Self {
        Self {
            position: [distance_m, 0.0, center_z_m],
            target: [0.0, 0.0, center_z_m],
            up: [0.0, 0.0, 1.0],
            fov_y_rad: 50.0_f32.to_radians(),
            width,
            height,
        }
    }

    /// Projects a world-space 3D point into 2D pixel coordinates `[px_x, px_y]`.
    /// Returns `None` if the point lies behind or on the camera plane.
    pub fn project(&self, point: [f32; 3]) -> Option<[f32; 2]> {
        let forward = normalize3(sub3(self.target, self.position))?;
        let right = normalize3(cross3(forward, self.up))?;
        let true_up = cross3(right, forward);

        let rel = sub3(point, self.position);
        let z_cam = dot3(rel, forward);
        if z_cam <= 1e-4_f32 {
            return None;
        }
        let x_cam = dot3(rel, right);
        let y_cam = dot3(rel, true_up);

        let tan_half_fov = (self.fov_y_rad * 0.5_f32).tan();
        if tan_half_fov <= 1e-5_f32 || self.width == 0 || self.height == 0 {
            return None;
        }
        let aspect = (self.width as f32) / (self.height as f32);
        let ndc_x = x_cam / (z_cam * tan_half_fov * aspect);
        let ndc_y = y_cam / (z_cam * tan_half_fov);

        let px_x = (ndc_x * 0.5_f32 + 0.5_f32) * (self.width as f32);
        let px_y = (0.5_f32 - ndc_y * 0.5_f32) * (self.height as f32);
        Some([px_x, px_y])
    }
}

/// Binary motion mask produced by diffing `before` and `after` camera frames.
#[derive(Clone, Debug, PartialEq)]
pub struct MotionMask {
    pub width: u32,
    pub height: u32,
    /// Row-major `0` (static) or `1` (moved) entries of length `width * height`.
    pub active: Vec<u8>,
    pub active_count: usize,
    pub centroid: Option<[f32; 2]>,
    pub bbox: Option<[f32; 4]>, // [min_x, min_y, max_x, max_y]
}

impl MotionMask {
    /// Builds a motion mask from two tightly-packed RGB (`width * height * 3`) frames.
    /// A pixel is marked active when its mean per-channel absolute delta `>= threshold`.
    pub fn from_rgb_diff(
        before_rgb: &[u8],
        after_rgb: &[u8],
        width: u32,
        height: u32,
        threshold: u8,
    ) -> Option<Self> {
        let pixels = (width as usize).checked_mul(height as usize)?;
        let expected = pixels.checked_mul(3)?;
        if before_rgb.len() != expected || after_rgb.len() != expected {
            return None;
        }
        let thresh = threshold as u16;
        let mut active = vec![0u8; pixels];
        for p in 0..pixels {
            let base = p * 3;
            let dr = (before_rgb[base] as i16 - after_rgb[base] as i16).unsigned_abs();
            let dg = (before_rgb[base + 1] as i16 - after_rgb[base + 1] as i16).unsigned_abs();
            let db = (before_rgb[base + 2] as i16 - after_rgb[base + 2] as i16).unsigned_abs();
            if (dr + dg + db) / 3 >= thresh {
                active[p] = 1;
            }
        }
        Some(Self::finalize(width, height, active))
    }

    /// Builds a motion mask from two grayscale/luma (`width * height`) planes
    /// (e.g., Android CameraX `YUV_420_888` Y plane).
    pub fn from_luma_diff(
        before_y: &[u8],
        after_y: &[u8],
        width: u32,
        height: u32,
        threshold: u8,
    ) -> Option<Self> {
        let pixels = (width as usize).checked_mul(height as usize)?;
        if before_y.len() != pixels || after_y.len() != pixels {
            return None;
        }
        let mut active = vec![0u8; pixels];
        for p in 0..pixels {
            if before_y[p].abs_diff(after_y[p]) >= threshold {
                active[p] = 1;
            }
        }
        Some(Self::finalize(width, height, active))
    }

    /// Renders a predicted 2D swept motion mask from paired 3D world-space points
    /// (`before_pts[i] -> after_pts[i]`) drawn as thick segments.
    pub fn from_projected_sweep(
        camera: &PinholeCamera,
        before_pts: &[[f32; 3]],
        after_pts: &[[f32; 3]],
        radius_px: f32,
    ) -> Self {
        let pixels = (camera.width as usize).saturating_mul(camera.height as usize);
        let mut active = vec![0u8; pixels];
        let r = radius_px.max(1.0_f32);
        let r2 = r * r;
        let w = camera.width as i32;
        let h = camera.height as i32;

        for (bp, ap) in before_pts.iter().zip(after_pts.iter()) {
            let (Some(p0), Some(p1)) = (camera.project(*bp), camera.project(*ap)) else {
                continue;
            };
            // Skip effectively stationary points so static torso doesn't pollute the mask.
            let seg_dx = p1[0] - p0[0];
            let seg_dy = p1[1] - p0[1];
            if seg_dx * seg_dx + seg_dy * seg_dy < 0.25_f32 {
                continue;
            }
            let min_x = (p0[0].min(p1[0]) - r).floor().max(0.0) as i32;
            let max_x = (p0[0].max(p1[0]) + r).ceil().min((w - 1).max(0) as f32) as i32;
            let min_y = (p0[1].min(p1[1]) - r).floor().max(0.0) as i32;
            let max_y = (p0[1].max(p1[1]) + r).ceil().min((h - 1).max(0) as f32) as i32;

            for y in min_y..=max_y {
                for x in min_x..=max_x {
                    if point_to_segment_dist2(x as f32, y as f32, p0[0], p0[1], p1[0], p1[1]) <= r2
                    {
                        active[(y as usize) * (camera.width as usize) + (x as usize)] = 1;
                    }
                }
            }
        }
        Self::finalize(camera.width, camera.height, active)
    }

    fn finalize(width: u32, height: u32, active: Vec<u8>) -> Self {
        let mut count = 0usize;
        let mut sx = 0.0_f64;
        let mut sy = 0.0_f64;
        let mut min_x = f32::INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut max_y = f32::NEG_INFINITY;

        let w = width as usize;
        for (idx, &v) in active.iter().enumerate() {
            if v != 0 {
                let x = (idx % w) as f32;
                let y = (idx / w) as f32;
                count += 1;
                sx += x as f64;
                sy += y as f64;
                min_x = min_x.min(x);
                min_y = min_y.min(y);
                max_x = max_x.max(x);
                max_y = max_y.max(y);
            }
        }

        let (centroid, bbox) = if count > 0 {
            (
                Some([(sx / count as f64) as f32, (sy / count as f64) as f32]),
                Some([min_x, min_y, max_x, max_y]),
            )
        } else {
            (None, None)
        };

        Self {
            width,
            height,
            active,
            active_count: count,
            centroid,
            bbox,
        }
    }

    /// Intersection-over-Union (`0.0..=1.0`) against another mask of identical dimensions.
    pub fn iou(&self, other: &Self) -> f32 {
        if self.width != other.width || self.height != other.height {
            return 0.0;
        }
        let mut inter = 0usize;
        let mut union = 0usize;
        for (&a, &b) in self.active.iter().zip(other.active.iter()) {
            let ab = (a != 0) as u8;
            let bb = (b != 0) as u8;
            inter += (ab & bb) as usize;
            union += (ab | bb) as usize;
        }
        if union == 0 {
            0.0
        } else {
            (inter as f32) / (union as f32)
        }
    }
}

/// Predicted 3D link-point motion produced by nudging one candidate joint.
#[derive(Clone, Debug)]
pub struct CandidateSweep {
    pub joint_index: usize,
    /// `+1` for positive nudge direction, `-1` for negative.
    pub sign: i8,
    pub before_pts: Vec<[f32; 3]>,
    pub after_pts: Vec<[f32; 3]>,
}

/// Ranked match result for a candidate `(joint_index, sign)`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointMatch {
    pub joint_index: usize,
    pub sign: i8,
    /// Combined score (`0.0..=1.0`, weighted IoU + centroid proximity).
    pub score: f32,
    pub iou: f32,
    pub centroid_dist_px: f32,
}

/// Outcome of matching an observed camera motion mask against candidate joint sweeps.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MatchReport {
    /// Sorted highest-score first.
    pub candidates: Vec<JointMatch>,
    /// Margin ratio between #1 and #2 scores (`0.0` when ambiguous or empty, `1.0` when decisive).
    pub confidence: f32,
    pub observed_pixels: usize,
}

/// Matches an observed camera [`MotionMask`] against predicted 3D joint sweeps.
///
/// If `observed.active_count < min_motion_pixels`, returns an empty report so camera noise
/// never falsely assigns an unmoving joint.
pub fn match_moved_joint(
    observed: &MotionMask,
    camera: &PinholeCamera,
    sweeps: &[CandidateSweep],
    sweep_radius_px: f32,
    min_motion_pixels: usize,
) -> MatchReport {
    if observed.active_count < min_motion_pixels {
        return MatchReport {
            candidates: Vec::new(),
            confidence: 0.0,
            observed_pixels: observed.active_count,
        };
    }

    let diag = ((camera.width as f32).powi(2) + (camera.height as f32).powi(2))
        .sqrt()
        .max(1.0);
    let obs_c = observed.centroid.unwrap_or([0.0, 0.0]);

    let mut ranked: Vec<JointMatch> = sweeps
        .iter()
        .map(|sw| {
            let pred = MotionMask::from_projected_sweep(
                camera,
                &sw.before_pts,
                &sw.after_pts,
                sweep_radius_px,
            );
            let iou = observed.iou(&pred);
            let centroid_dist_px = match pred.centroid {
                Some(pc) => ((obs_c[0] - pc[0]).powi(2) + (obs_c[1] - pc[1]).powi(2)).sqrt(),
                None => diag,
            };
            let prox = (1.0_f32 - centroid_dist_px / (diag * 0.5_f32)).clamp(0.0, 1.0);
            let score = 0.75_f32 * iou + 0.25_f32 * prox;
            JointMatch {
                joint_index: sw.joint_index,
                sign: sw.sign,
                score,
                iou,
                centroid_dist_px,
            }
        })
        .collect();

    ranked.sort_by(|a, b| b.score.total_cmp(&a.score));

    let confidence = match ranked.as_slice() {
        [] => 0.0,
        [only] => only.score.clamp(0.0, 1.0),
        [best, second, ..] => {
            if best.score <= 1e-5_f32 {
                0.0
            } else {
                ((best.score - second.score) / best.score).clamp(0.0, 1.0)
            }
        }
    };

    MatchReport {
        candidates: ranked,
        confidence,
        observed_pixels: observed.active_count,
    }
}

#[inline]
fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn normalize3(v: [f32; 3]) -> Option<[f32; 3]> {
    let len = dot3(v, v).sqrt();
    if len <= 1e-6_f32 {
        None
    } else {
        Some([v[0] / len, v[1] / len, v[2] / len])
    }
}

#[inline]
fn point_to_segment_dist2(px: f32, py: f32, x0: f32, y0: f32, x1: f32, y1: f32) -> f32 {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len2 = dx * dx + dy * dy;
    let t = if len2 <= 1e-6_f32 {
        0.0
    } else {
        (((px - x0) * dx + (py - y0) * dy) / len2).clamp(0.0, 1.0)
    };
    let cx = x0 + t * dx;
    let cy = y0 + t * dy;
    (px - cx) * (px - cx) + (py - cy) * (py - cy)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mask_to_rgb(mask: &MotionMask) -> (Vec<u8>, Vec<u8>) {
        let pixels = (mask.width * mask.height) as usize;
        let before = vec![40u8; pixels * 3];
        let mut after = before.clone();
        for p in 0..pixels {
            if mask.active[p] != 0 {
                after[p * 3] = 220;
                after[p * 3 + 1] = 220;
                after[p * 3 + 2] = 220;
            }
        }
        (before, after)
    }

    #[test]
    fn matches_exact_joint_and_sign_from_synthetic_rgb_diff() {
        let cam = PinholeCamera::front_view(0.75, 0.22, 96, 96);

        let left_arm_pos = CandidateSweep {
            joint_index: 25, // l_shoulder_roll
            sign: 1,
            before_pts: vec![[0.06, 0.0, 0.30], [0.06, 0.0, 0.18]],
            after_pts: vec![[0.06, 0.0, 0.30], [0.14, 0.0, 0.22]],
        };
        let left_arm_neg = CandidateSweep {
            joint_index: 25,
            sign: -1,
            before_pts: vec![[0.06, 0.0, 0.30], [0.06, 0.0, 0.18]],
            after_pts: vec![[0.06, 0.0, 0.30], [0.02, 0.0, 0.17]],
        };
        let right_arm_pos = CandidateSweep {
            joint_index: 21, // r_shoulder_roll
            sign: 1,
            before_pts: vec![[-0.06, 0.0, 0.30], [-0.06, 0.0, 0.18]],
            after_pts: vec![[-0.06, 0.0, 0.30], [-0.14, 0.0, 0.22]],
        };
        let left_knee_pos = CandidateSweep {
            joint_index: 11, // l_knee_pitch
            sign: 1,
            before_pts: vec![[0.03, 0.0, 0.12], [0.03, 0.0, 0.02]],
            after_pts: vec![[0.03, 0.0, 0.12], [0.03, -0.06, 0.05]],
        };

        // Synthesize camera frames where the left arm swept outward (+1).
        let gt_mask = MotionMask::from_projected_sweep(
            &cam,
            &left_arm_pos.before_pts,
            &left_arm_pos.after_pts,
            4.0,
        );
        let (before_rgb, after_rgb) = mask_to_rgb(&gt_mask);
        let observed =
            MotionMask::from_rgb_diff(&before_rgb, &after_rgb, cam.width, cam.height, 40)
                .expect("valid rgb diff");

        let report = match_moved_joint(
            &observed,
            &cam,
            &[left_arm_pos, left_arm_neg, right_arm_pos, left_knee_pos],
            4.0,
            10,
        );
        assert_eq!(report.candidates[0].joint_index, 25);
        assert_eq!(report.candidates[0].sign, 1);
        assert!(report.candidates[0].iou > 0.99);
        assert!(report.confidence > 0.5);
    }

    #[test]
    fn static_scene_returns_empty_report() {
        let cam = PinholeCamera::front_view(0.75, 0.22, 64, 64);
        let frame = vec![100u8; 64 * 64 * 3];
        let observed = MotionMask::from_rgb_diff(&frame, &frame, 64, 64, 20).unwrap();
        let report = match_moved_joint(&observed, &cam, &[], 3.0, 10);
        assert!(report.candidates.is_empty());
        assert_eq!(report.confidence, 0.0);
    }
}
