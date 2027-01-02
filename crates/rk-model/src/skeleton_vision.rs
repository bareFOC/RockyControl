//! Pure-Rust orange+white humanoid skeleton tracker (`skeleton_vision`).
//!
//! Zero OpenCV, zero ML, zero external dependencies — runs identically on
//! Desktop, Android, and WebAssembly in a few milliseconds per frame.
//!
//! Pipeline:
//! 1. RGB -> HSV segmentation for Rocky's built-in orange landmarks
//!    (head crown, chest stripe, pelvis mark, both hands, both knees)
//!    and white limb/torso silhouette.
//! 2. Connected-component labeling (BFS) to find orange marker centroids.
//! 3. Geometric assignment + white-silhouette shoulder/hip estimation +
//!    connected-component shin tracing below each knee for accurate ankles/feet.
//! 4. 2D bone angle estimation (`deg` from straight down, coronal plane).

use std::collections::VecDeque;

/// Number of semantic anatomical keypoints predicted by Rocky's custom YOLO11n-Pose model.
pub const POSE20_COUNT: usize = 20;

/// Canonical 20-keypoint names matching `training/vision_pose/keypoints.json`.
pub const POSE20_NAMES: [&str; POSE20_COUNT] = [
    "head_crown",
    "head_front",
    "neck",
    "chest",
    "waist",
    "pelvis",
    "r_shoulder",
    "r_elbow",
    "r_wrist",
    "l_shoulder",
    "l_elbow",
    "l_wrist",
    "r_hip",
    "r_knee",
    "r_ankle",
    "r_toe",
    "l_hip",
    "l_knee",
    "l_ankle",
    "l_toe",
];

/// Bone edges `(start_idx, end_idx)` matching `training/vision_pose/keypoints.json`.
pub const POSE20_EDGES: [(usize, usize); 20] = [
    (0, 1),
    (0, 2),
    (1, 2),
    (2, 3),
    (3, 4),
    (4, 5),
    (3, 6),
    (6, 7),
    (7, 8),
    (3, 9),
    (9, 10),
    (10, 11),
    (5, 12),
    (12, 13),
    (13, 14),
    (14, 15),
    (5, 16),
    (16, 17),
    (17, 18),
    (18, 19),
];

/// Anatomical group ID per keypoint (0=head, 1=torso, 2=r_arm, 3=l_arm, 4=r_leg, 5=l_leg).
pub const POSE20_GROUPS: [u8; POSE20_COUNT] = [
    0, 0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5,
];

/// Detected 20-keypoint pose from Rocky's synthetic-trained YOLO11n-Pose ONNX model.
#[derive(Clone, Debug, PartialEq)]
pub struct Pose20Frame {
    pub width: u32,
    pub height: u32,
    pub conf: f32,
    /// Bounding box `[x0, y0, x1, y1]` in pixel coordinates.
    pub bbox: [f32; 4],
    /// Keypoints `(x_px, y_px, confidence)`.
    pub kpts: [(f32, f32, f32); POSE20_COUNT],
    pub latency_ms: f32,
}

/// Packed RGB8 frame (row-major, `len == width * height * 3`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RgbFrame {
    pub width: u32,
    pub height: u32,
    pub rgb: Vec<u8>,
}

/// 2D point in pixel coordinates (origin top-left).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point2 {
    pub x: f32,
    pub y: f32,
}

/// Detected 2D skeleton landmarks & coronal-plane limb angles for Rocky.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Skeleton2D {
    pub width: u32,
    pub height: u32,
    pub head: Option<Point2>,
    pub chest: Option<Point2>,
    pub pelvis: Option<Point2>,
    pub r_sh: Option<Point2>,
    pub l_sh: Option<Point2>,
    pub r_hand: Option<Point2>,
    pub l_hand: Option<Point2>,
    pub r_hip: Option<Point2>,
    pub l_hip: Option<Point2>,
    pub r_knee: Option<Point2>,
    pub l_knee: Option<Point2>,
    pub r_foot: Option<Point2>,
    pub l_foot: Option<Point2>,
    pub r_arm_deg: Option<f32>,
    pub l_arm_deg: Option<f32>,
    pub r_thigh_deg: Option<f32>,
    pub l_thigh_deg: Option<f32>,
    pub r_shin_deg: Option<f32>,
    pub l_shin_deg: Option<f32>,
    pub orange_blob_count: usize,
}

impl Skeleton2D {
    /// Returns drawable skeleton bone segments `(start, end)`.
    pub fn edges(&self) -> Vec<(Point2, Point2)> {
        let pairs = [
            (self.head, self.chest),
            (self.chest, self.pelvis),
            (self.chest, self.r_sh),
            (self.r_sh, self.r_hand),
            (self.chest, self.l_sh),
            (self.l_sh, self.l_hand),
            (self.pelvis, self.r_hip),
            (self.r_hip, self.r_knee),
            (self.r_knee, self.r_foot),
            (self.pelvis, self.l_hip),
            (self.l_hip, self.l_knee),
            (self.l_knee, self.l_foot),
        ];
        pairs
            .into_iter()
            .filter_map(|(a, b)| Some((a?, b?)))
            .collect()
    }

    /// Returns drawable landmarks `(point, is_orange_marker)`.
    pub fn joints(&self) -> Vec<(Point2, bool)> {
        let items = [
            (self.head, true),
            (self.chest, false),
            (self.pelvis, false),
            (self.r_sh, false),
            (self.l_sh, false),
            (self.r_hand, true),
            (self.l_hand, true),
            (self.r_hip, false),
            (self.l_hip, false),
            (self.r_knee, true),
            (self.l_knee, true),
            (self.r_foot, false),
            (self.l_foot, false),
        ];
        items
            .into_iter()
            .filter_map(|(p, orange)| Some((p?, orange)))
            .collect()
    }
}

#[derive(Clone, Copy, Debug)]
struct Blob {
    area: usize,
    cx: f32,
    cy: f32,
}

/// Converts RGB `(0..=255)` to HSV `(h_deg: 0..360, s: 0..=1, v: 0..=1)`.
#[inline]
fn rgb_to_hsv(r: u8, g: u8, b: u8) -> (f32, f32, f32) {
    let rf = r as f32 / 255.0;
    let gf = g as f32 / 255.0;
    let bf = b as f32 / 255.0;
    let max = rf.max(gf).max(bf);
    let min = rf.min(gf).min(bf);
    let d = max - min;
    let v = max;
    let s = if max > 1e-5 { d / max } else { 0.0 };
    let h = if d <= 1e-5 {
        0.0
    } else if (max - rf).abs() <= 1e-5 {
        60.0 * (((gf - bf) / d).rem_euclid(6.0))
    } else if (max - gf).abs() <= 1e-5 {
        60.0 * (((bf - rf) / d) + 2.0)
    } else {
        60.0 * (((rf - gf) / d) + 4.0)
    };
    (h, s, v)
}

#[inline]
fn angle_from_down_deg(a: Option<Point2>, b: Option<Point2>) -> Option<f32> {
    let (a, b) = (a?, b?);
    Some((b.x - a.x).atan2(b.y - a.y).to_degrees())
}

fn find_orange_blobs(mask: &[bool], w: usize, h: usize, min_area: usize) -> Vec<Blob> {
    let mut visited = vec![false; w * h];
    let mut q = VecDeque::new();
    let mut blobs = Vec::new();
    for y in 0..h {
        for x in 0..w {
            let start = y * w + x;
            if !mask[start] || visited[start] {
                continue;
            }
            visited[start] = true;
            q.clear();
            q.push_back((x, y));
            let mut area = 0usize;
            let mut sx = 0f64;
            let mut sy = 0f64;
            while let Some((cx, cy)) = q.pop_front() {
                area += 1;
                sx += cx as f64;
                sy += cy as f64;
                let nbrs = [
                    (cx.wrapping_sub(1), cy),
                    (cx + 1, cy),
                    (cx, cy.wrapping_sub(1)),
                    (cx, cy + 1),
                ];
                for (nx, ny) in nbrs {
                    if nx < w && ny < h {
                        let ni = ny * w + nx;
                        if mask[ni] && !visited[ni] {
                            visited[ni] = true;
                            q.push_back((nx, ny));
                        }
                    }
                }
            }
            if area >= min_area {
                blobs.push(Blob {
                    area,
                    cx: (sx / area as f64) as f32,
                    cy: (sy / area as f64) as f32,
                });
            }
        }
    }
    blobs
}

/// Detects Rocky's 2D skeleton from an RGB8 frame.
pub fn detect_rocky_skeleton(frame: &RgbFrame) -> Skeleton2D {
    let w = frame.width as usize;
    let h = frame.height as usize;
    let mut skel = Skeleton2D {
        width: frame.width,
        height: frame.height,
        ..Default::default()
    };
    if w == 0 || h == 0 || frame.rgb.len() < w * h * 3 {
        return skel;
    }

    // Focus on the central backdrop band (skips bright ceilings & bottom PSU LCD)
    let y_min = (h as f32 * 0.25) as usize;
    let y_max = (h as f32 * 0.86) as usize;
    let x_min = (w as f32 * 0.03) as usize;
    let x_max = (w as f32 * 0.97) as usize;

    let mut orange = vec![false; w * h];
    let mut white = vec![false; w * h];
    for y in y_min..y_max {
        for x in x_min..x_max {
            let idx = y * w + x;
            let p = idx * 3;
            let (hue, sat, val) = rgb_to_hsv(frame.rgb[p], frame.rgb[p + 1], frame.rgb[p + 2]);
            // Orange marker: hue ~10..46°, high saturation, bright
            if (8.0..=46.0).contains(&hue) && sat >= 0.44 && val >= 0.36 {
                orange[idx] = true;
            }
            // White body/limb silhouette
            if sat <= 0.22 && val >= 0.56 {
                white[idx] = true;
            }
        }
    }

    // Scale minimum blob area with image resolution (tuned for ~270x480 / 540x960)
    let scale = ((w * h) as f32 / (270.0 * 480.0)).max(0.25);
    let min_area = (18.0 * scale).round() as usize;
    let blobs = find_orange_blobs(&orange, w, h, min_area.max(6));
    skel.orange_blob_count = blobs.len();
    if blobs.is_empty() {
        return skel;
    }

    // Head = topmost orange blob
    let head = blobs.iter().copied().min_by(|a, b| a.cy.total_cmp(&b.cy));
    let Some(head_b) = head else {
        return skel;
    };
    let mid_x = head_b.cx;
    skel.head = Some(Point2 { x: head_b.cx, y: head_b.cy });

    // Hands = leftmost and rightmost orange blobs below the head
    let lower: Vec<Blob> = blobs
        .iter()
        .copied()
        .filter(|b| b.cy > head_b.cy + h as f32 * 0.04)
        .collect();
    if let Some(rh) = lower.iter().min_by(|a, b| a.cx.total_cmp(&b.cx))
        && rh.cx < mid_x - w as f32 * 0.06
    {
        skel.r_hand = Some(Point2 { x: rh.cx, y: rh.cy });
    }
    if let Some(lh) = lower.iter().max_by(|a, b| a.cx.total_cmp(&b.cx))
        && lh.cx > mid_x + w as f32 * 0.06
    {
        skel.l_hand = Some(Point2 { x: lh.cx, y: lh.cy });
    }

    // Center stripe (chest) and pelvis mark
    let x_tol = w as f32 * 0.06;
    let center_blobs: Vec<Blob> = lower
        .iter()
        .copied()
        .filter(|b| (b.cx - mid_x).abs() < x_tol)
        .collect();
    if let Some(cb) = center_blobs.iter().min_by(|a, b| a.cy.total_cmp(&b.cy)) {
        skel.chest = Some(Point2 { x: cb.cx, y: cb.cy });
    }
    if center_blobs.len() >= 2
        && let Some(pb) = center_blobs.iter().max_by(|a, b| a.cy.total_cmp(&b.cy))
    {
        skel.pelvis = Some(Point2 { x: pb.cx, y: pb.cy });
    }

    // Knees = pair of orange blobs below pelvis (or middle-lower band)
    let knee_min_y = skel
        .pelvis
        .map(|p| p.y + h as f32 * 0.05)
        .unwrap_or(head_b.cy + h as f32 * 0.20);
    let mut knees: Vec<Blob> = lower
        .iter()
        .copied()
        .filter(|b| b.cy > knee_min_y && (b.cx - mid_x).abs() < w as f32 * 0.28)
        .collect();
    knees.sort_by(|a, b| a.cx.total_cmp(&b.cx));
    if knees.len() >= 2 {
        let rk = knees[0];
        let lk = knees[knees.len() - 1];
        skel.r_knee = Some(Point2 { x: rk.cx, y: rk.cy });
        skel.l_knee = Some(Point2 { x: lk.cx, y: lk.cy });
    }

    // Shoulders from white silhouette bands left/right of chest
    if let Some(ch) = skel.chest {
        let y0 = (ch.y - h as f32 * 0.03).max(0.0) as usize;
        let y1 = (ch.y + h as f32 * 0.03).min(h as f32) as usize;
        let inner = (w as f32 * 0.02) as usize;
        let outer = (w as f32 * 0.11) as usize;
        let mean_band = |xs: usize, xe: usize| -> Option<Point2> {
            let (mut cnt, mut sx, mut sy) = (0usize, 0f64, 0f64);
            for y in y0..y1 {
                for x in xs..xe.min(w) {
                    if white[y * w + x] {
                        cnt += 1;
                        sx += x as f64;
                        sy += y as f64;
                    }
                }
            }
            (cnt >= 10).then(|| Point2 {
                x: (sx / cnt as f64) as f32,
                y: (sy / cnt as f64) as f32,
            })
        };
        let mx = mid_x as usize;
        skel.r_sh = mean_band(mx.saturating_sub(outer), mx.saturating_sub(inner));
        skel.l_sh = mean_band((mx + inner).min(w), (mx + outer).min(w));
    }

    // Hips offset laterally from pelvis
    if let Some(p) = skel.pelvis {
        let dx = w as f32 * 0.052;
        let dy = h as f32 * 0.018;
        skel.r_hip = Some(Point2 { x: p.x - dx, y: p.y + dy });
        skel.l_hip = Some(Point2 { x: p.x + dx, y: p.y + dy });
    }

    // Feet via connected-component white shin tracing below each knee
    let trace_foot = |knee: Option<Point2>| -> Option<Point2> {
        let k = knee?;
        let start_y = (k.y + h as f32 * 0.008) as usize;
        if start_y >= y_max {
            return None;
        }
        let mut visited = vec![false; w * h];
        let mut q = VecDeque::new();
        let kx = k.x as usize;
        // Find nearest white seed below knee
        let search_r = (w as f32 * 0.06) as isize;
        let mut seed = None;
        'find: for dy in 0..(h as f32 * 0.05) as usize {
            let y = start_y + dy;
            if y >= y_max {
                break;
            }
            for dx in -search_r..=search_r {
                let x = kx as isize + dx;
                if x >= 0 && (x as usize) < w {
                    let i = y * w + x as usize;
                    if white[i] {
                        seed = Some((x as usize, y));
                        break 'find;
                    }
                }
            }
        }
        let (sx0, sy0) = seed?;
        visited[sy0 * w + sx0] = true;
        q.push_back((sx0, sy0));
        let mut pts = Vec::new();
        while let Some((cx, cy)) = q.pop_front() {
            pts.push((cx, cy));
            if pts.len() > 8000 {
                break;
            }
            for (nx, ny) in [
                (cx.wrapping_sub(1), cy),
                (cx + 1, cy),
                (cx, cy + 1),
            ] {
                if nx < w && ny >= start_y && ny < y_max {
                    let ni = ny * w + nx;
                    if white[ni] && !visited[ni] {
                        visited[ni] = true;
                        q.push_back((nx, ny));
                    }
                }
            }
        }
        if pts.len() < 12 {
            return None;
        }
        pts.sort_by_key(|&(_, y)| y);
        let cut = (pts.len() as f32 * 0.80) as usize;
        let tail = &pts[cut..];
        let mx = tail.iter().map(|&(x, _)| x as f32).sum::<f32>() / tail.len() as f32;
        let my = tail.iter().map(|&(_, y)| y as f32).sum::<f32>() / tail.len() as f32;
        Some(Point2 { x: mx, y: my })
    };
    skel.r_foot = trace_foot(skel.r_knee);
    skel.l_foot = trace_foot(skel.l_knee);

    // Coronal-plane bone angles (deg from straight down)
    skel.r_arm_deg = angle_from_down_deg(skel.r_sh, skel.r_hand);
    skel.l_arm_deg = angle_from_down_deg(skel.l_sh, skel.l_hand);
    skel.r_thigh_deg = angle_from_down_deg(skel.r_hip, skel.r_knee);
    skel.l_thigh_deg = angle_from_down_deg(skel.l_hip, skel.l_knee);
    skel.r_shin_deg = angle_from_down_deg(skel.r_knee, skel.r_foot);
    skel.l_shin_deg = angle_from_down_deg(skel.l_knee, skel.l_foot);
    skel
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_and_blank_frames_do_not_panic() {
        let empty = RgbFrame { width: 0, height: 0, rgb: vec![] };
        assert_eq!(detect_rocky_skeleton(&empty).orange_blob_count, 0);

        let blank = RgbFrame {
            width: 64,
            height: 96,
            rgb: vec![40; 64 * 96 * 3],
        };
        let sk = detect_rocky_skeleton(&blank);
        assert_eq!(sk.orange_blob_count, 0);
        assert!(sk.edges().is_empty());
    }

    #[test]
    fn rgb_to_hsv_detects_orange() {
        let (h, s, v) = rgb_to_hsv(255, 110, 20);
        assert!((15.0..=32.0).contains(&h), "h={h}");
        assert!(s > 0.8);
        assert!(v > 0.9);
    }
}
