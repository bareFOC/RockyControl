//! Zero-ML camera-assisted joint auto-mapping panel (`Auto-Map (Camera)`).
//!
//! Captures `before`/`after` luma frames from a platform [`CameraFrameProvider`]
//! (or synthesizes deterministic self-test frames directly from the URDF rig),
//! computes a binary motion mask, and ranks candidate `(joint_index, sign)` pairs
//! via [`rk_model::motion_match::match_moved_joint`].
//!
//! Platform-agnostic (Desktop, Android, WASM) with zero `std::fs` usage.
//! Explicitly never commands motor torque.

use egui::{Color32, ColorImage, CornerRadius, Margin, RichText, Stroke, TextureHandle, Vec2};
use rk_model::KinematicRig;
use rk_model::motion_match::{MatchReport, MotionMask, PinholeCamera, match_moved_joint};
pub use rk_model::skeleton_vision::{
    POSE20_EDGES, POSE20_GROUPS, POSE20_NAMES, Pose20Frame, RgbFrame,
};
use rk_model::skeleton_vision::{Skeleton2D, detect_rocky_skeleton};
use rk_proto::MAX_JOINTS;

use crate::{RockyStudioApp, theme};

const SELF_TEST_WIDTH: u32 = 160;
const SELF_TEST_HEIGHT: u32 = 120;
const MIN_MOTION_PIXELS: usize = 8;
const CONFIDENT_THRESHOLD: f32 = 0.35;
const FALLBACK_CENTER_Z_M: f32 = 0.22;

/// Single-plane grayscale/luma image (row-major, length `width * height`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LumaFrame {
    pub width: u32,
    pub height: u32,
    pub y: Vec<u8>,
}

/// Platform camera feed hook implemented by `apps/rk-android` (CameraX) or desktop backends.
pub trait CameraFrameProvider {
    fn is_available(&self) -> bool;

    fn permission_hint(&self) -> Option<&str> {
        None
    }

    fn request_permission(&mut self) {}

    fn set_active(&mut self, _active: bool) {}

    fn poll_latest_frame(&mut self) -> Option<LumaFrame>;

    fn poll_latest_rgb_frame(&mut self) -> Option<RgbFrame> {
        None
    }

    fn poll_latest_pose20(&mut self) -> Option<Pose20Frame> {
        None
    }
}

/// Default no-op camera provider for builds without a live camera feed.
#[derive(Default)]
pub struct NullCameraProvider;

impl CameraFrameProvider for NullCameraProvider {
    fn is_available(&self) -> bool {
        false
    }

    fn permission_hint(&self) -> Option<&str> {
        Some("Live camera feed unavailable on this build. Use Run Self-Test to verify matching.")
    }

    fn poll_latest_frame(&mut self) -> Option<LumaFrame> {
        None
    }
}

/// Preset pinhole camera orientation used for projecting URDF sweeps.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AutoMapView {
    #[default]
    Front,
    Side,
}

impl AutoMapView {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Front => "Front",
            Self::Side => "Side",
        }
    }

    pub fn pinhole_camera(
        self,
        distance_m: f32,
        center_z_m: f32,
        width: u32,
        height: u32,
    ) -> PinholeCamera {
        match self {
            Self::Front => PinholeCamera::front_view(distance_m, center_z_m, width, height),
            Self::Side => PinholeCamera::side_view(distance_m, center_z_m, width, height),
        }
    }
}

/// Image displayed in the preview pane of the Auto-Map panel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PreviewMode {
    #[default]
    Live,
    Before,
    After,
    DiffOverlay,
}

impl PreviewMode {
    pub const ALL: [Self; 4] = [Self::Live, Self::Before, Self::After, Self::DiffOverlay];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Live => "Live",
            Self::Before => "Before",
            Self::After => "After",
            Self::DiffOverlay => "Diff Overlay",
        }
    }
}

/// UI-local state for the collapsible `Auto-Map (Camera)` card in Calibration.
pub struct AutoMapUiState {
    pub expanded: bool,
    pub camera_view: AutoMapView,
    pub distance_m: f32,
    pub delta_rad: f32,
    pub threshold: u8,
    pub sweep_radius_px: f32,
    pub preview_mode: PreviewMode,
    pub self_test_joint: usize,
    pub self_test_sign: i8,
    pub before_frame: Option<LumaFrame>,
    pub after_frame: Option<LumaFrame>,
    pub live_frame: Option<LumaFrame>,
    pub live_rgb_frame: Option<RgbFrame>,
    pub live_pose20: Option<Pose20Frame>,
    pub live_skeleton: Option<Skeleton2D>,
    pub show_yolo_pose: bool,
    pub show_cv_skeleton: bool,
    pub show_urdf_overlay: bool,
    pub last_mask: Option<MotionMask>,
    pub last_report: Option<MatchReport>,
    pub status_text: String,
    pub preview_tex: Option<TextureHandle>,
    pub preview_dirty: bool,
    pub camera: Box<dyn CameraFrameProvider>,
}

impl Default for AutoMapUiState {
    fn default() -> Self {
        Self {
            expanded: false,
            camera_view: AutoMapView::Front,
            distance_m: 0.75,
            delta_rad: 0.26,
            threshold: 20,
            sweep_radius_px: 4.0,
            preview_mode: PreviewMode::Live,
            self_test_joint: 25,
            self_test_sign: 1,
            before_frame: None,
            after_frame: None,
            live_frame: None,
            live_rgb_frame: None,
            live_pose20: None,
            live_skeleton: None,
            show_yolo_pose: true,
            show_cv_skeleton: false,
            show_urdf_overlay: false,
            last_mask: None,
            last_report: None,
            status_text: "Ready. Does not command motor torque.".to_string(),
            preview_tex: None,
            preview_dirty: true,
            camera: Box::new(NullCameraProvider),
        }
    }
}

fn estimate_center_z(rig: &KinematicRig, pose: &[f32; MAX_JOINTS]) -> f32 {
    let links = rig.compute_link_transforms(pose);
    if links.is_empty() {
        return FALLBACK_CENTER_Z_M;
    }
    let mut min_z = f32::INFINITY;
    let mut max_z = f32::NEG_INFINITY;
    for iso in links.values() {
        let z = iso.translation.vector.z;
        min_z = min_z.min(z);
        max_z = max_z.max(z);
    }
    if min_z.is_finite() && max_z.is_finite() {
        0.5 * (min_z + max_z)
    } else {
        FALLBACK_CENTER_Z_M
    }
}

fn synthesize_luma_pair(mask: &MotionMask) -> (LumaFrame, LumaFrame) {
    let w = mask.width;
    let h = mask.height;
    let pixels = (w as usize).saturating_mul(h as usize);
    let mut before_y = vec![0u8; pixels];
    for row in 0..h {
        let grad = 36u8.saturating_add(((row * 24) / h.max(1)) as u8);
        for col in 0..w {
            before_y[(row * w + col) as usize] = grad;
        }
    }
    let mut after_y = before_y.clone();
    for (idx, &active) in mask.active.iter().enumerate() {
        if active != 0 && idx < after_y.len() {
            after_y[idx] = after_y[idx].saturating_add(165);
        }
    }
    (
        LumaFrame {
            width: w,
            height: h,
            y: before_y,
        },
        LumaFrame {
            width: w,
            height: h,
            y: after_y,
        },
    )
}

/// Synthesizes `160x120` grayscale before/after frames from `rig.candidate_sweeps`,
/// runs [`MotionMask::from_luma_diff`], and ranks matches with [`match_moved_joint`].
#[allow(clippy::too_many_arguments)]
pub fn run_self_test_match(
    rig: &KinematicRig,
    pose: &[f32; MAX_JOINTS],
    view: AutoMapView,
    distance_m: f32,
    delta_rad: f32,
    sweep_radius_px: f32,
    threshold: u8,
    joint_index: usize,
    sign: i8,
) -> Option<(LumaFrame, LumaFrame, MotionMask, MatchReport)> {
    let norm_sign: i8 = if sign >= 0 { 1 } else { -1 };
    let sweeps = rig.candidate_sweeps(pose, delta_rad);
    let target = sweeps
        .iter()
        .find(|s| s.joint_index == joint_index && s.sign == norm_sign)?;

    let center_z = estimate_center_z(rig, pose);
    let cam = view.pinhole_camera(distance_m, center_z, SELF_TEST_WIDTH, SELF_TEST_HEIGHT);
    let gt_mask = MotionMask::from_projected_sweep(
        &cam,
        &target.before_pts,
        &target.after_pts,
        sweep_radius_px,
    );
    let (before, after) = synthesize_luma_pair(&gt_mask);
    let observed =
        MotionMask::from_luma_diff(&before.y, &after.y, before.width, before.height, threshold)?;
    let report = match_moved_joint(&observed, &cam, &sweeps, sweep_radius_px, MIN_MOTION_PIXELS);
    Some((before, after, observed, report))
}

fn build_preview_color_image(state: &AutoMapUiState) -> Option<ColorImage> {
    let frame = match state.preview_mode {
        PreviewMode::Live => state.live_frame.as_ref(),
        PreviewMode::Before => state.before_frame.as_ref(),
        PreviewMode::After => state.after_frame.as_ref(),
        PreviewMode::DiffOverlay => state.after_frame.as_ref().or(state.before_frame.as_ref()),
    }?;
    let pixels = (frame.width as usize).checked_mul(frame.height as usize)?;
    if frame.y.len() != pixels || frame.width == 0 || frame.height == 0 {
        return None;
    }

    let overlay_mask = if state.preview_mode == PreviewMode::DiffOverlay {
        state
            .last_mask
            .as_ref()
            .filter(|m| m.width == frame.width && m.height == frame.height)
    } else {
        None
    };

    let mut rgba = Vec::with_capacity(pixels);
    for (i, &lum) in frame.y.iter().enumerate() {
        let is_active = overlay_mask.is_some_and(|m| m.active[i] != 0);
        let color = if is_active {
            // Blend active diff pixels with bright red overlay for crisp visual feedback.
            let r = (lum as u16 / 4 + 190).min(255) as u8;
            let g = (lum as u16 / 3).min(255) as u8;
            let b = (lum as u16 / 3).min(255) as u8;
            Color32::from_rgb(r, g, b)
        } else {
            Color32::from_gray(lum)
        };
        rgba.push(color);
    }

    Some(ColorImage {
        size: [frame.width as usize, frame.height as usize],
        source_size: Vec2::new(frame.width as f32, frame.height as f32),
        pixels: rgba,
    })
}

fn ensure_self_test_joint_valid(state: &mut AutoMapUiState, rig: &KinematicRig) {
    if rig.joints.is_empty() {
        state.self_test_joint = 0;
        return;
    }
    if !rig.joints.iter().any(|j| j.index == state.self_test_joint) {
        state.self_test_joint = rig.joints[0].index;
    }
}

fn joint_label(rig: &KinematicRig, idx: usize) -> String {
    rig.joints
        .iter()
        .find(|j| j.index == idx)
        .map(|j| j.label.clone())
        .unwrap_or_else(|| format!("joint_{idx}"))
}

impl RockyStudioApp {
    pub(crate) fn run_auto_map_match_from_captures(&mut self) {
        let (Some(before), Some(after)) = (
            self.auto_map_ui.before_frame.as_ref(),
            self.auto_map_ui.after_frame.as_ref(),
        ) else {
            self.auto_map_ui.status_text =
                "Capture both Before and After frames first.".to_string();
            return;
        };
        if before.width != after.width || before.height != after.height {
            self.auto_map_ui.status_text =
                "Before and After frames have different dimensions.".to_string();
            return;
        }
        let Some(mask) = MotionMask::from_luma_diff(
            &before.y,
            &after.y,
            before.width,
            before.height,
            self.auto_map_ui.threshold,
        ) else {
            self.auto_map_ui.status_text = "Invalid luma plane size for diff.".to_string();
            return;
        };

        let pose = self.model.latest_telemetry.measured_rad;
        let center_z = estimate_center_z(&self.model.rig, &pose);
        let cam = self.auto_map_ui.camera_view.pinhole_camera(
            self.auto_map_ui.distance_m,
            center_z,
            before.width,
            before.height,
        );
        let sweeps = self
            .model
            .rig
            .candidate_sweeps(&pose, self.auto_map_ui.delta_rad);
        let report = match_moved_joint(
            &mask,
            &cam,
            &sweeps,
            self.auto_map_ui.sweep_radius_px,
            MIN_MOTION_PIXELS,
        );

        let status = if let Some(best) = report.candidates.first() {
            format!("Looks like {} moved!", joint_label(&self.model.rig, best.joint_index))
        } else {
            "No clear move spotted — try moving the joint a bit more.".to_string()
        };
        self.auto_map_ui.last_mask = Some(mask);
        self.auto_map_ui.last_report = Some(report);
        self.auto_map_ui.preview_mode = PreviewMode::DiffOverlay;
        self.auto_map_ui.preview_dirty = true;
        self.auto_map_ui.status_text = status;
    }

    pub(crate) fn run_auto_map_self_test(&mut self) {
        ensure_self_test_joint_valid(&mut self.auto_map_ui, &self.model.rig);
        let pose = self.model.rig.default_pose();
        let joint = self.auto_map_ui.self_test_joint;
        let sign = self.auto_map_ui.self_test_sign;

        let Some((before, after, mask, report)) = run_self_test_match(
            &self.model.rig,
            &pose,
            self.auto_map_ui.camera_view,
            self.auto_map_ui.distance_m,
            self.auto_map_ui.delta_rad,
            self.auto_map_ui.sweep_radius_px,
            self.auto_map_ui.threshold,
            joint,
            sign,
        ) else {
            self.auto_map_ui.status_text =
                format!("Self-test failed: joint #{joint} not found in active rig.");
            return;
        };

        let status = if let Some(best) = report.candidates.first() {
            format!(
                "Self-test: expected #{} ({:+}) -> got #{} {} ({:+}) · {:.0}% IoU · {:.0}% conf.",
                joint,
                sign,
                best.joint_index,
                joint_label(&self.model.rig, best.joint_index),
                best.sign,
                best.iou * 100.0,
                report.confidence * 100.0,
            )
        } else {
            format!(
                "Self-test produced no motion mask ({} px moved). Try increasing Delta or Radius.",
                mask.active_count
            )
        };

        self.auto_map_ui.before_frame = Some(before);
        self.auto_map_ui.after_frame = Some(after);
        self.auto_map_ui.last_mask = Some(mask);
        self.auto_map_ui.last_report = Some(report);
        self.auto_map_ui.preview_mode = PreviewMode::DiffOverlay;
        self.auto_map_ui.preview_dirty = true;
        self.auto_map_ui.status_text = status;
    }

    pub(crate) fn render_auto_map_panel(&mut self, ui: &mut egui::Ui) {
        self.auto_map_ui
            .camera
            .set_active(self.auto_map_ui.expanded);

        if self.auto_map_ui.expanded {
            if let Some(p20) = self.auto_map_ui.camera.poll_latest_pose20() {
                self.auto_map_ui.live_pose20 = Some(p20);
            }
            if let Some(rgb) = self.auto_map_ui.camera.poll_latest_rgb_frame() {
                // Keep a grayscale copy for Before/After/Match compatibility
                let mut y = Vec::with_capacity((rgb.width * rgb.height) as usize);
                for px in rgb.rgb.chunks_exact(3) {
                    y.push((0.299 * px[0] as f32 + 0.587 * px[1] as f32 + 0.114 * px[2] as f32) as u8);
                }
                self.auto_map_ui.live_frame = Some(LumaFrame {
                    width: rgb.width,
                    height: rgb.height,
                    y,
                });
                if self.auto_map_ui.show_cv_skeleton {
                    self.auto_map_ui.live_skeleton = Some(detect_rocky_skeleton(&rgb));
                }
                self.auto_map_ui.live_rgb_frame = Some(rgb);
                if self.auto_map_ui.preview_mode == PreviewMode::Live {
                    self.auto_map_ui.preview_dirty = true;
                }
            } else if let Some(frame) = self.auto_map_ui.camera.poll_latest_frame() {
                self.auto_map_ui.live_frame = Some(frame);
                if self.auto_map_ui.preview_mode == PreviewMode::Live {
                    self.auto_map_ui.preview_dirty = true;
                }
            }
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(66));
        }

        let mut select_joint_req: Option<usize> = None;
        let mut flip_sign_req: Option<usize> = None;

        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());

            // Status badge row
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Point the camera at Rocky")
                        .strong()
                        .size(13.5)
                        .color(theme::ink_primary()),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let cam_ok = self.auto_map_ui.camera.is_available();
                    let (badge_txt, badge_fg, badge_bg) = if cam_ok {
                        (
                            "Camera Ready",
                            theme::accent_nominal(),
                            theme::accent_nominal_soft(),
                        )
                    } else {
                        ("Camera Off", theme::ink_secondary(), theme::bg_subtle())
                    };
                    egui::Frame::new()
                        .fill(badge_bg)
                        .stroke(Stroke::new(1.0, badge_fg))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(7, 2))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(badge_txt)
                                    .strong()
                                    .size(10.5)
                                    .color(badge_fg),
                            );
                        });
                });
            });

            if !self.auto_map_ui.expanded {
                return;
            }

            ui.add_space(4.0);
            theme::muted_caption(
                ui,
                "1. Snap Before  ->  2. Move one joint  ->  3. Snap After  ->  4. Match",
            );

            // Camera availability / permission hint
            let cam_available = self.auto_map_ui.camera.is_available();
            if !cam_available {
                ui.add_space(6.0);
                let hint = self
                    .auto_map_ui
                    .camera
                    .permission_hint()
                    .unwrap_or("Allow camera access to use this feature.")
                    .to_string();
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 4.0);
                    ui.label(
                        RichText::new(hint)
                            .size(11.5)
                            .color(theme::accent_drive_ink()),
                    );
                    if cfg!(target_os = "android")
                        && ui
                            .add(
                                egui::Button::new(
                                    RichText::new("Allow Camera").strong().size(11.5),
                                )
                                .corner_radius(CornerRadius::same(7)),
                            )
                            .clicked()
                    {
                        self.auto_map_ui.camera.request_permission();
                    }
                });
            }

            ui.add_space(10.0);

            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut self.auto_map_ui.show_yolo_pose, "YOLO11n-Pose (20kp)");
                ui.checkbox(&mut self.auto_map_ui.show_cv_skeleton, "CV Heuristic");
                ui.checkbox(&mut self.auto_map_ui.show_urdf_overlay, "URDF 28-DoF (amber)");
            });
            ui.add_space(6.0);

            // Refresh texture if dirty
            if self.auto_map_ui.preview_dirty {
                let color_img = if self.auto_map_ui.preview_mode == PreviewMode::Live
                    && let Some(rgb) = &self.auto_map_ui.live_rgb_frame
                {
                    let len = (rgb.width * rgb.height * 3) as usize;
                    (rgb.rgb.len() >= len).then(|| {
                        ColorImage::from_rgb([rgb.width as usize, rgb.height as usize], &rgb.rgb[..len])
                    })
                } else {
                    build_preview_color_image(&self.auto_map_ui)
                };
                if let Some(color_img) = color_img {
                    if let Some(tex) = &mut self.auto_map_ui.preview_tex {
                        tex.set(color_img, egui::TextureOptions::LINEAR);
                    } else {
                        self.auto_map_ui.preview_tex = Some(ui.ctx().load_texture(
                            "auto_map_preview",
                            color_img,
                            egui::TextureOptions::LINEAR,
                        ));
                    }
                } else {
                    self.auto_map_ui.preview_tex = None;
                }
                self.auto_map_ui.preview_dirty = false;
            }

            // Large clean camera preview frame at natural aspect ratio
            let (nat_w, nat_h) = self
                .auto_map_ui
                .preview_tex
                .as_ref()
                .map(|t| {
                    let s = t.size_vec2();
                    (s.x.max(1.0), s.y.max(1.0))
                })
                .unwrap_or((3.0, 4.0));
            let max_h = 460.0_f32;
            let mut preview_w = ui.available_width().clamp(200.0, 440.0);
            let mut preview_h = (preview_w * nat_h / nat_w).round();
            if preview_h > max_h {
                preview_h = max_h;
                preview_w = (preview_h * nat_w / nat_h).round();
            }
            if let Some(tex) = &self.auto_map_ui.preview_tex {
                let frame = egui::Frame::new()
                    .fill(Color32::from_rgb(12, 16, 22))
                    .stroke(Stroke::new(1.0, theme::border_strong()))
                    .corner_radius(CornerRadius::same(8));
                let inner = frame.show(ui, |ui| {
                    ui.add(
                        egui::Image::new((tex.id(), Vec2::new(preview_w, preview_h)))
                            .corner_radius(CornerRadius::same(7)),
                    )
                });
                let img_rect = inner.inner.rect;
                let painter = ui.painter_at(img_rect);

                // Overlay 1: Real 28-DoF URDF FK skeleton (amber/gold), auto-aligned to robot head/pelvis if detected
                if self.auto_map_ui.show_urdf_overlay {
                    let pose = self.model.latest_telemetry.measured_rad;
                    let transforms = self.model.rig.compute_link_transforms(&pose);
                    let pts_3d: Vec<([f32; 3], [f32; 3])> = self
                        .model
                        .rig
                        .joints
                        .iter()
                        .filter_map(|j| {
                            let parent = transforms.get(&j.parent_link)?.translation.vector;
                            let child = transforms.get(&j.child_link)?.translation.vector;
                            Some(([parent.x, parent.y, parent.z], [child.x, child.y, child.z]))
                        })
                        .collect();
                    if !pts_3d.is_empty() {
                        let (mut min_x, mut max_x) = (f32::MAX, f32::MIN);
                        let (mut min_z, mut max_z) = (f32::MAX, f32::MIN);
                        for (a, b) in &pts_3d {
                            min_x = min_x.min(a[0]).min(b[0]);
                            max_x = max_x.max(a[0]).max(b[0]);
                            min_z = min_z.min(a[2]).min(b[2]);
                            max_z = max_z.max(a[2]).max(b[2]);
                        }
                        let span_z = (max_z - min_z).max(0.15);
                        let cx_3d = 0.5 * (min_x + max_x);
                        let (target_cx, target_top_y, target_h) = if let Some(sk) =
                            &self.auto_map_ui.live_skeleton
                            && sk.width > 0
                            && sk.height > 0
                            && let (Some(hd), Some(pl)) = (sk.head, sk.pelvis)
                        {
                            let sx = img_rect.width() / sk.width as f32;
                            let sy = img_rect.height() / sk.height as f32;
                            let torso_px = (pl.y - hd.y).abs() * sy;
                            (
                                img_rect.left() + hd.x * sx,
                                img_rect.top() + hd.y * sy,
                                (torso_px * 2.15).max(img_rect.height() * 0.35),
                            )
                        } else {
                            (
                                img_rect.center().x,
                                img_rect.top() + img_rect.height() * 0.16,
                                img_rect.height() * 0.68,
                            )
                        };
                        let px_per_m = target_h / span_z;
                        let proj = |p: [f32; 3]| -> egui::Pos2 {
                            egui::pos2(
                                target_cx + (p[0] - cx_3d) * px_per_m,
                                target_top_y + (max_z - p[2]) * px_per_m,
                            )
                        };
                        let bone_col = Color32::from_rgba_unmultiplied(255, 184, 28, 220);
                        let dot_col = Color32::from_rgba_unmultiplied(255, 220, 90, 240);
                        for (a, b) in &pts_3d {
                            let pa = proj(*a);
                            let pb = proj(*b);
                            painter.line_segment([pa, pb], Stroke::new(1.8, bone_col));
                            painter.circle_filled(pb, 2.6, dot_col);
                        }
                    }
                }

                // Overlay 2: YOLO11n-Pose 20-keypoint neural detector (color-coded limbs + bbox)
                if self.auto_map_ui.show_yolo_pose
                    && let Some(p20) = &self.auto_map_ui.live_pose20
                    && p20.width > 0
                    && p20.height > 0
                {
                    let sx = img_rect.width() / p20.width as f32;
                    let sy = img_rect.height() / p20.height as f32;
                    let to_pos = |x: f32, y: f32| {
                        egui::pos2(img_rect.left() + x * sx, img_rect.top() + y * sy)
                    };
                    let group_col = |g: u8| -> Color32 {
                        match g {
                            0 => Color32::from_rgb(255, 220, 60),  // head
                            1 => Color32::from_rgb(0, 230, 255),   // torso
                            2 => Color32::from_rgb(255, 95, 95),   // r_arm
                            3 => Color32::from_rgb(100, 255, 120), // l_arm
                            4 => Color32::from_rgb(255, 160, 40),  // r_leg
                            _ => Color32::from_rgb(160, 130, 255), // l_leg
                        }
                    };
                    let b0 = to_pos(p20.bbox[0], p20.bbox[1]);
                    let b1 = to_pos(p20.bbox[2], p20.bbox[3]);
                    painter.rect_stroke(
                        egui::Rect::from_two_pos(b0, b1),
                        CornerRadius::same(4),
                        Stroke::new(1.5, Color32::from_rgba_unmultiplied(0, 255, 180, 180)),
                        egui::StrokeKind::Inside,
                    );
                    for &(a, b) in &POSE20_EDGES {
                        let (xa, ya, ca) = p20.kpts[a];
                        let (xb, yb, cb) = p20.kpts[b];
                        if ca >= 0.30 && cb >= 0.30 {
                            painter.line_segment(
                                [to_pos(xa, ya), to_pos(xb, yb)],
                                Stroke::new(2.8, group_col(POSE20_GROUPS[b])),
                            );
                        }
                    }
                    for (idx, &(x, y, c)) in p20.kpts.iter().enumerate() {
                        if c < 0.25 {
                            continue;
                        }
                        let pt = to_pos(x, y);
                        let col = group_col(POSE20_GROUPS[idx]);
                        if c >= 0.50 {
                            painter.circle_filled(pt, 4.2, col);
                            painter.circle_stroke(pt, 4.2, Stroke::new(1.0, Color32::BLACK));
                        } else {
                            painter.circle_stroke(pt, 3.8, Stroke::new(1.8, col));
                        }
                    }
                }

                // Overlay 3: Pure-Rust CV skeleton (cyan bones + orange/green dots)
                if self.auto_map_ui.show_cv_skeleton
                    && let Some(sk) = &self.auto_map_ui.live_skeleton
                    && sk.width > 0
                    && sk.height > 0
                {
                    let sx = img_rect.width() / sk.width as f32;
                    let sy = img_rect.height() / sk.height as f32;
                    let to_pos = |p: rk_model::skeleton_vision::Point2| {
                        egui::pos2(img_rect.left() + p.x * sx, img_rect.top() + p.y * sy)
                    };
                    let edge_col = Color32::from_rgb(0, 230, 255);
                    for (a, b) in sk.edges() {
                        painter.line_segment([to_pos(a), to_pos(b)], Stroke::new(2.6, edge_col));
                    }
                    for (p, is_orange) in sk.joints() {
                        let c = to_pos(p);
                        let fill = if is_orange {
                            Color32::from_rgb(255, 95, 15)
                        } else {
                            Color32::from_rgb(0, 255, 140)
                        };
                        painter.circle_filled(c, 4.5, fill);
                        painter.circle_stroke(c, 4.5, Stroke::new(1.0, Color32::BLACK));
                    }
                }

                // Live YOLO11n-Pose status readout strip
                if self.auto_map_ui.show_yolo_pose
                    && let Some(p20) = &self.auto_map_ui.live_pose20
                {
                    let vis_count = p20.kpts.iter().filter(|k| k.2 >= 0.30).count();
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "YOLO11n-Pose  conf {:.2} · {:.1} ms · {}/20 kpts",
                            p20.conf, p20.latency_ms, vis_count
                        ))
                        .monospace()
                        .size(10.5)
                        .color(theme::accent_nominal()),
                    );
                }

                // Live coronal-plane joint angle strip
                if self.auto_map_ui.show_cv_skeleton
                    && let Some(sk) = &self.auto_map_ui.live_skeleton
                    && sk.orange_blob_count > 0
                {
                    let fmt = |v: Option<f32>| {
                        v.map(|d| format!("{d:+.0}°"))
                            .unwrap_or_else(|| "--".to_string())
                    };
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "CV  R arm {} · L arm {} · R thigh {} · L thigh {} · R shin {} · L shin {}",
                            fmt(sk.r_arm_deg),
                            fmt(sk.l_arm_deg),
                            fmt(sk.r_thigh_deg),
                            fmt(sk.l_thigh_deg),
                            fmt(sk.r_shin_deg),
                            fmt(sk.l_shin_deg),
                        ))
                        .monospace()
                        .size(10.5)
                        .color(theme::ink_secondary()),
                    );
                }
            } else {
                let (rect, _) = ui.allocate_exact_size(
                    Vec2::new(preview_w, preview_h),
                    egui::Sense::hover(),
                );
                let painter = ui.painter();
                painter.rect(
                    rect,
                    CornerRadius::same(8),
                    Color32::from_rgb(15, 20, 28),
                    Stroke::new(1.0, theme::border_hairline()),
                    egui::StrokeKind::Inside,
                );
                painter.text(
                    rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "Waiting for camera...",
                    egui::FontId::proportional(13.0),
                    Color32::from_rgb(148, 163, 184),
                );
            }

            ui.add_space(10.0);

            // Simple 1-2-3 action buttons
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(8.0, 8.0);
                let can_capture = self.auto_map_ui.live_frame.is_some();
                if ui
                    .add_enabled(
                        can_capture,
                        egui::Button::new(RichText::new("1. Snap Before").strong().size(13.0))
                            .min_size(Vec2::new(112.0, 38.0))
                            .corner_radius(CornerRadius::same(8)),
                    )
                    .clicked()
                {
                    self.auto_map_ui.before_frame = self.auto_map_ui.live_frame.clone();
                    self.auto_map_ui.preview_mode = PreviewMode::Before;
                    self.auto_map_ui.preview_dirty = true;
                    self.auto_map_ui.status_text =
                        "Now move one joint, then tap 2. Snap After.".to_string();
                }
                if ui
                    .add_enabled(
                        can_capture,
                        egui::Button::new(RichText::new("2. Snap After").strong().size(13.0))
                            .min_size(Vec2::new(108.0, 38.0))
                            .corner_radius(CornerRadius::same(8)),
                    )
                    .clicked()
                {
                    self.auto_map_ui.after_frame = self.auto_map_ui.live_frame.clone();
                    self.auto_map_ui.preview_mode = PreviewMode::After;
                    self.auto_map_ui.preview_dirty = true;
                    self.auto_map_ui.status_text = "Ready! Tap 3. Match.".to_string();
                }
                let can_match = self.auto_map_ui.before_frame.is_some()
                    && self.auto_map_ui.after_frame.is_some();
                if ui
                    .add_enabled(
                        can_match,
                        egui::Button::new(
                            RichText::new("3. Match")
                                .strong()
                                .size(13.0)
                                .color(Color32::WHITE),
                        )
                        .fill(theme::accent_primary())
                        .min_size(Vec2::new(96.0, 38.0))
                        .corner_radius(CornerRadius::same(8)),
                    )
                    .clicked()
                {
                    self.run_auto_map_match_from_captures();
                }
                if ui
                    .add(
                        egui::Button::new(RichText::new("Clear").size(12.5))
                            .min_size(Vec2::new(66.0, 38.0))
                            .corner_radius(CornerRadius::same(8)),
                    )
                    .clicked()
                {
                    self.auto_map_ui.before_frame = None;
                    self.auto_map_ui.after_frame = None;
                    self.auto_map_ui.last_mask = None;
                    self.auto_map_ui.last_report = None;
                    self.auto_map_ui.preview_mode = PreviewMode::Live;
                    self.auto_map_ui.preview_dirty = true;
                    self.auto_map_ui.status_text = "Cleared. Ready to start again.".to_string();
                }
            });

            // Friendly status line
            ui.add_space(6.0);
            ui.label(
                RichText::new(&self.auto_map_ui.status_text)
                    .size(12.0)
                    .color(theme::ink_secondary()),
            );

            // Clean top match card (no IoU / px / sign math jargon)
            if let Some(report) = &self.auto_map_ui.last_report {
                ui.add_space(10.0);
                if let Some(m) = report.candidates.first() {
                    let name = joint_label(&self.model.rig, m.joint_index);
                    let confident = report.confidence >= CONFIDENT_THRESHOLD;
                    egui::Frame::new()
                        .fill(theme::bg_panel())
                        .stroke(Stroke::new(
                            1.5,
                            if confident {
                                theme::accent_primary()
                            } else {
                                theme::accent_drive()
                            },
                        ))
                        .corner_radius(CornerRadius::same(10))
                        .inner_margin(Margin::symmetric(12, 10))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.label(
                                RichText::new(if confident {
                                    format!("{name} moved!")
                                } else {
                                    format!("Maybe {name} moved?")
                                })
                                .strong()
                                .size(15.0)
                                .color(theme::ink_primary()),
                            );
                            ui.add_space(6.0);
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing = egui::vec2(8.0, 6.0);
                                if ui
                                    .add(
                                        egui::Button::new(
                                            RichText::new("Select")
                                                .strong()
                                                .size(12.5)
                                                .color(Color32::WHITE),
                                        )
                                        .fill(theme::accent_primary())
                                        .min_size(Vec2::new(82.0, 34.0))
                                        .corner_radius(CornerRadius::same(7)),
                                    )
                                    .clicked()
                                {
                                    select_joint_req = Some(m.joint_index);
                                }
                                let can_flip = m.joint_index < self.model.calibration.len();
                                if ui
                                    .add_enabled(
                                        can_flip,
                                        egui::Button::new(
                                            RichText::new("Flip Direction").size(12.5),
                                        )
                                        .min_size(Vec2::new(108.0, 34.0))
                                        .corner_radius(CornerRadius::same(7)),
                                    )
                                    .clicked()
                                {
                                    flip_sign_req = Some(m.joint_index);
                                }
                            });
                        });
                } else {
                    ui.label(
                        RichText::new("Couldn't spot a clear move — try moving the joint a bit more!")
                            .size(12.0)
                            .color(theme::accent_drive_ink()),
                    );
                }
            }
        });

        if let Some(idx) = select_joint_req {
            self.model.selected_joint = idx;
            self.auto_map_ui.status_text = format!(
                "Selected joint #{idx} {}.",
                joint_label(&self.model.rig, idx)
            );
        }
        if let Some(idx) = flip_sign_req {
            self.model.toggle_invert(idx);
            self.auto_map_ui.status_text = format!(
                "Queued sign flip for joint #{idx} {} in pending_config.",
                joint_label(&self.model.rig, idx)
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rk_model::StudioModel;

    #[test]
    fn self_test_match_identifies_shoulder_roll_positive() {
        let model = StudioModel::new_default();
        let pose = model.rig.default_pose();
        let target = model
            .rig
            .joints
            .iter()
            .find(|j| j.name.contains("l_shoulder_roll") || j.name.contains("r_shoulder_roll"))
            .expect("default rig should have a shoulder roll joint");

        let (before, after, mask, report) = run_self_test_match(
            &model.rig,
            &pose,
            AutoMapView::Front,
            0.75,
            0.26,
            4.0,
            20,
            target.index,
            1,
        )
        .expect("self-test match should succeed");

        assert_eq!(before.width, SELF_TEST_WIDTH);
        assert_eq!(before.height, SELF_TEST_HEIGHT);
        assert_eq!(after.y.len(), (SELF_TEST_WIDTH * SELF_TEST_HEIGHT) as usize);
        assert!(mask.active_count >= MIN_MOTION_PIXELS);
        assert!(!report.candidates.is_empty());
        let best = &report.candidates[0];
        assert_eq!(best.joint_index, target.index);
        assert_eq!(best.sign, 1);
        assert!(best.iou > 0.95);
    }
}
