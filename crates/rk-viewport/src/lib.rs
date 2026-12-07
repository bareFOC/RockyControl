//! Layer 4 — Embedded 3D Mirror Viewport (`rk-viewport`).
//!
//! Renders inside `egui::PaintCallback` sharing `eframe`'s `Arc<glow::Context>` (`glow 0.17`):
//! - Solid PBR meshes tracking live `measured_rad` + live IMU `(pitch, roll)` tilt & foot grounding
//! - Translucent cyan wireframe ghost tracking `target_rad` in `Drive` mode
//! - Orange -> Red heat-tinting when joint `current_ma` > 70% rated current (1400 mA)
//! - Always-fit-to-view auto-framing camera with horizontal turntable world rotation
//! - Direct 3D robot manipulation: drag joints (axis-plane FK + 3D protractor arc) or arms/hands (k Jacobian IK)
//!
//! Per-foot contact/GRF marks use simulator-only WORLD/GRF telemetry channels;
//! hardware v1 reports zero, so feet are marked neutrally rather than falsely loaded.

mod camera;
mod scene;

use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use egui::{Color32, CornerRadius, FontId, Pos2, Rect, Stroke, pos2, vec2};
use glow::HasContext as _;
use rk_control::JointCalibration;
use rk_model::nalgebra::{Isometry3, Point3, Vector3};
use rk_model::{AssetBundle, KinematicRig, UpAxis, VisualShape};
use rk_proto::MAX_JOINTS;
use three_d::{ScissorBox, Viewport};

pub use camera::{CAMERA_FOV_DEG, CameraPreset, OrbitState};
pub use scene::ViewportFrameData;
use scene::SceneResources;

static NEXT_VIEWPORT_ID: AtomicU64 = AtomicU64::new(1);

thread_local! {
    static VIEWPORT_SCENES: RefCell<HashMap<u64, SceneResources>> = RefCell::new(HashMap::new());
}

/// How direct pointer dragging on the 3D robot manipulates joints and limbs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DragMode {
    /// Joint spheres -> single-joint axis FK; forearm/hand/foot -> multi-joint Limb IK.
    #[default]
    Auto,
    /// Always single-joint axis-plane FK rotation.
    FkJoint,
    /// Always multi-joint Limb IK reach on the grabbed link.
    LimbIk,
}

impl DragMode {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Auto => "Auto (FK/IK)",
            Self::FkJoint => "FK Joint",
            Self::LimbIk => "IK Limb",
        }
    }
}

/// Interactive result returned each frame from [`HumanoidViewport::show`].
#[derive(Clone, Debug)]
pub struct ViewportInteraction {
    pub rect: Rect,
    pub picked_joint: Option<usize>,
    /// Single-joint FK drag update: `(joint_idx, new_angle_rad)`.
    pub dragged_joint: Option<(usize, f32)>,
    /// Multi-joint Limb IK drag update: `(link_name, solved_angles_rad)`.
    pub ik_pose: Option<(String, [f32; MAX_JOINTS])>,
    pub is_dragging_robot: bool,
    pub active_drag_label: Option<String>,
}

impl Default for ViewportInteraction {
    fn default() -> Self {
        Self {
            rect: Rect::NOTHING,
            picked_joint: None,
            dragged_joint: None,
            ik_pose: None,
            is_dragging_robot: false,
            active_drag_label: None,
        }
    }
}

/// Per-foot contact/load signal used to color the rendered feet.
///
/// WORLD/GRF telemetry is simulator enrichment: `rk-sim` publishes the GRF
/// validity bit together with nonzero plant forces, while hardware v1 leaves
/// both the mask and the forces zero. A zero `grf_n` therefore means "unknown /
/// unloaded" and the feet render dim rather than claiming a load.
#[derive(Clone, Copy, Debug)]
pub struct FootContactState {
    /// Bit 0 = right foot stance, bit 1 = left foot stance (wire `contact_mask`).
    pub contact_mask: u8,
    pub grf_left_n: f32,
    pub grf_right_n: f32,
    /// Body-aligned ground-frame tangential slip velocity `[lat, sag]` in m/s.
    pub left_slip_vel_xz_m_s: [f32; 2],
    pub right_slip_vel_xz_m_s: [f32; 2],
    /// Signed yaw spin-slip angular velocity about the vertical axis (rad/s).
    pub left_spin_slip_rad_s: f32,
    pub right_spin_slip_rad_s: f32,
    /// Ellipsoidal Coulomb friction demand / static limit ratio (`>= 1.0` sliding).
    pub left_friction_util: f32,
    pub right_friction_util: f32,
    /// Toggle for drawing 3D CoG rings, slip arrows, and spin arcs.
    pub show_slip_visualizer: bool,
    /// Total robot body weight in Newtons for CoG load fraction scaling.
    pub body_weight_n: f32,
}

impl Default for FootContactState {
    fn default() -> Self {
        Self {
            contact_mask: 0,
            grf_left_n: 0.0,
            grf_right_n: 0.0,
            left_slip_vel_xz_m_s: [0.0; 2],
            right_slip_vel_xz_m_s: [0.0; 2],
            left_spin_slip_rad_s: 0.0,
            right_spin_slip_rad_s: 0.0,
            left_friction_util: 0.0,
            right_friction_util: 0.0,
            show_slip_visualizer: true,
            body_weight_n: 13.67,
        }
    }
}

impl FootContactState {
    /// `true` when the GRF channel is actually published. With no GRF bit there
    /// is no trustworthy load information, so feet stay at their base color.
    fn loaded(self, left: bool) -> bool {
        let bit = if left { 0b10 } else { 0b01 };
        // Require both the contact bit and a positive (finite) GRF so a v1 MCU
        // that leaves GRF at zero never paints a phantom "loaded" foot.
        self.contact_mask & bit != 0 && self.grf(left) > 0.0
    }

    fn grf(self, left: bool) -> f32 {
        if left {
            self.grf_left_n
        } else {
            self.grf_right_n
        }
    }
}

/// Locks the scrolling studio floor grid directly to the grounded foot sole(s)
/// in world XZ coordinates so stationary feet have zero drift, walking stance
/// feet stick 1:1 to grid dots at any heading, and turning rotates cleanly around
/// the center of the cross without phantom linear sliding.
#[derive(Clone, Debug, Default)]
pub(crate) struct PlantedFootOdometry {
    /// Accumulated horizontal robot travel `[x, z]` in world meters.
    /// Passed as `[travel_xz[0], 0.0, travel_xz[1]]` into `floor_grid_transform`.
    travel_xz: [f32; 2],
    prev_left_xz: Option<[f32; 2]>,
    prev_right_xz: Option<[f32; 2]>,
    prev_yaw_rad: Option<f32>,
    prev_telemetry_offset: [f32; 3],
}

impl PlantedFootOdometry {
    /// Clears accumulated grid travel and previous sole snapshots (e.g. on rig switch or reset).
    pub(crate) fn reset(&mut self) {
        self.travel_xz = [0.0; 2];
        self.prev_left_xz = None;
        self.prev_right_xz = None;
        self.prev_yaw_rad = None;
        self.prev_telemetry_offset = [0.0; 3];
    }

    /// Updates accumulated world-space grid travel from the current frame's foot sole
    /// positions and live heading yaw (`world_yaw_rad`, CCW around `+Y`).
    ///
    /// Returns the `[x, 0.0, z]` world travel vector to pass to [`ViewportFrameData::world_offset`].
    pub(crate) fn update(
        &mut self,
        left_pos: Option<[f32; 3]>,
        right_pos: Option<[f32; 3]>,
        feet: FootContactState,
        telemetry_offset: [f32; 3],
        world_yaw_rad: f32,
        fall_event_active: bool,
    ) -> [f32; 3] {
        // Detect scenario reset (telemetry offset snapped back to origin after travel).
        let prev_telem_dist = self.prev_telemetry_offset[0].hypot(self.prev_telemetry_offset[2]);
        let curr_telem_dist = telemetry_offset[0].hypot(telemetry_offset[2]);
        if prev_telem_dist > 0.02 && curr_telem_dist < 1e-4 {
            self.reset();
        }
        self.prev_telemetry_offset = telemetry_offset;

        let yaw = if world_yaw_rad.is_finite() {
            world_yaw_rad
        } else {
            0.0
        };
        let dyaw = match self.prev_yaw_rad {
            Some(prev) => {
                let raw = (yaw - prev + std::f32::consts::PI)
                    .rem_euclid(std::f32::consts::TAU)
                    - std::f32::consts::PI;
                if raw.abs() < 0.5 { raw } else { 0.0 }
            }
            None => 0.0,
        };
        self.prev_yaw_rad = Some(yaw);

        // Fallback to raw telemetry offset for non-biped test rigs without foot links.
        if left_pos.is_none() && right_pos.is_none() {
            return telemetry_offset;
        }

        let curr_left_xz = left_pos.map(|p| [p[0], p[2]]);
        let curr_right_xz = right_pos.map(|p| [p[0], p[2]]);

        if !fall_event_active {
            // Determine which sole(s) are currently planted and their relative support weights.
            let (left_w, right_w) = if feet.contact_mask != 0 {
                let l_on = (feet.contact_mask & 0b10) != 0 && curr_left_xz.is_some();
                let r_on = (feet.contact_mask & 0b01) != 0 && curr_right_xz.is_some();
                match (l_on, r_on) {
                    (true, true) => {
                        let sum = feet.grf_left_n + feet.grf_right_n;
                        if sum > 1e-3 {
                            (feet.grf_left_n / sum, feet.grf_right_n / sum)
                        } else {
                            (0.5, 0.5)
                        }
                    }
                    (true, false) => (1.0, 0.0),
                    (false, true) => (0.0, 1.0),
                    (false, false) => (0.0, 0.0),
                }
            } else {
                // Hardware v1 or preview without GRF mask: pick the lowest sole(s) within 12 mm.
                match (left_pos, right_pos) {
                    (Some(l), Some(r)) => {
                        let min_y = l[1].min(r[1]);
                        let l_on = l[1] <= min_y + 0.012;
                        let r_on = r[1] <= min_y + 0.012;
                        match (l_on, r_on) {
                            (true, true) => (0.5, 0.5),
                            (true, false) => (1.0, 0.0),
                            (false, true) => (0.0, 1.0),
                            (false, false) => (0.0, 0.0),
                        }
                    }
                    (Some(_), None) => (1.0, 0.0),
                    (None, Some(_)) => (0.0, 1.0),
                    (None, None) => (0.0, 0.0),
                }
            };

            const MAX_STEP_DELTA_M: f32 = 0.08;
            const NOISE_DEADBAND_M: f32 = 5e-5;

            let mut sum_dx = 0.0_f32;
            let mut sum_dz = 0.0_f32;
            let mut sum_w = 0.0_f32;

            if left_w > 0.0 {
                if let (Some(curr), Some(prev)) = (curr_left_xz, self.prev_left_xz) {
                    // Subtract the rigid-rotation arc already accounted for by rotating the floor by -dyaw.
                    let dx = (curr[0] - prev[0]) - (-dyaw * prev[1]);
                    let dz = (curr[1] - prev[1]) - (dyaw * prev[0]);
                    if dx.is_finite() && dz.is_finite() && dx.hypot(dz) < MAX_STEP_DELTA_M {
                        sum_dx += dx * left_w;
                        sum_dz += dz * left_w;
                        sum_w += left_w;
                    }
                }
            }

            if right_w > 0.0 {
                if let (Some(curr), Some(prev)) = (curr_right_xz, self.prev_right_xz) {
                    let dx = (curr[0] - prev[0]) - (-dyaw * prev[1]);
                    let dz = (curr[1] - prev[1]) - (dyaw * prev[0]);
                    if dx.is_finite() && dz.is_finite() && dx.hypot(dz) < MAX_STEP_DELTA_M {
                        sum_dx += dx * right_w;
                        sum_dz += dz * right_w;
                        sum_w += right_w;
                    }
                }
            }

            if sum_w > 1e-4 {
                let foot_dx = sum_dx / sum_w;
                let foot_dz = sum_dz / sum_w;
                if foot_dx.hypot(foot_dz) >= NOISE_DEADBAND_M {
                    // Convert body-frame travel (-foot_dx, -foot_dz) into world XZ via R_y(+yaw)
                    // so the world-aligned dotted lattice glides 1:1 under the planted sole at any heading.
                    let tx_body = -foot_dx;
                    let tz_body = -foot_dz;
                    let (sin_y, cos_y) = yaw.sin_cos();
                    self.travel_xz[0] += cos_y * tx_body + sin_y * tz_body;
                    self.travel_xz[1] += -sin_y * tx_body + cos_y * tz_body;
                }
            }
        }

        self.prev_left_xz = curr_left_xz;
        self.prev_right_xz = curr_right_xz;

        [self.travel_xz[0], 0.0, self.travel_xz[1]]
    }
}

/// Locates left and right foot world positions `[x, y, z]` in viewport space from
/// measured URDF transforms (supports `Foot_Left_1`/`Foot_Right_1` and `l_foot`/`r_foot`).
fn find_foot_world_positions(
    rig: &KinematicRig,
    measured_transforms: &HashMap<String, Isometry3<f32>>,
) -> (Option<[f32; 3]>, Option<[f32; 3]>) {
    let mut left_pos = None;
    let mut right_pos = None;

    for vis in &rig.visuals {
        let lower = vis.link_name.to_ascii_lowercase();
        if !lower.contains("foot") {
            continue;
        }
        let is_left = lower.contains("left") || lower.starts_with("l_foot");
        let is_right = lower.contains("right") || lower.starts_with("r_foot");
        let Some(iso) = measured_transforms.get(&vis.link_name) else {
            continue;
        };
        let t = vis.world_center(iso);
        let pt = [t.x, t.y, t.z];
        if is_left && left_pos.is_none() {
            left_pos = Some(pt);
        } else if is_right && right_pos.is_none() {
            right_pos = Some(pt);
        }
        if left_pos.is_some() && right_pos.is_some() {
            break;
        }
    }

    // Fallback to raw link transforms if a URDF defines foot links without visuals.
    if left_pos.is_none() || right_pos.is_none() {
        for (name, iso) in measured_transforms {
            let lower = name.to_ascii_lowercase();
            if !lower.contains("foot") {
                continue;
            }
            let t = iso.translation.vector;
            let pt = [t.x, t.y, t.z];
            if left_pos.is_none() && (lower.contains("left") || lower.starts_with("l_foot")) {
                left_pos = Some(pt);
            } else if right_pos.is_none()
                && (lower.contains("right") || lower.starts_with("r_foot"))
            {
                right_pos = Some(pt);
            }
        }
    }

    (left_pos, right_pos)
}

/// Display & interaction options for rendering the 3D viewport.
#[derive(Clone, Copy, Debug)]
pub struct ViewportOptions {
    pub show_ghost: bool,
    pub estop_active: bool,
    pub hud_blocked: bool,
    pub show_protractor: bool,
    pub interactive_drag: bool,
    /// When true, orient robot per live real-world IMU pitch/roll; when false, always keep upright (top-up).
    pub imu_available: bool,
    pub imu_pitch_rad: f32,
    pub imu_roll_rad: f32,
    /// True while a fall event is active; drives the pulsing red fall highlight.
    pub fall_event_active: bool,
    /// Ground-plane world displacement `[x, y, z]` from plant telemetry.
    /// Drives the modulo-wrapped scrolling floor grid while the robot stays centered.
    pub world_offset: [f32; 3],
    /// Live robot heading angle around world `+Y` (radians; positive = CCW / left turn).
    /// Rotates the dotted grid and arena origin markings beneath the centered robot.
    pub world_yaw_rad: f32,
    /// True when `world_offset` comes from true-physics simulator telemetry
    /// (`estimator_valid::WORLD`), bypassing kinematic planted-foot floor locking
    /// so genuine Coulomb sliding is visible against the floor dot grid.
    pub world_valid: bool,
    /// When true, renders the 3D studio scene with an obsidian dark-room backdrop,
    /// matte slate arena floor, high-contrast light 20 cm dots, and sculpted 3-point lighting.
    pub dark_mode: bool,
}

impl ViewportOptions {
    /// Returns the effective `(pitch_rad, roll_rad)` applied to the 3D robot.
    /// Uses real-world IMU orientation when `imu_available` is true, or strictly upright `(0.0, 0.0)` otherwise.
    pub fn effective_imu_tilt(self) -> (f32, f32) {
        if self.imu_available {
            (self.imu_pitch_rad, self.imu_roll_rad)
        } else {
            (0.0, 0.0)
        }
    }

    /// Finite-only world displacement for scrolling the tiled floor grid.
    pub fn effective_world_offset(self) -> [f32; 3] {
        self.world_offset.map(|v| if v.is_finite() { v } else { 0.0 })
    }

    /// Live heading yaw applied to rotate the floor grid and arena cross when turning.
    pub fn effective_world_yaw(self) -> f32 {
        if self.imu_available && self.world_yaw_rad.is_finite() {
            self.world_yaw_rad
        } else {
            0.0
        }
    }
}

impl Default for ViewportOptions {
    fn default() -> Self {
        Self {
            show_ghost: false,
            estop_active: false,
            hud_blocked: false,
            show_protractor: true,
            interactive_drag: true,
            imu_available: false,
            imu_pitch_rad: 0.0,
            imu_roll_rad: 0.0,
            fall_event_active: false,
            world_offset: [0.0; 3],
            world_yaw_rad: 0.0,
            world_valid: false,
            dark_mode: false,
        }
    }
}

/// Pins the horizontal turntable orbit pivot strictly to the center of the world
/// origin cross `(0.0, y, 0.0)` while preserving vertical framing and expanding
/// the framing radius to cover any horizontal URDF offset.
fn rig_pivot_center_and_radius(rig: &KinematicRig) -> ([f32; 3], f32) {
    let c = rig.bounds_center();
    let horiz_ecc = c[0].hypot(c[2]);
    ([0.0, c[1], 0.0], rig.bounds_radius() + horiz_ecc)
}

#[derive(Clone, Copy, Debug)]
enum PickVolume {
    BoxHalf([f32; 3]),
    Sphere(f32),
}

#[derive(Clone, Debug)]
struct PickBound {
    link_name: String,
    joint_index: Option<usize>,
    world: Isometry3<f32>,
    volume: PickVolume,
}

#[derive(Clone, Debug)]
enum ActiveViewportDrag {
    Orbit {
        button: egui::PointerButton,
    },
    Fk {
        joint_idx: usize,
        pivot: Point3<f32>,
        axis: Vector3<f32>,
        start_dir: Option<Vector3<f32>>,
        start_screen: Pos2,
        tangent_2d: egui::Vec2,
        start_angle: f32,
        current_angle: f32,
    },
    Ik {
        link_name: String,
        joint_idx: usize,
        plane_point: Point3<f32>,
        plane_normal: Vector3<f32>,
    },
}

/// Encoded PNG screenshot captured from the 3D viewport framebuffer.
#[derive(Clone, Debug)]
pub struct ViewportScreenshot {
    pub width: u32,
    pub height: u32,
    pub png_bytes: Vec<u8>,
}

/// Public handle held by `rk-ui` to render the embedded 3D mirror viewport.
pub struct HumanoidViewport {
    pub orbit: OrbitState,
    pub show_grid: bool,
    pub show_joint_markers: bool,
    pub pick_radius_scale: f32,
    pub touch_mode: bool,
    pub drag_mode: DragMode,
    viewport_id: u64,
    rig_generation: u64,
    last_error: Option<String>,
    pick_bounds: Vec<PickBound>,
    joint_pick_spheres: Vec<(usize, Point3<f32>, f32)>,
    active_drag: Option<ActiveViewportDrag>,
    /// Latest per-foot contact/GRF signal used to mark the rendered feet.
    feet: FootContactState,
    /// Kinematic planted-foot odometry locking floor grid scroll to grounded soles.
    foot_odometry: PlantedFootOdometry,
    pending_screenshot: Option<Arc<Mutex<Option<Result<ViewportScreenshot, String>>>>>,
}

impl Drop for HumanoidViewport {
    fn drop(&mut self) {
        let id = self.viewport_id;
        VIEWPORT_SCENES.with(|scenes| {
            scenes.borrow_mut().remove(&id);
        });
    }
}

impl Default for HumanoidViewport {
    fn default() -> Self {
        Self::new()
    }
}

impl HumanoidViewport {
    pub fn new() -> Self {
        Self {
            orbit: OrbitState::default(),
            show_grid: true,
            show_joint_markers: true,
            pick_radius_scale: 1.25,
            touch_mode: true,
            drag_mode: DragMode::Auto,
            viewport_id: NEXT_VIEWPORT_ID.fetch_add(1, Ordering::Relaxed),
            rig_generation: 1,
            last_error: None,
            pick_bounds: Vec::new(),
            joint_pick_spheres: Vec::new(),
            active_drag: None,
            feet: FootContactState::default(),
            foot_odometry: PlantedFootOdometry::default(),
            pending_screenshot: None,
        }
    }

    /// Requests a PNG screenshot of the 3D viewport on the next rendered frame.
    pub fn request_screenshot(&mut self) {
        if self.pending_screenshot.is_none() {
            self.pending_screenshot = Some(Arc::new(Mutex::new(None)));
        }
    }

    /// Takes the completed screenshot if the render callback has finished capturing it.
    pub fn take_screenshot(&mut self) -> Option<Result<ViewportScreenshot, String>> {
        let slot = self.pending_screenshot.as_ref()?;
        let result = slot.lock().ok()?.take();
        if result.is_some() {
            self.pending_screenshot = None;
        }
        result
    }

    /// Updates the simulator-only per-foot contact/GRF signal used to mark the
    /// feet. Hardware v1 reports a zero state, which leaves feet neutrally marked.
    /// Non-finite force samples are treated as no load.
    pub fn set_foot_contact_state(&mut self, state: FootContactState) {
        let finite_or_zero = |v: f32| if v.is_finite() { v } else { 0.0 };
        let non_neg = |v: f32| if v.is_finite() { v.max(0.0) } else { 0.0 };
        self.feet = FootContactState {
            contact_mask: state.contact_mask,
            grf_left_n: non_neg(state.grf_left_n),
            grf_right_n: non_neg(state.grf_right_n),
            left_slip_vel_xz_m_s: [
                finite_or_zero(state.left_slip_vel_xz_m_s[0]).clamp(-3.0, 3.0),
                finite_or_zero(state.left_slip_vel_xz_m_s[1]).clamp(-3.0, 3.0),
            ],
            right_slip_vel_xz_m_s: [
                finite_or_zero(state.right_slip_vel_xz_m_s[0]).clamp(-3.0, 3.0),
                finite_or_zero(state.right_slip_vel_xz_m_s[1]).clamp(-3.0, 3.0),
            ],
            left_spin_slip_rad_s: finite_or_zero(state.left_spin_slip_rad_s).clamp(-8.0, 8.0),
            right_spin_slip_rad_s: finite_or_zero(state.right_spin_slip_rad_s).clamp(-8.0, 8.0),
            left_friction_util: non_neg(state.left_friction_util).min(2.0),
            right_friction_util: non_neg(state.right_friction_util).min(2.0),
            show_slip_visualizer: state.show_slip_visualizer,
            body_weight_n: if state.body_weight_n.is_finite() && state.body_weight_n > 0.5 {
                state.body_weight_n.clamp(1.0, 200.0)
            } else {
                13.67
            },
        };
    }

    pub fn notify_rig_changed(&mut self) {
        self.rig_generation = self.rig_generation.wrapping_add(1);
        self.active_drag = None;
        self.foot_odometry.reset();
    }

    /// Resets view angle to isometric and frames the active URDF around the origin cross `(0, y, 0)`.
    pub fn fit_to_rig(&mut self, rig: &KinematicRig) {
        let (center, radius) = rig_pivot_center_and_radius(rig);
        self.orbit
            .apply_preset_for_bounds(CameraPreset::Iso, center, radius);
    }

    pub fn apply_preset_for_rig(&mut self, preset: CameraPreset, rig: &KinematicRig) {
        let (center, radius) = rig_pivot_center_and_radius(rig);
        self.orbit.apply_preset_for_bounds(preset, center, radius);
    }

    pub fn last_error(&self) -> Option<&str> {
        self.last_error.as_deref()
    }

    /// Shows the full-bleed 3D viewport with horizontal world rotation and direct 3D joint/arm dragging.
    #[allow(clippy::too_many_arguments)]
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        dt_sec: f32,
        rig: &KinematicRig,
        bundle: &AssetBundle,
        measured_rad: &[f32; MAX_JOINTS],
        target_rad: &[f32; MAX_JOINTS],
        calibration: &[JointCalibration],
        current_ma: &[u16; MAX_JOINTS],
        selected_joint: usize,
        opts: ViewportOptions,
    ) -> ViewportInteraction {
        let desired_size = ui.available_size();
        let size = egui::vec2(desired_size.x.max(120.0), desired_size.y.max(120.0));
        let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());

        // Advance any smooth horizontal rotation transition
        if self.orbit.advance(dt_sec) {
            ui.ctx().request_repaint();
        }

        let world_offset = opts.effective_world_offset();
        let world_yaw_rad = opts.effective_world_yaw();

        // Always fit the centered robot's bounding sphere cleanly inside the current
        // viewport aspect ratio around the origin cross `(0, y, 0)` unless custom
        // agent framing is explicitly active.
        if !self.orbit.custom_framing {
            let aspect = (rect.width() / rect.height().max(1.0)).max(0.2);
            let (pivot_center, pivot_radius) = rig_pivot_center_and_radius(rig);
            self.orbit
                .fit_to_bounds(pivot_center, pivot_radius, aspect, CAMERA_FOV_DEG);
        }

        let (eff_pitch_rad, eff_roll_rad) = opts.effective_imu_tilt();
        // Keep the robot's torso aligned to Front (+Z) in viewport coordinates while
        // the floor grid & arena crosshairs rotate by `-world_yaw_rad` around `(0, 0, 0)`
        // and live IMU pitch/roll tilting, dynamic grounding, walking, and falls remain active.
        let eff_yaw_rad = 0.0_f32;
        let measured_transforms =
            rig.compute_link_transforms_with_tilt(measured_rad, eff_pitch_rad, eff_roll_rad, eff_yaw_rad);
        let target_transforms = if opts.show_ghost {
            rig.compute_link_transforms_with_tilt(target_rad, eff_pitch_rad, eff_roll_rad, eff_yaw_rad)
        } else {
            HashMap::new()
        };

        // Use true-physics simulator world offset directly when available so genuine
        // Coulomb sliding (e.g. on Ice/Desk or during sharp turns) is visible against
        // the floor dot grid. Fall back to kinematic planted-foot odometry on hardware.
        let (left_foot_pos, right_foot_pos) =
            find_foot_world_positions(rig, &measured_transforms);
        let locked_world_offset = if opts.world_valid {
            [world_offset[0], 0.0, world_offset[2]]
        } else {
            self.foot_odometry.update(
                left_foot_pos,
                right_foot_pos,
                self.feet,
                world_offset,
                world_yaw_rad,
                opts.fall_event_active,
            )
        };

        let marker_radius = (rig.bounds_radius() * 0.018).clamp(0.004, 0.026);
        let pick_scale = self.pick_radius_scale.clamp(0.9, 2.0);
        let hit_pad = if self.touch_mode { 0.012 } else { 0.008 } * (pick_scale / 1.25);

        // Collect live world-space positions of movable joints for markers & direct grabbing
        let mut joint_positions = Vec::with_capacity(rig.joints.len());
        self.joint_pick_spheres.clear();
        for j in &rig.joints {
            if let Some(iso) = measured_transforms.get(&j.child_link) {
                let t = iso.translation.vector;
                joint_positions.push((j.index, [t.x, t.y, t.z]));
                self.joint_pick_spheres.push((
                    j.index,
                    Point3::new(t.x, t.y, t.z),
                    (marker_radius * 1.9 * pick_scale).max(0.028),
                ));
            }
        }

        // Update exact oriented link pick volumes for direct robot hit-testing vs empty-space orbit
        self.pick_bounds.clear();
        for vis in &rig.visuals {
            if let Some(iso) = measured_transforms.get(&vis.link_name) {
                let world = iso * vis.local_offset;
                let volume = match vis.shape {
                    VisualShape::Box(s) => PickVolume::BoxHalf([
                        s[0].max(0.01) * 0.5 + hit_pad,
                        s[1].max(0.01) * 0.5 + hit_pad,
                        s[2].max(0.01) * 0.5 + hit_pad,
                    ]),
                    VisualShape::Cylinder { radius, length } => {
                        let r = radius.max(0.01) + hit_pad;
                        let half_l = length.max(0.01) * 0.5 + hit_pad;
                        match rig.up_axis {
                            UpAxis::YUp => PickVolume::BoxHalf([r, half_l, r]),
                            UpAxis::ZUp => PickVolume::BoxHalf([r, r, half_l]),
                        }
                    }
                    VisualShape::Sphere { radius } => {
                        PickVolume::Sphere(radius.max(0.015) + hit_pad)
                    }
                    VisualShape::Mesh { scale, .. } => PickVolume::Sphere(
                        (scale[0].abs().max(scale[1].abs()).max(scale[2].abs()) * 0.14)
                            .clamp(0.055, 0.25)
                            + hit_pad,
                    ),
                };
                self.pick_bounds.push(PickBound {
                    link_name: vis.link_name.clone(),
                    joint_index: vis.joint_index,
                    world,
                    volume,
                });
            }
        }

        let mut interaction = ViewportInteraction {
            rect,
            ..Default::default()
        };

        // 1. Canvas interaction: dragging a robot part moves the robot (FK/IK);
        //    dragging empty space (or secondary/middle drag) rotates the world horizontally.
        if opts.hud_blocked {
            if !ui.ctx().input(|i| i.pointer.any_down()) {
                self.active_drag = None;
            }
        } else {
            // Start drag: check robot part hit first, fall back to empty-space camera orbit
            if response.drag_started_by(egui::PointerButton::Primary) {
                if let Some(ptr) = ui
                    .ctx()
                    .input(|i| i.pointer.press_origin().or_else(|| i.pointer.interact_pos()))
                {
                    if opts.interactive_drag {
                        if let Some((hit_link, hit_joint, hit_pt, from_joint_sphere)) =
                            self.pick_hit_at(ptr, rect)
                        {
                            interaction.picked_joint = Some(hit_joint);
                            let use_ik = match self.drag_mode {
                                DragMode::LimbIk => hit_link.is_some(),
                                DragMode::FkJoint => false,
                                DragMode::Auto => {
                                    !from_joint_sphere
                                        && hit_link
                                            .as_deref()
                                            .is_some_and(|l| rig.is_ik_end_effector(l))
                                }
                            };

                            if use_ik {
                                if let Some(link_name) = hit_link {
                                    let forward = -self.orbit.back_world();
                                    self.active_drag = Some(ActiveViewportDrag::Ik {
                                        link_name,
                                        joint_idx: hit_joint,
                                        plane_point: hit_pt,
                                        plane_normal: forward,
                                    });
                                }
                            } else if let Some((pivot, axis)) =
                                rig.joint_world_pivot_and_axis(hit_joint, &measured_transforms)
                            {
                                let (ray_o, ray_d) = self.pointer_ray(ptr, rect);
                                let start_dir = intersect_ray_plane(ray_o, ray_d, pivot, axis)
                                    .and_then(|p| (p - pivot).try_normalize(1e-4));

                                // Compute robust screen-space tangent perpendicular to projected axis for edge-on views
                                let p0 = self.project_world_to_screen(pivot, rect);
                                let p1 = self.project_world_to_screen(pivot + axis * 0.15, rect);
                                let tangent_2d = match (p0, p1) {
                                    (Some(a), Some(b)) => {
                                        let d = b - a;
                                        if d.length_sq() > 1.0 {
                                            egui::vec2(-d.y, d.x).normalized()
                                        } else {
                                            egui::vec2(1.0, 0.0)
                                        }
                                    }
                                    _ => egui::vec2(1.0, 0.0),
                                };

                                let start_angle = target_rad
                                    .get(hit_joint)
                                    .copied()
                                    .unwrap_or(0.0);

                                self.active_drag = Some(ActiveViewportDrag::Fk {
                                    joint_idx: hit_joint,
                                    pivot,
                                    axis,
                                    start_dir,
                                    start_screen: ptr,
                                    tangent_2d,
                                    start_angle,
                                    current_angle: start_angle,
                                });
                            }
                        } else if !self.hits_any_robot_part(ptr, rect) {
                            self.active_drag = Some(ActiveViewportDrag::Orbit {
                                button: egui::PointerButton::Primary,
                            });
                        }
                    } else if !self.hits_any_robot_part(ptr, rect) {
                        self.active_drag = Some(ActiveViewportDrag::Orbit {
                            button: egui::PointerButton::Primary,
                        });
                    }
                }
            } else if response.drag_started_by(egui::PointerButton::Secondary) {
                self.active_drag = Some(ActiveViewportDrag::Orbit {
                    button: egui::PointerButton::Secondary,
                });
            } else if response.drag_started_by(egui::PointerButton::Middle) {
                self.active_drag = Some(ActiveViewportDrag::Orbit {
                    button: egui::PointerButton::Middle,
                });
            }

            // Continue active camera orbit or direct robot joint/limb drag
            match self.active_drag {
                Some(ActiveViewportDrag::Orbit { button }) if response.dragged_by(button) => {
                    let delta = response.drag_delta();
                    if delta.x.abs() > 0.0 {
                        self.orbit.drag_orbit(delta.x, 0.0);
                        ui.ctx().request_repaint();
                    }
                }
                _ if opts.interactive_drag && response.dragged_by(egui::PointerButton::Primary) => {
                    if let Some(ptr) = response.interact_pointer_pos() {
                        let (ray_o, ray_d) = self.pointer_ray(ptr, rect);
                        let mut active_drag = self.active_drag.take();
                        match &mut active_drag {
                            Some(ActiveViewportDrag::Fk {
                                joint_idx,
                                pivot,
                                axis,
                                start_dir,
                                start_screen,
                                tangent_2d,
                                start_angle,
                                current_angle,
                            }) => {
                                let (lo, hi) = calibration
                                    .get(*joint_idx)
                                    .map(|c| (c.min_rad, c.max_rad))
                                    .unwrap_or((-1.57, 1.57));

                                let ray_dot = ray_d.dot(axis).abs();
                                let delta_rad = if ray_dot > 0.22 {
                                    if let (Some(s_dir), Some(hit_pt)) = (
                                        *start_dir,
                                        intersect_ray_plane(ray_o, ray_d, *pivot, *axis),
                                    ) {
                                        if let Some(cur_dir) =
                                            (hit_pt - *pivot).try_normalize(1e-4)
                                        {
                                            let sin_a = s_dir.cross(&cur_dir).dot(axis);
                                            let cos_a = s_dir.dot(&cur_dir);
                                            sin_a.atan2(cos_a)
                                        } else {
                                            0.0
                                        }
                                    } else {
                                        (ptr - *start_screen).dot(*tangent_2d) * 0.012
                                    }
                                } else {
                                    // Smooth edge-on view fallback along screen tangent
                                    (ptr - *start_screen).dot(*tangent_2d) * 0.012
                                };

                                let next_angle = (*start_angle + delta_rad).clamp(lo, hi);
                                *current_angle = next_angle;
                                interaction.picked_joint = Some(*joint_idx);
                                interaction.dragged_joint = Some((*joint_idx, next_angle));
                                interaction.is_dragging_robot = true;
                                if let Some(jm) = rig.joints.get(*joint_idx) {
                                    interaction.active_drag_label = Some(format!(
                                        "FK {} ({:+.1} deg)",
                                        jm.label,
                                        next_angle.to_degrees()
                                    ));
                                }
                            }
                            Some(ActiveViewportDrag::Ik {
                                link_name,
                                joint_idx,
                                plane_point,
                                plane_normal,
                            }) => {
                                if let Some(body_target) =
                                    intersect_ray_plane(ray_o, ray_d, *plane_point, *plane_normal)
                                {
                                    if let Some(solved) = rig.solve_limb_ik_with_yaw(
                                        link_name,
                                        target_rad,
                                        body_target,
                                        eff_pitch_rad,
                                        eff_roll_rad,
                                        eff_yaw_rad,
                                        calibration,
                                    ) {
                                        interaction.picked_joint = Some(*joint_idx);
                                        interaction.ik_pose = Some((link_name.clone(), solved));
                                        interaction.is_dragging_robot = true;
                                        interaction.active_drag_label =
                                            Some(format!("IK Limb Reach: {}", link_name));
                                    }
                                }
                            }
                            Some(ActiveViewportDrag::Orbit { .. }) | None => {}
                        }
                        self.active_drag = active_drag;
                    }
                }
                _ => {}
            }

            if response.drag_stopped() || !ui.ctx().input(|i| i.pointer.any_down()) {
                self.active_drag = None;
            }

            // Simple click/tap selects joint or limb cleanly
            if opts.interactive_drag && response.clicked() && self.active_drag.is_none() {
                if let Some(pointer_pos) = response.interact_pointer_pos() {
                    if let Some((_, j_idx, _, _)) = self.pick_hit_at(pointer_pos, rect) {
                        interaction.picked_joint = Some(j_idx);
                    }
                }
            }
        }

        // Visual cursor feedback when orbiting empty space or hovering/dragging a robot part
        if self.active_drag.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
        } else if opts.interactive_drag && !opts.hud_blocked {
            if let Some(hpos) = response.hover_pos() {
                if self.pick_hit_at(hpos, rect).is_some() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
                }
            }
        }

        let active_sel = interaction.picked_joint.unwrap_or(selected_joint);
        let frame_data = ViewportFrameData {
            measured_transforms: measured_transforms.clone(),
            target_transforms,
            joint_positions,
            show_ghost: opts.show_ghost,
            show_grid: self.show_grid,
            show_joint_markers: self.show_joint_markers,
            selected_joint: active_sel,
            current_ma: *current_ma,
            estop_active: opts.estop_active,
            fall_event_active: opts.fall_event_active,
            time_sec: ui.ctx().input(|i| i.time),
            orbit: self.orbit.clone(),
            marker_radius,
            world_offset: locked_world_offset,
            world_yaw_rad,
            dark_mode: opts.dark_mode,
        };

        let viewport_id = self.viewport_id;
        let rig_name = rig.robot_name.clone();
        let up_axis = rig.up_axis;
        let urdf_xml = bundle.urdf_xml.clone();
        let bundle_files = bundle.files.clone();
        let bundle_source = bundle.source.clone();
        let generation = self.rig_generation;
        let screenshot_sink = self.pending_screenshot.clone();
        let egui_ctx = ui.ctx().clone();

        let callback = egui_glow::CallbackFn::new(move |info, painter| {
            let gl = painter.gl().clone();
            VIEWPORT_SCENES.with(|scenes_cell| {
                let mut scenes = scenes_cell.borrow_mut();

                if !scenes.contains_key(&viewport_id) {
                    let bundle_copy = AssetBundle {
                        robot_name: rig_name.clone(),
                        urdf_xml: urdf_xml.clone(),
                        files: bundle_files.clone(),
                        source: bundle_source.clone(),
                    };
                    if let Ok(temp_rig) =
                        KinematicRig::from_urdf_xml_with_up(&bundle_copy.urdf_xml, Some(up_axis))
                    {
                        if let Ok(res) =
                            SceneResources::new(gl.clone(), &temp_rig, &bundle_copy, generation)
                        {
                            scenes.insert(viewport_id, res);
                        }
                    }
                } else if let Some(res) = scenes.get_mut(&viewport_id) {
                    if res.rig_generation != generation {
                        let bundle_copy = AssetBundle {
                            robot_name: rig_name.clone(),
                            urdf_xml: urdf_xml.clone(),
                            files: bundle_files.clone(),
                            source: bundle_source.clone(),
                        };
                        if let Ok(temp_rig) = KinematicRig::from_urdf_xml_with_up(
                            &bundle_copy.urdf_xml,
                            Some(up_axis),
                        ) {
                            res.rebuild_rig(&temp_rig, &bundle_copy, generation);
                        }
                    }
                }

                if let Some(res) = scenes.get_mut(&viewport_id) {
                    let vp = info.viewport_in_pixels();
                    let clip = info.clip_rect_in_pixels();
                    let viewport = Viewport {
                        x: vp.left_px,
                        y: vp.from_bottom_px,
                        width: vp.width_px.max(1) as u32,
                        height: vp.height_px.max(1) as u32,
                    };
                    let x0 = vp.left_px.max(clip.left_px);
                    let y0 = vp.from_bottom_px.max(clip.from_bottom_px);
                    let x1 = (vp.left_px + vp.width_px).min(clip.left_px + clip.width_px);
                    let y1 = (vp.from_bottom_px + vp.height_px)
                        .min(clip.from_bottom_px + clip.height_px);
                    let scissor = ScissorBox {
                        x: x0,
                        y: y0,
                        width: (x1 - x0).max(1) as u32,
                        height: (y1 - y0).max(1) as u32,
                    };
                    let screen_w = info.screen_size_px[0].max(1);
                    let screen_h = info.screen_size_px[1].max(1);

                    res.render(viewport, scissor, screen_w, screen_h, &frame_data);

                    if let Some(sink) = &screenshot_sink {
                        let should_capture = sink.lock().map(|g| g.is_none()).unwrap_or(false);
                        if should_capture {
                            let captured = capture_framebuffer_png(&gl, scissor);
                            if let Ok(mut guard) = sink.lock() {
                                *guard = Some(captured);
                            }
                            egui_ctx.request_repaint();
                        }
                    }

                    unsafe {
                        gl.bind_vertex_array(None);
                        gl.disable(glow::DEPTH_TEST);
                        gl.disable(glow::CULL_FACE);
                    }
                }
            });
        });

        // 1. Paint WebGL2 3D scene first
        ui.painter().add(egui::PaintCallback {
            rect,
            callback: Arc::new(callback),
        });

        // 2. Paint 3D Protractor Rotation Arc Gizmo over the active/selected joint
        let overlay_painter = ui.painter_at(rect);
        let is_robot_drag = matches!(
            self.active_drag,
            Some(ActiveViewportDrag::Fk { .. } | ActiveViewportDrag::Ik { .. })
        );
        if opts.show_protractor || is_robot_drag {
            self.paint_joint_protractor_gizmo(
                &overlay_painter,
                rect,
                rig,
                &measured_transforms,
                measured_rad,
                target_rad,
                calibration,
                active_sel,
                opts.dark_mode,
            );
        }

        // 3. Mark each foot with its contact/GRF state on top of the 3D scene.
        //    Uses the already-computed per-foot transforms, so this is just
        //    two projected circles per frame (cheap, no extra GPU passes).
        self.paint_foot_contact_markers(
            &overlay_painter,
            rect,
            rig,
            &measured_transforms,
            marker_radius,
            opts.dark_mode,
        );

        interaction
    }

    /// Draws ground-plane CoG load rings, Coulomb friction utilization coloring,
    /// directional tangential slip velocity arrows, and rotational spin-slip arcs.
    fn paint_foot_contact_markers(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        rig: &KinematicRig,
        world_transforms: &HashMap<String, Isometry3<f32>>,
        _marker_radius: f32,
        dark_mode: bool,
    ) {
        if !self.feet.show_slip_visualizer {
            return;
        }
        let (left_pos, right_pos) = find_foot_world_positions(rig, world_transforms);
        let body_weight = self.feet.body_weight_n.max(1.0);

        for (is_left, foot_pos_opt) in [(true, left_pos), (false, right_pos)] {
            let Some(foot_pos) = foot_pos_opt else {
                continue;
            };
            let loaded = self.feet.loaded(is_left);
            let grf = self.feet.grf(is_left);
            let util = if is_left {
                self.feet.left_friction_util
            } else {
                self.feet.right_friction_util
            };
            let slip_vel = if is_left {
                self.feet.left_slip_vel_xz_m_s
            } else {
                self.feet.right_slip_vel_xz_m_s
            };
            let spin_slip = if is_left {
                self.feet.left_spin_slip_rad_s
            } else {
                self.feet.right_spin_slip_rad_s
            };

            let y_plane = if loaded { 0.0025_f32 } else { foot_pos[1].max(0.004_f32) };
            let center_w = Point3::new(foot_pos[0], y_plane, foot_pos[2]);
            let Some(center_px) = self.project_world_to_screen(center_w, rect) else {
                continue;
            };

            // Color encodes ellipsoidal Coulomb friction cone utilization:
            // emerald (< 0.65 stick), amber (0.65..0.98 near limit), crimson (>= 0.98 sliding).
            let (fill_col, stroke_col) = if !loaded {
                if dark_mode {
                    (
                        Color32::from_rgba_unmultiplied(30, 41, 59, 85),
                        Color32::from_rgba_unmultiplied(148, 163, 184, 170),
                    )
                } else {
                    (
                        Color32::from_rgba_unmultiplied(241, 245, 249, 75),
                        Color32::from_rgba_unmultiplied(148, 163, 184, 155),
                    )
                }
            } else if util >= 0.98 {
                (
                    Color32::from_rgba_unmultiplied(239, 68, 68, 70),
                    Color32::from_rgba_unmultiplied(220, 38, 38, 240),
                )
            } else if util >= 0.65 {
                (
                    Color32::from_rgba_unmultiplied(245, 158, 11, 65),
                    Color32::from_rgba_unmultiplied(217, 119, 6, 235),
                )
            } else {
                (
                    Color32::from_rgba_unmultiplied(16, 185, 129, 55),
                    Color32::from_rgba_unmultiplied(5, 150, 105, 225),
                )
            };

            // CoG normal-load scaled perspective ring flush on the floor plane.
            let load_frac = if loaded {
                (grf / body_weight).clamp(0.05, 1.25)
            } else {
                0.0
            };
            let ring_r_m = if loaded {
                0.016 + 0.024 * load_frac.sqrt()
            } else {
                0.013
            };
            const SEGMENTS: usize = 24;
            let mut ring_pts: Vec<Pos2> = Vec::with_capacity(SEGMENTS + 1);
            for s in 0..=SEGMENTS {
                let a = (s as f32 / SEGMENTS as f32) * std::f32::consts::TAU;
                let p = Point3::new(
                    foot_pos[0] + ring_r_m * a.cos(),
                    y_plane,
                    foot_pos[2] + ring_r_m * a.sin(),
                );
                if let Some(sp) = self.project_world_to_screen(p, rect) {
                    ring_pts.push(sp);
                }
            }
            if ring_pts.len() >= 4 {
                if loaded {
                    painter.add(egui::Shape::convex_polygon(
                        ring_pts[..ring_pts.len() - 1].to_vec(),
                        fill_col,
                        Stroke::NONE,
                    ));
                }
                painter.add(egui::Shape::line(
                    ring_pts,
                    Stroke::new(if loaded { 2.2 } else { 1.1 }, stroke_col),
                ));
            }

            if !loaded {
                continue;
            }

            // Directional tangential slip velocity vector arrow on the floor (> 8 mm/s).
            let slip_speed = slip_vel[0].hypot(slip_vel[1]);
            if slip_speed > 0.008 {
                let arrow_len_m = (slip_speed * 0.45).clamp(0.028, 0.18);
                let dir_x = slip_vel[0] / slip_speed;
                let dir_z = slip_vel[1] / slip_speed;
                let tip_w = Point3::new(
                    foot_pos[0] + dir_x * arrow_len_m,
                    0.0045,
                    foot_pos[2] + dir_z * arrow_len_m,
                );
                if let Some(tip_px) = self.project_world_to_screen(tip_w, rect) {
                    let arrow_col = if util >= 0.98 {
                        Color32::from_rgb(220, 38, 38)
                    } else {
                        Color32::from_rgb(217, 119, 6)
                    };
                    painter.line_segment([center_px, tip_px], Stroke::new(2.6, arrow_col));
                    let v = tip_px - center_px;
                    let vlen = v.length();
                    if vlen > 4.0 {
                        let u = v / vlen;
                        let perp = vec2(-u.y, u.x);
                        let head = 7.5_f32;
                        let wing = 4.2_f32;
                        let left_pt = tip_px - u * head + perp * wing;
                        let right_pt = tip_px - u * head - perp * wing;
                        painter.add(egui::Shape::convex_polygon(
                            vec![tip_px, left_pt, right_pt],
                            arrow_col,
                            Stroke::NONE,
                        ));
                    }
                }
            }

            // Rotational spin-slip arc around the loaded sole (> 0.12 rad/s).
            if spin_slip.abs() > 0.12 {
                let arc_r_m = ring_r_m + 0.013;
                let span_rad = (spin_slip.abs() * 0.85).clamp(0.45, 2.2) * spin_slip.signum();
                let start_ang = if is_left { 0.35_f32 } else { std::f32::consts::PI + 0.35_f32 };
                const ARC_STEPS: usize = 12;
                let mut arc_pts: Vec<Pos2> = Vec::with_capacity(ARC_STEPS + 1);
                for k in 0..=ARC_STEPS {
                    let t = k as f32 / ARC_STEPS as f32;
                    let a = start_ang + span_rad * t;
                    let p = Point3::new(
                        foot_pos[0] + arc_r_m * a.cos(),
                        0.0045,
                        foot_pos[2] + arc_r_m * a.sin(),
                    );
                    if let Some(sp) = self.project_world_to_screen(p, rect) {
                        arc_pts.push(sp);
                    }
                }
                if arc_pts.len() >= 2 {
                    let spin_col = if util >= 0.98 {
                        Color32::from_rgb(220, 38, 38)
                    } else {
                        Color32::from_rgb(217, 119, 6)
                    };
                    let tip_px = *arc_pts.last().unwrap();
                    let prev_px = arc_pts[arc_pts.len() - 2];
                    painter.add(egui::Shape::line(arc_pts, Stroke::new(2.0, spin_col)));
                    let tangent = tip_px - prev_px;
                    let tlen = tangent.length();
                    if tlen > 1.5 {
                        let u = tangent / tlen;
                        let perp = vec2(-u.y, u.x);
                        painter.add(egui::Shape::convex_polygon(
                            vec![
                                tip_px,
                                tip_px - u * 6.5 + perp * 3.5,
                                tip_px - u * 6.5 - perp * 3.5,
                            ],
                            spin_col,
                            Stroke::NONE,
                        ));
                    }
                }
            }
        }
    }

    fn pointer_ray(&self, pos: Pos2, rect: Rect) -> (Point3<f32>, Vector3<f32>) {
        let nx = ((pos.x - rect.left()) / rect.width().max(1.0)) * 2.0 - 1.0;
        let ny = 1.0 - ((pos.y - rect.top()) / rect.height().max(1.0)) * 2.0;
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);
        let fov_rad = CAMERA_FOV_DEG.to_radians();
        let tan_half = (fov_rad * 0.5).tan();

        let eye_v = self.orbit.eye_position();
        let eye = Point3::new(eye_v.x, eye_v.y, eye_v.z);
        let forward = -self.orbit.back_world();
        let right = self.orbit.right_world();
        let up = self.orbit.up_world();

        let ray_dir =
            (forward + right * (nx * aspect * tan_half) + up * (ny * tan_half)).normalize();
        (eye, ray_dir)
    }

    fn project_world_to_screen(&self, pt: Point3<f32>, rect: Rect) -> Option<Pos2> {
        let eye_v = self.orbit.eye_position();
        let eye = Point3::new(eye_v.x, eye_v.y, eye_v.z);
        let rel = pt - eye;
        let forward = -self.orbit.back_world();
        let right = self.orbit.right_world();
        let up = self.orbit.up_world();

        let z = rel.dot(&forward);
        if z <= 0.05 {
            return None;
        }
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);
        let tan_half = (CAMERA_FOV_DEG.to_radians() * 0.5).tan();

        let nx = rel.dot(&right) / (z * tan_half * aspect);
        let ny = rel.dot(&up) / (z * tan_half);
        let sx = rect.left() + (nx * 0.5 + 0.5) * rect.width();
        let sy = rect.top() + (0.5 - ny * 0.5) * rect.height();
        Some(pos2(sx, sy))
    }

    /// Picks either a joint pivot sphere (preferred for exact FK) or a movable link visual (for Limb IK / FK).
    /// Returns `(link_name, joint_idx, world_hit_point, hit_joint_sphere)`.
    fn pick_hit_at(&self, pos: Pos2, rect: Rect) -> Option<(Option<String>, usize, Point3<f32>, bool)> {
        let (eye, ray_dir) = self.pointer_ray(pos, rect);

        // 1. Check joint pivot spheres first when visible so grabbing a joint sphere is unambiguous
        if self.show_joint_markers {
            let mut best_t = f32::INFINITY;
            let mut best_hit = None;
            for &(j_idx, center, radius) in &self.joint_pick_spheres {
                if let Some(t) = ray_sphere_hit(eye, ray_dir, center, radius) {
                    if t < best_t {
                        best_t = t;
                        best_hit = Some((None, j_idx, eye + ray_dir * t, true));
                    }
                }
            }
            if best_hit.is_some() {
                return best_hit;
            }
        }

        // 2. Check movable link visual geometries (forearms, hands, torso, legs, feet) via exact OBB/sphere
        let mut best_t = f32::INFINITY;
        let mut best_link = None;
        for bound in &self.pick_bounds {
            let Some(j_idx) = bound.joint_index else {
                continue;
            };
            if let Some(t) = ray_pick_bound_hit(eye, ray_dir, bound) {
                if t < best_t {
                    best_t = t;
                    best_link = Some((Some(bound.link_name.clone()), j_idx, eye + ray_dir * t, false));
                }
            }
        }
        best_link
    }

    /// Returns `true` if the ray hits any robot visual (including static root links like `pelvis`)
    /// or visible joint marker, distinguishing robot clicks from empty-space clicks.
    fn hits_any_robot_part(&self, pos: Pos2, rect: Rect) -> bool {
        let (eye, ray_dir) = self.pointer_ray(pos, rect);
        if self.show_joint_markers {
            for &(_, center, radius) in &self.joint_pick_spheres {
                if ray_sphere_hit(eye, ray_dir, center, radius).is_some() {
                    return true;
                }
            }
        }
        self.pick_bounds
            .iter()
            .any(|bound| ray_pick_bound_hit(eye, ray_dir, bound).is_some())
    }

    #[allow(clippy::too_many_arguments)]
    fn paint_joint_protractor_gizmo(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        rig: &KinematicRig,
        transforms: &HashMap<String, Isometry3<f32>>,
        measured_rad: &[f32; MAX_JOINTS],
        target_rad: &[f32; MAX_JOINTS],
        calibration: &[JointCalibration],
        joint_idx: usize,
        dark_mode: bool,
    ) {
        let Some(jm) = rig.joints.get(joint_idx) else {
            return;
        };
        let Some((pivot, axis)) = rig.joint_world_pivot_and_axis(joint_idx, transforms) else {
            return;
        };
        let Some(center_2d) = self.project_world_to_screen(pivot, rect) else {
            return;
        };

        let (lo, hi) = calibration
            .get(joint_idx)
            .map(|c| (c.min_rad, c.max_rad))
            .unwrap_or((jm.default_min_rad, jm.default_max_rad));
        let cur_rad = measured_rad.get(joint_idx).copied().unwrap_or(0.0);
        let tgt_rad = target_rad.get(joint_idx).copied().unwrap_or(cur_rad);

        // Build orthonormal basis (u, v) in the joint's rotation plane
        let ref_v = if axis.y.abs() < 0.85 {
            Vector3::y()
        } else {
            Vector3::x()
        };
        let u = axis.cross(&ref_v).normalize();
        let v = axis.cross(&u).normalize();
        let ring_r = (rig.bounds_radius() * 0.14).clamp(0.065, 0.16);

        let sample_arc = |a0: f32, a1: f32, steps: usize| -> Vec<Pos2> {
            let mut pts = Vec::with_capacity(steps + 1);
            for s in 0..=steps {
                let t = (s as f32) / (steps.max(1) as f32);
                let a = a0 + (a1 - a0) * t;
                let world_p = pivot + (u * a.cos() + v * a.sin()) * ring_r;
                if let Some(p2) = self.project_world_to_screen(world_p, rect) {
                    pts.push(p2);
                }
            }
            pts
        };

        // 1. Subtle slate reference ring
        let full_ring = sample_arc(0.0, std::f32::consts::TAU, 36);
        if full_ring.len() >= 2 {
            painter.add(egui::Shape::line(
                full_ring,
                Stroke::new(1.3, Color32::from_rgba_unmultiplied(100, 116, 139, 135)),
            ));
        }

        // 2. Warm amber soft-limit travel arc [lo, hi]
        let limit_arc = sample_arc(lo, hi, 28);
        if limit_arc.len() >= 2 {
            painter.add(egui::Shape::line(
                limit_arc,
                Stroke::new(2.6, Color32::from_rgba_unmultiplied(217, 119, 6, 225)),
            ));
        }

        // 3. Soft-limit stop ticks at lo and hi
        for &lim in &[lo, hi] {
            let p_in = pivot + (u * lim.cos() + v * lim.sin()) * (ring_r * 0.82);
            let p_out = pivot + (u * lim.cos() + v * lim.sin()) * (ring_r * 1.18);
            if let (Some(a), Some(b)) = (
                self.project_world_to_screen(p_in, rect),
                self.project_world_to_screen(p_out, rect),
            ) {
                painter.line_segment([a, b], Stroke::new(2.4, Color32::from_rgb(180, 83, 9)));
            }
        }

        // 4. Active cerulean angle arc (0 -> target) and needle
        let active_arc = sample_arc(0.0, tgt_rad, 20);
        if active_arc.len() >= 2 {
            painter.add(egui::Shape::line(
                active_arc,
                Stroke::new(3.2, Color32::from_rgb(2, 132, 199)),
            ));
        }
        let tip_world = pivot + (u * tgt_rad.cos() + v * tgt_rad.sin()) * (ring_r * 1.05);
        if let Some(tip_2d) = self.project_world_to_screen(tip_world, rect) {
            painter.line_segment(
                [center_2d, tip_2d],
                Stroke::new(2.4, Color32::from_rgb(2, 132, 199)),
            );
            painter.circle_filled(tip_2d, 5.0, Color32::from_rgb(2, 132, 199));
        }

        // 5. Crisp floating angle readout beside the pivot
        let badge_text = format!("{}  {:+.1}°", jm.label, cur_rad.to_degrees());
        let font = FontId::monospace(12.0);
        let text_col = if dark_mode {
            Color32::from_rgb(241, 245, 249)
        } else {
            Color32::from_rgb(15, 23, 42)
        };
        let fill_col = if dark_mode {
            Color32::from_rgba_unmultiplied(20, 27, 38, 242)
        } else {
            Color32::from_rgba_unmultiplied(255, 255, 255, 242)
        };
        let stroke_col = if dark_mode {
            Color32::from_rgb(56, 189, 248)
        } else {
            Color32::from_rgb(2, 132, 199)
        };
        let galley = painter.layout_no_wrap(badge_text, font, text_col);
        let pad = vec2(8.0, 4.5);
        let pill_pos = pos2(
            (center_2d.x + 14.0).clamp(rect.left() + 8.0, rect.right() - galley.size().x - 24.0),
            (center_2d.y - 28.0).clamp(rect.top() + 8.0, rect.bottom() - 34.0),
        );
        let pill_rect = Rect::from_min_size(pill_pos, galley.size() + pad * 2.0);
        painter.rect_filled(pill_rect, CornerRadius::same(6), fill_col);
        painter.rect_stroke(
            pill_rect,
            CornerRadius::same(6),
            Stroke::new(1.2, stroke_col),
            egui::StrokeKind::Inside,
        );
        painter.galley(pill_rect.min + pad, galley, text_col);
    }
}

#[inline]
fn ray_pick_bound_hit(
    eye: Point3<f32>,
    ray_dir: Vector3<f32>,
    bound: &PickBound,
) -> Option<f32> {
    match bound.volume {
        PickVolume::BoxHalf(half) => ray_obb_hit(eye, ray_dir, &bound.world, half),
        PickVolume::Sphere(radius) => {
            let center = Point3::new(
                bound.world.translation.x,
                bound.world.translation.y,
                bound.world.translation.z,
            );
            ray_sphere_hit(eye, ray_dir, center, radius)
        }
    }
}

#[inline]
fn ray_obb_hit(
    eye: Point3<f32>,
    ray_dir: Vector3<f32>,
    world: &Isometry3<f32>,
    half: [f32; 3],
) -> Option<f32> {
    let inv = world.inverse();
    let o = inv * eye;
    let d = inv.rotation * ray_dir;

    let mut t_min = 0.05_f32;
    let mut t_max = f32::INFINITY;
    let origins = [o.x, o.y, o.z];
    let dirs = [d.x, d.y, d.z];

    for axis in 0..3 {
        let h = half[axis];
        if dirs[axis].abs() < 1e-6 {
            if origins[axis] < -h || origins[axis] > h {
                return None;
            }
        } else {
            let inv_d = 1.0 / dirs[axis];
            let mut t1 = (-h - origins[axis]) * inv_d;
            let mut t2 = (h - origins[axis]) * inv_d;
            if t1 > t2 {
                core::mem::swap(&mut t1, &mut t2);
            }
            t_min = t_min.max(t1);
            t_max = t_max.min(t2);
            if t_min > t_max {
                return None;
            }
        }
    }
    Some(t_min)
}

#[inline]
fn ray_sphere_hit(
    eye: Point3<f32>,
    ray_dir: Vector3<f32>,
    center: Point3<f32>,
    radius: f32,
) -> Option<f32> {
    let oc = eye - center;
    let b = oc.dot(&ray_dir);
    let c = oc.dot(&oc) - radius * radius;
    let disc = b * b - c;
    if disc < 0.0 {
        return None;
    }
    let t = -b - disc.sqrt();
    if t > 0.05 { Some(t) } else { None }
}

#[inline]
fn intersect_ray_plane(
    ray_o: Point3<f32>,
    ray_d: Vector3<f32>,
    plane_pt: Point3<f32>,
    plane_normal: Vector3<f32>,
) -> Option<Point3<f32>> {
    let denom = ray_d.dot(&plane_normal);
    if denom.abs() < 1e-4 {
        return None;
    }
    let t = (plane_pt - ray_o).dot(&plane_normal) / denom;
    if t > 0.05 && t < 50.0 {
        Some(ray_o + ray_d * t)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ray_plane_intersection_recovers_exact_3d_point() {
        let plane_pt = Point3::new(0.2, 0.8, 0.0);
        let plane_n = Vector3::z();
        let eye = Point3::new(0.2, 0.8, 2.0);
        let dir = Vector3::new(0.1, -0.05, -1.0).normalize();
        let hit = intersect_ray_plane(eye, dir, plane_pt, plane_n).expect("hit plane");
        assert!((hit.z - 0.0).abs() < 1e-5);
        assert!((hit.x - 0.4).abs() < 1e-4);
        assert!((hit.y - 0.7).abs() < 1e-4);
    }

    #[test]
    fn world_to_screen_projection_centers_camera_target() {
        let vp = HumanoidViewport::new();
        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(1000.0, 800.0));
        let target = Point3::new(vp.orbit.target[0], vp.orbit.target[1], vp.orbit.target[2]);
        let projected = vp.project_world_to_screen(target, rect).expect("project target");
        assert!((projected.x - 500.0).abs() < 1.0);
        assert!((projected.y - 400.0).abs() < 1.0);
    }

    #[test]
    fn foot_contact_requires_both_bit_and_positive_grf() {
        // Left = bit 1, right = bit 0 (matches rk-sim contact_mask convention).
        let s = FootContactState {
            contact_mask: 0b10,
            grf_left_n: 9.0,
            grf_right_n: 0.0,
            ..Default::default()
        };
        assert!(s.loaded(true));
        assert!(!s.loaded(false), "right has no contact bit and no GRF");

        // A stale contact bit with zero GRF (hardware v1 default) is not a load.
        let hw = FootContactState {
            contact_mask: 0b11,
            grf_left_n: 0.0,
            grf_right_n: 0.0,
            ..Default::default()
        };
        assert!(!hw.loaded(true));
        assert!(!hw.loaded(false));
    }

    #[test]
    fn set_foot_contact_state_clamps_non_finite_grf_to_zero() {
        let mut vp = HumanoidViewport::new();
        vp.set_foot_contact_state(FootContactState {
            contact_mask: 0b11,
            grf_left_n: f32::NAN,
            grf_right_n: f32::INFINITY,
            left_slip_vel_xz_m_s: [f32::NAN, f32::INFINITY],
            left_spin_slip_rad_s: f32::NEG_INFINITY,
            left_friction_util: f32::NAN,
            ..Default::default()
        });
        assert_eq!(vp.feet.grf_left_n, 0.0);
        assert_eq!(vp.feet.grf_right_n, 0.0);
        assert_eq!(vp.feet.left_slip_vel_xz_m_s, [0.0, 0.0]);
        assert_eq!(vp.feet.left_spin_slip_rad_s, 0.0);
        assert_eq!(vp.feet.left_friction_util, 0.0);
        assert!(!vp.feet.loaded(true));
        assert!(!vp.feet.loaded(false));
    }

    #[test]
    fn obb_picking_hits_limb_and_misses_adjacent_empty_space() {
        let mut vp = HumanoidViewport::new();
        vp.orbit.apply_preset(CameraPreset::Front);
        vp.orbit.target = [0.0, 0.5, 0.0];
        vp.orbit.distance = 2.0;

        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(1000.0, 800.0));
        vp.pick_bounds.push(PickBound {
            link_name: "l_thigh".into(),
            joint_index: Some(11),
            world: Isometry3::translation(0.0, 0.5, 0.0),
            volume: PickVolume::BoxHalf([0.04, 0.16, 0.04]),
        });

        // Dead center hits the limb
        assert!(vp.hits_any_robot_part(pos2(500.0, 400.0), rect));
        assert_eq!(vp.pick_hit_at(pos2(500.0, 400.0), rect).map(|h| h.1), Some(11));

        // 90 px to the right is empty space outside the thin thigh -> misses robot so drag orbits view
        assert!(!vp.hits_any_robot_part(pos2(590.0, 400.0), rect));
        assert!(vp.pick_hit_at(pos2(590.0, 400.0), rect).is_none());
    }

    #[test]
    fn encode_rgba_png_flips_rows_vertically_and_produces_valid_png() {
        // 2x2 bottom-to-top RGBA buffer: row 0 (bottom) = blue, row 1 (top) = red.
        let mut raw = Vec::new();
        raw.extend_from_slice(&[0, 0, 255, 255, 0, 0, 255, 255]); // bottom row
        raw.extend_from_slice(&[255, 0, 0, 255, 255, 0, 0, 255]); // top row

        let shot = encode_rgba_png(2, 2, &raw).expect("PNG encode");
        assert_eq!(shot.width, 2);
        assert_eq!(shot.height, 2);
        assert!(shot.png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"));

        let decoded = image::load_from_memory_with_format(&shot.png_bytes, image::ImageFormat::Png)
            .expect("decode PNG")
            .to_rgba8();
        assert_eq!(decoded.get_pixel(0, 0).0, [255, 0, 0, 255]); // top-left is red
        assert_eq!(decoded.get_pixel(0, 1).0, [0, 0, 255, 255]); // bottom-left is blue
    }

    #[test]
    fn planted_foot_odometry_has_zero_stationary_drift_and_locks_1_to_1_during_stance() {
        let mut odom = PlantedFootOdometry::default();
        let both = FootContactState {
            contact_mask: 0b11,
            grf_left_n: 10.0,
            grf_right_n: 10.0,
            ..Default::default()
        };
        let left_only = FootContactState {
            contact_mask: 0b10,
            grf_left_n: 18.0,
            grf_right_n: 0.0,
            ..Default::default()
        };
        let right_only = FootContactState {
            contact_mask: 0b01,
            grf_left_n: 0.0,
            grf_right_n: 18.0,
            ..Default::default()
        };

        // 1. Stationary double-support: zero drift across frames even if raw telemetry jitters.
        let _ = odom.update(
            Some([-0.04, 0.0, 0.0]),
            Some([0.04, 0.0, 0.0]),
            both,
            [0.0; 3],
            0.0,
            false,
        );
        let stationary = odom.update(
            Some([-0.04, 0.0, 0.0]),
            Some([0.04, 0.0, 0.0]),
            both,
            [0.01, 0.0, 0.02],
            0.0,
            false,
        );
        assert_eq!(stationary, [0.0, 0.0, 0.0], "stationary feet must produce zero grid drift");

        // 2. Left foot planted sweeps backward by -0.025 m while right foot swings forward by +0.040 m.
        //    Grid travel must advance by +0.025 m (exact 1:1 lock to planted left foot; ignores swinging right).
        let step1 = odom.update(
            Some([-0.04, 0.0, -0.025]),
            Some([0.04, 0.03, 0.040]),
            left_only,
            [0.0, 0.0, 0.03],
            0.0,
            false,
        );
        assert!(
            (step1[2] - 0.025).abs() < 1e-5 && step1[0].abs() < 1e-5,
            "expected +0.025 m Z travel locked to planted left sole, got {:?}",
            step1
        );

        // 3. Support handoff to right foot: right foot sweeps backward from +0.040 -> +0.010 (-0.030 m),
        //    while left foot swings forward (-0.025 -> +0.020). No jump on swap, total travel = 0.055 m.
        let step2 = odom.update(
            Some([-0.04, 0.03, 0.020]),
            Some([0.04, 0.0, 0.010]),
            right_only,
            [0.0, 0.0, 0.06],
            0.0,
            false,
        );
        assert!(
            (step2[2] - 0.055).abs() < 1e-5,
            "expected seamless 0.055 m Z travel across support swap, got {:?}",
            step2
        );
    }

    #[test]
    fn world_orbit_pivot_stays_locked_at_cross_center_across_all_angles() {
        let mut vp = HumanoidViewport::new();
        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(1200.0, 800.0));
        // Simulate fitting an asymmetric rig: pivot must remain pinned to XZ = (0.0, 0.0).
        vp.orbit.fit_to_bounds([0.0, 0.35, 0.0], 0.45, 1.5, CAMERA_FOV_DEG);
        let cross_center = Point3::new(0.0, 0.0015, 0.0);

        vp.orbit.apply_preset(CameraPreset::Front);
        let p0 = vp
            .project_world_to_screen(cross_center, rect)
            .expect("project cross center at Front");

        for &deg in &[35.0_f32, 90.0, 145.0, 180.0, 240.0, 315.0] {
            vp.orbit
                .set_custom_orbit(None, None, Some(deg), None);
            let p = vp
                .project_world_to_screen(cross_center, rect)
                .expect("project cross center at rotated yaw");
            assert!(
                (p.x - p0.x).abs() < 1e-2 && (p.y - p0.y).abs() < 1e-2,
                "cross center must stay pinned on screen across 360-deg world rotation: deg={deg}, p0={p0:?}, p={p:?}"
            );
        }
    }

    #[test]
    fn planted_foot_odometry_rotates_travel_into_world_frame_when_turned() {
        let mut odom = PlantedFootOdometry::default();
        let left_only = FootContactState {
            contact_mask: 0b10,
            grf_left_n: 18.0,
            grf_right_n: 0.0,
            ..Default::default()
        };
        let yaw = std::f32::consts::FRAC_PI_2; // Facing 90 deg left (world +X)
        let _ = odom.update(
            Some([0.03, 0.0, 0.0]),
            Some([-0.03, 0.02, 0.0]),
            left_only,
            [0.0; 3],
            yaw,
            false,
        );
        // Planted left foot sweeps backward (-0.015 m in body Z) -> robot advances +0.015 m in world +X.
        let travel = odom.update(
            Some([0.03, 0.0, -0.015]),
            Some([-0.03, 0.02, 0.02]),
            left_only,
            [0.015, 0.0, 0.0],
            yaw,
            false,
        );
        assert!(
            (travel[0] - 0.015).abs() < 1e-5 && travel[2].abs() < 1e-5,
            "expected +0.015 m world X travel when walking forward at +90 deg heading, got {:?}",
            travel
        );
    }
}

fn capture_framebuffer_png(
    gl: &glow::Context,
    scissor: ScissorBox,
) -> Result<ViewportScreenshot, String> {
    let w = scissor.width.max(1);
    let h = scissor.height.max(1);
    let byte_len = (w as usize)
        .checked_mul(h as usize)
        .and_then(|px| px.checked_mul(4))
        .ok_or_else(|| "Viewport dimensions overflowed pixel buffer size".to_string())?;
    let mut raw = vec![0u8; byte_len];
    unsafe {
        gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
        gl.read_pixels(
            scissor.x,
            scissor.y,
            w as i32,
            h as i32,
            glow::RGBA,
            glow::UNSIGNED_BYTE,
            glow::PixelPackData::Slice(Some(&mut raw)),
        );
    }
    encode_rgba_png(w, h, &raw)
}

fn encode_rgba_png(width: u32, height: u32, bottom_up_rgba: &[u8]) -> Result<ViewportScreenshot, String> {
    use image::ImageEncoder as _;
    use image::codecs::png::PngEncoder;

    let w = width as usize;
    let h = height as usize;
    let row_bytes = w * 4;
    if bottom_up_rgba.len() != row_bytes * h {
        return Err(format!(
            "Unexpected RGBA buffer length {} for {}x{}",
            bottom_up_rgba.len(),
            width,
            height
        ));
    }

    let mut top_down = vec![0u8; row_bytes * h];
    for row in 0..h {
        let src_start = (h - 1 - row) * row_bytes;
        let dst_start = row * row_bytes;
        top_down[dst_start..dst_start + row_bytes]
            .copy_from_slice(&bottom_up_rgba[src_start..src_start + row_bytes]);
    }

    let mut png_bytes = Vec::new();
    PngEncoder::new(&mut png_bytes)
        .write_image(&top_down, width, height, image::ExtendedColorType::Rgba8)
        .map_err(|e| format!("PNG encode failed: {e}"))?;

    Ok(ViewportScreenshot {
        width,
        height,
        png_bytes,
    })
}
