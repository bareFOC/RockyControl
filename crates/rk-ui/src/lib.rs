//! Layer 5 — Rocky Studio GUI (`rk-ui`).
//!
//! Unified touch-first 2-screen Daylight Engineering Studio app shared identically
//! across Android tablets, Desktop, and Browser WASM:
//! - [`dashboard_screen`]: Home Dashboard (Transport selection + live 3D robot preview -> connects directly to Control)
//! - [`control_screen`]: Unified Control Workspace (Clean Pilot 3D view + Adaptive Tool Rail + Docked Workbenches: Joints, Actions, Tune, Telemetry, Setup)
//! - [`top_bar`]: Single-row command bar (`< Home`, tabular telemetry, segmented Teach/Drive toggle, always-pinned E-Stop)
//! - [`theme`] & [`responsive`]: Daylight Engineering Studio palette and touch-first (>= 44 dp) responsive metrics

mod action_studio;
pub mod auto_map_panel;
mod calibration_tab;
mod control_screen;
mod dashboard_screen;
mod hardware_screen;
mod mcp_bridge;
mod mcp_drawer;
mod responsive;
mod sim_tab;
mod skills_panel;
mod sidebar;
mod theme;
mod top_bar;
mod train_screen;
mod urdf_panel;

use std::collections::VecDeque;

use action_studio::ActionCategoryFilter;

use craft_keymap::{Active, Bindable, Binding, Keymap, Scope, Scopes};
pub use auto_map_panel::{CameraFrameProvider, LumaFrame, Pose20Frame, RgbFrame};
pub use rk_model::skeleton_vision::{POSE20_COUNT, POSE20_EDGES, POSE20_GROUPS, POSE20_NAMES};
use egui::{Color32, CornerRadius, Key, RichText, Stroke, Vec2};
pub use mcp_bridge::McpUiState;
#[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
pub use mcp_bridge::NativeMcpListenerStatus;
use rk_link::{
    DiscoveryProvider, NullDiscoveryProvider, PairState, RobotTransport, SimTransport,
    TransportKind, WifiHint,
};
use rk_model::{AssetBundle, StudioModel};
use rk_proto::{
    ControlMode, FallOrientation, FaultFlags, LocomotionMode, ModelFormat, estimator_valid,
    uvc_phase,
};
use rk_viewport::{HumanoidViewport, ViewportInteraction};
pub use responsive::{FormFactor, UiMetrics};
use responsive::apply_responsive_style;
pub use theme::ThemePreference;
pub use train_screen::{TrainPreset, TrainStage, TrainUiState};
use urdf_panel::McuModelSyncState;
use web_time::Instant;

const TELEMETRY_HISTORY_LEN: usize = 180;
const CMD_ESTOP: &str = "safety.estop";

/// Transient safety notification shown as a floating toast instead of a
/// persistent top banner (which displaces the toolbar and 3D canvas).
#[derive(Clone, Debug)]
struct SafetyToast {
    text: String,
    is_error: bool,
    expires_at_sec: f64,
    allow_reset: bool,
}

/// Fixed control period of the shared Embassy task (5 ms / 200 Hz).
const CONTROL_STEP_SEC: f32 = rk_fw_core::config::CONTROL_DT_SEC;
/// Bounded catch-up: at most this many fixed ticks are executed in one frame.
const MAX_CONTROL_STEPS_PER_FRAME: usize = 4;
/// Upper bound on buffered frame time (~10 ticks); excess is dropped so a long
/// stall (tab backgrounded, debugger pause) cannot trigger a catch-up spiral.
const MAX_CONTROL_ACCUM_SEC: f32 = 0.05;
/// Sustained low-angular-rate settle dwell required after a fall before recovery starts.
const RECOVERY_STABLE_DWELL_SEC: f32 = 0.45;
/// Maximum pitch/roll angular rate (rad/s) considered settled on the floor or upright.
const RECOVERY_SETTLED_RATE_RAD_S: f32 = 0.35;
/// Temporary tilt cutoff (rad, ~115 deg) while pushing off the ground during 90-degree get-up playback.
/// Still trips immediately on a violent re-shove or operator E-Stop.
const RECOVERY_PLAYBACK_CUTOFF_RAD: f32 = 2.00;

/// Ordered, multi-frame fall-recovery sequence owned by [`RockyStudioApp`].
///
/// Every transition is driven by fresh telemetry in `update_fall_watcher()` so
/// no safety interlock is bypassed in a single frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RecoveryState {
    #[default]
    Idle,
    /// A `TILT_FALL_CUTOFF` (or E-Stop during playback) has been latched.
    FallLatched,
    /// `ClearFaults` queued via `reset_estop()`; waiting for the fault to clear in telemetry.
    ClearingFault,
    /// Fault clear observed; `Drive` requested, waiting one control frame before playing.
    ArmingDrive,
    /// Get-up keyframes are playing with torque enabled.
    PlayingGetUp,
    /// Playback finished; returning to `Teach` and waiting for a stable upright stance.
    Completed,
}

impl RecoveryState {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::FallLatched => "FALL LATCHED",
            Self::ClearingFault => "CLEARING FAULT",
            Self::ArmingDrive => "ARMING DRIVE",
            Self::PlayingGetUp => "GETTING UP",
            Self::Completed => "COMPLETED",
        }
    }
}

#[cfg(target_arch = "wasm32")]
thread_local! {
    static PENDING_WASM_DROPS: std::cell::RefCell<Vec<(String, Vec<u8>)>> =
        const { std::cell::RefCell::new(Vec::new()) };
}

/// Top-level app navigation screen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AppScreen {
    Dashboard,
    Hardware,
    Joints,
    Vision,
    Telemetry,
    Control,
    Train,
}

/// Docked engineering workbenches toggled from the Control page Tool Rail / Thumb Bar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlTool {
    Joints,
    Actions,
    Tune,
    Telemetry,
    Setup,
}

impl ControlTool {
    pub const ALL: [Self; 5] = [
        Self::Joints,
        Self::Actions,
        Self::Tune,
        Self::Telemetry,
        Self::Setup,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Joints => "Joints",
            Self::Actions => "Actions",
            Self::Tune => "Tune",
            Self::Telemetry => "Telemetry",
            Self::Setup => "Setup",
        }
    }

    pub const fn short_label(self) -> &'static str {
        match self {
            Self::Joints => "Joints",
            Self::Actions => "Moves",
            Self::Tune => "Tune",
            Self::Telemetry => "Tele",
            Self::Setup => "Setup",
        }
    }

    pub const fn title(self) -> &'static str {
        match self {
            Self::Joints => "Joint Calibration & Direct Pose",
            Self::Actions => "Keyframe Action Studio",
            Self::Tune => "Balance, Gait & Live Plots",
            Self::Telemetry => "Telemetry, Recovery & Faults",
            Self::Setup => "Robot Setup & MCU Sync",
        }
    }
}

/// Platform file I/O hook supplied by `apps/rk-desktop` (`craft-atomic` + native picker)
/// or `apps/rk-web` (`craft-platform::browser` + pure-Rust `web-sys` `<input type="file">`).
pub trait PlatformSaver {
    fn save_file(&mut self, filename: &str, mime: &str, bytes: &[u8]) -> Result<String, String>;

    /// Opens the platform's file picker for `.urdf`, `.xml`, or `.zip` robot bundles.
    fn request_open_urdf_file(&mut self) -> Result<(), String> {
        Err("File picker not configured on this platform — drag & drop a .urdf/.zip file instead."
            .to_string())
    }

    /// Drains any files chosen asynchronously via `request_open_urdf_file`.
    fn poll_opened_files(&mut self) -> Vec<(String, Vec<u8>)> {
        Vec::new()
    }

    /// Returns true if the host desktop window or browser document is currently fullscreen.
    fn is_fullscreen(&self, _ctx: &egui::Context) -> bool {
        false
    }

    /// Toggles fullscreen mode on the host window or browser document.
    fn toggle_fullscreen(&mut self, _ctx: &egui::Context) -> Result<bool, String> {
        Err("Fullscreen mode is not supported on this platform.".to_string())
    }

    /// Optional hook notified whenever the resolved UI theme switches between light and dark.
    fn sync_theme(&mut self, _dark_mode: bool) {}
}

#[derive(Default)]
pub struct NoopSaver;

impl PlatformSaver for NoopSaver {
    fn save_file(&mut self, filename: &str, _mime: &str, _bytes: &[u8]) -> Result<String, String> {
        Ok(format!("Prepared '{filename}'"))
    }
}

/// One sampled telemetry frame for the live history plots in the config drawer.
///
/// The `world_pos`/`grf`/`contact` fields are simulator enrichment: `rk-sim`
/// publishes the WORLD and GRF validity bits together with nonzero plant forces,
/// while hardware v1 leaves them zero/clear. Sampling therefore gates every
/// achieved signal on its validity bit and falls back to `0.0` so a v1 MCU (or a
/// malformed packet) never produces misleading "achieved" traces.
#[derive(Clone, Copy, Debug)]
pub(crate) struct TelemetryPoint {
    pub(crate) t_sec: f64,
    pub(crate) pitch_deg: f64,
    pub(crate) roll_deg: f64,
    /// Achieved CoM lateral (right) position in the ground frame, metres.
    /// Zero unless `estimator_valid::WORLD` is set.
    pub(crate) com_x_m: f64,
    /// Achieved CoM forward position in the ground frame, metres.
    /// Zero unless `estimator_valid::WORLD` is set.
    pub(crate) com_z_m: f64,
    /// Achieved left-foot normal ground reaction force, newtons.
    /// Zero unless `estimator_valid::GRF` is set (hardware v1 has no GRF sensors).
    pub(crate) grf_left_n: f64,
    /// Achieved right-foot normal ground reaction force, newtons.
    /// Zero unless `estimator_valid::GRF` is set (hardware v1 has no GRF sensors).
    pub(crate) grf_right_n: f64,
    /// Simulated contact mask (bit 0 = right stance, bit 1 = left stance).
    /// Zero unless `estimator_valid::GRF` is set.
    pub(crate) contact_mask: u8,
    /// Peak torso angular rate (pitch/roll/yaw) converted to deg/s from the IMU gyro.
    pub(crate) tilt_rate_dps: f64,
}

/// Complete Rocky Studio UI state shared identically between Desktop, Web, and Tablet.
pub struct RockyStudioApp {
    pub model: StudioModel,
    pub transport: Box<dyn RobotTransport>,
    pub viewport: HumanoidViewport,
    pub connected: bool,
    pub active_screen: AppScreen,
    /// Active workbench inside the collapsible Control Tools Drawer (`None` = Clean Robo-One Game HUD).
    pub active_tool: Option<ControlTool>,
    /// Last opened workbench tab so toggling the top-bar Tools button re-opens the user's tab.
    pub last_tool: ControlTool,
    /// Opt-in translucent cyan target pose ghost overlay (off by default in Game Control).
    pub show_target_ghost: bool,
    pub(crate) action_category_filter: ActionCategoryFilter,
    keymap: Keymap,
    keymap_dispatcher: craft_keymap::egui::Dispatcher,
    keymap_platform: craft_keymap::Platform,
    theme_applied: bool,
    /// User-selected appearance mode (`System` default, or explicit `Dark` / `Light`).
    pub theme_preference: ThemePreference,
    /// Resolved dark mode flag for the current frame (shared with the 3D viewport).
    pub resolved_dark_mode: bool,
    last_frame: Instant,
    pub(crate) last_dt_sec: f32,
    /// Unconsumed real frame time awaiting conversion to fixed 5 ms control ticks.
    sim_control_accum_sec: f32,
    /// Achieved control ticks per wall second, reported by the sim transport.
    pub(crate) control_rate_hz: f32,
    /// True when the bounded catch-up cap dropped ticks in the latest frame.
    pub(crate) sim_catchup_cap_hit: bool,
    sim_time_sec: f64,
    pub(crate) history: VecDeque<TelemetryPoint>,
    gilrs: Option<gilrs::Gilrs>,
    pub(crate) active_gamepad_name: Option<String>,
    gamepad_vx: f32,
    gamepad_vy: f32,
    gamepad_yaw: f32,
    gamepad_height: f32,
    pub(crate) pad_vx: f32,
    pub(crate) pad_vy: f32,
    pub(crate) pad_yaw: f32,
    pub(crate) pad_height: f32,
    calibration_import_buf: String,
    pub(crate) show_import_dialog: bool,
    pub(crate) paste_urdf_buf: String,
    pub(crate) show_paste_urdf_dialog: bool,
    pub(crate) mcu_sync: McuModelSyncState,
    pub(crate) staged_sim_model: Option<(String, ModelFormat, Vec<u8>, u8)>,
    pub(crate) ui_metrics: UiMetrics,
    applied_form_factor: Option<FormFactor>,
    pub(crate) viewport_hud_rects: [egui::Rect; 8],
    /// Live 3D foot contact ring, slip vector, and spin-slip arc visualizer toggle.
    pub show_slip_visualizer: bool,
    /// Live 3D CoG plumb-line, DCM capture point, and convex support-polygon overlay toggle.
    pub show_cog_overlay: bool,
    pub(crate) saver: Box<dyn PlatformSaver>,
    pub(crate) selected_transport_ui: TransportKind,
    /// Platform-agnostic BLE / Wi-Fi / USB discovery provider polled once per frame.
    pub(crate) discovery: Box<dyn DiscoveryProvider>,
    pub(crate) manual_udp_endpoint: String,
    pub(crate) sidebar_expanded: bool,
    pub(crate) wifi_hint: WifiHint,
    pub(crate) sta_ssid_input: String,
    pub(crate) sta_pass_input: String,
    pub(crate) scan_started_at_sec: Option<f64>,
    pub(crate) discovery_auto_connected_addr: Option<String>,
    pub(crate) discovery_now_ms: u64,
    /// When true, the DJI-style Nearby Robots pairing bottom sheet is visible over Dashboard.
    pub(crate) pair_sheet_open: bool,
    /// Integrated `bareConfig`-style hardware commissioning workbench state.
    pub hardware: rk_link::hardware_setup::HardwareSetupState,
    pub mcp: McpUiState,
    /// Native-only consumer half of the HTTP→egui MCP bridge (desktop only).
    #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
    mcp_bridge_rx: Option<rk_mcp::McpBridgeRx>,
    /// Captured PNG screenshot staged by `pump_mcp_bridge` for `McpHost::capture_viewport_screenshot`.
    pub(crate) pending_viewport_screenshot: Option<Result<(u32, u32, Vec<u8>), String>>,
    /// Visual alarm / latch state for the most recent fall event.
    pub fall_event_active: bool,
    /// Classification captured from telemetry when the fall latched.
    pub fall_orientation: FallOrientation,
    /// Standing opt-in for autonomous recovery (off by default).
    pub auto_recovery_enabled: bool,
    /// Per-event operator confirmation (set by the confirm checkbox or Get Up button).
    pub operator_confirmed: bool,
    /// Ordered recovery sequence state.
    pub recovery_state: RecoveryState,
    /// Seconds of continuous settled state since the last fall latch.
    pub fall_dwell_sec: f32,
    /// True when the Get Up button (not the autonomous path) initiated this sequence.
    get_up_requested: bool,
    /// Operator's original `(BalanceGains, balance_enabled)` saved while get-up plays.
    saved_recovery_gains: Option<(rk_proto::BalanceGains, bool)>,
    /// Latest transient safety notification (auto-dismissing toast).
    safety_toast: Option<SafetyToast>,
    /// Last (E-Stop, fault) pair used to detect state transitions for toasts.
    last_safety_signature: (bool, FaultFlags),
    /// Dedicated `Train` tab UI and local Fedora training bridge state.
    pub train: TrainUiState,
    /// Compact onboard Skills panel selection state.
    pub(crate) skills_ui: skills_panel::SkillsUiState,
    /// Zero-ML camera-assisted Auto-Map UI state.
    pub auto_map_ui: auto_map_panel::AutoMapUiState,
}

impl RockyStudioApp {
    pub fn new(saver: Box<dyn PlatformSaver>) -> Self {
        let model = StudioModel::new_default();
        let transport: Box<dyn RobotTransport> = if model.rig.joints.len() >= 17 {
            Box::new(SimTransport::new_supine(
                model.rig.joints.len(),
                &model.calibration,
            ))
        } else {
            Box::new(SimTransport::new(
                model.rig.joints.len(),
                &model.calibration,
                model.rig.default_pose(),
            ))
        };

        let platform = craft_keymap::Platform::Linux;
        let keymap = build_rocky_keymap(platform);
        let gilrs = gilrs::Gilrs::new().ok();

        let mut viewport = HumanoidViewport::new();
        viewport.apply_preset_for_rig(rk_viewport::CameraPreset::Front, &model.rig);
        viewport.orbit.apply_preset(rk_viewport::CameraPreset::Front);

        let default_metrics = UiMetrics::resolve(Vec2::new(1440.0, 900.0));

        Self {
            model,
            transport,
            viewport,
            connected: false,
            active_screen: AppScreen::Dashboard,
            active_tool: None,
            last_tool: ControlTool::Tune,
            show_target_ghost: false,
            action_category_filter: ActionCategoryFilter::All,
            keymap,
            keymap_dispatcher: craft_keymap::egui::Dispatcher::new(),
            keymap_platform: platform,
            theme_applied: false,
            theme_preference: ThemePreference::System,
            resolved_dark_mode: false,
            last_frame: Instant::now(),
            last_dt_sec: 0.016,
            sim_control_accum_sec: 0.0,
            control_rate_hz: 200.0,
            sim_catchup_cap_hit: false,
            sim_time_sec: 0.0,
            history: VecDeque::with_capacity(TELEMETRY_HISTORY_LEN + 4),
            gilrs,
            active_gamepad_name: None,
            gamepad_vx: 0.0,
            gamepad_vy: 0.0,
            gamepad_yaw: 0.0,
            gamepad_height: 0.0,
            pad_vx: 0.0,
            pad_vy: 0.0,
            pad_yaw: 0.0,
            pad_height: 0.0,
            calibration_import_buf: String::new(),
            show_import_dialog: false,
            paste_urdf_buf: String::new(),
            show_paste_urdf_dialog: false,
            mcu_sync: McuModelSyncState::default(),
            staged_sim_model: None,
            ui_metrics: default_metrics,
            applied_form_factor: None,
            viewport_hud_rects: [egui::Rect::NOTHING; 8],
            show_slip_visualizer: true,
            show_cog_overlay: true,
            saver,
            selected_transport_ui: TransportKind::SimKernel,
            discovery: Box::new(NullDiscoveryProvider::default()),
            #[cfg(target_os = "android")]
            manual_udp_endpoint: "192.168.4.1:7777".to_string(),
            #[cfg(not(target_os = "android"))]
            manual_udp_endpoint: "10.42.0.2:7777".to_string(),
            sidebar_expanded: false,
            wifi_hint: WifiHint::Auto,
            sta_ssid_input: String::new(),
            sta_pass_input: String::new(),
            scan_started_at_sec: None,
            discovery_auto_connected_addr: None,
            discovery_now_ms: 0,
            pair_sheet_open: false,
            hardware: rk_link::hardware_setup::HardwareSetupState::default(),
            mcp: McpUiState::default(),
            #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
            mcp_bridge_rx: None,
            pending_viewport_screenshot: None,
            fall_event_active: false,
            fall_orientation: FallOrientation::Unknown,
            auto_recovery_enabled: false,
            operator_confirmed: false,
            recovery_state: RecoveryState::Idle,
            fall_dwell_sec: 0.0,
            get_up_requested: false,
            saved_recovery_gains: None,
            safety_toast: None,
            last_safety_signature: (false, FaultFlags::empty()),
            train: TrainUiState::default(),
            skills_ui: skills_panel::SkillsUiState::default(),
            auto_map_ui: auto_map_panel::AutoMapUiState::default(),
        }
    }

    /// Replaces the platform discovery provider (Android BLE bridge, Desktop `btleplug`, or mock).
    pub fn set_discovery_provider(&mut self, provider: Box<dyn DiscoveryProvider>) {
        self.discovery = provider;
        self.discovery_auto_connected_addr = None;
    }

    /// Connects directly to a UDP endpoint (`ip:port`) using the requested [`TransportKind`].
    #[cfg(not(target_arch = "wasm32"))]
    pub fn connect_udp_endpoint(&mut self, endpoint: &str, kind: TransportKind) -> bool {
        self.clear_fall_recovery_state();
        self.model.set_authority_mode(ControlMode::Teach);
        self.model.walk_cmd.walk_enabled = false;
        self.model.walk_cmd.vx = 0.0;
        self.model.walk_cmd.vy = 0.0;
        self.model.walk_cmd.yaw_rate = 0.0;
        self.model.walk_cmd.height_offset = 0.0;
        self.pad_vx = 0.0;
        self.pad_vy = 0.0;
        self.pad_yaw = 0.0;
        self.pad_height = 0.0;
        self.selected_transport_ui = kind;

        match rk_link::UdpTransport::connect_with_kind(endpoint, kind) {
            Ok(udp) => {
                self.transport = Box::new(udp);
                self.connected = true;
                self.query_mcu_model_info();
                self.viewport.reset_cog_filter();
                self.viewport
                    .apply_preset_for_rig(rk_viewport::CameraPreset::Back, &self.model.rig);
                self.viewport
                    .orbit
                    .apply_preset(rk_viewport::CameraPreset::Back);
                self.active_screen = AppScreen::Control;
                self.active_tool = None;
                self.model.status_message =
                    format!("Connected UDP -> {endpoint} (Teach mode).");
                true
            }
            Err(err) => {
                self.connected = false;
                self.model.status_message = format!("UDP bind failed ({endpoint}): {err}");
                false
            }
        }
    }

    fn poll_discovery(&mut self, ctx: &egui::Context) {
        let now_sec = ctx.input(|i| i.time);
        self.discovery_now_ms = (now_sec.max(0.0) * 1000.0) as u64;
        self.discovery.poll(self.discovery_now_ms);
        if self.discovery.is_scanning() {
            if self.scan_started_at_sec.is_none() {
                self.scan_started_at_sec = Some(now_sec);
            }
            // Keep UI repainting smoothly for scan spinner / RSSI updates.
            ctx.request_repaint_after(std::time::Duration::from_millis(120));
        } else if matches!(self.discovery.pair_state(), PairState::Idle | PairState::Failed { .. }) {
            self.scan_started_at_sec = None;
        }
        if self.discovery.pair_state().is_busy() {
            ctx.request_repaint_after(std::time::Duration::from_millis(120));
        }

        let ready_addr = match self.discovery.pair_state() {
            PairState::Ready { addr, .. } => Some(addr.clone()),
            _ => {
                self.discovery_auto_connected_addr = None;
                None
            }
        };
        if let Some(addr) = ready_addr
            && self.discovery_auto_connected_addr.as_deref() != Some(addr.as_str())
        {
            self.discovery_auto_connected_addr = Some(addr.clone());
            self.pair_sheet_open = false;
            let host = addr.split(':').next().unwrap_or(addr.as_str());
            self.hardware.endpoint_kind = rk_link::hardware_setup::HardwareEndpointKind::WifiUdp;
            self.hardware.endpoint = format!(
                "udp://{host}:{}",
                rk_link::hardware_setup::DEFAULT_PASSTHROUGH_UDP_PORT
            );
            #[cfg(not(target_arch = "wasm32"))]
            {
                self.connect_udp_endpoint(&addr, TransportKind::WifiUdp);
            }
        }
    }

    /// Connects the selected robot transport in safe `Teach` mode (Torque OFF) and queries MCU model metadata.
    pub fn connect_active_transport(&mut self) {
        // A reconnect is a new session: never carry a latched fall, recovery
        // sequence, saved gains or operator consent across transports. Do this
        // before the safe-mode walk reset below, which must win over any saved
        // `balance_enabled` value restored by the helper.
        self.clear_fall_recovery_state();
        self.model.set_authority_mode(ControlMode::Teach);
        self.model.walk_cmd.walk_enabled = false;
        self.model.walk_cmd.vx = 0.0;
        self.model.walk_cmd.vy = 0.0;
        self.model.walk_cmd.yaw_rate = 0.0;
        self.model.walk_cmd.height_offset = 0.0;
        self.pad_vx = 0.0;
        self.pad_vy = 0.0;
        self.pad_yaw = 0.0;
        self.pad_height = 0.0;

        match self.selected_transport_ui {
            TransportKind::SimKernel => {
                let mut sim = if self.model.rig.joints.len() >= 17 {
                    SimTransport::new_supine(self.model.rig.joints.len(), &self.model.calibration)
                } else {
                    SimTransport::new(
                        self.model.rig.joints.len().max(1),
                        &self.model.calibration,
                        self.model.rig.default_pose(),
                    )
                };
                if let Some((name, fmt, blob, joints)) = &self.staged_sim_model {
                    sim.stage_sim_mcu_model(name, *fmt, blob.clone(), *joints);
                }
                self.transport = Box::new(sim);
                self.connected = true;
                // A fresh SimTransport is the sim's clean-slate reset: new kernel,
                // plant, fault flags, wire state and recorder. Clear host history
                // as well so a reconnect starts a reproducible tuning run.
                self.history.clear();
                self.sim_time_sec = 0.0;
                self.sim_control_accum_sec = 0.0;
                self.sim_catchup_cap_hit = false;
                self.query_mcu_model_info();
                // Prime one fixed telemetry frame so Dashboard stats immediately populate
                let pkt = self.model.build_next_host_packet(0.01);
                if let Some(telem) = self.transport.step_fixed(1, &pkt, CONTROL_STEP_SEC) {
                    self.model.ingest_telemetry(telem);
                }
                self.control_rate_hz = self.transport.stats().packet_rate_hz;
                self.viewport.reset_cog_filter();
                self.viewport
                    .apply_preset_for_rig(rk_viewport::CameraPreset::Back, &self.model.rig);
                self.viewport
                    .orbit
                    .apply_preset(rk_viewport::CameraPreset::Back);
                self.active_screen = AppScreen::Control;
                self.active_tool = None;
                self.model.status_message = if self.model.rig.joints.len() >= 17 {
                    "Connected in safe Teach mode lying flat on back. Engage Drive to sit up and stand.".to_string()
                } else {
                    "Connected to Simulated Rocky MCU Twin in safe Teach mode.".to_string()
                };
            }
            #[cfg(not(target_arch = "wasm32"))]
            TransportKind::UsbSerialStage2 => {
                // Prefer passive live 9-board mirroring over `if02` passthrough when present,
                // falling back cleanly to Stage-2 COBS `if00` serial.
                match rk_link::PassthroughMirrorTransport::connect_auto() {
                    Ok(tr) => {
                        let port = tr.port_path().to_string();
                        self.transport = Box::new(tr);
                        self.connected = true;
                        self.model.set_authority_mode(ControlMode::Teach);
                        self.active_screen = AppScreen::Control;
                        self.active_tool = None;
                        self.model.status_message = format!(
                            "Live-mirroring 9 FishyServo boards over USB ({port}) in safe Teach mode."
                        );
                    }
                    Err(pt_err) => match rk_link::SerialTransport::connect_auto() {
                        Ok(tr) => {
                            let port = tr.port_path().to_string();
                            self.transport = Box::new(tr);
                            self.connected = true;
                            self.model.set_authority_mode(ControlMode::Teach);
                            self.active_screen = AppScreen::Control;
                            self.active_tool = None;
                            self.model.status_message =
                                format!("Connected over USB Serial ({port}) in safe Teach mode.");
                        }
                        Err(err) => {
                            self.connected = false;
                            self.model.status_message = format!(
                                "USB connect failed (if02: {pt_err}; if00: {err})"
                            );
                        }
                    },
                }
            }
            #[cfg(not(target_arch = "wasm32"))]
            TransportKind::UsbNetworkingUdp | TransportKind::WifiUdp => {
                let kind = self.selected_transport_ui;
                let endpoint = self.manual_udp_endpoint.trim().to_string();
                let fallback = match kind {
                    TransportKind::WifiUdp => "192.168.4.1:7777",
                    _ => "10.42.0.2:7777",
                };
                let target = if endpoint.is_empty() {
                    fallback.to_string()
                } else {
                    endpoint
                };
                let _ = self.connect_udp_endpoint(&target, kind);
            }
            _ => {
                self.connected = false;
                self.model.status_message =
                    "Selected transport is not available on this build.".to_string();
            }
        }
    }

    /// Safely drops to `Teach` mode, stops walking, and returns to the disconnected Dashboard Home.
    pub fn disconnect_transport(&mut self) {
        self.model.set_authority_mode(ControlMode::Teach);
        self.model.walk_cmd.walk_enabled = false;
        self.model.walk_cmd.vx = 0.0;
        self.model.walk_cmd.vy = 0.0;
        self.model.walk_cmd.yaw_rate = 0.0;
        self.pad_vx = 0.0;
        self.pad_vy = 0.0;
        self.pad_yaw = 0.0;
        self.clear_fall_recovery_state();
        self.connected = false;
        self.active_screen = AppScreen::Dashboard;
        self.active_tool = None;
        self.viewport.reset_cog_filter();
        self.viewport
            .apply_preset_for_rig(rk_viewport::CameraPreset::Front, &self.model.rig);
        self.viewport
            .orbit
            .apply_preset(rk_viewport::CameraPreset::Front);
        self.model.status_message = "Disconnected from robot. Returned to Home.".to_string();
    }

    /// Injects a deterministic directional shove strong enough to knock Rocky into
    /// the requested fall orientation (`Prone`, `Supine`, `SideLeft`, `SideRight`) in simulation.
    pub fn trigger_simulated_fall(&mut self, orientation: FallOrientation) {
        if self.model.requested_mode == ControlMode::Teach && !self.model.is_estop_active() {
            self.model.set_authority_mode(ControlMode::Drive);
        }
        self.model.walk_cmd.walk_enabled = false;
        self.model.playback = None;
        let (dp, dr) = match orientation {
            FallOrientation::Prone => (6.0_f32, 0.0_f32),
            FallOrientation::Supine => (-6.0_f32, 0.0_f32),
            FallOrientation::SideLeft => (0.0_f32, -6.0_f32),
            FallOrientation::SideRight => (0.0_f32, 6.0_f32),
            FallOrientation::Unknown => (6.0_f32, 0.0_f32),
        };
        self.transport.apply_push_impulse(dp, dr);
        self.model.status_message = format!(
            "Simulated {} fall impulse injected — watching IMU threshold breach.",
            orientation.label()
        );
    }

    fn restore_recovery_gains(&mut self) {
        if let Some((orig_gains, orig_balance_enabled)) = self.saved_recovery_gains.take() {
            self.model.update_balance_gains(orig_gains);
            self.model.walk_cmd.balance_enabled = orig_balance_enabled;
        }
    }

    /// Clears every alarm / recovery / operator-consent field so a new session
    /// (experiment reset or transport reconnect) never inherits a stale fall.
    /// `auto_recovery_enabled` is a standing user preference, not event state,
    /// and is deliberately preserved.
    pub(crate) fn clear_fall_recovery_state(&mut self) {
        self.transport.set_recovery_progress(None);
        self.restore_recovery_gains();
        self.fall_event_active = false;
        self.fall_orientation = FallOrientation::Unknown;
        self.recovery_state = RecoveryState::Idle;
        self.fall_dwell_sec = 0.0;
        self.operator_confirmed = false;
        self.get_up_requested = false;
        self.saved_recovery_gains = None;
        self.model.playback_aborted = false;
        // A clean experiment must not inherit a latched E-Stop either.
        if self.model.is_estop_active() {
            self.model.reset_estop();
        }
    }

    /// Explicit operator manual reset (stands sim upright, resets E-Stop to Teach, and clears fall alarm).
    pub fn manual_reset_upright_and_clear(&mut self) {
        if let Some(f) = self.transport.sim_faults_mut() {
            f.drop_heartbeat = false;
        }
        let upright_pose = self.model.rig.default_pose();
        self.transport.reset_upright_with_pose(
            self.model.rig.joints.len(),
            &self.model.calibration,
            upright_pose,
        );
        self.model.target_rad = upright_pose;
        self.model.walk_cmd.walk_enabled = false;
        self.pad_vx = 0.0;
        self.pad_vy = 0.0;
        self.pad_yaw = 0.0;
        self.pad_height = 0.0;
        self.model.walk_cmd.height_offset = 0.0;
        if self.model.is_estop_active() {
            self.model.reset_estop();
        }
        self.clear_fall_recovery_state();
        self.viewport.reset_cog_filter();
    }

    /// Applies a newly parsed `AssetBundle` (from upload, drop, paste, preset, or MCU pull),
    /// refreshes the 3D scene and camera bounds, and resets the simulation plant cleanly.
    pub fn apply_loaded_bundle(&mut self, bundle: AssetBundle) {
        if let Err(err) = self.model.load_bundle(bundle) {
            self.model.status_message = err;
            return;
        }
        if self.selected_transport_ui == TransportKind::SimKernel {
            let mut sim = if self.model.rig.joints.len() >= 17 {
                SimTransport::new_supine(self.model.rig.joints.len(), &self.model.calibration)
            } else {
                SimTransport::new(
                    self.model.rig.joints.len().max(1),
                    &self.model.calibration,
                    self.model.rig.default_pose(),
                )
            };
            if let Some((name, fmt, blob, joints)) = &self.staged_sim_model {
                sim.stage_sim_mcu_model(name, *fmt, blob.clone(), *joints);
            }
            self.transport = Box::new(sim);
        }
        self.viewport.notify_rig_changed();
        self.viewport.fit_to_rig(&self.model.rig);
    }

    /// Applies a direct joint angle edit (from 3D dragging or the visual joint bar) in either Drive or Teach mode.
    pub(crate) fn apply_direct_joint_angle(&mut self, joint_idx: usize, rad: f32) {
        if joint_idx >= self.model.rig.joints.len() || self.model.is_estop_active() {
            return;
        }
        let cal = self.model.calibration[joint_idx];
        let clamped = rad.clamp(cal.min_rad, cal.max_rad);
        self.model.selected_joint = joint_idx;
        self.model.playback = None;

        if self.model.requested_mode == ControlMode::Drive {
            self.model.target_rad[joint_idx] = clamped;
        } else {
            // In Teach mode (Torque OFF), visually hand-pose the simulated physical robot
            let raw = rk_sim::calibrated_joint_to_raw(joint_idx, &cal, clamped);
            self.transport.set_virtual_hand_angle(joint_idx, raw);
            self.model.target_rad[joint_idx] = clamped;
        }
    }

    /// Applies selection, FK joint drag, or `k` Jacobian Limb IK drag returned from the 3D viewport.
    pub(crate) fn apply_viewport_interaction(&mut self, inter: &ViewportInteraction) {
        if let Some(picked_idx) = inter.picked_joint {
            self.model.selected_joint = picked_idx;
            if let Some(j) = self.model.rig.joints.get(picked_idx) {
                self.model.status_message = format!(
                    "Selected #{:02} {} ({}) — drag robot to pose, or drag empty space to rotate view.",
                    picked_idx, j.label, j.name
                );
            }
        }

        if let Some((joint_idx, angle_rad)) = inter.dragged_joint {
            self.apply_direct_joint_angle(joint_idx, angle_rad);
            if let Some(j) = self.model.rig.joints.get(joint_idx) {
                self.model.status_message = format!(
                    "FK Drag: {} -> {:+.1} deg",
                    j.label,
                    angle_rad.to_degrees()
                );
            }
        } else if let Some((ref link_name, solved)) = inter.ik_pose {
            let dof = self.model.rig.joints.len().min(rk_proto::MAX_JOINTS);
            self.model.playback = None;
            for idx in 0..dof {
                let cal = self.model.calibration[idx];
                let clamped = solved[idx].clamp(cal.min_rad, cal.max_rad);
                if self.model.requested_mode == ControlMode::Drive {
                    self.model.target_rad[idx] = clamped;
                } else {
                    let raw = rk_sim::calibrated_joint_to_raw(idx, &cal, clamped);
                    self.transport.set_virtual_hand_angle(idx, raw);
                    self.model.target_rad[idx] = clamped;
                }
            }
            self.model.status_message = format!("IK Limb Reach: dragging '{link_name}'");
        }
    }

    /// Detect new E-Stop / fault transitions and raise a transient toast.
    /// Faults that persist are not re-announced every frame.
    fn update_safety_toast(&mut self) {
        let estop = self.model.is_estop_active();
        let faults = self.model.latest_telemetry.faults;
        let signature = (estop, faults);
        if signature == self.last_safety_signature {
            return;
        }
        self.last_safety_signature = signature;

        if !estop && faults.is_empty() {
            self.safety_toast = None;
            return;
        }

        let is_error = estop || faults.contains(FaultFlags::TILT_FALL_CUTOFF);
        let reason = if faults.contains(FaultFlags::TILT_FALL_CUTOFF) {
            "FALL CUTOFF LATCHED — torque OFF"
        } else if estop {
            "E-STOP LATCHED — torque OFF"
        } else {
            "Active advisory / faults"
        };
        self.safety_toast = Some(SafetyToast {
            text: format!("{reason}  |  {faults:?}"),
            is_error,
            expires_at_sec: self.sim_time_sec + if is_error { 8.0 } else { 5.0 },
            allow_reset: estop,
        });
    }

    /// Floating safety toast; replaces the persistent banner that used to sit
    /// above the 3D canvas and push the UI down.
    fn render_safety_toast(&mut self, ctx: &egui::Context) {
        let expired = self
            .safety_toast
            .as_ref()
            .is_some_and(|toast| self.sim_time_sec >= toast.expires_at_sec);
        if expired {
            self.safety_toast = None;
        }
        let Some(toast) = self.safety_toast.clone() else {
            return;
        };

        let (fill, stroke) = if toast.is_error {
            (theme::accent_danger(), theme::accent_danger_ink())
        } else {
            (theme::accent_drive(), theme::accent_drive_ink())
        };
        let mut open = true;
        egui::Area::new(egui::Id::new("rocky_safety_toast"))
            .anchor(
                egui::Align2::RIGHT_TOP,
                Vec2::new(-16.0, self.ui_metrics.top_bar_height + 10.0),
            )
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                egui::Frame::new()
                    .fill(fill)
                    .stroke(Stroke::new(1.2, stroke))
                    .corner_radius(CornerRadius::same(10))
                    .inner_margin(egui::Margin::symmetric(14, 10))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 10.0;
                            ui.label(
                                RichText::new(&toast.text)
                                    .strong()
                                    .size(13.0)
                                    .color(Color32::WHITE),
                            );
                            if toast.allow_reset {
                                let reset_btn = egui::Button::new(
                                    RichText::new("Reset Upright -> Teach")
                                        .strong()
                                        .size(12.5)
                                        .color(theme::ink_primary()),
                                )
                                .fill(theme::bg_panel())
                                .stroke(Stroke::NONE)
                                .min_size(Vec2::new(0.0, 34.0))
                                .corner_radius(CornerRadius::same(7));
                                if ui.add(reset_btn).clicked() {
                                    self.manual_reset_upright_and_clear();
                                    open = false;
                                }
                            }
                            let close_btn = egui::Button::new(
                                RichText::new("Dismiss")
                                    .strong()
                                    .size(12.0)
                                    .color(Color32::WHITE),
                            )
                            .fill(Color32::from_black_alpha(48))
                            .stroke(Stroke::NONE)
                            .min_size(Vec2::new(0.0, 34.0))
                            .corner_radius(CornerRadius::same(7));
                            if ui.add(close_btn).clicked() {
                                open = false;
                            }
                        });
                    });
            });
        if !open {
            self.safety_toast = None;
        }
    }

    pub fn update_frame(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();

        if !self.theme_applied {
            theme::install_themes(&ctx);
            self.keymap_platform = craft_keymap::egui::platform(&ctx);
            self.keymap = build_rocky_keymap(self.keymap_platform);
        }
        let dark_now = theme::sync_theme(&ctx, self.theme_preference);
        if !self.theme_applied || dark_now != self.resolved_dark_mode {
            self.resolved_dark_mode = dark_now;
            self.saver.sync_theme(dark_now);
            self.theme_applied = true;
        }

        // Resolve unified touch-first ergonomics for Landscape / Portrait
        let viewport_size = ctx.content_rect().size();
        self.ui_metrics = UiMetrics::resolve(viewport_size);
        self.viewport.pick_radius_scale = self.ui_metrics.viewport_pick_scale;
        self.viewport.touch_mode = true;
        if self.applied_form_factor != Some(self.ui_metrics.form_factor) {
            apply_responsive_style(&ctx, &self.ui_metrics);
            self.applied_form_factor = Some(self.ui_metrics.form_factor);
        }

        // 1. High-priority Spacebar E-Stop via craft-keymap (disabled only while typing in a text field)
        let typing = ctx.egui_wants_keyboard_input();
        let mut estop_pressed = false;
        ctx.input_mut(|input| {
            let active = Active {
                typing,
                ..Active::NONE
            };
            for hit in self
                .keymap_dispatcher
                .dispatch(input, &self.keymap, &active)
            {
                if hit.command.id == CMD_ESTOP {
                    estop_pressed = true;
                }
            }
        });
        if estop_pressed && self.connected {
            self.mcp.on_estop_disarm();
            self.model.trigger_estop();
        }

        // 1b. Non-blocking Nearby Robots discovery & BLE -> Wi-Fi pairing poll
        self.poll_discovery(&ctx);

        // 2. Handle drag-and-drop URDF / .zip bundles directly onto the window
        #[cfg(not(target_arch = "wasm32"))]
        let dropped: Vec<(String, Vec<u8>)> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .filter_map(|f| {
                    let bytes = f.bytes().ok()?;
                    let name = f
                        .path()
                        .file_name()
                        .map(|n| n.to_string_lossy().into_owned())
                        .unwrap_or_else(|| "uploaded.urdf".to_string());
                    Some((name, bytes))
                })
                .collect()
        });
        #[cfg(target_arch = "wasm32")]
        let dropped: Vec<(String, Vec<u8>)> = {
            let files = ctx.input(|i| i.raw.dropped_files.clone());
            for f in files {
                let name = f
                    .path()
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "uploaded.urdf".to_string());
                let ctx_clone = ctx.clone();
                wasm_bindgen_futures::spawn_local(async move {
                    if let Ok(bytes) = f.bytes_async().await {
                        PENDING_WASM_DROPS.with(|q| q.borrow_mut().push((name, bytes)));
                        ctx_clone.request_repaint();
                    }
                });
            }
            PENDING_WASM_DROPS.with(|q| std::mem::take(&mut *q.borrow_mut()))
        };
        let mut incoming_files = self.saver.poll_opened_files();
        incoming_files.extend(dropped);
        for (name, bytes) in incoming_files {
            match AssetBundle::from_bytes(&name, &bytes) {
                Ok(bundle) => self.apply_loaded_bundle(bundle),
                Err(err) => {
                    self.model.status_message = err;
                }
            }
        }

        // 3. Advance real-time control loop, keyboard WASD, gamepad, and MCU pull only while connected
        let now = Instant::now();
        let raw_dt_sec = now.duration_since(self.last_frame).as_secs_f32();
        let dt_sec = raw_dt_sec.clamp(0.004, 0.05);
        self.last_frame = now;
        self.last_dt_sec = dt_sec;

        if self.connected {
            self.step_mcu_model_pull();
            self.poll_gamepad();
            self.update_walk_command_from_inputs(&ctx, typing);

            // Fixed-step accumulator: convert real frame time into whole 5 ms
            // control ticks, run at most MAX_CONTROL_STEPS_PER_FRAME of them,
            // and keep the remainder for the next frame. The cap means a slow
            // frame slows simulated time rather than corrupting determinism.
            // Use the unclamped (but upper-bounded) frame time here: clamping a
            // very fast frame up to 4 ms would drive the sim faster than real time.
            self.sim_control_accum_sec = (self.sim_control_accum_sec
                + raw_dt_sec.min(MAX_CONTROL_ACCUM_SEC))
            .min(MAX_CONTROL_ACCUM_SEC);
            let available_steps = (self.sim_control_accum_sec / CONTROL_STEP_SEC) as usize;
            let steps = available_steps.min(MAX_CONTROL_STEPS_PER_FRAME);
            self.sim_control_accum_sec -= steps as f32 * CONTROL_STEP_SEC;
            self.sim_catchup_cap_hit = available_steps > steps;

            self.sim_time_sec += dt_sec as f64;
            // Host command/UI state is sampled exactly once per rendered frame;
            // the transport repeats it across the fixed ticks of this frame.
            let host_pkt = self.model.build_next_host_packet(dt_sec);
            if steps > 0 {
                if let Some(telem) = self.transport.step_fixed(steps, &host_pkt, dt_sec) {
                    self.model.ingest_telemetry(telem);
                    if self.model.is_estop_active() {
                        self.mcp.on_estop_disarm();
                    }
                }
            }
            // Achieved control rate (ticks/wall-second), not render FPS.
            self.control_rate_hz = self.transport.stats().packet_rate_hz;
            // Advance the consent-gated, multi-frame fall recovery sequence only after
            // fresh telemetry has been ingested so every safety gate is observed.
            self.update_fall_watcher(dt_sec);

            let telem = &self.model.latest_telemetry;
            let world_valid = telem.estimator.valid_mask & estimator_valid::WORLD != 0;
            let grf_valid = telem.estimator.valid_mask & estimator_valid::GRF != 0;
            // WORLD/GRF are simulator-only enrichment. Gate each achieved signal on
            // its validity bit so hardware v1 (which leaves both clear) samples zeros.
            let com_x_m = if world_valid { telem.balance.world_pos_m[0] as f64 } else { 0.0 };
            let com_z_m = if world_valid { telem.balance.world_pos_m[2] as f64 } else { 0.0 };
            let grf_left_n = if grf_valid { telem.estimator.grf_left_n as f64 } else { 0.0 };
            let grf_right_n = if grf_valid { telem.estimator.grf_right_n as f64 } else { 0.0 };
            let contact_mask = if grf_valid { telem.estimator.contact_mask } else { 0 };
            // Peak of the three gyro axes: one compact "tilt rate" trend for tuning.
            let tilt_rate_dps = telem
                .imu
                .pitch_rate_rad_s
                .abs()
                .max(telem.imu.roll_rate_rad_s.abs())
                .max(telem.imu.yaw_rate_rad_s.abs())
                .to_degrees() as f64;
            self.history.push_back(TelemetryPoint {
                t_sec: self.sim_time_sec,
                pitch_deg: telem.imu.pitch_rad.to_degrees() as f64,
                roll_deg: telem.imu.roll_rad.to_degrees() as f64,
                com_x_m,
                com_z_m,
                grf_left_n,
                grf_right_n,
                contact_mask,
                tilt_rate_dps,
            });
            while self.history.len() > TELEMETRY_HISTORY_LEN {
                self.history.pop_front();
            }
        } else {
            self.sim_control_accum_sec = 0.0;
            self.sim_catchup_cap_hit = false;
            self.sim_time_sec += dt_sec as f64;
            if matches!(
                self.active_screen,
                AppScreen::Control
                    | AppScreen::Hardware
                    | AppScreen::Telemetry
                    | AppScreen::Joints
                    | AppScreen::Vision
            ) {
                self.active_screen = AppScreen::Dashboard;
            }
        }
        self.update_safety_toast();

        // 3b. WASM polls the host bridge here. On native the bridge is drained
        // from DesktopWrapper::logic so hidden windows still service requests.
        #[cfg(target_arch = "wasm32")]
        self.pump_mcp_bridge(&ctx);
        self.pump_training_bridge(&ctx);

        // 4. Contextual Top Command Bar (Daylight paper-white with 1 px hairline divider)
        let top_h = self.ui_metrics.top_bar_height;
        egui::Panel::top("rocky_top_toolbar")
            .exact_size(top_h)
            .frame(
                egui::Frame::new()
                    .fill(theme::bg_panel())
                    .inner_margin(egui::Margin::symmetric(12, 5))
                    .stroke(Stroke::new(1.0, theme::border_hairline())),
            )
            .show(ui, |ui| {
                self.render_top_toolbar(ui);
            });

        // 4b. Collapsible Left Navigation Sidebar (Landscape — starts collapsed with icons)
        let sidebar_w = if self.sidebar_expanded { 168.0 } else { 56.0 };
        egui::Panel::left("rocky_sidebar")
            .exact_size(sidebar_w)
            .frame(
                egui::Frame::new()
                    .fill(theme::bg_panel())
                    .inner_margin(egui::Margin::symmetric(10, 8))
                    .stroke(Stroke::new(1.0, theme::border_hairline())),
            )
            .show(ui, |ui| {
                self.render_sidebar(ui);
            });

        // 5. Full-bleed Central Workspace: Home | Hardware | Train | Control
        //    The unified collapsible Tools Drawer renders as a clean non-crushing overlay inside
        //    `render_control_screen` so the 3D arena never clips or collides on tablets.
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(theme::bg_canvas()))
            .show(ui, |ui| {
                if self.active_screen != AppScreen::Vision {
                    self.auto_map_ui.camera.set_active(false);
                }
                match self.active_screen {
                    AppScreen::Dashboard => self.render_dashboard_screen(ui),
                    AppScreen::Hardware => self.render_hardware_screen(ui),
                    AppScreen::Joints => self.render_joints_split_page(ui),
                    AppScreen::Vision => self.render_vision_split_page(ui),
                    AppScreen::Telemetry => self.render_telemetry_page(ui),
                    AppScreen::Control => self.render_control_screen(ui),
                    AppScreen::Train => self.render_train_screen(ui),
                }
            });

        // Optional Calibration JSON import modal
        if self.show_import_dialog {
            let mut open = self.show_import_dialog;
            egui::Window::new("Import Calibration JSON")
                .open(&mut open)
                .collapsible(false)
                .default_width(440.0)
                .show(&ctx, |ui| {
                    ui.label("Paste exported calibration JSON below:");
                    egui::ScrollArea::vertical().max_height(200.0).show(ui, |ui| {
                        ui.add(
                            egui::TextEdit::multiline(&mut self.calibration_import_buf)
                                .font(egui::TextStyle::Monospace)
                                .desired_width(f32::INFINITY),
                        );
                    });
                    ui.horizontal(|ui| {
                        if ui.button("Apply Calibration").clicked() {
                            match self.model.import_calibration_json(&self.calibration_import_buf) {
                                Ok(()) => self.show_import_dialog = false,
                                Err(err) => self.model.status_message = err,
                            }
                        }
                        if ui.button("Cancel").clicked() {
                            self.show_import_dialog = false;
                        }
                    });
                });
            if !open {
                self.show_import_dialog = false;
            }
        }

        // Optional Paste URDF XML modal
        self.render_paste_urdf_modal(&ctx);

        // Floating safety notifications (transient toasts, no layout displacement)
        self.render_safety_toast(&ctx);

        // Slide-over MCP Agent Drawer
        self.render_mcp_drawer(&ctx);

        // Visual drag-and-drop overlay when hovering a .urdf/.zip file over the window
        let hovered_files = ctx.input(|i| i.raw.hovered_files.len());
        if hovered_files > 0 {
            let screen_rect = ctx.content_rect();
            let painter = ctx.layer_painter(egui::LayerId::new(
                egui::Order::Foreground,
                ui.scope_id().with("rocky_drop_overlay"),
            ));
            painter.rect_filled(
                screen_rect,
                0.0,
                theme::bg_drop_overlay(),
            );
            painter.rect_stroke(
                screen_rect.shrink(20.0),
                CornerRadius::same(14),
                Stroke::new(2.2, theme::accent_primary()),
                egui::StrokeKind::Inside,
            );
            painter.text(
                screen_rect.center(),
                egui::Align2::CENTER_CENTER,
                "Drop .urdf / .xml / .zip robot file to load into 3D Studio",
                egui::FontId::proportional(20.0),
                theme::ink_primary(),
            );
        }

        ctx.request_repaint();
    }

    /// Advances the fall-recovery state machine from freshly ingested telemetry.
    ///
    /// Safety invariants mirrored here:
    /// - nothing leaves `Teach` or clears faults unless `ClearFaults` was queued first;
    /// - `Drive` is entered only after `is_estop_active()` is false in telemetry;
    /// - a get-up move is played only while `requested_mode == Drive` and no fault is latched;
    /// - any new fall / E-Stop during playback cuts torque and re-latches immediately.
    /// Switches Rocky's active locomotion mode (`Walk | Crouch | Crawl`)
    /// cleanly and updates the status readout.
    pub fn set_locomotion_mode(&mut self, mode: LocomotionMode) {
        self.model.walk_cmd.locomotion_mode = mode;
        if !self.model.is_estop_active() {
            if self.model.requested_mode == ControlMode::Teach {
                self.model.set_authority_mode(ControlMode::Drive);
            }
            self.model.walk_cmd.balance_enabled = true;
            if mode == LocomotionMode::Crawl {
                self.fall_event_active = false;
            }
        }
        self.model.status_message = match mode {
            LocomotionMode::Walk => {
                "Locomotion mode: Walk (upright stride; auto-blends to jog above 65% speed)."
                    .to_string()
            }
            LocomotionMode::Crouch => {
                "Locomotion mode: Crouch (deep double-gated knee & backbone squat; left stick fine-tunes depth)."
                    .to_string()
            }
            LocomotionMode::Crawl => {
                "Locomotion mode: Crawl (3-stage squat -> hands-down kneel -> low crawl)."
                    .to_string()
            }
        };
    }

    fn update_fall_watcher(&mut self, dt_sec: f32) {
        let telem = &self.model.latest_telemetry;
        let crawling = self.model.walk_cmd.locomotion_mode == LocomotionMode::Crawl
            || uvc_phase::is_crawl_active(telem.balance.uvc_phase);
        let posture_transition = uvc_phase::is_standup_active(telem.balance.uvc_phase)
            || uvc_phase::is_park_active(telem.balance.uvc_phase);
        let fall_suppressed = crawling || posture_transition;
        let fall_fault = !fall_suppressed
            && telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF)
            && telem.imu.available;
        let estop_active = self.model.is_estop_active();
        let imu_ok = telem.imu.available;
        let tilt = telem.imu.pitch_rad.abs().max(telem.imu.roll_rad.abs());
        let rate = telem
            .imu
            .pitch_rate_rad_s
            .abs()
            .max(telem.imu.roll_rate_rad_s.abs());
        let nominal_cutoff = self
            .saved_recovery_gains
            .map(|(g, _)| g.fall_cutoff_rad)
            .unwrap_or(self.model.balance_gains.fall_cutoff_rad);
        let upright = imu_ok && tilt < nominal_cutoff;
        let settled = imu_ok && rate < RECOVERY_SETTLED_RATE_RAD_S;
        let orientation = FallOrientation::from_wire(telem.balance.fall_orientation);
        // An action abort in `StudioModel::ingest_telemetry` latches this signal so
        // recovery can take over even when the MCU has not yet published a fall fault.
        let aborted = !fall_suppressed && self.model.playback_aborted;
        if fall_fault && self.fall_orientation == FallOrientation::Unknown {
            self.fall_orientation = orientation;
        }

        // 1. Latch a new fall (or abort an in-progress get-up on a re-fall / E-Stop).
        match self.recovery_state {
            RecoveryState::Idle | RecoveryState::Completed => {
                if fall_fault || aborted {
                    self.model.playback_aborted = false;
                    self.transport.set_recovery_progress(None);
                    self.restore_recovery_gains();
                    self.fall_event_active = true;
                    if fall_fault || orientation != FallOrientation::Unknown {
                        self.fall_orientation = orientation;
                    }
                    self.fall_dwell_sec = 0.0;
                    // Preserve standing opt-in; require fresh confirmation unless auto-recovery is armed.
                    self.operator_confirmed = false;
                    self.get_up_requested = false;
                    self.recovery_state = RecoveryState::FallLatched;
                    if fall_fault {
                        self.model.status_message = format!(
                            "FALL DETECTED ({}). Click Get Up or confirm Auto Recovery to stand up.",
                            self.fall_orientation.label()
                        );
                    } else {
                        self.model.status_message = format!(
                            "ACTION ABORTED ({}). Recovery standby — click Get Up or confirm Auto Recovery.",
                            self.fall_orientation.label()
                        );
                    }
                }
            }
            RecoveryState::PlayingGetUp => {
                if fall_fault || estop_active {
                    self.model.playback_aborted = false;
                    self.model.stop_playback();
                    self.transport.set_recovery_progress(None);
                    self.restore_recovery_gains();
                    // Explicitly cut torque even if the MCU has not yet mirrored the fault.
                    self.model.trigger_estop();
                    self.model.walk_cmd.walk_enabled = false;
                    self.fall_event_active = true;
                    if fall_fault {
                        self.fall_orientation = orientation;
                    }
                    self.fall_dwell_sec = 0.0;
                    self.operator_confirmed = false;
                    self.get_up_requested = false;
                    self.recovery_state = RecoveryState::FallLatched;
                    self.model.status_message =
                        "Get-up ABORTED by new fall / E-Stop — torque OFF.".to_string();
                    return;
                }
            }
            RecoveryState::FallLatched
            | RecoveryState::ClearingFault
            | RecoveryState::ArmingDrive => {
                // An operator E-Stop (without a new fall) also aborts an armed sequence.
                if estop_active && !fall_fault && self.recovery_state != RecoveryState::FallLatched {
                    self.model.playback_aborted = false;
                    self.model.recovery_playback = false;
                    self.transport.set_recovery_progress(None);
                    self.restore_recovery_gains();
                    self.model.walk_cmd.walk_enabled = false;
                    self.fall_dwell_sec = 0.0;
                    self.operator_confirmed = false;
                    self.get_up_requested = false;
                    self.recovery_state = RecoveryState::FallLatched;
                    self.model.status_message =
                        "Recovery aborted by E-Stop. Torque OFF.".to_string();
                    return;
                }
            }
        }

        // 2. Track dwell:
        //    - While FallLatched: wait for the robot to settle (stop tumbling/bouncing on the
        //      floor, or sit upright) so recovery can start directly from a fallen pose.
        //    - After playback (Completed): require genuine upright attitude before clearing alarm.
        if self.fall_event_active {
            let dwell_ok = match self.recovery_state {
                RecoveryState::FallLatched => settled,
                _ => upright && !fall_fault,
            };
            if dwell_ok {
                self.fall_dwell_sec += dt_sec;
            } else {
                self.fall_dwell_sec = 0.0;
            }
        }

        // 3. Ordered state transitions — at most one per control frame.
        match self.recovery_state {
            RecoveryState::FallLatched => {
                let consent = self.get_up_requested
                    || (self.auto_recovery_enabled && self.operator_confirmed);
                if consent && self.fall_dwell_sec >= RECOVERY_STABLE_DWELL_SEC {
                    self.operator_confirmed = false;
                    self.get_up_requested = false;
                    // Save operator gains and temporarily disable UVC balance & raise fall cutoff
                    // BEFORE ClearFaults so the fallen torso (~65-71 deg) can push off without re-tripping.
                    if self.saved_recovery_gains.is_none() {
                        self.saved_recovery_gains =
                            Some((self.model.balance_gains, self.model.walk_cmd.balance_enabled));
                    }
                    self.model.walk_cmd.balance_enabled = false;
                    let mut rec_gains = self.model.balance_gains;
                    rec_gains.fall_cutoff_rad = RECOVERY_PLAYBACK_CUTOFF_RAD;
                    self.model.update_balance_gains(rec_gains);
                    self.model.reset_estop();
                    self.recovery_state = RecoveryState::ClearingFault;
                    self.model.status_message =
                        "Recovery step 1/3: ClearFaults queued; waiting for fault clear."
                            .to_string();
                }
            }
            RecoveryState::ClearingFault => {
                if !estop_active {
                    self.model.set_authority_mode(ControlMode::Drive);
                    self.recovery_state = RecoveryState::ArmingDrive;
                    self.model.status_message =
                        "Recovery step 2/3: fault clear observed; Drive requested.".to_string();
                }
            }
            RecoveryState::ArmingDrive => {
                if self.model.requested_mode == ControlMode::Drive && !estop_active {
                    self.model.walk_cmd.walk_enabled = false;
                    if let Some(idx) = self.recovery_move_index() {
                        self.model.play_move(idx);
                        // Elevated tilt during get-up belongs to this state machine,
                        // not to the action-abort path in `ingest_telemetry`.
                        self.model.playback_aborted = false;
                        self.model.recovery_playback = true;
                        self.transport.set_recovery_progress(Some(0.0));
                        self.recovery_state = RecoveryState::PlayingGetUp;
                        self.model.status_message = format!(
                            "Recovery step 3/3: playing '{}'.",
                            self.model.moves[idx].name
                        );
                    } else {
                        // No matching motion: fail safe instead of playing the wrong move.
                        self.restore_recovery_gains();
                        self.model.set_authority_mode(ControlMode::Teach);
                        self.recovery_state = RecoveryState::Completed;
                        self.model.status_message = format!(
                            "No get-up motion for {} — staying in Teach.",
                            self.fall_orientation.label()
                        );
                    }
                }
            }
            RecoveryState::PlayingGetUp => {
                self.model.walk_cmd.walk_enabled = false;
                if let Some(pb) = &self.model.playback {
                    self.transport.set_recovery_progress(Some(pb.progress));
                } else {
                    self.transport.set_recovery_progress(None);
                    self.model.recovery_playback = false;
                    self.restore_recovery_gains();
                    self.model.set_authority_mode(ControlMode::Teach);
                    self.recovery_state = RecoveryState::Completed;
                    self.model.status_message =
                        "Get-up finished — returning to Teach; verifying upright stance."
                            .to_string();
                }
            }
            RecoveryState::Completed => {
                if upright && !fall_fault && !estop_active {
                    self.fall_event_active = false;
                    self.fall_orientation = FallOrientation::Unknown;
                    self.fall_dwell_sec = 0.0;
                    self.recovery_state = RecoveryState::Idle;
                    self.model.status_message =
                        "Recovery complete — stable guard stance, alarm cleared.".to_string();
                }
            }
            RecoveryState::Idle => {}
        }
    }

    /// Index of the pre-computed get-up move matching the latched fall orientation.
    fn recovery_move_index(&self) -> Option<usize> {
        let name = match self.fall_orientation {
            FallOrientation::Prone => "Get Up Prone",
            FallOrientation::Supine => "Get Up Supine",
            FallOrientation::SideLeft => "Get Up Left Side",
            FallOrientation::SideRight => "Get Up Right Side",
            FallOrientation::Unknown => return None,
        };
        self.model.moves.iter().position(|mv| mv.name == name)
    }

    fn update_walk_command_from_inputs(&mut self, ctx: &egui::Context, typing: bool) {
        let mut kb_vx = 0.0_f32;
        let mut kb_vy = 0.0_f32;
        let mut kb_yaw = 0.0_f32;
        let mut kb_height = 0.0_f32;

        if self.active_screen == AppScreen::Control && !typing && !self.model.is_estop_active() {
            ctx.input(|i| {
                if i.key_down(Key::W) || i.key_down(Key::ArrowUp) {
                    kb_vx += 1.0;
                }
                if i.key_down(Key::S) || i.key_down(Key::ArrowDown) {
                    kb_vx -= 1.0;
                }
                if i.key_down(Key::A) || i.key_down(Key::ArrowLeft) {
                    kb_vy += 1.0;
                }
                if i.key_down(Key::D) || i.key_down(Key::ArrowRight) {
                    kb_vy -= 1.0;
                }
                if i.key_down(Key::Q) {
                    kb_yaw += 1.0;
                }
                if i.key_down(Key::E) {
                    kb_yaw -= 1.0;
                }
                if i.key_down(Key::R) {
                    kb_height += 1.0;
                }
                if i.key_down(Key::F) {
                    kb_height -= 1.0;
                }
            });
        }

        let total_vx = (kb_vx + self.pad_vx + self.gamepad_vx).clamp(-1.0, 1.0);
        let total_vy = (kb_vy + self.pad_vy + self.gamepad_vy).clamp(-1.0, 1.0);
        let total_yaw = (kb_yaw + self.pad_yaw + self.gamepad_yaw).clamp(-1.0, 1.0);
        let total_height = (kb_height + self.pad_height + self.gamepad_height).clamp(-1.0, 1.0);
        let has_walk_input =
            total_vx.abs() > 0.05 || total_vy.abs() > 0.05 || total_yaw.abs() > 0.05;
        let has_height_input = total_height.abs() > 0.05;

        if has_walk_input && !self.model.is_estop_active() {
            // Human input always supersedes any prior MCP walk velocity override
            self.mcp.mcp_walk_override = None;
            self.model.walk_cmd.walk_enabled = true;
            if self.model.requested_mode == ControlMode::Teach {
                self.model.set_authority_mode(ControlMode::Drive);
            }
            self.model.walk_cmd.vx = total_vx;
            self.model.walk_cmd.vy = total_vy;
            self.model.walk_cmd.yaw_rate = total_yaw;
            self.model.walk_cmd.height_offset = total_height;
        } else if has_height_input && !self.model.is_estop_active() {
            // Momentary stand-tall / crouch works while standing still without forcing steps.
            self.mcp.mcp_walk_override = None;
            self.model.walk_cmd.walk_enabled = false;
            if self.model.requested_mode == ControlMode::Teach {
                self.model.set_authority_mode(ControlMode::Drive);
            }
            self.model.walk_cmd.vx = total_vx;
            self.model.walk_cmd.vy = total_vy;
            self.model.walk_cmd.yaw_rate = total_yaw;
            self.model.walk_cmd.height_offset = total_height;
        } else if let Some((vx, vy, yaw, enabled)) = self.mcp.mcp_walk_override {
            if self.model.is_estop_active() || !self.mcp.policy.drive_armed {
                self.mcp.mcp_walk_override = None;
                self.model.walk_cmd.walk_enabled = false;
                self.model.walk_cmd.vx = 0.0;
                self.model.walk_cmd.vy = 0.0;
                self.model.walk_cmd.yaw_rate = 0.0;
                self.model.walk_cmd.height_offset = 0.0;
            } else {
                self.model.walk_cmd.vx = vx;
                self.model.walk_cmd.vy = vy;
                self.model.walk_cmd.yaw_rate = yaw;
                self.model.walk_cmd.height_offset = 0.0;
                self.model.walk_cmd.walk_enabled = enabled;
            }
        } else {
            self.model.walk_cmd.walk_enabled = false;
            self.model.walk_cmd.vx = total_vx;
            self.model.walk_cmd.vy = total_vy;
            self.model.walk_cmd.yaw_rate = total_yaw;
            self.model.walk_cmd.height_offset = total_height;
        }
    }

    fn poll_gamepad(&mut self) {
        let Some(gilrs) = self.gilrs.as_mut() else {
            return;
        };

        while let Some(gilrs::Event { id, event, .. }) = gilrs.next_event() {
            let name = gilrs.gamepad(id).name().to_string();
            self.active_gamepad_name = Some(name);

            match event {
                gilrs::EventType::ButtonPressed(btn, _) => {
                    match btn {
                        gilrs::Button::Start | gilrs::Button::Select => {
                            self.mcp.on_estop_disarm();
                            self.model.trigger_estop();
                        }
                        _ => {}
                    }
                }
                gilrs::EventType::AxisChanged(axis, val, _) => {
                    let v = if val.abs() > 0.14 { val } else { 0.0 };
                    match axis {
                        // Left stick: Lateral Strafe (X) + Standing Height / Crouch (Y)
                        gilrs::Axis::LeftStickX => self.gamepad_vy = -v,
                        gilrs::Axis::LeftStickY => self.gamepad_height = v,
                        // Right stick: Walk Fwd/Back (Y) + Turn / Yaw (X)
                        gilrs::Axis::RightStickY => self.gamepad_vx = v,
                        gilrs::Axis::RightStickX => self.gamepad_yaw = -v,
                        _ => {}
                    }
                }
                _ => {}
            }
        }
    }
}

fn build_rocky_keymap(platform: craft_keymap::Platform) -> Keymap {
    let mut catalog = Vec::new();
    if let Ok(space) = Binding::parse("Space") {
        catalog.push(
            Bindable::new(CMD_ESTOP, "Emergency Stop", Scope::app())
                .with_path(vec!["Safety".to_string(), "E-Stop".to_string()])
                .with_default(space),
        );
    }
    Keymap::new(catalog, Scopes::new(), platform)
}


#[cfg(test)]
mod fall_recovery_tests {
    use super::*;
    use rk_proto::{ConfigCmd, fall_orientation};

    fn new_app() -> RockyStudioApp {
        RockyStudioApp::new(Box::new(NoopSaver))
    }

    /// Pushes a synthetic telemetry frame into the model, mirroring what
    /// `ingest_telemetry()` observes after a `step_exchange()` in the real loop.
    fn telemetry(app: &mut RockyStudioApp, fall: bool, pitch: f32, roll: f32, code: u8) {
        let t = &mut app.model.latest_telemetry;
        t.imu.available = true;
        t.imu.pitch_rad = pitch;
        t.imu.roll_rad = roll;
        t.balance.fall_orientation = code;
        if fall {
            t.faults.insert(FaultFlags::TILT_FALL_CUTOFF);
            t.active_mode = ControlMode::EStop;
        } else {
            t.faults.remove(FaultFlags::TILT_FALL_CUTOFF);
            t.active_mode = ControlMode::Teach;
        }
    }

    fn latch(app: &mut RockyStudioApp, code: u8) {
        telemetry(app, true, 1.2, 0.0, code);
        app.update_fall_watcher(0.016);
        assert_eq!(app.recovery_state, RecoveryState::FallLatched);
        assert!(app.fall_event_active);
    }

    /// Advances stable-upright frames until the dwell elapses and the first
    /// transition out of `FallLatched` occurs (one control frame at a time).
    fn settle_upright(app: &mut RockyStudioApp, code: u8) {
        for _ in 0..60 {
            telemetry(app, false, 0.02, 0.0, code);
            app.update_fall_watcher(0.016);
            if app.recovery_state != RecoveryState::FallLatched {
                break;
            }
        }
    }

    /// Drives a consented fall through ClearFaults -> Drive -> get-up playback.
    fn drive_to_playback(app: &mut RockyStudioApp, code: u8) {
        latch(app, code);
        app.auto_recovery_enabled = true;
        app.operator_confirmed = true;
        settle_upright(app, code);
        assert_eq!(app.recovery_state, RecoveryState::ClearingFault);
        assert_eq!(app.model.requested_mode, ControlMode::Teach);
        assert!(app
            .model
            .pending_config
            .contains(&ConfigCmd::ClearFaults));

        // Fault still latched in telemetry -> cannot arm Drive yet.
        telemetry(app, true, 1.2, 0.0, code);
        app.update_fall_watcher(0.016);
        assert_eq!(app.recovery_state, RecoveryState::ClearingFault);
        assert_eq!(app.model.requested_mode, ControlMode::Teach);

        // Fault clear observed in telemetry -> Drive is requested.
        telemetry(app, false, 0.02, 0.0, code);
        app.update_fall_watcher(0.016);
        assert_eq!(app.recovery_state, RecoveryState::ArmingDrive);
        assert_eq!(app.model.requested_mode, ControlMode::Drive);

        // One full control frame later -> get-up playback starts.
        telemetry(app, false, 0.02, 0.0, code);
        app.update_fall_watcher(0.016);
        assert_eq!(app.recovery_state, RecoveryState::PlayingGetUp);
        assert!(app.model.playback.is_some());
        assert!(!app.model.walk_cmd.walk_enabled);
    }

    #[test]
    fn auto_disabled_does_not_start_recovery() {
        let mut app = new_app();
        latch(&mut app, fall_orientation::PRONE);
        // No consent flags set: auto recovery is off by default.
        settle_upright(&mut app, fall_orientation::PRONE);
        assert_eq!(app.recovery_state, RecoveryState::FallLatched);
        assert_eq!(app.model.requested_mode, ControlMode::Teach);
        assert!(app.model.pending_config.is_empty());
        assert!(app.model.playback.is_none());
        assert!(app.fall_event_active);
    }

    #[test]
    fn ordered_recovery_reaches_completed_and_clears_alarm() {
        let mut app = new_app();
        drive_to_playback(&mut app, fall_orientation::PRONE);

        // Playback finished -> return to Teach and wait for stable upright.
        app.model.playback = None;
        telemetry(&mut app, false, 0.02, 0.0, fall_orientation::PRONE);
        app.update_fall_watcher(0.016);
        assert_eq!(app.recovery_state, RecoveryState::Completed);
        assert_eq!(app.model.requested_mode, ControlMode::Teach);
        assert!(app.fall_event_active, "alarm must persist until upright");

        // Dwell already satisfied -> alarm clears and state returns to Idle.
        telemetry(&mut app, false, 0.02, 0.0, fall_orientation::PRONE);
        app.update_fall_watcher(0.016);
        assert_eq!(app.recovery_state, RecoveryState::Idle);
        assert!(!app.fall_event_active);
        assert_eq!(app.fall_orientation, FallOrientation::Unknown);
    }

    #[test]
    fn re_fall_during_get_up_aborts_and_cuts_torque() {
        let mut app = new_app();
        drive_to_playback(&mut app, fall_orientation::PRONE);

        telemetry(&mut app, true, -1.1, 0.0, fall_orientation::SUPINE);
        app.update_fall_watcher(0.016);

        assert!(app.model.playback.is_none());
        assert_eq!(app.model.requested_mode, ControlMode::EStop);
        assert!(!app.model.walk_cmd.walk_enabled);
        assert_eq!(app.recovery_state, RecoveryState::FallLatched);
        assert_eq!(app.fall_orientation, FallOrientation::Supine);
        assert!(!app.operator_confirmed);
        assert!(app.fall_event_active);
    }

    #[test]
    fn get_up_button_works_with_auto_disabled() {
        let mut app = new_app();
        latch(&mut app, fall_orientation::SIDE_LEFT);
        // Explicit Get Up initiation does not require the auto opt-in.
        app.operator_confirmed = true;
        app.get_up_requested = true;
        settle_upright(&mut app, fall_orientation::SIDE_LEFT);
        assert_eq!(app.recovery_state, RecoveryState::ClearingFault);
        assert!(app
            .model
            .pending_config
            .contains(&ConfigCmd::ClearFaults));
    }

    /// Pushes a synthetic telemetry frame through the real `ingest_telemetry` path
    /// so the abort signal is produced exactly as it is in the live control loop.
    fn ingest(app: &mut RockyStudioApp, fall: bool, pitch: f32, roll: f32, code: u8) {
        let mut t = app.model.latest_telemetry;
        t.imu.available = true;
        t.imu.pitch_rad = pitch;
        t.imu.roll_rad = roll;
        t.balance.fall_orientation = code;
        if fall {
            t.faults.insert(FaultFlags::TILT_FALL_CUTOFF);
            t.active_mode = ControlMode::EStop;
        } else {
            t.faults.remove(FaultFlags::TILT_FALL_CUTOFF);
            t.active_mode = ControlMode::Teach;
        }
        app.model.ingest_telemetry(t);
    }

    #[test]
    fn action_abort_hands_off_to_fall_recovery() {
        let mut app = new_app();
        app.model.set_authority_mode(ControlMode::Drive);
        let combo = app
            .model
            .moves
            .iter()
            .position(|m| m.category == "Combo")
            .expect("combo exists");
        app.model.play_move(combo);
        assert!(app.model.playback.is_some());

        // Tilt breach before the MCU latches a fall fault.
        ingest(&mut app, false, 0.62, 0.0, fall_orientation::UNKNOWN);
        assert!(app.model.playback.is_none());
        assert!(app.model.playback_aborted);

        app.update_fall_watcher(0.016);
        assert_eq!(app.recovery_state, RecoveryState::FallLatched);
        assert!(!app.model.playback_aborted, "handoff signal is consumed once");
        assert!(app.model.playback.is_none(), "no playback may fight recovery");
        assert!(app.fall_event_active);
        assert!(app.model.status_message.contains("ACTION ABORTED"));
    }

    #[test]
    fn get_up_playback_is_not_aborted_by_its_own_tilt() {
        let mut app = new_app();
        drive_to_playback(&mut app, fall_orientation::PRONE);
        assert!(app.model.recovery_playback);

        ingest(&mut app, false, 1.10, 0.0, fall_orientation::UNKNOWN);
        assert!(app.model.playback.is_some());
        assert!(!app.model.playback_aborted);

        // A genuine new fall still cuts get-up playback and re-latches.
        ingest(&mut app, true, 1.20, 0.0, fall_orientation::PRONE);
        app.update_fall_watcher(0.016);
        assert!(app.model.playback.is_none());
        assert_eq!(app.recovery_state, RecoveryState::FallLatched);
        assert_eq!(app.fall_orientation, FallOrientation::Prone);
    }
}

/// Headless, real-plant E2E scenario for task 7.3 (separate file to keep the
/// synthetic-telemetry state-machine tests above focused).
#[cfg(test)]
#[path = "e2e_fall_recovery_test.rs"]
mod e2e_fall_recovery_test;

/// Headless, real-plant end-to-end tests on the fixed-step (`step_fixed`) path.
#[cfg(test)]
#[path = "e2e_fixed_step_tests.rs"]
mod e2e_fixed_step_tests;

#[cfg(all(test, not(any(target_arch = "wasm32", target_os = "android"))))]
mod native_mcp_bridge_tests {
    use std::io::{Read, Write};
    use std::net::TcpStream;
    use std::thread;
    use std::time::{Duration, Instant};

    use egui::Context;
    use rk_mcp::{mcp_bridge_channel, spawn_http_bridge};
    use serde_json::{Value, json};

    use super::*;

    #[test]
    fn attached_bridge_replies_to_tools_list() {
        let mut app = RockyStudioApp::new(Box::new(NoopSaver));
        let (tx, rx) = mcp_bridge_channel(|| {});
        app.attach_mcp_bridge(rx);

        // `submit` blocks on the oneshot reply, so enqueue from a worker thread.
        // The worker signals once submit has returned; pump repeatedly until
        // then because the worker may not enqueue before the first pump runs.
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let worker = thread::spawn(move || {
            let reply = tx.submit(
                json!({
                    "jsonrpc": "2.0",
                    "id": 1,
                    "method": "tools/list",
                    "params": {},
                }),
                Duration::from_secs(5),
            );
            let _ = done_tx.send(());
            reply
        });

        for _ in 0..1000 {
            if done_rx.try_recv().is_ok() {
                break;
            }
            app.pump_mcp_bridge(&Context::default());
            thread::sleep(Duration::from_millis(2));
        }

        let reply = worker
            .join()
            .expect("bridge submit worker panicked")
            .expect("tools/list reply")
            .expect("tools/list reply body");
        assert!(reply
            .get("result")
            .and_then(|r| r.get("tools"))
            .and_then(serde_json::Value::as_array)
            .is_some());
    }

    /// POST one JSON-RPC tools/call to the real Streamable HTTP listener and
    /// parse its JSON body. Bounded socket timeouts keep a stalled GUI visible
    /// as a test failure instead of a hang.
    fn raw_post(addr: std::net::SocketAddr, id: u64, name: &str, args: Value) -> Value {
        let body = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": {"name": name, "arguments": args}
        })
        .to_string();
        let mut stream = TcpStream::connect(addr).expect("connect to loopback MCP listener");
        stream.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        stream.set_write_timeout(Some(Duration::from_secs(5))).unwrap();
        write!(
            stream,
            "POST /mcp HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        )
        .unwrap();
        let mut response = Vec::new();
        stream.read_to_end(&mut response).expect("read HTTP response");
        let text = String::from_utf8(response).expect("HTTP response is UTF-8");
        assert!(text.starts_with("HTTP/1.1 200 OK"), "{text}");
        let start = text.find("\r\n\r\n").expect("HTTP headers") + 4;
        serde_json::from_str(&text[start..]).unwrap_or_else(|e| panic!("bad JSON body ({e}): {text}"))
    }

    fn tool_body(reply: &Value) -> Value {
        assert!(reply["result"]["isError"].is_null(), "{reply}");
        serde_json::from_str(
            reply["result"]["content"][0]["text"]
                .as_str()
                .unwrap_or_else(|| panic!("no tool text: {reply}")),
        )
        .unwrap_or_else(|e| panic!("tool body is not JSON ({e}): {reply}"))
    }

    /// The actual desktop wiring (`mcp_bridge_channel` + `spawn_http_bridge` +
    /// `pump_mcp_bridge` on the GUI thread) must drive the live app simulation,
    /// not a stub: `run_experiment` returns an exact replay and
    /// `sim_inject_fault` mutates the app's real transport fault state.
    #[test]
    fn live_http_bridge_drives_gui_experiment_and_fault() {
        let _guard = super::e2e_fixed_step_tests::E2E_HARNESS_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let mut app = RockyStudioApp::new(Box::new(NoopSaver));
        app.transport.reset_experiment();
        app.model = StudioModel::new_default();
        app.connected = true;

        let (tx, rx) = mcp_bridge_channel(|| {});
        app.attach_mcp_bridge(rx);
        let mut handle = spawn_http_bridge("127.0.0.1:0", tx).expect("bind loopback listener");
        let addr = handle.local_addr();
        assert!(handle.is_running());

        let script = rk_sim::ExperimentScript {
            seed: 7,
            events: Vec::new(),
            packets: (0..12u32)
                .map(|seq| rk_proto::HostToMcu {
                    seq,
                    ..Default::default()
                })
                .collect(),
            max_ticks: 12,
        };
        let client = thread::spawn(move || {
            let experiment = raw_post(addr, 1, "run_experiment", json!({"script": script}));
            let fault = raw_post(
                addr,
                2,
                "sim_inject_fault",
                json!({"voltage_sag": true, "servo_lag_factor": 0.25}),
            );
            (experiment, fault)
        });

        // Behave like `DesktopWrapper::logic`: drain the bridge on the GUI
        // thread until both HTTP calls have been answered.
        let deadline = Instant::now() + Duration::from_secs(10);
        while !client.is_finished() && Instant::now() < deadline {
            app.pump_mcp_bridge(&Context::default());
            thread::sleep(Duration::from_millis(2));
        }
        assert!(client.is_finished(), "HTTP client did not finish before the deadline");

        let (experiment, fault) = client.join().expect("HTTP client thread panicked");
        let body = tool_body(&experiment);
        assert_eq!(body["exact_match"], true, "{body}");
        assert_eq!(body["total_ticks"], 12, "{body}");
        assert_eq!(body["matched_ticks"], 12, "{body}");

        let body = tool_body(&fault);
        assert_eq!(body["voltage_sag"], true, "{body}");
        assert!((body["servo_lag_factor"].as_f64().unwrap() - 0.25_f64).abs() < 1.0e-6);
        let faults = app.transport.sim_faults().expect("sim transport fault state");
        assert!(faults.voltage_sag, "HTTP tool must change the live GUI sim faults");
        assert!((faults.servo_lag_factor - 0.25_f32).abs() < 1.0e-6);

        handle.stop();
        assert!(!handle.is_running());
    }
}
