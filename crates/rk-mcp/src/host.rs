//! Platform-agnostic host facade (`McpHost`) and Guarded Autonomy policy (`McpPolicy`).

use rk_fw_core::replay::{ReplayVerification, verify_deterministic_replay};
use rk_link::{RobotTransport, TransportKind};
use rk_model::{AssetBundle, StudioModel};
use rk_proto::ConfigCmd;
use rk_sim::{CopperSimRunner, ExperimentScript, WalkQuality};
use serde::{Deserialize, Serialize};

/// Outcome of a scripted experiment: the bit-exact replay verdict together with
/// the walk-quality metrics accumulated by the simulator during that run.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct ExperimentResult {
    pub verification: ReplayVerification,
    pub quality: Option<WalkQuality>,
}

/// Live 3D viewport camera state returned by `viewport_inspect`.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct ViewportCameraState {
    pub eye: [f32; 3],
    pub target: [f32; 3],
    pub distance: f32,
    pub yaw_rad: f32,
    pub pitch_rad: f32,
    pub fov_deg: f32,
}

/// Orbit/zoom request for `viewport_camera` (preset and/or custom orbit parameters).
#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct CameraOrbitRequest {
    pub preset: Option<String>,
    pub target: Option<[f32; 3]>,
    pub distance: Option<f32>,
    pub yaw_deg: Option<f32>,
    pub pitch_deg: Option<f32>,
}

/// Guarded autonomy policy controlling external MCP agent permissions.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct McpPolicy {
    /// Master MCP enable switch (enabled by default; toggleable from Dashboard Home screen).
    pub enabled: bool,
    /// Opt-in operator guard for energized `Drive` mode and active locomotion (defaults to `false`;
    /// automatically reset to `false` whenever E-Stop triggers).
    pub drive_armed: bool,
}

impl Default for McpPolicy {
    fn default() -> Self {
        Self {
            enabled: true,
            drive_armed: false,
        }
    }
}

/// Outcome classification recorded in the live MCP activity log.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum McpCallOutcome {
    Ok,
    Guarded,
    Error,
}

impl McpCallOutcome {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Ok => "OK",
            Self::Guarded => "GUARDED",
            Self::Error => "ERR",
        }
    }
}

/// One timestamped audit entry for the Rocky Studio MCP drawer activity feed.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct McpActivityEntry {
    pub seq: u64,
    pub method: String,
    pub summary: String,
    pub outcome: McpCallOutcome,
    pub detail: String,
}

/// Bridge trait implemented by both live `RockyStudioApp` (3D browser/desktop UI)
/// and standalone `HeadlessHost` (`rk-mcp` CLI binary).
pub trait McpHost {
    fn model(&self) -> &StudioModel;
    fn model_mut(&mut self) -> &mut StudioModel;

    fn transport(&self) -> &dyn RobotTransport;
    fn transport_mut(&mut self) -> &mut dyn RobotTransport;

    /// Accumulated walk-quality metrics of the active transport, if it measures
    /// them. Mirrors [`RobotTransport::walk_quality`] for host implementations.
    fn walk_quality(&self) -> Option<WalkQuality> {
        self.transport().walk_quality()
    }

    fn is_connected(&self) -> bool;
    fn connect(&mut self, kind: TransportKind) -> Result<String, String>;
    fn disconnect(&mut self);

    /// Connects to a Wi-Fi UDP endpoint (`<ip>:7777`) in safe Teach mode.
    fn connect_wifi_udp(&mut self, addr: &str) -> Result<String, String> {
        Err(format!("Wi-Fi UDP transport ({addr}) is not available on this host."))
    }

    /// Returns nearby discovered robots (`BLE` / `Wi-Fi` / `USB`) and current pairing state.
    fn list_devices(&self) -> serde_json::Value {
        serde_json::json!({
            "devices": [],
            "scanning": false,
            "pair_state": "idle",
        })
    }

    fn hw_scan_bus(&mut self, _endpoint: Option<&str>, _bus_id: u8) -> Result<serde_json::Value, String> {
        Err("hw_scan_bus is not supported on this host backend.".to_string())
    }

    fn hw_board_health(&mut self, _endpoint: Option<&str>) -> Result<serde_json::Value, String> {
        Err("hw_board_health is not supported on this host backend.".to_string())
    }

    fn hw_set_joint_name(
        &mut self,
        _endpoint: Option<&str>,
        _bus_id: u8,
        _addr: u8,
        _slot: u8,
        _name: &str,
    ) -> Result<serde_json::Value, String> {
        Err("hw_set_joint_name is not supported on this host backend.".to_string())
    }

    fn hw_set_sensor_map(
        &mut self,
        _endpoint: Option<&str>,
        _bus_id: u8,
        _addr: u8,
        _map: [u8; 4],
    ) -> Result<serde_json::Value, String> {
        Err("hw_set_sensor_map is not supported on this host backend.".to_string())
    }

    fn hw_save_config_nvm(
        &mut self,
        _endpoint: Option<&str>,
        _bus_id: u8,
        _addr: u8,
    ) -> Result<serde_json::Value, String> {
        Err("hw_save_config_nvm is not supported on this host backend.".to_string())
    }

    fn hw_reboot_node(
        &mut self,
        _endpoint: Option<&str>,
        _bus_id: u8,
        _addr: u8,
    ) -> Result<serde_json::Value, String> {
        Err("hw_reboot_node is not supported on this host backend.".to_string())
    }

    fn vision_status(&self) -> Result<serde_json::Value, String> {
        Err("vision_status is not supported on this host backend.".to_string())
    }

    fn vision_set_view(&mut self, _view: &str) -> Result<serde_json::Value, String> {
        Err("vision_set_view is not supported on this host backend.".to_string())
    }

    fn vision_capture(&mut self, _action: &str) -> Result<serde_json::Value, String> {
        Err("vision_capture is not supported on this host backend.".to_string())
    }

    fn vision_match(&mut self) -> Result<serde_json::Value, String> {
        Err("vision_match is not supported on this host backend.".to_string())
    }

    fn vision_self_test(&mut self) -> Result<serde_json::Value, String> {
        Err("vision_self_test is not supported on this host backend.".to_string())
    }

    /// Sends a Wi-Fi provisioning request (`auto` / `ap` / `sta` / `off`) using the
    /// shared `rk_fw_core::ble_prov` contract. Returns explicit async state
    /// (`"pairing"` | `"ready"` | `"failed"`).
    fn wifi_provision(
        &mut self,
        mode: &str,
        _ssid: Option<&str>,
        _password: Option<&str>,
        _channel: Option<u8>,
    ) -> Result<serde_json::Value, String> {
        Err(format!("BLE/Wi-Fi provisioning (mode={mode}) is not available on this host."))
    }

    /// Returns current Wi-Fi provisioning status & endpoint metadata.
    fn wifi_status(&self) -> serde_json::Value {
        serde_json::json!({
            "mode": "unknown",
            "state": "idle",
            "ctrl_port": 7777,
            "pt_port": 7779,
            "service_uuid": "524b5333-0001-4d43-5501-524f434b5900",
            "status_char_uuid": "524b5333-0002-4d43-5501-524f434b5900",
            "cmd_char_uuid": "524b5333-0003-4d43-5501-524f434b5900",
        })
    }

    fn load_bundle(&mut self, bundle: AssetBundle) -> Result<String, String>;
    fn sync_mcu_model(&mut self) -> Result<String, String>;

    fn active_screen_name(&self) -> &'static str;
    fn navigate_screen(&mut self, screen: &str) -> Result<(), String>;
    fn set_camera_preset(&mut self, preset: &str) -> Result<(), String>;

    /// Applies a camera preset and/or custom orbit/zoom parameters.
    fn set_camera_orbit(&mut self, req: &CameraOrbitRequest) -> Result<(), String> {
        if let Some(preset) = req.preset.as_deref() {
            self.set_camera_preset(preset)?;
        }
        Ok(())
    }

    /// Returns the live 3D viewport camera state, or `None` in headless CLI mode.
    fn viewport_camera_state(&self) -> Option<ViewportCameraState> {
        None
    }

    fn apply_joint_angle(&mut self, joint_idx: usize, rad: f32) -> Result<(), String>;
    fn set_walk_override(&mut self, vx: f32, vy: f32, yaw_rate: f32, enabled: bool);
    /// Advances the simulation by `ticks` deterministic fixed 5 ms control steps
    /// (200 Hz), matching the GUI's shared fixed-step control path.
    ///
    /// `dt_sec` is the caller-provided per-tick value used to build the host
    /// packet (`dt_sec * ticks` advances action playback by the same total time);
    /// it does not change the fixed 5 ms control tick duration.
    fn step_ticks(&mut self, ticks: usize, dt_sec: f32);

    fn policy(&self) -> McpPolicy;
    fn set_drive_armed(&mut self, armed: bool);
    fn trigger_estop_and_disarm(&mut self);
    fn reset_estop_upright(&mut self);

    /// Restarts the simulation from clean construction inputs: fresh control
    /// kernel, plant, fault flags, wire state and recorder, plus cleared host
    /// history where the host owns any.
    ///
    /// The default asks the simulation transport to reset in place, preserving
    /// its persistent Embassy executor. The GUI bridge overrides this to also
    /// drop its telemetry history. Host packet sequencing is reset in both
    /// paths so scripted runs do not inherit frame-derived `tx_seq` values.
    /// Wired transports do not support a reset.
    fn reset_experiment(&mut self) -> Result<String, String> {
        if self.transport().kind() != TransportKind::SimKernel {
            return Err("Reset experiment is only supported on the Simulation transport.".to_string());
        }
        self.transport_mut().reset_experiment();
        self.model_mut().reset_experiment_state();
        Ok("Simulation experiment reset: kernel, plant, faults, wire, recorder and host sequencing are clean.".to_string())
    }

    /// Executes a deterministic [`ExperimentScript`] on a fresh software twin
    /// and verifies the resulting `.copper` log bit-exactly.
    ///
    /// The script owns its whole input stream (typed host packets, timed plant
    /// events and PRNG seed), so this path never builds frame-derived packets.
    /// Host-side sequencing is reset first to keep seq values independent of
    /// prior UI activity. The default works for both the headless CLI host and
    /// the live GUI bridge without requiring transport-specific access.
    ///
    /// The script is cloned before use: tick 0 is rewritten with the host's
    /// current tuned `BalanceGains` (`ConfigCmd::SetBalanceGains`) so scripted
    /// runs exercise the same gains as live tuning, and caller-owned scripts are
    /// never mutated. A config already on packet 0 is replaced (there is one
    /// config slot per packet), so other configs belong on later ticks. The
    /// response carries both replay verification and the run's walk quality.
    fn run_experiment(&mut self, script: &ExperimentScript) -> Result<ExperimentResult, String> {
        if self.transport().kind() != TransportKind::SimKernel {
            return Err("Scripted experiments require the Simulation transport.".to_string());
        }
        self.model_mut().reset_experiment_state();
        let model = self.model();
        let gains = model.balance_gains;
        let joint_count = model.rig.joints.len().max(1);
        let calibration = model.calibration.clone();
        let pose = model.rig.default_pose();

        let mut script = script.clone();
        if let Some(first) = script.packets.first_mut() {
            first.config = ConfigCmd::SetBalanceGains(gains);
        }

        let mut runner = CopperSimRunner::new(joint_count, &calibration, pose);
        let log = runner.run_script(&script);
        Ok(ExperimentResult {
            verification: verify_deterministic_replay(&log),
            quality: Some(runner.last_walk_quality()),
        })
    }

    fn record_activity(&mut self, entry: McpActivityEntry);

    /// Optional canonical file read confined to `--automation-read-root` (native CLI only).
    fn read_confined_file(&self, _path: &str) -> Result<Vec<u8>, String> {
        Err("File-path reading is only available on the native rk-mcp CLI with --automation-read-root.".to_string())
    }

    /// Optional canonical file write confined to `--automation-write-root` (native CLI only).
    fn write_confined_file(&self, _path: &str, _bytes: &[u8]) -> Result<String, String> {
        Err("File-path writing is only available on the native rk-mcp CLI with --automation-write-root.".to_string())
    }

    /// Captures a PNG screenshot of the live 3D viewport, returning `(width, height, png_bytes)`.
    /// Headless hosts without a GL viewport return a clear error.
    fn capture_viewport_screenshot(&mut self) -> Result<(u32, u32, Vec<u8>), String> {
        Err("Viewport screenshot requires a live 3D GUI window (unavailable in headless CLI mode).".to_string())
    }

    /// Returns live onboard `.rkskill` telemetry and active control mode.
    fn skill_status(&self) -> serde_json::Value {
        let model = self.model();
        let skill = model.latest_telemetry.skill;
        let control_mode = if model.is_estop_active() {
            "EStop"
        } else {
            match model.requested_mode {
                rk_proto::ControlMode::Teach => "Teach",
                rk_proto::ControlMode::Drive => "Drive",
                rk_proto::ControlMode::EStop => "EStop",
            }
        };
        serde_json::json!({
            "active_slot": skill.active_slot,
            "target_slot": skill.target_slot,
            "blend_progress_pct": skill.blend_progress_pct,
            "last_inference_us": skill.last_inference_us,
            "slot_mask": skill.slot_mask,
            "fault_code": format!("{:?}", skill.fault_code),
            "control_mode": control_mode,
        })
    }

    /// Reads, validates, and queues a chunked `.rkskill` upload into `slot` (Teach mode only).
    fn skill_upload(&mut self, _path: &str, _slot: u8) -> Result<serde_json::Value, String> {
        Err("skill_upload is only implemented on the live native GUI bridge.".to_string())
    }

    /// Queues `ConfigCmd::SelectSkill { slot, blend_ms }` (`slot = 255` falls back to UVC).
    fn skill_select(&mut self, slot: u8, blend_ms: u16) -> Result<serde_json::Value, String> {
        self.model_mut()
            .pending_config
            .push(ConfigCmd::SelectSkill { slot, blend_ms });
        Ok(serde_json::json!({
            "queued": true,
            "slot": slot,
            "blend_ms": blend_ms,
        }))
    }
}
