//! MCP Tool, Resource, Resource Template, and Prompt schemas built on `craft-mcp-server`.

use craft_mcp_server::{Effect, object, string, tool};
use serde_json::{Value, json};

/// Built-in URDF preset identifiers exposed to MCP clients and completions.
pub const URDF_PRESETS: &[(&str, &str)] = &[
    ("humanoid", "Humanoid (28-DoF Humanoid, 6-DoF+Toe UVC Legs)"),
    ("combat_arm", "Combat Arm (6-DoF Continuous + Prismatic)"),
];

/// Available camera view presets for `viewport_camera`.
pub const CAMERA_PRESETS: &[&str] = &[
    "iso", "front", "back", "left", "right", "top", "bottom", "fit",
];

/// Available transport backend identifiers for `robot_connect`.
pub const TRANSPORT_KINDS: &[&str] = &["sim", "usb_udp", "usb_serial", "wifi_udp"];

/// Available Wi-Fi provisioning modes for `robot_wifi_provision`.
pub const WIFI_PROV_MODES: &[&str] = &["auto", "ap", "sta", "off"];

/// Committed deterministic experiment fixtures exposed through
/// `experiment_list`/`experiment_run_named`. The JSON bodies are embedded from
/// these exact files by `tools.rs`, so this list is also available in the GUI
/// bridge where confined file reads are unavailable.
pub const EXPERIMENT_FIXTURES: &[(&str, &str)] = &[
    (
        "walk_nominal.json",
        "Clean-sensor 4 s forward walk at 0.25 m/s; P4 acceptance band (800 ticks).",
    ),
    (
        "walk_shove.json",
        "Realistic sensor profile with a tick-300 shove; recovers without latched faults (800 ticks).",
    ),
    (
        "fall_recover.json",
        "Fall at tick 30, consented get-up sweep, ends upright (400 ticks).",
    ),
];

fn num(desc: &str) -> Value {
    json!({"type": "number", "description": desc})
}

fn integer(desc: &str) -> Value {
    json!({"type": "integer", "description": desc})
}

fn boolean(desc: &str) -> Value {
    json!({"type": "boolean", "description": desc})
}

fn enum_str(desc: &str, vals: &[&str]) -> Value {
    json!({"type": "string", "description": desc, "enum": vals})
}

fn joint_ref(desc: &str) -> Value {
    // Gemini-safe union using `anyOf` (per craft-mcp-server::check_arguments convention).
    json!({
        "description": desc,
        "anyOf": [
            {"type": "integer"},
            {"type": "string"}
        ]
    })
}

/// Complete annotated MCP tool catalog served by `tools/list`.
pub fn tool_definitions() -> Vec<Value> {
    vec![
        // --- Connection & Studio ---
        tool(
            "robot_connect",
            "Connect to Robot",
            "Connects Rocky Studio to the simulated MCU twin, wired USB transport, or Wi-Fi UDP transport in safe Teach mode.",
            object(
                json!({
                    "transport": enum_str("Transport backend: sim (default), usb_udp, usb_serial, or wifi_udp", TRANSPORT_KINDS),
                    "addr": string("Optional host:port endpoint for wifi_udp (default 192.168.4.1:7777)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "robot_list_devices",
            "List Nearby Robots",
            "Returns nearby discovered robots (BLE, Wi-Fi UDP, USB-Net, USB serial) with board kind, RSSI, IPv4 address, remembered flag, and current pairing state.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "hw_scan_bus",
            "Scan Connected Boards & Sensors",
            "Scans a downstream actuator bus over bareboot-passthrough (USB if02 or Wi-Fi UDP :7779) and returns board names, joint names, REG_SENSOR_MAP, active Hall sensor counts, and |B| norms.",
            object(
                json!({
                    "endpoint": { "type": "string", "description": "Optional passthrough endpoint (e.g. /dev/ttyACM1 or udp://192.168.4.1:7779)" },
                    "bus_id": integer("Downstream bus index (0..=15, default 0)"),
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "hw_board_health",
            "Read Bridge Health",
            "Reads BUS_LOCAL diagnostics (fw_version, reset_reason, boot_failures, control_ticks, max_step_us, crash_len) over bareboot-passthrough.",
            object(
                json!({
                    "endpoint": { "type": "string", "description": "Optional passthrough endpoint (e.g. /dev/ttyACM1 or udp://192.168.4.1:7779)" },
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "hw_set_joint_name",
            "Set Board Joint Name",
            "Writes a joint slot name on a FishyServo board over bareboot-passthrough.",
            object(
                json!({
                    "endpoint": { "type": "string", "description": "Optional passthrough endpoint" },
                    "bus_id": integer("Downstream bus index (0..=15, default 0)"),
                    "addr": integer("I2C/I3C board address (e.g. 33 for 0x21)"),
                    "slot": integer("Joint slot index (0..=3)"),
                    "name": string("Joint name string"),
                }),
                &["addr", "slot", "name"],
            ),
            Effect::Edits,
        ),
        tool(
            "hw_set_sensor_map",
            "Set Board Sensor Map",
            "Writes REG_SENSOR_MAP [s0, s1, s2, s3] on a FishyServo board over bareboot-passthrough.",
            object(
                json!({
                    "endpoint": { "type": "string", "description": "Optional passthrough endpoint" },
                    "bus_id": integer("Downstream bus index (0..=15, default 0)"),
                    "addr": integer("I2C/I3C board address"),
                    "map": { "type": "array", "items": { "type": "integer" }, "minItems": 4, "maxItems": 4, "description": "4-byte sensor map" },
                }),
                &["addr", "map"],
            ),
            Effect::Edits,
        ),
        tool(
            "hw_save_config_nvm",
            "Save Board Config to NVM",
            "Commits active board configuration (names, sensor map, offsets) to NVM over bareboot-passthrough.",
            object(
                json!({
                    "endpoint": { "type": "string", "description": "Optional passthrough endpoint" },
                    "bus_id": integer("Downstream bus index (0..=15, default 0)"),
                    "addr": integer("I2C/I3C board address"),
                }),
                &["addr"],
            ),
            Effect::Edits,
        ),
        tool(
            "hw_reboot_node",
            "Reboot Board Node",
            "Reboots a FishyServo board node over bareboot-passthrough.",
            object(
                json!({
                    "endpoint": { "type": "string", "description": "Optional passthrough endpoint" },
                    "bus_id": integer("Downstream bus index (0..=15, default 0)"),
                    "addr": integer("I2C/I3C board address"),
                }),
                &["addr"],
            ),
            Effect::Edits,
        ),
        tool(
            "vision_status",
            "Vision Calibration Status",
            "Returns camera availability, permission hint, active view, preview mode, captured frame state, and last Auto-Map match report.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "vision_set_view",
            "Set Vision Camera View",
            "Selects the pinhole camera preset (front or side) for Vision Auto-Map calibration.",
            object(
                json!({
                    "view": enum_str("Camera view preset", &["front", "side"]),
                }),
                &["view"],
            ),
            Effect::Edits,
        ),
        tool(
            "vision_capture",
            "Capture Vision Frame",
            "Captures the latest live camera frame into the before/after slot, or clears captured frames.",
            object(
                json!({
                    "action": enum_str("Capture action", &["before", "after", "clear"]),
                }),
                &["action"],
            ),
            Effect::Edits,
        ),
        tool(
            "vision_match",
            "Run Vision Motion Match",
            "Computes the before/after motion diff mask and matches it against URDF joint sweeps.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        tool(
            "vision_self_test",
            "Run Vision Self-Test",
            "Runs the deterministic synthetic URDF self-test in Vision Calibration.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        tool(
            "robot_wifi_provision",
            "Provision Robot Wi-Fi",
            "Selects Wi-Fi mode (auto, ap, sta, or off) and optional SSID/password/channel using the shared rk_fw_core::ble_prov contract. Returns explicit async state: pairing | ready | failed.",
            object(
                json!({
                    "mode": enum_str("Wi-Fi provisioning mode: auto, ap, sta, or off", WIFI_PROV_MODES),
                    "ssid": string("Target Wi-Fi SSID (STA router or AP hotspot name)"),
                    "password": string("WPA2-PSK password (8..=64 chars; empty for open)"),
                    "channel": integer("AP Wi-Fi channel 1..=13 (default 6)")
                }),
                &["mode"],
            ),
            Effect::Edits,
        ),
        tool(
            "robot_wifi_status",
            "Robot Wi-Fi Status",
            "Returns current Wi-Fi provisioning mode, state, endpoint address, and BLE GATT UUIDs.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "robot_disconnect",
            "Disconnect Robot",
            "Safely drops to Teach mode, zeroes velocity commands, and disconnects the active robot transport.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        tool(
            "studio_navigate",
            "Navigate Studio Screen",
            "Switches the active Rocky Studio screen between dashboard and control.",
            object(
                json!({
                    "screen": enum_str("Target screen", &["dashboard", "control"])
                }),
                &["screen"],
            ),
            Effect::Edits,
        ),
        tool(
            "viewport_camera",
            "Orient 3D Camera",
            "Snaps the 3D viewport camera to a standard orthographic/isometric preset, refits the active robot, or applies custom orbit target/distance/yaw/pitch.",
            object(
                json!({
                    "preset": enum_str("Optional camera preset", CAMERA_PRESETS),
                    "target": {
                        "type": "array",
                        "items": {"type": "number"},
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Optional [x, y, z] orbit target in meters"
                    },
                    "distance": num("Optional camera distance from target in meters"),
                    "yaw_deg": num("Optional horizontal azimuth angle in degrees"),
                    "pitch_deg": num("Optional elevation pitch angle in degrees")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "viewport_inspect",
            "Inspect 3D Viewport & Rig",
            "Returns live 3D camera state (or null in headless CLI mode), rig bounding sphere, per-link world positions, and URDF mesh resolution diagnostics.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "viewport_screenshot",
            "Capture 3D Viewport Screenshot",
            "Captures a PNG screenshot of the live 3D viewport on the next rendered frame. Returns base64-encoded PNG image content and dimensions, or writes to a confined path when `path` is provided.",
            object(
                json!({
                    "path": string("Optional output file path inside --automation-write-root (native CLI only)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "telemetry_snapshot",
            "Read Telemetry Snapshot",
            "Returns live bus voltage, IMU pitch/roll, UVC balance phase and foot offsets, faults, and joint states. Optionally advances simulation ticks first.",
            object(
                json!({
                    "step_ticks": integer("Optional number of simulation ticks (0..=400) to advance before reading")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "quality_snapshot",
            "Read Walk Quality Snapshot",
            "Returns all 14 accumulated walk-quality metrics (speed, tilt, CoM height/drift, foot slip, GRF, support counts, currents, margins and contact swaps) plus the acceptance `bounds`, per-metric `violations` and `pass` verdict. Metrics are null on wired transports.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "diagnostics_snapshot",
            "Read Diagnostics Snapshot",
            "Returns wire errors, faults, active mode, estimator CoM/DCM/ZMP/foot-margin/GRF/contact/ukemi/fall state, and per-joint current/temp/limit-clamped summary in one call.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "events_tail",
            "Tail Recent Studio Events",
            "Returns the most recent timestamped mode transitions, fault latches, E-Stop triggers, action aborts, and URDF loads from the StudioModel ring buffer.",
            object(
                json!({
                    "limit": integer("Optional max number of recent events to return (default 20, max 64)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        // --- Robot Model & Configuration ---
        tool(
            "robot_list_presets",
            "List Built-in Robot Presets",
            "Lists bundled URDF robot models that can be loaded immediately.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "robot_load_preset",
            "Load Built-in Robot Preset",
            "Loads a bundled robot URDF preset (humanoid or combat_arm) in safe Teach mode.",
            object(
                json!({
                    "preset": enum_str("Preset identifier", &["humanoid", "combat_arm"])
                }),
                &["preset"],
            ),
            Effect::Replaces,
        ),
        tool(
            "robot_load_urdf",
            "Load Custom URDF XML",
            "Parses and loads a custom URDF XML string (up to 2 MB) or confined local URDF file path into Rocky Studio in safe Teach mode.",
            object(
                json!({
                    "name": string("Display filename or robot label (e.g. custom_bot.urdf)"),
                    "urdf_xml": string("Raw URDF XML content (provide either urdf_xml or file_path)"),
                    "file_path": string("Path inside --automation-read-root (native CLI only)")
                }),
                &[],
            ),
            Effect::Replaces,
        ),
        tool(
            "mcu_sync_model",
            "Query Onboard MCU Model",
            "Queries the connected MCU flash model store metadata (name, joint count, CRC32, size).",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        // --- Calibration & Joint Setup ---
        tool(
            "calibration_get",
            "Get Joint Calibration Table",
            "Returns per-joint zero offsets, soft limits, inversion flags, and live measured angles.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "calibration_set_joint",
            "Configure Joint Calibration",
            "Updates soft limits (min_rad, max_rad), zero_offset_rad, and/or inverted flag for a joint and queues ConfigCmd to the MCU.",
            object(
                json!({
                    "joint": joint_ref("Joint index (0..N-1) or exact joint name (e.g. l_hip_pitch)"),
                    "min_rad": num("Lower soft limit in radians"),
                    "max_rad": num("Upper soft limit in radians"),
                    "zero_offset_rad": num("Zero offset in radians"),
                    "inverted": boolean("Whether servo polarity is inverted")
                }),
                &["joint"],
            ),
            Effect::Edits,
        ),
        tool(
            "calibration_zero_here",
            "Zero Joint at Current Angle",
            "Captures the joint's current measured raw position as its calibrated zero offset.",
            object(
                json!({
                    "joint": joint_ref("Joint index or exact joint name")
                }),
                &["joint"],
            ),
            Effect::Edits,
        ),
        tool(
            "calibration_export_json",
            "Export Calibration JSON",
            "Exports the active robot's full calibration JSON (optionally writes to a path inside --automation-write-root on native CLI).",
            object(
                json!({
                    "file_path": string("Optional output path confined to --automation-write-root (native CLI only)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "calibration_import_json",
            "Import Calibration JSON",
            "Imports a CalibrationFile JSON payload and queues updates to the MCU control kernel.",
            object(
                json!({
                    "json": string("Calibration JSON string")
                }),
                &["json"],
            ),
            Effect::Replaces,
        ),
        // --- UVC Balance & Locomotion Tuning ---
        tool(
            "balance_get_gains",
            "Get UVC Balance & Gait Settings",
            "Returns the active geometric UVC BalanceGains and WalkCmd gait parameters.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "balance_set_gains",
            "Tune UVC Balance Gains",
            "Updates one or more UVC BalanceGains fields and queues ConfigCmd::SetBalanceGains to the MCU.",
            object(
                json!({
                    "uvc_gain_pitch": num("Sagittal spherical UVC projection gain (0.0..=1.5)"),
                    "uvc_gain_roll": num("Lateral spherical UVC projection gain (0.0..=1.5)"),
                    "tilt_deadband_rad": num("Radial IMU tilt deadband in radians (0.005..=0.15)"),
                    "gyro_damp_pitch": num("Direct sagittal ankle gyro rate damping (0.0..=1.0)"),
                    "gyro_damp_roll": num("Direct lateral ankle gyro rate damping (0.0..=1.0)"),
                    "arm_assist": num("Arm counter-spread balance assist gain (0.0..=1.5)"),
                    "fall_cutoff_rad": num("Protective fall tuck and torque cutoff tilt threshold in radians (0.30..=1.35)"),
                    "dcm_step_gain": num("Kinematic DCM swing-foot landing modulation gain (0.0..=1.5)"),
                    "h_com_m": num("Fixed CoM height for DCM/ZMP in meters (0.12..=0.80, default 0.25)"),
                    "foot_half_length_m": num("Physical printed foot half-length in meters (default 0.035 m = 7 cm foot)"),
                    "foot_margin_m": num("Usable sagittal ankle/CoP margin before capture step (default 0.025 m = ±2.5 cm)"),
                    "ukemi_tilt_rad": num("Ukemi pre-fall torque relaxation tilt threshold in radians (0.25..=1.20)"),
                    "ukemi_torque_scale": num("Ukemi torque ceiling multiplier (0.05..=0.50)"),
                    "compliance_scale": num("Global software current/torque compliance ceiling scale (0.10..=1.0)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "balance_reset_defaults",
            "Reset UVC Balance Gains to Defaults",
            "Restores all 14 balance gains to BalanceGains::default(), queues ConfigCmd::SetBalanceGains and steps two ticks when connected. Returns the restored gains and gait settings.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        tool(
            "balance_set_enabled",
            "Toggle UVC Active Balance",
            "Enables or disables onboard MCU upper-body vertical control (UVC) balance.",
            object(
                json!({
                    "enabled": boolean("True to enable UVC active balance, false to disable")
                }),
                &["enabled"],
            ),
            Effect::Edits,
        ),
        tool(
            "gait_configure",
            "Configure Walking Gait Parameters",
            "Adjusts walking step clearance, cadence, and combat stance crouch.",
            object(
                json!({
                    "step_height": num("Normalized swing foot lift height (0.1..=1.0)"),
                    "cadence_hz": num("Step cadence in Hz (0.6..=2.8)"),
                    "stance_crouch": num("Nominal combat stance crouch (0.0..=1.0)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "uvc_gait_get",
            "Get Runtime UVC Gait Config",
            "Returns the active runtime UVC gait and swing parameters.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "uvc_gait_set",
            "Tune Runtime UVC Gait Config",
            "Updates one or more runtime UVC gait & swing parameters and queues ConfigCmd::SetUvcGait to the MCU.",
            object(
                json!({
                    "max_foot_lift": num("Peak swing foot lift in meters (0.005..=0.15)"),
                    "max_sway": num("Max lateral pelvis sway in meters (0.005..=0.12)"),
                    "max_dx": num("Max sagittal support offset in meters (0.01..=0.25)"),
                    "max_dy": num("Max lateral support offset in meters (0.01..=0.25)"),
                    "max_swing_dx": num("Max sagittal swing offset in meters (0.01..=0.30)"),
                    "max_swing_dy": num("Max lateral swing offset in meters (0.01..=0.30)"),
                    "step_duration_s": num("Nominal catch-step duration in seconds (0.16..=0.45)"),
                    "toe_push_off_gain": num("Toe push-off pitch gain (0.0..=0.60)"),
                    "waist_balance_gain": num("Waist pitch/roll balance coupling gain (0.0..=1.0)"),
                    "arm_swing_gain": num("Arm swing/counter-spread multiplier (0.0..=2.0)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "actuator_set_limits",
            "Set Joint Actuator Limits",
            "Updates per-joint torque and velocity limits (clamped to hardware bounds) via ConfigCmd::SetActuatorLimits.",
            object(
                json!({
                    "joint": joint_ref("Joint index (0..N-1) or exact joint name"),
                    "max_torque_nm": num("Max torque limit in N*m (0.05..=10.0)"),
                    "max_velocity_rad_s": num("Max velocity limit in rad/s (0.5..=30.0)")
                }),
                &["joint"],
            ),
            Effect::Edits,
        ),
        tool(
            "impact_get_config",
            "Get Combat Impact Config",
            "Returns the active combat impact detector parameters.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "impact_set_config",
            "Configure Combat Impact Detector",
            "Updates combat impact detector parameters and queues ConfigCmd::SetImpactConfig to the MCU.",
            object(
                json!({
                    "torque_capable": boolean("Use momentum observer (true) or v1 current spike (false)"),
                    "k_o": num("Observer gain K_O in s^-1 (1.0..=200.0)"),
                    "threshold_nm": num("Residual threshold in N*m (0.01..=5.0)"),
                    "debounce_ticks": integer("Consecutive ticks above threshold (1..=20)"),
                    "refractory_s": num("Refractory suppression window in seconds (0.0..=1.0)"),
                    "current_spike_ma": num("Current jump threshold in mA (1.0..=3000.0)"),
                    "ma_per_nm": num("mA per N*m conversion factor (100.0..=5000.0)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "flash_commit",
            "Commit Calibration & Tuning to Flash",
            "Queues ConfigCmd::CommitFlash to persist calibration, balance gains, UVC gait config, and impact config to MCU flash.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        // --- Safety & Authority Control ---
        tool(
            "mode_set",
            "Switch Control Authority Mode",
            "Switches between safe Teach mode (Torque OFF) and energized Drive mode (requires Allow Agent Drive to be armed by the operator).",
            object(
                json!({
                    "mode": enum_str("Target control mode", &["teach", "drive"])
                }),
                &["mode"],
            ),
            Effect::Edits,
        ),
        tool(
            "speed_limit_set",
            "Set Slew Speed Limit",
            "Sets the MCU joint slew-rate speed limit percentage (10..=100).",
            object(
                json!({
                    "speed_limit_pct": integer("Speed limit percent (10..=100)")
                }),
                &["speed_limit_pct"],
            ),
            Effect::Edits,
        ),
        tool(
            "safety_estop",
            "Trigger Emergency Stop",
            "Immediately latches E-Stop, forces servo torque OFF, stops walking/actions, and disarms Allow Agent Drive.",
            object(json!({}), &[]),
            Effect::Replaces,
        ),
        tool(
            "safety_reset_estop",
            "Reset E-Stop to Safe Teach Mode",
            "Clears latched E-Stop/fall faults, resets simulated torso upright, and returns strictly to Teach mode (Torque OFF).",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        // --- Motion, Posing & Testing ---
        tool(
            "joint_set_target",
            "Set Single Joint Angle",
            "Commands one joint angle (radians or degrees). Works in Teach (virtual hand posing) or armed Drive mode.",
            object(
                json!({
                    "joint": joint_ref("Joint index or exact joint name"),
                    "angle_rad": num("Target angle in radians (provide angle_rad or angle_deg)"),
                    "angle_deg": num("Target angle in degrees (converted to radians)")
                }),
                &["joint"],
            ),
            Effect::Edits,
        ),
        tool(
            "joints_set_targets",
            "Set Multiple Joint Angles",
            "Applies a map of joint_name -> angle_rad targets in one call. Works in Teach or armed Drive mode.",
            object(
                json!({
                    "targets": json!({"type": "object", "description": "Map of joint name (or index string) to target angle in radians"}),
                    "units": enum_str("Angle unit: rad (default) or deg", &["rad", "deg"])
                }),
                &["targets"],
            ),
            Effect::Edits,
        ),
        tool(
            "limb_solve_ik",
            "Solve Limb Inverse Kinematics",
            "Solves multi-joint Jacobian IK to move an end-effector link (e.g. l_hand, r_hand, l_foot, r_foot) toward a 3D world position [x, y, z] in meters.",
            object(
                json!({
                    "link_name": string("End-effector link name (e.g. l_hand, r_hand, l_forearm, r_forearm, l_foot, r_foot)"),
                    "x": num("Target world X in meters"),
                    "y": num("Target world Y in meters (height above floor)"),
                    "z": num("Target world Z in meters (forward)")
                }),
                &["link_name", "x", "y", "z"],
            ),
            Effect::Edits,
        ),
        tool(
            "walk_set_velocity",
            "Command Walking Velocity",
            "Commands normalized bipedal walking velocity (vx, vy, yaw_rate in -1.0..=1.0). Enabling walking in Drive mode requires Allow Agent Drive.",
            object(
                json!({
                    "vx": num("Forward/backward speed (-1.0..=1.0)"),
                    "vy": num("Lateral strafe speed (-1.0..=1.0)"),
                    "yaw_rate": num("Turn rate (-1.0..=1.0)"),
                    "walk_enabled": boolean("Whether continuous stepping is active"),
                    "step_ticks": integer("Optional simulation ticks (0..=400) to step immediately")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "action_play",
            "Play Combat / Motion Action",
            "Plays a named keyframe action from the robot's library. Posture actions: Neutral Zero. Recovery get-ups: Get Up Prone, Get Up Supine, Get Up Left Side, Get Up Right Side. Requires armed Drive mode.",
            object(
                json!({
                    "name": string("Action name (case-insensitive)"),
                    "step_ticks": integer("Optional simulation ticks (0..=400) to step immediately")
                }),
                &["name"],
            ),
            Effect::Edits,
        ),
        tool(
            "action_stop",
            "Stop Action Playback",
            "Stops any active keyframe action playback cleanly at the current measured pose.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        tool(
            "sim_push_shove",
            "Inject Combat Shove Impulse (Sim)",
            "Injects an angular velocity push impulse into the simulated torso to test UVC catch-stepping and recovery.",
            object(
                json!({
                    "pitch_impulse_rad_s": num("Forward/back pitch impulse in rad/s (-5.0..=5.0)"),
                    "roll_impulse_rad_s": num("Sideways roll impulse in rad/s (-5.0..=5.0)"),
                    "step_ticks": integer("Optional simulation ticks (0..=400) to advance after shove and return recovery telemetry")
                }),
                &["pitch_impulse_rad_s"],
            ),
            Effect::Edits,
        ),
        tool(
            "sim_inject_fault",
            "Inject Simulation Fault (Sim)",
            "Configures every simulation fault knob (heartbeat, voltage, stalls, servo bus, IMU, hand wave, actuator lag and RX wire faults) with the same semantics as the native Sim drawer.",
            object(
                json!({
                    "drop_heartbeat": boolean("Drop host heartbeats to test 100 ms watchdog cutoff"),
                    "voltage_sag": boolean("Simulate under-voltage battery sag"),
                    "stall_joint": joint_ref("Optional joint to stall/unstall"),
                    "stalled": boolean("Stall state for stall_joint"),
                    "corrupt_frame": boolean("Inject one malformed COBS wire frame"),
                    "servo_bus_error": boolean("Inject a servo bus communication error flag"),
                    "external_hand_wave": boolean("Drive a smooth external hand wave in Teach mode"),
                    "imu_disconnected": boolean("Disconnect the virtual IMU (upright lock)"),
                    "servo_lag_factor": num("Actuator responsiveness factor (0.03..=0.35); lower is laggier"),
                    "rx_crc_error": boolean("Inject a CRC mismatch on the host -> MCU wire path"),
                    "rx_version_mismatch": boolean("Inject a protocol version mismatch on the host -> MCU wire path"),
                    "rx_truncated_frame": boolean("Inject a truncated host frame"),
                    "rx_fragmented_frame": boolean("Inject a fragmented host frame")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "reset_experiment",
            "Reset Simulation Experiment (Sim)",
            "Restarts the simulation from clean construction inputs (kernel, plant, faults, wire, recorder and UI history) so scripted runs are reproducible. Simulation transport only.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        tool(
            "run_experiment",
            "Run Scripted Experiment (Sim)",
            "Runs a deterministic experiment script (typed host packets, timed plant events, PRNG seed) from a clean simulation reset and returns bit-exact replay verification plus the run's walk quality. Supply `script` as ExperimentScript JSON, or a `file_path` confined to --automation-read-root on the native CLI.",
            object(
                json!({
                    "script": json!({
                        "description": "ExperimentScript JSON object (or a string containing JSON): {seed: u64, events: [{tick_index, kind}], packets: [HostToMcu], max_ticks: usize}",
                        "anyOf": [{"type": "object"}, {"type": "string"}]
                    }),
                    "file_path": string("Path to a JSON experiment script inside --automation-read-root (native CLI only)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "auto_map_joint",
            "Auto-Map Moved Joint via Motion-Diff",
            "Matches an observed before/after luma motion mask against URDF forward-projected sweeps (`KinematicRig::candidate_sweeps`) to identify which joint moved and its sign without ML or OpenCV. Accepts either raw `before_y`/`after_y` luma arrays (length `width * height`) or `simulate_joint` + `simulate_sign` to test against a synthetic projection of the current rig pose.",
            object(
                json!({
                    "width": integer("Frame width in pixels (default 96)"),
                    "height": integer("Frame height in pixels (default 96)"),
                    "camera_view": { "type": "string", "enum": ["front", "side"], "description": "Camera preset (default front)" },
                    "camera_distance_m": { "type": "number", "description": "Camera distance from robot origin in meters (default 0.75)" },
                    "delta_rad": { "type": "number", "description": "Candidate joint nudge angle in radians (default 0.26, ~15 deg)" },
                    "threshold": integer("Luma pixel diff threshold 0..=255 (default 20)"),
                    "sweep_radius_px": { "type": "number", "description": "Projected link sweep thickness in pixels (default 4.0)" },
                    "min_motion_pixels": integer("Minimum active pixels before matching (default 8)"),
                    "top_k": integer("Number of ranked candidates to return (default 5)"),
                    "before_y": { "type": "array", "items": { "type": "integer" }, "description": "Before-nudge grayscale luma plane (`width * height` bytes)." },
                    "after_y": { "type": "array", "items": { "type": "integer" }, "description": "After-nudge grayscale luma plane (`width * height` bytes)." },
                    "simulate_joint": string("Optional joint name or alias to synthesize an observed sweep for self-test."),
                    "simulate_sign": integer("Optional sign (+1 or -1) used with simulate_joint (default +1).")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "experiment_list",
            "List Committed Experiments",
            "Lists the committed deterministic experiment fixtures (walk_nominal, walk_shove, fall_recover) with descriptions. Available in both the native CLI and GUI bridge.",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "experiment_run_named",
            "Run a Committed Experiment by Name",
            "Runs a committed fixture by name (as listed by experiment_list; .json suffix optional) through the same deterministic run_experiment path and returns the identical replay verdict and walk-quality response. Prefers a confined file read when available, otherwise uses the embedded fixture bytes.",
            object(
                json!({
                    "name": string("Fixture name from experiment_list, e.g. walk_nominal.json or walk_nominal")
                }),
                &["name"],
            ),
            Effect::Edits,
        ),
        tool(
            "recording_control",
            "Copper Recording & Deterministic Replay",
            "Starts or stops a Copper telemetry recording, or runs bit-exact deterministic replay verification.",
            object(
                json!({
                    "action": enum_str("Recording action", &["start", "stop", "verify_replay"])
                }),
                &["action"],
            ),
            Effect::Edits,
        ),
        // --- Offline RL Training Bridge (local & Google Colab) ---
        tool(
            "training_health",
            "Training Bridge Health & Colab Status",
            "Calls GET /health on the loopback training bridge (default http://127.0.0.1:7799) to inspect NVIDIA GPU, JAX CUDA status, active job state, and non-interactive google-colab-cli auth/sessions/usage.",
            object(
                json!({
                    "bridge_url": string("Optional loopback bridge base URL (default http://127.0.0.1:7799)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "training_status",
            "Training Job Status & Live Metrics",
            "Calls GET /status on the loopback training bridge to return job_state, active_config (including downloaded_path on Colab runs), elapsed_s, exit_code, parsed reward/success metrics, bounded log tail, and torque audit report.",
            object(
                json!({
                    "bridge_url": string("Optional loopback bridge base URL (default http://127.0.0.1:7799)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "training_start",
            "Start Offline MJX Training Job",
            "Calls POST /train/start on the loopback training bridge to launch training/train_mjx_standup.py on either the local GPU or a named Google Colab session.",
            object(
                json!({
                    "backend": enum_str("Execution backend: local (default) or colab", &["local", "colab"]),
                    "session": string("Colab session name (when backend=colab, default rocky-train)"),
                    "accelerator": enum_str("Colab GPU accelerator (when backend=colab)", &["T4", "L4", "G4", "H100", "A100"]),
                    "preset": enum_str("Training hardware preset", &["auto", "cpu-smoke", "local-3050-4gb", "local-3050-8gb", "cloud-t4", "cloud-a100"]),
                    "stage": enum_str("Training milestone stage", &["supine", "mixed"]),
                    "torque_nm": num("Per-joint torque cap in N*m (0.05..=5.0)"),
                    "timesteps": integer("Total timesteps (0 for preset default, or 100..=100000000)"),
                    "seed": integer("Random seed (0..=2147483647)"),
                    "no_dr": boolean("Disable domain randomization"),
                    "dry_run": boolean("Run trainer in dry-run mode"),
                    "bridge_url": string("Optional loopback bridge base URL (default http://127.0.0.1:7799)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "training_stop",
            "Stop Active Training Job",
            "Calls POST /train/stop on the loopback training bridge. On local runs terminates the trainer; on Colab runs stops local `colab exec` and restarts the remote kernel while keeping the GPU VM warm.",
            object(
                json!({
                    "bridge_url": string("Optional loopback bridge base URL (default http://127.0.0.1:7799)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "training_colab_session_new",
            "Provision Google Colab GPU Session",
            "Calls POST /colab/session/new on the loopback training bridge to allocate a named Colab GPU runtime with automatic orphan adoption on slow-assign/HTTP 412.",
            object(
                json!({
                    "session": string("Colab session name (default rocky-train)"),
                    "gpu": enum_str("GPU accelerator variant", &["T4", "L4", "G4", "H100", "A100"]),
                    "bridge_url": string("Optional loopback bridge base URL (default http://127.0.0.1:7799)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "training_colab_session_stop",
            "Stop Google Colab Session or Orphan",
            "Calls POST /colab/session/stop on the loopback training bridge to release a named Colab session or orphaned [?] endpoint ID.",
            object(
                json!({
                    "session": string("Colab session name or orphaned endpoint ID to stop"),
                    "bridge_url": string("Optional loopback bridge base URL (default http://127.0.0.1:7799)")
                }),
                &["session"],
            ),
            Effect::Edits,
        ),
        tool(
            "training_audit",
            "Run Torque Feasibility Audit",
            "Calls POST /audit on the loopback training bridge to run training/audit_torque.py and return the structured torque feasibility report.",
            object(
                json!({
                    "analytic": boolean("Run fast analytic lever-arm check only (default false)"),
                    "bridge_url": string("Optional loopback bridge base URL (default http://127.0.0.1:7799)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        // --- Onboard .rkskill Policy Switching ---
        tool(
            "skill_status",
            "Get Onboard .rkskill Telemetry & Mode",
            "Returns live SkillTelemetry (active_slot, target_slot, blend_progress_pct, last_inference_us, slot_mask, fault_code) and current control_mode (Teach/Drive/EStop).",
            object(json!({}), &[]),
            Effect::ReadOnly,
        ),
        tool(
            "skill_upload",
            "Upload .rkskill Policy to Slot",
            "Reads a local .rkskill file (native desktop), verifies Teach mode safety guard, validates header/CRC-32 via SkillUploadPlan, and queues Begin -> Chunk -> Commit into pending_config.",
            object(
                json!({
                    "path": string("Path to the .rkskill binary file on the host"),
                    "slot": integer("Target skill slot (0..7, default 0)")
                }),
                &["path"],
            ),
            Effect::Edits,
        ),
        tool(
            "skill_select",
            "Activate .rkskill Policy Slot",
            "Queues ConfigCmd::SelectSkill { slot, blend_ms } to smoothly cross-fade into a loaded RL skill slot (or 255 for classical UVC baseline).",
            object(
                json!({
                    "slot": integer("Target slot (0..7, or 255 for classical UVC baseline)"),
                    "blend_ms": integer("Cross-fade blend duration in ms (0..5000, default 150)")
                }),
                &["slot"],
            ),
            Effect::Edits,
        ),
        tool(
            "skill_fallback",
            "Fallback to Classical UVC Controller",
            "Queues ConfigCmd::SelectSkill { slot: 255, blend_ms } to smoothly cross-fade back to the compiled-in classical UVC baseline controller.",
            object(
                json!({
                    "blend_ms": integer("Cross-fade blend duration in ms (0..5000, default 150)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
    ]
}

/// Static MCP resources served by `resources/list`.
pub fn resource_definitions() -> Vec<Value> {
    vec![
        json!({
            "uri": "rocky://status",
            "name": "Studio Status & Safety Policy",
            "description": "Connection status, active transport, control mode, guarded autonomy gates, active screen, and latched faults.",
            "mimeType": "application/json"
        }),
        json!({
            "uri": "rocky://telemetry",
            "name": "Live Telemetry & UVC Balance State",
            "description": "Bus voltage, peak current, max temperature, IMU pitch/roll & rates, UVC phase, support foot, foot offsets, and joint angles.",
            "mimeType": "application/json"
        }),
        json!({
            "uri": "rocky://robot",
            "name": "Active Robot Kinematics & Presets",
            "description": "Active URDF robot metadata, DoF count, up-axis, joint definitions, limb groups, and built-in presets.",
            "mimeType": "application/json"
        }),
        json!({
            "uri": "rocky://calibration",
            "name": "Joint Calibration Table",
            "description": "Per-joint zero offsets, soft limits, and servo inversion flags.",
            "mimeType": "application/json"
        }),
        json!({
            "uri": "rocky://balance",
            "name": "UVC Balance Gains & Gait Command",
            "description": "Active UVC BalanceGains and WalkCmd configuration.",
            "mimeType": "application/json"
        }),
        json!({
            "uri": "rocky://actions",
            "name": "Action & Combat Library",
            "description": "Available keyframe actions and active playback progress.",
            "mimeType": "application/json"
        }),
        json!({
            "uri": "rocky://quality",
            "name": "Walk Quality Metrics",
            "description": "All 14 accumulated walk-quality metrics plus acceptance bounds, violations and pass verdict from the simulation recorder (metrics null on wired transports).",
            "mimeType": "application/json"
        }),
    ]
}

/// Resource templates served by `resources/templates/list`.
pub fn resource_template_definitions() -> Vec<Value> {
    vec![json!({
        "uriTemplate": "rocky://joints/{joint_name}",
        "name": "Single Joint State & Calibration",
        "description": "Live measured/target angle, current, temperature, soft limits, and zero offset for a specific joint.",
        "mimeType": "application/json"
    })]
}

/// Guided robotics workflow prompts served by `prompts/list`.
pub fn prompt_definitions() -> Vec<Value> {
    vec![
        json!({
            "name": "calibrate_robot",
            "title": "Calibrate Robot Joints & Soft Limits",
            "description": "Guided workflow to inspect joint limits, check zero offsets in Teach mode, and export a verified calibration JSON.",
            "arguments": [
                {"name": "preset", "description": "Optional robot preset to load first (humanoid, combat_arm)", "required": false}
            ]
        }),
        json!({
            "name": "tune_uvc_balance",
            "title": "Tune Geometric UVC Balance Gains",
            "description": "Autonomous loop to tune UVC pitch/roll gains, deadband, and gyro damping against combat shove tests.",
            "arguments": [
                {"name": "target_shove_rad_s", "description": "Target shove impulse in rad/s (default 1.6)", "required": false}
            ]
        }),
        json!({
            "name": "verify_shove_recovery",
            "title": "Verify Shove Catch-Step & Fall Cutoff",
            "description": "Runs both an assisted UVC catch-step shove test and an unassisted fall-cutoff safety verification.",
            "arguments": []
        }),
        json!({
            "name": "diagnose_faults",
            "title": "Diagnose Robot Faults & Telemetry",
            "description": "Inspects live telemetry, voltage, servo currents, temperatures, and latched faults to recommend recovery steps.",
            "arguments": []
        }),
    ]
}
