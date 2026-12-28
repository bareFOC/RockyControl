//! Dedicated `Train` screen — equal sibling to `Teach` and `Drive` in Rocky Studio's top bar.
//!
//! Combines an always-available offline engineering workbench (live analytic torque
//! feasibility audit, local Fedora RTX 3050 & cloud GPU presets, copy-ready CLI commands,
//! and honest `Baseline Only` vs. `Hybrid Residual` kernel policy gate) with optional
//! live control & monitoring via the zero-dependency local Fedora training bridge
//! (`training/training_bridge.py` on `127.0.0.1:7799`).

use std::collections::VecDeque;

use egui::{Color32, CornerRadius, Margin, RichText, ScrollArea, Stroke, Vec2};
use egui_plot::{Line, Plot, PlotPoints};
use rk_proto::ControlMode;
use serde_json::{Value, json};

use crate::{AppScreen, RockyStudioApp, theme};

const DEFAULT_BRIDGE_URL: &str = "http://127.0.0.1:7799";
const GRAVITY_M_S2: f32 = 9.81;
const MAX_UI_LOGS: usize = 200;
const MAX_UI_METRICS: usize = 240;
const TORQUE_SWEEP_NM: [f32; 4] = [0.25, 0.50, 0.90, 1.20];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TrainPreset {
    #[default]
    Auto,
    Local3050_4Gb,
    Local3050_8Gb,
    CloudT4,
    CloudA100,
    CpuSmoke,
}

impl TrainPreset {
    pub const ALL: [Self; 6] = [
        Self::Auto,
        Self::Local3050_4Gb,
        Self::Local3050_8Gb,
        Self::CloudT4,
        Self::CloudA100,
        Self::CpuSmoke,
    ];

    pub const fn wire_name(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Local3050_4Gb => "local-3050-4gb",
            Self::Local3050_8Gb => "local-3050-8gb",
            Self::CloudT4 => "cloud-t4",
            Self::CloudA100 => "cloud-a100",
            Self::CpuSmoke => "cpu-smoke",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Auto => "Auto",
            Self::Local3050_4Gb => "3050 4GB",
            Self::Local3050_8Gb => "3050 8GB",
            Self::CloudT4 => "Cloud T4",
            Self::CloudA100 => "Cloud A100",
            Self::CpuSmoke => "CPU Smoke",
        }
    }

    pub const fn detail(self) -> &'static str {
        match self {
            Self::Auto => "Auto-detects VRAM via nvidia-smi (local or cloud)",
            Self::Local3050_4Gb => "256 envs, batch 128, dynamic VRAM (0.75 cap)",
            Self::Local3050_8Gb => "512 envs, batch 256, dynamic VRAM (0.80 cap)",
            Self::CloudT4 => "2048 envs, batch 512 (Colab / Kaggle 16 GB)",
            Self::CloudA100 => "4096 envs, batch 1024 (L4 / A100 24-80 GB)",
            Self::CpuSmoke => "4 envs, batch 4 (no GPU sanity check)",
        }
    }

    pub const fn default_steps(self, stage: TrainStage) -> u32 {
        match (self, stage) {
            (Self::CpuSmoke, _) => 2_048,
            (Self::Local3050_4Gb, TrainStage::Supine) => 4_000_000,
            (Self::Local3050_4Gb, TrainStage::Mixed) => 6_000_000,
            (Self::Local3050_8Gb, TrainStage::Supine) => 6_000_000,
            (Self::Local3050_8Gb, TrainStage::Mixed) => 8_000_000,
            (Self::CloudA100, TrainStage::Supine) => 12_000_000,
            (Self::CloudA100, TrainStage::Mixed) => 16_000_000,
            (_, TrainStage::Supine) => 8_000_000,
            (_, TrainStage::Mixed) => 12_000_000,
        }
    }

    pub const fn is_cloud(self) -> bool {
        matches!(self, Self::CloudT4 | Self::CloudA100)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TrainStage {
    #[default]
    Supine,
    Mixed,
}

impl TrainStage {
    pub const fn wire_name(self) -> &'static str {
        match self {
            Self::Supine => "supine",
            Self::Mixed => "mixed",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Supine => "Supine -> Stand",
            Self::Mixed => "Mixed + Shoves",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CliSnippetTab {
    #[default]
    LocalFedora,
    CloudGpu,
    StartBridge,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BridgeConnState {
    #[default]
    Offline,
    Connecting,
    Connected,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TrainBackend {
    #[default]
    Local,
    Colab,
}

impl TrainBackend {
    pub const ALL: [Self; 2] = [Self::Local, Self::Colab];

    pub const fn wire_name(self) -> &'static str {
        match self {
            Self::Local => "local",
            Self::Colab => "colab",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Local => "Local",
            Self::Colab => "Colab",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ColabAccelerator {
    #[default]
    T4,
    L4,
    G4,
    H100,
    A100,
}

impl ColabAccelerator {
    pub const ALL: [Self; 5] = [Self::T4, Self::L4, Self::G4, Self::H100, Self::A100];

    pub const fn wire_name(self) -> &'static str {
        match self {
            Self::T4 => "T4",
            Self::L4 => "L4",
            Self::G4 => "G4",
            Self::H100 => "H100",
            Self::A100 => "A100",
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct BridgeColabSession {
    pub name: Option<String>,
    pub endpoint: String,
    pub hardware: String,
    pub variant: String,
    pub orphaned: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BridgeColabUsage {
    pub balance: f64,
    pub rate_per_hr: f64,
    pub active_assignments: u64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BridgeColabStatus {
    pub available: bool,
    pub authenticated: bool,
    pub auth_email: Option<String>,
    pub sessions: Vec<BridgeColabSession>,
    pub usage: Option<BridgeColabUsage>,
    pub allowed_accelerators: Vec<String>,
    pub default_session: String,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BridgeGpuInfo {
    pub name: String,
    pub vram_mb: u32,
    pub driver_version: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BridgeHealth {
    pub os: String,
    pub is_fedora: bool,
    pub python: String,
    pub gpu: Option<BridgeGpuInfo>,
    pub recommended_preset: String,
    pub jax_installed: bool,
    pub jax_backend: Option<String>,
    pub job_state: String,
    pub colab: Option<BridgeColabStatus>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TrainMetricPoint {
    pub step: u64,
    pub reward: f32,
    pub success: f32,
    pub steps_per_sec: f32,
    pub elapsed_s: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TorqueCaseRow {
    pub label: String,
    pub required_nm: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TorqueSweepRow {
    pub cap_nm: f32,
    pub cases_covered: usize,
    pub total_cases: usize,
    pub safety_factor: f32,
    pub status: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TorqueAuditReport {
    pub mode: String,
    pub mass_kg: f32,
    pub weight_n: f32,
    pub cases: Vec<TorqueCaseRow>,
    pub sweep: Vec<TorqueSweepRow>,
}

#[derive(Clone, Debug)]
pub struct TrainConfigForm {
    pub backend: TrainBackend,
    pub colab_session: String,
    pub colab_accelerator: ColabAccelerator,
    pub preset: TrainPreset,
    pub stage: TrainStage,
    pub torque_nm: f32,
    pub timesteps: u32,
    pub seed: u32,
    pub domain_rand: bool,
    pub use_custom_steps: bool,
}

impl Default for TrainConfigForm {
    fn default() -> Self {
        Self {
            backend: TrainBackend::Local,
            colab_session: "rocky-train".to_string(),
            colab_accelerator: ColabAccelerator::T4,
            preset: TrainPreset::Auto,
            stage: TrainStage::Supine,
            torque_nm: 0.90,
            timesteps: TrainPreset::Auto.default_steps(TrainStage::Supine),
            seed: 42,
            domain_rand: true,
            use_custom_steps: false,
        }
    }
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
pub(crate) enum BridgeReply {
    Health(Result<BridgeHealth, String>),
    Status(Result<BridgeStatusUpdate, String>),
    Action(Result<String, String>),
    Audit(Result<TorqueAuditReport, String>),
}

#[derive(Clone, Debug, Default)]
pub struct BridgeStatusUpdate {
    pub job_state: String,
    pub elapsed_s: f32,
    pub exit_code: Option<i64>,
    pub error_message: Option<String>,
    pub active_preset: Option<String>,
    pub active_out_path: Option<String>,
    pub metrics: Vec<TrainMetricPoint>,
    pub logs: Vec<String>,
    pub audit_running: bool,
    pub audit_report: Option<TorqueAuditReport>,
}

pub struct TrainUiState {
    pub bridge_url: String,
    pub conn_state: BridgeConnState,
    pub health: Option<BridgeHealth>,
    pub last_error: Option<String>,
    pub job_state: String,
    pub elapsed_s: f32,
    pub exit_code: Option<i64>,
    pub error_message: Option<String>,
    pub active_preset: Option<String>,
    pub active_out_path: Option<String>,
    pub metrics: Vec<TrainMetricPoint>,
    pub logs: VecDeque<String>,
    pub audit_running: bool,
    pub audit_report: TorqueAuditReport,
    pub config: TrainConfigForm,
    pub cli_tab: CliSnippetTab,
    pub copied_notice_until: f64,
    pub notice_text: Option<String>,
    pub(crate) next_poll_at: f64,
    pub(crate) poll_in_flight: bool,
    pub(crate) last_sim_time: f64,
    #[cfg(target_arch = "wasm32")]
    pub(crate) pending_replies: std::rc::Rc<std::cell::RefCell<VecDeque<BridgeReply>>>,
    #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
    pub(crate) pending_replies: std::sync::Arc<std::sync::Mutex<VecDeque<BridgeReply>>>,
    #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
    pub(crate) auto_probe_done: bool,
    #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
    pub(crate) auto_probe_in_flight: bool,
}

impl Default for TrainUiState {
    fn default() -> Self {
        let default_mass = rk_control::HUMANOID_TOTAL_MASS_KG;
        Self {
            bridge_url: DEFAULT_BRIDGE_URL.to_string(),
            conn_state: BridgeConnState::Offline,
            health: None,
            last_error: None,
            job_state: "idle".to_string(),
            elapsed_s: 0.0,
            exit_code: None,
            error_message: None,
            active_preset: None,
            active_out_path: None,
            metrics: Vec::with_capacity(MAX_UI_METRICS),
            logs: VecDeque::with_capacity(MAX_UI_LOGS),
            audit_running: false,
            audit_report: compute_analytic_torque_audit(default_mass, &TORQUE_SWEEP_NM),
            config: TrainConfigForm::default(),
            cli_tab: CliSnippetTab::LocalFedora,
            copied_notice_until: -10.0,
            notice_text: None,
            next_poll_at: 0.0,
            poll_in_flight: false,
            last_sim_time: 0.0,
            #[cfg(target_arch = "wasm32")]
            pending_replies: std::rc::Rc::new(std::cell::RefCell::new(VecDeque::new())),
            #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
            pending_replies: std::sync::Arc::new(std::sync::Mutex::new(VecDeque::new())),
            #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
            auto_probe_done: false,
            #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
            auto_probe_in_flight: false,
        }
    }
}

/// Pure analytic lever-arm feasibility calculation matching `training/audit_torque.py`.
pub fn compute_analytic_torque_audit(mass_kg: f32, caps: &[f32]) -> TorqueAuditReport {
    let m = if mass_kg.is_finite() && mass_kg > 0.1 {
        mass_kg
    } else {
        rk_control::HUMANOID_TOTAL_MASS_KG
    };
    let weight_n = m * GRAVITY_M_S2;
    let cases = vec![
        TorqueCaseRow {
            label: "Deep squat knee extension (bilateral)".to_string(),
            required_nm: 0.5 * weight_n * 0.065,
        },
        TorqueCaseRow {
            label: "Deep squat hip rise (bilateral)".to_string(),
            required_nm: 0.5 * weight_n * 0.055,
        },
        TorqueCaseRow {
            label: "Rear-palm supine press-up (shoulders)".to_string(),
            required_nm: 0.38 * weight_n * 0.115,
        },
        TorqueCaseRow {
            label: "Single-leg balance ankle pitch".to_string(),
            required_nm: 1.0 * weight_n * 0.032,
        },
        TorqueCaseRow {
            label: "Dynamic push-off (1.5x quasi-static)".to_string(),
            required_nm: 0.5 * weight_n * 0.098,
        },
    ];
    let max_quasi = cases
        .iter()
        .take(4)
        .map(|c| c.required_nm)
        .fold(0.01_f32, f32::max);
    let sweep = caps
        .iter()
        .map(|&cap| {
            let covered = cases.iter().filter(|c| c.required_nm <= cap).count();
            let ratio = cap / max_quasi;
            let status = if ratio >= 1.25 {
                "PASS"
            } else if ratio >= 0.75 {
                "MARGINAL"
            } else {
                "UNDER-TORQUED"
            };
            TorqueSweepRow {
                cap_nm: cap,
                cases_covered: covered,
                total_cases: cases.len(),
                safety_factor: ratio,
                status: status.to_string(),
            }
        })
        .collect();
    TorqueAuditReport {
        mode: "analytic".to_string(),
        mass_kg: m,
        weight_n,
        cases,
        sweep,
    }
}

pub fn validate_train_request(url: &str, torque_nm: f32, timesteps: u32) -> Result<(), String> {
    let trimmed = url.trim();
    if !(trimmed.starts_with("http://") || trimmed.starts_with("https://")) {
        return Err("Bridge URL must start with http:// or https://".to_string());
    }
    if !torque_nm.is_finite() || !(0.05..=5.0).contains(&torque_nm) {
        return Err("Torque cap must be between 0.05 and 5.0 N·m.".to_string());
    }
    if timesteps < 100 || timesteps > 100_000_000 {
        return Err("Timesteps must be between 100 and 100,000,000.".to_string());
    }
    Ok(())
}

pub fn build_cli_command(cfg: &TrainConfigForm, tab: CliSnippetTab) -> String {
    let steps = if cfg.use_custom_steps {
        cfg.timesteps
    } else {
        cfg.preset.default_steps(cfg.stage)
    };
    let dr_flag = if cfg.domain_rand { "" } else { " --no-dr" };
    match tab {
        CliSnippetTab::LocalFedora => format!(
            "source .venv/bin/activate\npython3 training/train_mjx_standup.py --check-gpu\npython3 training/train_mjx_standup.py --preset {} --stage {} --torque-nm {:.2} --timesteps {} --seed {}{}",
            if cfg.preset.is_cloud() {
                "auto"
            } else {
                cfg.preset.wire_name()
            },
            cfg.stage.wire_name(),
            cfg.torque_nm,
            steps,
            cfg.seed,
            dr_flag
        ),
        CliSnippetTab::CloudGpu => format!(
            "# Open training/colab_train_rocky_mjx.ipynb on Colab/Kaggle/RunPod, or run:\npython3 training/train_mjx_standup.py --preset {} --stage {} --torque-nm {:.2} --timesteps {} --seed {}{}",
            if cfg.preset.is_cloud() {
                cfg.preset.wire_name()
            } else {
                "cloud-t4"
            },
            cfg.stage.wire_name(),
            cfg.torque_nm,
            steps,
            cfg.seed,
            dr_flag
        ),
        CliSnippetTab::StartBridge => {
            "source .venv/bin/activate\npython3 training/training_bridge.py --port 7799".to_string()
        }
    }
}

fn parse_colab_status(v: &Value) -> BridgeColabStatus {
    let sessions = v
        .get("sessions")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|item| {
                    let obj = item.as_object()?;
                    Some(BridgeColabSession {
                        name: obj
                            .get("name")
                            .and_then(Value::as_str)
                            .map(ToString::to_string),
                        endpoint: obj
                            .get("endpoint")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .to_string(),
                        hardware: obj
                            .get("hardware")
                            .and_then(Value::as_str)
                            .unwrap_or("UNKNOWN")
                            .to_string(),
                        variant: obj
                            .get("variant")
                            .and_then(Value::as_str)
                            .unwrap_or("CPU")
                            .to_string(),
                        orphaned: obj
                            .get("orphaned")
                            .and_then(Value::as_bool)
                            .unwrap_or(false),
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    let usage = v.get("usage").and_then(Value::as_object).map(|u| BridgeColabUsage {
        balance: u.get("balance").and_then(Value::as_f64).unwrap_or(0.0),
        rate_per_hr: u.get("rate_per_hr").and_then(Value::as_f64).unwrap_or(0.0),
        active_assignments: u
            .get("active_assignments")
            .and_then(Value::as_u64)
            .unwrap_or(0),
    });
    let allowed_accelerators = v
        .get("allowed_accelerators")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(ToString::to_string)
                .collect()
        })
        .unwrap_or_default();

    BridgeColabStatus {
        available: v.get("available").and_then(Value::as_bool).unwrap_or(false),
        authenticated: v
            .get("authenticated")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        auth_email: v
            .get("auth_email")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        sessions,
        usage,
        allowed_accelerators,
        default_session: v
            .get("default_session")
            .and_then(Value::as_str)
            .unwrap_or("rocky-train")
            .to_string(),
        error: v.get("error").and_then(Value::as_str).map(ToString::to_string),
    }
}

pub fn parse_bridge_health(raw: &str) -> Result<BridgeHealth, String> {
    let v: Value = serde_json::from_str(raw).map_err(|e| format!("Invalid health JSON: {e}"))?;
    let gpu = v.get("gpu").and_then(|g| g.as_object()).map(|g| BridgeGpuInfo {
        name: g
            .get("name")
            .and_then(Value::as_str)
            .unwrap_or("NVIDIA GPU")
            .to_string(),
        vram_mb: g.get("vram_mb").and_then(Value::as_u64).unwrap_or(0) as u32,
        driver_version: g
            .get("driver_version")
            .and_then(Value::as_str)
            .unwrap_or("?")
            .to_string(),
    });
    let jax = v.get("jax");
    let colab = v.get("colab").filter(|c| c.is_object()).map(parse_colab_status);
    Ok(BridgeHealth {
        os: v
            .get("os")
            .and_then(Value::as_str)
            .unwrap_or("Unknown OS")
            .to_string(),
        is_fedora: v
            .get("is_fedora")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        python: v
            .get("python")
            .and_then(Value::as_str)
            .unwrap_or("?")
            .to_string(),
        gpu,
        recommended_preset: v
            .get("recommended_preset")
            .and_then(Value::as_str)
            .unwrap_or("auto")
            .to_string(),
        jax_installed: jax
            .and_then(|j| j.get("installed"))
            .and_then(Value::as_bool)
            .unwrap_or(false),
        jax_backend: jax
            .and_then(|j| j.get("backend"))
            .and_then(Value::as_str)
            .map(ToString::to_string),
        job_state: v
            .get("job_state")
            .and_then(Value::as_str)
            .unwrap_or("idle")
            .to_string(),
        colab,
    })
}

fn parse_audit_value(v: &Value) -> Option<TorqueAuditReport> {
    let mode = v.get("mode")?.as_str()?.to_string();
    let mass_kg = v.get("mass_kg").and_then(Value::as_f64).unwrap_or(1.393) as f32;
    let weight_n = v
        .get("weight_n")
        .and_then(Value::as_f64)
        .unwrap_or((mass_kg * GRAVITY_M_S2) as f64) as f32;
    let cases = v
        .get("cases")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|item| {
                    let pair = item.as_array()?;
                    Some(TorqueCaseRow {
                        label: pair.first()?.as_str()?.to_string(),
                        required_nm: pair.get(1)?.as_f64()? as f32,
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    let sweep = v
        .get("sweep")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|row| {
                    let cap_nm = row.get("torque_cap_nm")?.as_f64()? as f32;
                    let status = row
                        .get("status")
                        .and_then(Value::as_str)
                        .map(ToString::to_string)
                        .unwrap_or_else(|| {
                            if row.get("success").and_then(Value::as_bool).unwrap_or(false) {
                                "PASS".to_string()
                            } else {
                                "FAIL".to_string()
                            }
                        });
                    Some(TorqueSweepRow {
                        cap_nm,
                        cases_covered: row
                            .get("cases_covered")
                            .and_then(Value::as_u64)
                            .unwrap_or(0) as usize,
                        total_cases: row.get("total_cases").and_then(Value::as_u64).unwrap_or(0)
                            as usize,
                        safety_factor: row
                            .get("safety_factor")
                            .and_then(Value::as_f64)
                            .unwrap_or(0.0) as f32,
                        status,
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    Some(TorqueAuditReport {
        mode,
        mass_kg,
        weight_n,
        cases,
        sweep,
    })
}

pub fn parse_bridge_status(raw: &str) -> Result<BridgeStatusUpdate, String> {
    let v: Value = serde_json::from_str(raw).map_err(|e| format!("Invalid status JSON: {e}"))?;
    let metrics = v
        .get("metrics")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|m| {
                    Some(TrainMetricPoint {
                        step: m.get("step")?.as_u64()?,
                        reward: m.get("reward")?.as_f64()? as f32,
                        success: m.get("success")?.as_f64()? as f32,
                        steps_per_sec: m.get("steps_per_sec").and_then(Value::as_f64).unwrap_or(0.0)
                            as f32,
                        elapsed_s: m.get("elapsed_s").and_then(Value::as_f64).unwrap_or(0.0) as f32,
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    let logs = v
        .get("logs")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(ToString::to_string)
                .collect()
        })
        .unwrap_or_default();
    let cfg = v.get("active_config");
    Ok(BridgeStatusUpdate {
        job_state: v
            .get("job_state")
            .and_then(Value::as_str)
            .unwrap_or("idle")
            .to_string(),
        elapsed_s: v.get("elapsed_s").and_then(Value::as_f64).unwrap_or(0.0) as f32,
        exit_code: v.get("exit_code").and_then(Value::as_i64),
        error_message: v
            .get("error_message")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        active_preset: cfg
            .and_then(|c| c.get("preset"))
            .and_then(Value::as_str)
            .map(ToString::to_string),
        active_out_path: cfg
            .and_then(|c| c.get("out_path"))
            .and_then(Value::as_str)
            .map(ToString::to_string),
        metrics,
        logs,
        audit_running: v
            .get("audit_running")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        audit_report: v.get("audit_report").and_then(parse_audit_value),
    })
}

/// Parses a single stdout progress line emitted by `training/train_mjx_standup.py`.
#[cfg(test)]
pub fn parse_progress_line(line: &str) -> Option<TrainMetricPoint> {
    let step_part = line.split("step=").nth(1)?;
    let step: u64 = step_part.split('|').next()?.trim().parse().ok()?;
    let reward_part = line.split("reward=").nth(1)?;
    let reward_raw = reward_part.split('|').next()?.trim();
    let reward: f32 = if reward_raw.eq_ignore_ascii_case("nan") {
        0.0
    } else {
        reward_raw.parse().ok()?
    };
    let succ_part = line.split("success=").nth(1)?;
    let succ_raw = succ_part.split('|').next()?.trim();
    let success: f32 = if succ_raw.eq_ignore_ascii_case("nan") {
        0.0
    } else {
        succ_raw.parse().ok()?
    };
    let sps = line
        .split("steps/s")
        .next()
        .and_then(|prefix| prefix.rsplit('|').next())
        .and_then(|tok| tok.trim().parse::<f32>().ok())
        .unwrap_or(0.0);
    Some(TrainMetricPoint {
        step,
        reward,
        success,
        steps_per_sec: sps,
        elapsed_s: 0.0,
    })
}

#[cfg(target_arch = "wasm32")]
mod wasm_bridge {
    use super::{
        BridgeReply, parse_audit_value, parse_bridge_health, parse_bridge_status,
    };
    use serde_json::Value;
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::rc::Rc;
    use wasm_bindgen::JsCast;
    use wasm_bindgen::JsValue;
    use wasm_bindgen_futures::{JsFuture, spawn_local};
    use web_sys::{Headers, Request, RequestInit, RequestMode, Response};

    async fn fetch_text(method: &str, url: &str, body: Option<String>) -> Result<String, String> {
        let win = web_sys::window().ok_or_else(|| "No browser window available.".to_string())?;
        let opts = RequestInit::new();
        opts.set_method(method);
        opts.set_mode(RequestMode::Cors);
        if let Some(b) = body {
            let headers = Headers::new().map_err(|e| format!("{e:?}"))?;
            headers
                .set("Content-Type", "application/json")
                .map_err(|e| format!("{e:?}"))?;
            opts.set_headers(&headers);
            opts.set_body(&JsValue::from_str(&b));
        }
        let req = Request::new_with_str_and_init(url, &opts).map_err(|e| format!("{e:?}"))?;
        let resp_val = JsFuture::from(win.fetch_with_request(&req))
            .await
            .map_err(|_| "Bridge unreachable at configured loopback URL.".to_string())?;
        let resp: Response = resp_val.dyn_into().map_err(|e| format!("{e:?}"))?;
        let text_prom = resp.text().map_err(|e| format!("{e:?}"))?;
        let text_val = JsFuture::from(text_prom).await.map_err(|e| format!("{e:?}"))?;
        let text = text_val.as_string().unwrap_or_default();
        if !resp.ok() {
            let err_msg = serde_json::from_str::<Value>(&text)
                .ok()
                .and_then(|v| v.get("error").and_then(Value::as_str).map(ToString::to_string))
                .unwrap_or_else(|| format!("HTTP {}", resp.status()));
            return Err(err_msg);
        }
        Ok(text)
    }

    pub(crate) fn spawn_health(base: String, q: Rc<RefCell<VecDeque<BridgeReply>>>) {
        let url = format!("{}/health", base.trim_end_matches('/'));
        spawn_local(async move {
            let res = fetch_text("GET", &url, None)
                .await
                .and_then(|txt| parse_bridge_health(&txt));
            q.borrow_mut().push_back(BridgeReply::Health(res));
        });
    }

    pub(crate) fn spawn_status(base: String, q: Rc<RefCell<VecDeque<BridgeReply>>>) {
        let url = format!("{}/status", base.trim_end_matches('/'));
        spawn_local(async move {
            let res = fetch_text("GET", &url, None)
                .await
                .and_then(|txt| parse_bridge_status(&txt));
            q.borrow_mut().push_back(BridgeReply::Status(res));
        });
    }

    pub(crate) fn spawn_post(
        base: String,
        path: &'static str,
        payload: String,
        ok_label: &'static str,
        q: Rc<RefCell<VecDeque<BridgeReply>>>,
    ) {
        let url = format!("{}{path}", base.trim_end_matches('/'));
        spawn_local(async move {
            let res = fetch_text("POST", &url, Some(payload))
                .await
                .map(|_| ok_label.to_string());
            q.borrow_mut().push_back(BridgeReply::Action(res));
        });
    }

    pub(crate) fn spawn_audit(
        base: String,
        analytic: bool,
        q: Rc<RefCell<VecDeque<BridgeReply>>>,
    ) {
        let url = format!("{}/audit", base.trim_end_matches('/'));
        let body = serde_json::json!({ "analytic": analytic }).to_string();
        spawn_local(async move {
            let res = fetch_text("POST", &url, Some(body))
                .await
                .and_then(|txt| {
                    let v: Value =
                        serde_json::from_str(&txt).map_err(|e| format!("Invalid JSON: {e}"))?;
                    v.get("report")
                        .and_then(parse_audit_value)
                        .ok_or_else(|| "Audit response missing report.".to_string())
                });
            q.borrow_mut().push_back(BridgeReply::Audit(res));
        });
    }
}

#[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
mod native_bridge {
    use super::{
        BridgeReply, parse_audit_value, parse_bridge_health, parse_bridge_status,
    };
    use serde_json::Value;
    use std::collections::VecDeque;
    use std::io::{Read, Write};
    use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, TcpStream};
    use std::sync::{Arc, Mutex};
    use std::thread;
    use std::time::Duration;

    pub(crate) const DEFAULT_TIMEOUT: Duration = Duration::from_secs(15);
    pub(crate) const COLAB_NEW_TIMEOUT: Duration = Duration::from_secs(330);
    pub(crate) const AUDIT_TIMEOUT: Duration = Duration::from_secs(130);
    const CONNECT_TIMEOUT: Duration = Duration::from_secs(5);
    const WRITE_TIMEOUT: Duration = Duration::from_secs(10);
    const MAX_RESPONSE_BYTES: usize = 1_048_576;

    /// Validates that `raw` is an `http://` URL pointing strictly to a loopback host
    /// (`127.0.0.1`, `localhost`, or `[::1]`) with no extra path, query, or fragment.
    pub(crate) fn validate_bridge_url(raw: &str) -> Result<(String, u16, SocketAddr), String> {
        let trimmed = raw.trim().trim_end_matches('/');
        let rest = trimmed
            .strip_prefix("http://")
            .ok_or_else(|| format!("Bridge URL must start with http:// (got `{raw}`)."))?;
        if rest.contains('/') || rest.contains('?') || rest.contains('#') {
            return Err(format!(
                "Bridge URL must not include a path, query, or fragment (got `{raw}`)."
            ));
        }

        let (host_str, port_str) = if let Some(after_open) = rest.strip_prefix('[') {
            let (addr, after_close) = after_open
                .split_once(']')
                .ok_or_else(|| format!("Invalid IPv6 host in bridge URL `{raw}`."))?;
            let port = after_close
                .strip_prefix(':')
                .ok_or_else(|| format!("Missing port in bridge URL `{raw}`."))?;
            (addr, port)
        } else if let Some((h, p)) = rest.rsplit_once(':') {
            (h, p)
        } else {
            (rest, "7799")
        };

        let port: u16 = port_str
            .parse()
            .map_err(|_| format!("Invalid port `{port_str}` in bridge URL `{raw}`."))?;
        if port == 0 {
            return Err("Bridge port must be between 1 and 65535.".to_string());
        }

        let ip = if host_str.eq_ignore_ascii_case("localhost") || host_str == "127.0.0.1" {
            IpAddr::V4(Ipv4Addr::LOCALHOST)
        } else if host_str == "::1" {
            IpAddr::V6(Ipv6Addr::LOCALHOST)
        } else {
            return Err(format!(
                "Bridge URL must target loopback only (127.0.0.1, localhost, or [::1]); got `{host_str}`."
            ));
        };

        let host_header = if ip.is_ipv6() {
            format!("[{host_str}]")
        } else {
            host_str.to_string()
        };
        Ok((host_header, port, SocketAddr::new(ip, port)))
    }

    fn split_http_response(raw: &[u8]) -> Result<(u16, Option<usize>, &[u8]), String> {
        let sep = raw
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .ok_or_else(|| "Malformed HTTP response from training bridge.".to_string())?;
        let head = std::str::from_utf8(&raw[..sep])
            .map_err(|_| "Non-UTF-8 HTTP headers from training bridge.".to_string())?;
        let mut lines = head.lines();
        let status_line = lines
            .next()
            .ok_or_else(|| "Empty HTTP status line from training bridge.".to_string())?;
        let code: u16 = status_line
            .split_whitespace()
            .nth(1)
            .and_then(|tok| tok.parse().ok())
            .ok_or_else(|| format!("Unparseable HTTP status line: `{status_line}`"))?;
        let mut content_length = None;
        for line in lines {
            if let Some((k, v)) = line.split_once(':') {
                if k.trim().eq_ignore_ascii_case("content-length") {
                    content_length = v.trim().parse::<usize>().ok();
                }
            }
        }
        Ok((code, content_length, &raw[sep + 4..]))
    }

    pub(crate) fn fetch_text(
        base: &str,
        method: &str,
        path: &str,
        body: Option<&str>,
        timeout: Duration,
    ) -> Result<String, String> {
        let (host, port, addr) = validate_bridge_url(base)?;
        let body_bytes = body.map(|s| s.as_bytes()).unwrap_or(&[]);

        let mut stream = TcpStream::connect_timeout(&addr, CONNECT_TIMEOUT).map_err(|e| {
            format!(
                "Bridge unreachable at http://{host}:{port} ({e}). Start it with `python3 training/training_bridge.py --port {port}`."
            )
        })?;
        let _ = stream.set_read_timeout(Some(timeout));
        let _ = stream.set_write_timeout(Some(WRITE_TIMEOUT));

        let mut req =
            format!("{method} {path} HTTP/1.1\r\nHost: {host}:{port}\r\nConnection: close\r\n");
        if !body_bytes.is_empty() {
            req.push_str("Content-Type: application/json\r\n");
            req.push_str(&format!("Content-Length: {}\r\n", body_bytes.len()));
        } else if method.eq_ignore_ascii_case("POST") {
            req.push_str("Content-Length: 0\r\n");
        }
        req.push_str("\r\n");

        let mut wire = req.into_bytes();
        wire.extend_from_slice(body_bytes);

        stream
            .write_all(&wire)
            .and_then(|()| stream.flush())
            .map_err(|e| format!("Failed sending request to training bridge: {e}"))?;

        let mut raw = Vec::new();
        stream
            .take(MAX_RESPONSE_BYTES as u64)
            .read_to_end(&mut raw)
            .map_err(|e| format!("Failed reading response from training bridge: {e}"))?;

        let (status_code, content_length, body_slice) = split_http_response(&raw)?;
        let body_slice = match content_length {
            Some(len) if body_slice.len() >= len => &body_slice[..len],
            Some(len) => {
                return Err(format!(
                    "Truncated HTTP response from training bridge (expected {len} bytes, got {}).",
                    body_slice.len()
                ));
            }
            None => body_slice,
        };
        let text = String::from_utf8(body_slice.to_vec())
            .map_err(|_| "Non-UTF-8 response body from training bridge.".to_string())?;

        if !(200..300).contains(&status_code) {
            let err_msg = serde_json::from_str::<Value>(&text)
                .ok()
                .and_then(|v| {
                    v.get("error")
                        .and_then(Value::as_str)
                        .map(ToString::to_string)
                })
                .unwrap_or_else(|| format!("HTTP {status_code}"));
            return Err(format!("Bridge error (HTTP {status_code}): {err_msg}"));
        }
        Ok(text)
    }

    fn push_reply(
        q: &Arc<Mutex<VecDeque<BridgeReply>>>,
        ctx: &egui::Context,
        reply: BridgeReply,
    ) {
        if let Ok(mut guard) = q.lock() {
            guard.push_back(reply);
        }
        ctx.request_repaint();
    }

    pub(crate) fn spawn_health(
        base: String,
        q: Arc<Mutex<VecDeque<BridgeReply>>>,
        ctx: egui::Context,
    ) {
        thread::spawn(move || {
            let res = fetch_text(&base, "GET", "/health", None, DEFAULT_TIMEOUT)
                .and_then(|txt| parse_bridge_health(&txt));
            push_reply(&q, &ctx, BridgeReply::Health(res));
        });
    }

    pub(crate) fn spawn_status(
        base: String,
        q: Arc<Mutex<VecDeque<BridgeReply>>>,
        ctx: egui::Context,
    ) {
        thread::spawn(move || {
            let res = fetch_text(&base, "GET", "/status", None, DEFAULT_TIMEOUT)
                .and_then(|txt| parse_bridge_status(&txt));
            push_reply(&q, &ctx, BridgeReply::Status(res));
        });
    }

    pub(crate) fn spawn_post(
        base: String,
        path: &'static str,
        payload: String,
        ok_label: &'static str,
        timeout: Duration,
        q: Arc<Mutex<VecDeque<BridgeReply>>>,
        ctx: egui::Context,
    ) {
        thread::spawn(move || {
            let res = fetch_text(&base, "POST", path, Some(&payload), timeout)
                .map(|_| ok_label.to_string());
            push_reply(&q, &ctx, BridgeReply::Action(res));
        });
    }

    pub(crate) fn spawn_audit(
        base: String,
        analytic: bool,
        q: Arc<Mutex<VecDeque<BridgeReply>>>,
        ctx: egui::Context,
    ) {
        let body = serde_json::json!({ "analytic": analytic }).to_string();
        thread::spawn(move || {
            let res = fetch_text(&base, "POST", "/audit", Some(&body), AUDIT_TIMEOUT)
                .and_then(|txt| {
                    let v: Value =
                        serde_json::from_str(&txt).map_err(|e| format!("Invalid JSON: {e}"))?;
                    v.get("report")
                        .and_then(parse_audit_value)
                        .ok_or_else(|| "Audit response missing report.".to_string())
                });
            push_reply(&q, &ctx, BridgeReply::Audit(res));
        });
    }
}

impl RockyStudioApp {
    /// Navigates safely to the dedicated `Train` tab while keeping motor authority in `Teach`.
    pub(crate) fn open_train_screen(&mut self) {
        if self.connected
            && self.model.requested_mode == ControlMode::Drive
            && !self.model.is_estop_active()
        {
            self.model.set_authority_mode(ControlMode::Teach);
        }
        self.active_screen = AppScreen::Train;
        self.model.status_message =
            "Training workbench open (robot authority kept safe in Teach).".to_string();
    }

    #[cfg(not(target_os = "android"))]
    fn apply_bridge_reply(&mut self, reply: BridgeReply) {
        self.train.poll_in_flight = false;
        match reply {
            BridgeReply::Health(Ok(h)) => {
                #[cfg(not(target_arch = "wasm32"))]
                {
                    self.train.auto_probe_in_flight = false;
                }
                self.train.conn_state = BridgeConnState::Connected;
                self.train.job_state = h.job_state.clone();
                self.train.health = Some(h);
                self.train.last_error = None;
                self.train.next_poll_at = self.sim_time_sec + 0.3;
            }
            BridgeReply::Health(Err(err)) => {
                #[cfg(not(target_arch = "wasm32"))]
                let silent = {
                    let was_auto = self.train.auto_probe_in_flight;
                    self.train.auto_probe_in_flight = false;
                    was_auto
                };
                #[cfg(target_arch = "wasm32")]
                let silent = false;
                self.train.conn_state = BridgeConnState::Offline;
                self.train.health = None;
                if !silent {
                    self.train.last_error = Some(err);
                }
            }
            BridgeReply::Status(Ok(st)) => {
                self.train.conn_state = BridgeConnState::Connected;
                self.train.job_state = st.job_state;
                self.train.elapsed_s = st.elapsed_s;
                self.train.exit_code = st.exit_code;
                self.train.error_message = st.error_message;
                self.train.active_preset = st.active_preset;
                self.train.active_out_path = st.active_out_path;
                self.train.metrics = st.metrics;
                self.train.logs.clear();
                for ln in st.logs.into_iter().rev().take(MAX_UI_LOGS).rev() {
                    self.train.logs.push_back(ln);
                }
                self.train.audit_running = st.audit_running;
                if let Some(r) = st.audit_report {
                    self.train.audit_report = r;
                }
            }
            BridgeReply::Status(Err(err)) => {
                self.train.conn_state = BridgeConnState::Offline;
                self.train.last_error = Some(err);
            }
            BridgeReply::Action(Ok(msg)) => {
                self.train.notice_text = Some(msg);
                self.train.next_poll_at = self.sim_time_sec + 0.15;
            }
            BridgeReply::Action(Err(err)) => {
                self.train.last_error = Some(err);
            }
            BridgeReply::Audit(Ok(report)) => {
                self.train.audit_running = false;
                self.train.audit_report = report;
                self.train.notice_text = Some("Torque audit updated.".to_string());
            }
            BridgeReply::Audit(Err(err)) => {
                self.train.audit_running = false;
                self.train.last_error = Some(err);
            }
        }
    }

    pub(crate) fn pump_training_bridge(&mut self, ctx: &egui::Context) {
        self.train.last_sim_time = self.sim_time_sec;
        #[cfg(target_arch = "wasm32")]
        {
            let replies: Vec<BridgeReply> =
                self.train.pending_replies.borrow_mut().drain(..).collect();
            for reply in replies {
                self.apply_bridge_reply(reply);
            }

            if self.active_screen == AppScreen::Train
                && self.train.conn_state == BridgeConnState::Connected
                && !self.train.poll_in_flight
                && self.sim_time_sec >= self.train.next_poll_at
            {
                self.train.poll_in_flight = true;
                self.train.next_poll_at = if self.train.job_state == "running" {
                    self.sim_time_sec + 0.75
                } else {
                    self.sim_time_sec + 2.5
                };
                wasm_bridge::spawn_status(
                    self.train.bridge_url.clone(),
                    self.train.pending_replies.clone(),
                );
                ctx.request_repaint_after(std::time::Duration::from_millis(500));
            }
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            let replies: Vec<BridgeReply> = self
                .train
                .pending_replies
                .lock()
                .map(|mut q| q.drain(..).collect())
                .unwrap_or_default();
            for reply in replies {
                self.apply_bridge_reply(reply);
            }

            if self.active_screen == AppScreen::Train
                && self.train.conn_state == BridgeConnState::Offline
                && !self.train.auto_probe_done
                && !self.train.poll_in_flight
            {
                self.train.auto_probe_done = true;
                self.train.auto_probe_in_flight = true;
                self.train.conn_state = BridgeConnState::Connecting;
                self.train.poll_in_flight = true;
                native_bridge::spawn_health(
                    self.train.bridge_url.clone(),
                    self.train.pending_replies.clone(),
                    ctx.clone(),
                );
                ctx.request_repaint_after(std::time::Duration::from_millis(250));
            } else if self.active_screen == AppScreen::Train
                && self.train.conn_state == BridgeConnState::Connected
                && !self.train.poll_in_flight
                && self.sim_time_sec >= self.train.next_poll_at
            {
                self.train.poll_in_flight = true;
                self.train.next_poll_at = if self.train.job_state == "running" {
                    self.sim_time_sec + 0.75
                } else {
                    self.sim_time_sec + 2.5
                };
                native_bridge::spawn_status(
                    self.train.bridge_url.clone(),
                    self.train.pending_replies.clone(),
                    ctx.clone(),
                );
                ctx.request_repaint_after(std::time::Duration::from_millis(500));
            }
        }
        #[cfg(target_os = "android")]
        {
            let _ = ctx;
        }
    }

    fn trigger_bridge_connect(&mut self, ctx: &egui::Context) {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = ctx;
            self.train.conn_state = BridgeConnState::Connecting;
            self.train.last_error = None;
            self.train.poll_in_flight = true;
            wasm_bridge::spawn_health(
                self.train.bridge_url.clone(),
                self.train.pending_replies.clone(),
            );
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            if let Err(err) = native_bridge::validate_bridge_url(&self.train.bridge_url) {
                self.train.conn_state = BridgeConnState::Offline;
                self.train.last_error = Some(err);
                return;
            }
            self.train.auto_probe_done = true;
            self.train.auto_probe_in_flight = false;
            self.train.conn_state = BridgeConnState::Connecting;
            self.train.last_error = None;
            self.train.poll_in_flight = true;
            native_bridge::spawn_health(
                self.train.bridge_url.clone(),
                self.train.pending_replies.clone(),
                ctx.clone(),
            );
        }
        #[cfg(target_os = "android")]
        {
            let _ = ctx;
            self.train.last_error = Some(
                "Run `python3 training/training_bridge.py` and connect from desktop or web UI."
                    .to_string(),
            );
        }
    }

    fn trigger_colab_session_new(&mut self, ctx: &egui::Context) {
        let _payload = json!({
            "session": self.train.config.colab_session.trim(),
            "gpu": self.train.config.colab_accelerator.wire_name(),
        })
        .to_string();
        #[cfg(target_arch = "wasm32")]
        {
            let _ = ctx;
            self.train.last_error = None;
            wasm_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/colab/session/new",
                _payload,
                "Colab session ready.",
                self.train.pending_replies.clone(),
            );
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            self.train.last_error = None;
            native_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/colab/session/new",
                _payload,
                "Colab session ready.",
                native_bridge::COLAB_NEW_TIMEOUT,
                self.train.pending_replies.clone(),
                ctx.clone(),
            );
        }
        #[cfg(target_os = "android")]
        {
            let _ = ctx;
            self.train.notice_text = Some(
                "Connect from desktop or web UI to call POST /colab/session/new on the bridge."
                    .to_string(),
            );
        }
    }

    fn trigger_colab_session_stop(&mut self, target: String, ctx: &egui::Context) {
        let _payload = json!({ "session": target }).to_string();
        #[cfg(target_arch = "wasm32")]
        {
            let _ = ctx;
            self.train.last_error = None;
            wasm_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/colab/session/stop",
                _payload,
                "Colab session stopped.",
                self.train.pending_replies.clone(),
            );
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            self.train.last_error = None;
            native_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/colab/session/stop",
                _payload,
                "Colab session stopped.",
                native_bridge::DEFAULT_TIMEOUT,
                self.train.pending_replies.clone(),
                ctx.clone(),
            );
        }
        #[cfg(target_os = "android")]
        {
            let _ = ctx;
            self.train.notice_text = Some(format!(
                "Connect from desktop or web UI to stop Colab session '{target}'."
            ));
        }
    }

    fn trigger_start_training(&mut self, ctx: &egui::Context) {
        let steps = if self.train.config.use_custom_steps {
            self.train.config.timesteps
        } else {
            self.train.config.preset.default_steps(self.train.config.stage)
        };
        if let Err(err) = validate_train_request(
            &self.train.bridge_url,
            self.train.config.torque_nm,
            steps,
        ) {
            self.train.last_error = Some(err);
            return;
        }
        let mut payload_obj = json!({
            "backend": self.train.config.backend.wire_name(),
            "preset": self.train.config.preset.wire_name(),
            "stage": self.train.config.stage.wire_name(),
            "torque_nm": self.train.config.torque_nm,
            "timesteps": steps,
            "seed": self.train.config.seed,
            "no_dr": !self.train.config.domain_rand,
        });
        if self.train.config.backend == TrainBackend::Colab {
            if let Some(map) = payload_obj.as_object_mut() {
                map.insert(
                    "session".to_string(),
                    json!(self.train.config.colab_session.trim()),
                );
                map.insert(
                    "accelerator".to_string(),
                    json!(self.train.config.colab_accelerator.wire_name()),
                );
            }
        }
        let _payload = payload_obj.to_string();
        #[cfg(target_arch = "wasm32")]
        {
            let _ = ctx;
            self.train.last_error = None;
            self.train.job_state = "running".to_string();
            wasm_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/train/start",
                _payload,
                if self.train.config.backend == TrainBackend::Colab {
                    "Training job launched on Google Colab via bridge."
                } else {
                    "Training job launched on local bridge."
                },
                self.train.pending_replies.clone(),
            );
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            self.train.last_error = None;
            self.train.job_state = "running".to_string();
            native_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/train/start",
                _payload,
                if self.train.config.backend == TrainBackend::Colab {
                    "Training job launched on Google Colab via bridge."
                } else {
                    "Training job launched on local bridge."
                },
                native_bridge::DEFAULT_TIMEOUT,
                self.train.pending_replies.clone(),
                ctx.clone(),
            );
        }
        #[cfg(target_os = "android")]
        {
            let _ = ctx;
            self.train.notice_text =
                Some("Copy the local Fedora CLI command below to launch training.".to_string());
        }
    }

    fn trigger_stop_training(&mut self, ctx: &egui::Context) {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = ctx;
            wasm_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/train/stop",
                "{}".to_string(),
                "Stop signal sent to training job.",
                self.train.pending_replies.clone(),
            );
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            native_bridge::spawn_post(
                self.train.bridge_url.clone(),
                "/train/stop",
                "{}".to_string(),
                "Stop signal sent to training job.",
                native_bridge::DEFAULT_TIMEOUT,
                self.train.pending_replies.clone(),
                ctx.clone(),
            );
        }
        #[cfg(target_os = "android")]
        {
            let _ = ctx;
        }
    }

    fn trigger_bridge_audit(&mut self, ctx: &egui::Context) {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = ctx;
            self.train.audit_running = true;
            self.train.last_error = None;
            wasm_bridge::spawn_audit(
                self.train.bridge_url.clone(),
                false,
                self.train.pending_replies.clone(),
            );
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            self.train.audit_running = true;
            self.train.last_error = None;
            native_bridge::spawn_audit(
                self.train.bridge_url.clone(),
                false,
                self.train.pending_replies.clone(),
                ctx.clone(),
            );
        }
        #[cfg(target_os = "android")]
        {
            let _ = ctx;
            self.train.audit_report = compute_analytic_torque_audit(
                rk_control::HUMANOID_TOTAL_MASS_KG,
                &TORQUE_SWEEP_NM,
            );
            self.train.notice_text = Some("Analytic torque audit refreshed.".to_string());
        }
    }

    pub(crate) fn render_train_screen(&mut self, ui: &mut egui::Ui) {
        let wide = ui.available_width() >= 920.0;
        let pad = if wide { 18.0 } else { 10.0 };
        ScrollArea::vertical()
            .id_salt("train_screen_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Frame::new()
                    .inner_margin(Margin::same(pad as i8))
                    .show(ui, |ui| {
                        ui.spacing_mut().item_spacing.y = 12.0;
                        self.render_train_header(ui);

                        if wide {
                            ui.columns(2, |cols| {
                                cols[0].spacing_mut().item_spacing.y = 12.0;
                                cols[1].spacing_mut().item_spacing.y = 12.0;
                                self.render_train_config_card(&mut cols[0]);
                                self.render_torque_audit_card(&mut cols[0]);
                                self.render_cli_commands_card(&mut cols[0]);

                                self.render_live_progress_card(&mut cols[1]);
                                self.render_runtime_policy_card(&mut cols[1]);
                            });
                        } else {
                            self.render_runtime_policy_card(ui);
                            self.render_train_config_card(ui);
                            self.render_live_progress_card(ui);
                            self.render_torque_audit_card(ui);
                            self.render_cli_commands_card(ui);
                        }
                    });
            });
    }

    fn render_train_header(&mut self, ui: &mut egui::Ui) {
        theme::card_frame().show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                ui.label(
                    RichText::new("TRAINING WORKBENCH")
                        .strong()
                        .size(15.0)
                        .color(theme::ink_primary()),
                );

                let (conn_txt, conn_fg, conn_bg) = match self.train.conn_state {
                    BridgeConnState::Connected => (
                        "BRIDGE CONNECTED",
                        theme::accent_nominal(),
                        theme::accent_nominal_soft(),
                    ),
                    BridgeConnState::Connecting => (
                        "CONNECTING",
                        theme::accent_drive_ink(),
                        theme::accent_drive_soft(),
                    ),
                    BridgeConnState::Offline => (
                        "BRIDGE OFFLINE",
                        theme::ink_secondary(),
                        theme::bg_subtle(),
                    ),
                };
                egui::Frame::new()
                    .fill(conn_bg)
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(8, 3))
                    .show(ui, |ui| {
                        ui.label(RichText::new(conn_txt).monospace().strong().size(11.0).color(conn_fg));
                    });

                let (job_txt, job_col) = match self.train.job_state.as_str() {
                    "running" => ("RUNNING", theme::accent_drive()),
                    "succeeded" => ("DONE", theme::accent_nominal()),
                    "failed" => ("FAILED", theme::accent_danger()),
                    "stopped" => ("STOPPED", theme::ink_secondary()),
                    _ => ("IDLE", theme::ink_muted()),
                };
                ui.label(
                    RichText::new(format!("JOB: {job_txt}"))
                        .monospace()
                        .strong()
                        .size(11.5)
                        .color(job_col),
                );

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let btn_lbl = if self.train.conn_state == BridgeConnState::Connected {
                        "Refresh"
                    } else {
                        "Connect Bridge"
                    };
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new(btn_lbl).strong().size(12.0).color(Color32::WHITE),
                            )
                            .fill(theme::accent_combo())
                            .stroke(Stroke::NONE)
                            .corner_radius(CornerRadius::same(6))
                            .min_size(Vec2::new(112.0, 28.0)),
                        )
                        .clicked()
                    {
                        self.trigger_bridge_connect(ui.ctx());
                    }
                    ui.add(
                        egui::TextEdit::singleline(&mut self.train.bridge_url)
                            .desired_width(205.0)
                            .font(egui::TextStyle::Monospace),
                    );
                });
            });

            ui.add_space(4.0);
            if let Some(h) = &self.train.health {
                let gpu_txt = match &h.gpu {
                    Some(g) => format!(
                        "{} · {} MB VRAM · Driver {}",
                        g.name, g.vram_mb, g.driver_version
                    ),
                    None => "No NVIDIA GPU detected (CPU fallback)".to_string(),
                };
                let jax_txt = if !h.jax_installed {
                    "JAX not installed".to_string()
                } else {
                    match h.jax_backend.as_deref() {
                        Some("gpu") => "CUDA OK".to_string(),
                        Some(other) => format!("JAX: {other}"),
                        None => "JAX unknown".to_string(),
                    }
                };
                ui.label(
                    RichText::new(format!(
                        "{}  ·  {}  ·  {}  ·  Recommended: {}",
                        h.os, gpu_txt, jax_txt, h.recommended_preset
                    ))
                    .monospace()
                    .size(11.5)
                    .color(theme::ink_secondary()),
                );
            } else {
                theme::muted_caption(
                    ui,
                    "Offline mode active: live analytic torque audit, presets, CLI commands, and runtime policy gate work without a bridge. Run `training/training_bridge.py` on Fedora for live GPU launch & charts.",
                );
            }

            if self.mcp.follow_agent {
                if let Some(action) = &self.mcp.last_agent_action {
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!("Following agent: {action}"))
                            .monospace()
                            .size(11.0)
                            .color(theme::accent_combo()),
                    );
                }
            }
            if let Some(err) = &self.train.last_error {
                ui.add_space(4.0);
                ui.label(
                    RichText::new(err)
                        .monospace()
                        .size(11.5)
                        .color(theme::accent_danger()),
                );
            } else if let Some(msg) = &self.train.notice_text {
                ui.add_space(4.0);
                ui.label(
                    RichText::new(msg)
                        .size(11.5)
                        .color(theme::accent_nominal()),
                );
            }
        });
    }

    fn render_train_config_card(&mut self, ui: &mut egui::Ui) {
        let mut colab_new_clicked = false;
        let mut colab_stop_target: Option<String> = None;
        let colab_status = self.train.health.as_ref().and_then(|h| h.colab.clone());
        let bridge_ok = self.train.conn_state == BridgeConnState::Connected;

        theme::card_frame().show(ui, |ui| {
            theme::section_heading(ui, "Run Configuration & Hardware Presets");
            ui.add_space(6.0);

            ui.horizontal(|ui| {
                ui.label(RichText::new("Execution Backend").size(12.0).color(theme::ink_secondary()));
                for backend in TrainBackend::ALL {
                    let active = self.train.config.backend == backend;
                    if ui
                        .add(theme::segmented_button(
                            backend.label(),
                            active,
                            theme::accent_combo(),
                            Vec2::new(76.0, 26.0),
                        ))
                        .clicked()
                    {
                        self.train.config.backend = backend;
                    }
                }
            });

            if self.train.config.backend == TrainBackend::Colab {
                ui.add_space(6.0);
                egui::Frame::new()
                    .fill(theme::bg_subtle())
                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::same(8))
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Session").size(11.5).color(theme::ink_secondary()));
                            ui.add(
                                egui::TextEdit::singleline(&mut self.train.config.colab_session)
                                    .desired_width(120.0)
                                    .font(egui::TextStyle::Monospace),
                            );
                            ui.label(RichText::new("GPU").size(11.5).color(theme::ink_secondary()));
                            for accel in ColabAccelerator::ALL {
                                let sel = self.train.config.colab_accelerator == accel;
                                if ui
                                    .add(theme::segmented_button(
                                        accel.wire_name(),
                                        sel,
                                        theme::accent_combo(),
                                        Vec2::new(48.0, 24.0),
                                    ))
                                    .clicked()
                                {
                                    self.train.config.colab_accelerator = accel;
                                }
                            }
                        });

                        ui.add_space(4.0);
                        if let Some(cs) = &colab_status {
                            if !cs.available {
                                ui.label(
                                    RichText::new("Colab CLI not found on PATH.")
                                        .monospace()
                                        .size(11.0)
                                        .color(theme::accent_danger()),
                                );
                            } else if !cs.authenticated {
                                ui.label(
                                    RichText::new(
                                        cs.error
                                            .as_deref()
                                            .unwrap_or("Not authenticated. Run `colab whoami`."),
                                    )
                                    .monospace()
                                    .size(11.0)
                                    .color(theme::accent_drive()),
                                );
                            } else {
                                let email = cs.auth_email.as_deref().unwrap_or("authenticated");
                                let usage_txt = cs
                                    .usage
                                    .as_ref()
                                    .map(|u| {
                                        format!(" · {:.2} CU · {:.2}/hr", u.balance, u.rate_per_hr)
                                    })
                                    .unwrap_or_default();
                                ui.label(
                                    RichText::new(format!("Colab: {email}{usage_txt}"))
                                        .monospace()
                                        .size(11.0)
                                        .color(theme::accent_nominal()),
                                );
                            }

                            for s in &cs.sessions {
                                let label = if s.orphaned {
                                    format!("ORPHAN [?] {} ({})", s.endpoint, s.hardware)
                                } else {
                                    format!(
                                        "{} · {} ({})",
                                        s.name.as_deref().unwrap_or("?"),
                                        s.endpoint,
                                        s.hardware
                                    )
                                };
                                let col = if s.orphaned {
                                    theme::accent_drive()
                                } else {
                                    theme::ink_secondary()
                                };
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(label).monospace().size(11.0).color(col));
                                    let stop_id = if s.orphaned {
                                        s.endpoint.clone()
                                    } else {
                                        s.name.clone().unwrap_or_else(|| s.endpoint.clone())
                                    };
                                    if !stop_id.is_empty()
                                        && ui
                                            .add_enabled(
                                                bridge_ok,
                                                egui::Button::new(RichText::new("Stop").size(10.5))
                                                    .corner_radius(CornerRadius::same(4)),
                                            )
                                            .clicked()
                                    {
                                        colab_stop_target = Some(stop_id);
                                    }
                                });
                            }
                        } else if bridge_ok {
                            theme::muted_caption(
                                ui,
                                "Bridge did not report Colab status (older bridge?).",
                            );
                        } else {
                            theme::muted_caption(
                                ui,
                                "Connect bridge to inspect Colab auth, sessions, and compute units.",
                            );
                        }

                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            if ui
                                .add_enabled(
                                    bridge_ok,
                                    egui::Button::new(RichText::new("Start Session").size(11.5))
                                        .corner_radius(CornerRadius::same(5)),
                                )
                                .clicked()
                            {
                                colab_new_clicked = true;
                            }
                            if ui
                                .add_enabled(
                                    bridge_ok,
                                    egui::Button::new(RichText::new("Stop Session").size(11.5))
                                        .corner_radius(CornerRadius::same(5)),
                                )
                                .clicked()
                            {
                                colab_stop_target =
                                    Some(self.train.config.colab_session.trim().to_string());
                            }
                        });
                    });
            }

            ui.add_space(6.0);
            ui.label(RichText::new("Hardware Preset").size(12.0).color(theme::ink_secondary()));
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
                for preset in TrainPreset::ALL {
                    let active = self.train.config.preset == preset;
                    if ui
                        .add(theme::segmented_button(
                            preset.label(),
                            active,
                            theme::accent_combo(),
                            Vec2::new(76.0, 28.0),
                        ))
                        .clicked()
                    {
                        self.train.config.preset = preset;
                        if !self.train.config.use_custom_steps {
                            self.train.config.timesteps =
                                preset.default_steps(self.train.config.stage);
                        }
                    }
                }
            });
            theme::muted_caption(ui, self.train.config.preset.detail());

            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Milestone Stage").size(12.0).color(theme::ink_secondary()));
                for stage in [TrainStage::Supine, TrainStage::Mixed] {
                    let active = self.train.config.stage == stage;
                    if ui
                        .add(theme::segmented_button(
                            stage.label(),
                            active,
                            theme::accent_combo(),
                            Vec2::new(112.0, 28.0),
                        ))
                        .clicked()
                    {
                        self.train.config.stage = stage;
                        if !self.train.config.use_custom_steps {
                            self.train.config.timesteps =
                                self.train.config.preset.default_steps(stage);
                        }
                    }
                }
            });

            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Torque Cap").size(12.0).color(theme::ink_secondary()));
                for cap in TORQUE_SWEEP_NM {
                    let sel = (self.train.config.torque_nm - cap).abs() < 0.01;
                    if ui
                        .add(theme::segmented_button(
                            &format!("{cap:.2} N·m"),
                            sel,
                            theme::accent_combo(),
                            Vec2::new(76.0, 28.0),
                        ))
                        .clicked()
                    {
                        self.train.config.torque_nm = cap;
                    }
                }
            });
            ui.add(
                egui::Slider::new(&mut self.train.config.torque_nm, 0.15..=2.00)
                    .suffix(" N·m")
                    .step_by(0.05),
            );

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.train.config.use_custom_steps, "Custom steps");
                let mut steps_val = if self.train.config.use_custom_steps {
                    self.train.config.timesteps
                } else {
                    self.train.config.preset.default_steps(self.train.config.stage)
                };
                ui.add_enabled(
                    self.train.config.use_custom_steps,
                    egui::DragValue::new(&mut steps_val)
                        .range(100..=100_000_000)
                        .speed(100_000.0),
                );
                if self.train.config.use_custom_steps {
                    self.train.config.timesteps = steps_val;
                }
                ui.separator();
                ui.label(RichText::new("Seed").size(12.0).color(theme::ink_secondary()));
                ui.add(egui::DragValue::new(&mut self.train.config.seed).range(0..=999_999));
            });

            ui.checkbox(
                &mut self.train.config.domain_rand,
                "Domain randomization (IMU noise + upright shoves in Stage B)",
            );

            let effective_steps = if self.train.config.use_custom_steps {
                self.train.config.timesteps
            } else {
                self.train.config.preset.default_steps(self.train.config.stage)
            };
            let validation = validate_train_request(
                &self.train.bridge_url,
                self.train.config.torque_nm,
                effective_steps,
            );
            if let Err(msg) = &validation {
                ui.label(RichText::new(msg).size(11.5).color(theme::accent_danger()));
            }

            let scope_tag = if self.train.config.backend == TrainBackend::Colab
                || self.train.config.preset.is_cloud()
            {
                "training/checkpoints/cloud/"
            } else {
                "training/checkpoints/local/"
            };
            ui.label(
                RichText::new(format!("Output scope: {scope_tag} (local and cloud stay independent)"))
                    .monospace()
                    .size(11.0)
                    .color(theme::ink_muted()),
            );

            ui.add_space(8.0);
            let is_running = self.train.job_state == "running";
            let bridge_ok = self.train.conn_state == BridgeConnState::Connected;
            ui.horizontal(|ui| {
                let start_enabled = bridge_ok && !is_running && validation.is_ok();
                if ui
                    .add_enabled(
                        start_enabled,
                        egui::Button::new(
                            RichText::new("Start Training")
                                .strong()
                                .size(12.5)
                                .color(Color32::WHITE),
                        )
                        .fill(if start_enabled {
                            theme::accent_combo()
                        } else {
                            theme::bg_recessed()
                        })
                        .stroke(Stroke::NONE)
                        .corner_radius(CornerRadius::same(7))
                        .min_size(Vec2::new(132.0, 34.0)),
                    )
                    .clicked()
                {
                    self.trigger_start_training(ui.ctx());
                }

                let stop_enabled = bridge_ok && is_running;
                if ui
                    .add_enabled(
                        stop_enabled,
                        egui::Button::new(
                            RichText::new("Stop").strong().size(12.5).color(if stop_enabled {
                                Color32::WHITE
                            } else {
                                theme::ink_muted()
                            }),
                        )
                        .fill(if stop_enabled {
                            theme::accent_danger()
                        } else {
                            theme::bg_subtle()
                        })
                        .stroke(Stroke::new(1.0, theme::border_hairline()))
                        .corner_radius(CornerRadius::same(7))
                        .min_size(Vec2::new(82.0, 34.0)),
                    )
                    .clicked()
                {
                    self.trigger_stop_training(ui.ctx());
                }
            });
            if !bridge_ok {
                theme::muted_caption(
                    ui,
                    "Connect the local Fedora bridge above to start/stop runs directly from this screen.",
                );
            }
        });
        if colab_new_clicked {
            self.trigger_colab_session_new(ui.ctx());
        }
        if let Some(target) = colab_stop_target {
            self.trigger_colab_session_stop(target, ui.ctx());
        }
    }

    fn render_torque_audit_card(&mut self, ui: &mut egui::Ui) {
        theme::card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                theme::section_heading(ui, "Torque Feasibility Audit");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let btn_lbl = if self.train.audit_running {
                        "Auditing..."
                    } else if self.train.conn_state == BridgeConnState::Connected {
                        "Run MuJoCo Audit"
                    } else {
                        "Recompute"
                    };
                    if ui
                        .add_enabled(
                            !self.train.audit_running,
                            egui::Button::new(RichText::new(btn_lbl).size(11.5))
                                .corner_radius(CornerRadius::same(6)),
                        )
                        .clicked()
                    {
                        self.trigger_bridge_audit(ui.ctx());
                    }
                    ui.label(
                        RichText::new(format!(
                            "{} · {:.3} kg ({:.2} N)",
                            self.train.audit_report.mode.to_uppercase(),
                            self.train.audit_report.mass_kg,
                            self.train.audit_report.weight_n
                        ))
                        .monospace()
                        .size(11.0)
                        .color(theme::ink_muted()),
                    );
                });
            });
            ui.add_space(6.0);

            if !self.train.audit_report.cases.is_empty() {
                for c in &self.train.audit_report.cases {
                    let ok = c.required_nm <= self.train.config.torque_nm;
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(&c.label).size(11.5).color(theme::ink_secondary()));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                RichText::new(format!("{:.3} N·m", c.required_nm))
                                    .monospace()
                                    .strong()
                                    .size(11.5)
                                    .color(if ok {
                                        theme::accent_nominal()
                                    } else {
                                        theme::accent_danger()
                                    }),
                            );
                        });
                    });
                }
                ui.add_space(6.0);
                ui.separator();
                ui.add_space(4.0);
            }

            for row in &self.train.audit_report.sweep {
                let selected = (self.train.config.torque_nm - row.cap_nm).abs() < 0.03;
                let col = match row.status.as_str() {
                    "PASS" => theme::accent_nominal(),
                    "MARGINAL" => theme::accent_drive(),
                    _ => theme::accent_danger(),
                };
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!(
                            "{}{:.2} N·m",
                            if selected { "> " } else { "  " },
                            row.cap_nm
                        ))
                        .monospace()
                        .strong()
                        .size(12.0)
                        .color(if selected {
                            theme::ink_primary()
                        } else {
                            theme::ink_secondary()
                        }),
                    );
                    if row.total_cases > 0 {
                        ui.label(
                            RichText::new(format!(
                                "{}/{} · {:.2}x",
                                row.cases_covered, row.total_cases, row.safety_factor
                            ))
                            .monospace()
                            .size(11.5)
                            .color(theme::ink_muted()),
                        );
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(&row.status)
                                .monospace()
                                .strong()
                                .size(11.5)
                                .color(col),
                        );
                    });
                });
            }
        });
    }

    fn render_cli_commands_card(&mut self, ui: &mut egui::Ui) {
        theme::card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                theme::section_heading(ui, "Launch Commands");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let copied = self.sim_time_sec < self.train.copied_notice_until;
                    let cmd = build_cli_command(&self.train.config, self.train.cli_tab);
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new(if copied { "Copied" } else { "Copy" }).size(11.5),
                            )
                            .corner_radius(CornerRadius::same(6)),
                        )
                        .clicked()
                    {
                        ui.ctx().copy_text(cmd);
                        self.train.copied_notice_until = self.sim_time_sec + 2.0;
                    }
                });
            });
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                for (tab, lbl) in [
                    (CliSnippetTab::LocalFedora, "Local Fedora"),
                    (CliSnippetTab::CloudGpu, "Cloud GPU"),
                    (CliSnippetTab::StartBridge, "Start Bridge"),
                ] {
                    if ui
                        .add(theme::segmented_button(
                            lbl,
                            self.train.cli_tab == tab,
                            theme::accent_combo(),
                            Vec2::new(92.0, 26.0),
                        ))
                        .clicked()
                    {
                        self.train.cli_tab = tab;
                    }
                }
            });
            ui.add_space(6.0);
            let mut cmd_text = build_cli_command(&self.train.config, self.train.cli_tab);
            egui::Frame::new()
                .fill(theme::bg_code())
                .stroke(Stroke::new(1.0, theme::border_hairline()))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::same(8))
                .show(ui, |ui| {
                    ui.add(
                        egui::TextEdit::multiline(&mut cmd_text)
                            .font(egui::TextStyle::Monospace)
                            .desired_rows(3)
                            .desired_width(f32::INFINITY)
                            .interactive(true),
                    );
                });
        });
    }

    fn render_live_progress_card(&mut self, ui: &mut egui::Ui) {
        theme::card_frame().show(ui, |ui| {
            theme::section_heading(ui, "Live Training Progress");
            ui.add_space(6.0);

            let latest = self.train.metrics.last();
            let step_str = latest
                .map(|m| format!("{}", m.step))
                .unwrap_or_else(|| "0".to_string());
            let reward_str = latest
                .map(|m| format!("{:.2}", m.reward))
                .unwrap_or_else(|| "--".to_string());
            let succ_str = latest
                .map(|m| format!("{:.1}%", m.success * 100.0))
                .unwrap_or_else(|| "--".to_string());
            let sps_str = latest
                .map(|m| format!("{:.0}", m.steps_per_sec))
                .unwrap_or_else(|| "--".to_string());
            let elapsed_str = format!("{:.0}s", self.train.elapsed_s);

            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 18.0;
                for (lbl, val) in [
                    ("STEP", step_str),
                    ("REWARD", reward_str),
                    ("SUCCESS", succ_str),
                    ("STEPS/S", sps_str),
                    ("ELAPSED", elapsed_str),
                ] {
                    ui.vertical(|ui| {
                        ui.label(RichText::new(lbl).size(10.0).color(theme::ink_muted()));
                        ui.label(
                            RichText::new(val)
                                .monospace()
                                .strong()
                                .size(15.0)
                                .color(theme::ink_primary()),
                        );
                    });
                }
            });

            if let Some(p) = &self.train.active_out_path {
                ui.add_space(4.0);
                ui.label(
                    RichText::new(format!("Target checkpoint: {p}"))
                        .monospace()
                        .size(11.0)
                        .color(theme::ink_muted()),
                );
            }
            if let Some(err) = &self.train.error_message {
                ui.add_space(4.0);
                ui.label(
                    RichText::new(format!("Last error: {err}"))
                        .monospace()
                        .size(11.5)
                        .color(theme::accent_danger()),
                );
            }

            ui.add_space(8.0);
            let reward_pts: PlotPoints<'_> = self
                .train
                .metrics
                .iter()
                .map(|m| [m.step as f64, m.reward as f64])
                .collect();
            Plot::new("train_reward_plot")
                .height(130.0)
                .show_axes([true, true])
                .allow_drag(false)
                .allow_zoom(false)
                .y_axis_label("Reward")
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("Reward", reward_pts)
                            .color(theme::accent_combo())
                            .width(2.0),
                    );
                });

            ui.add_space(6.0);
            let succ_pts: PlotPoints<'_> = self
                .train
                .metrics
                .iter()
                .map(|m| [m.step as f64, (m.success * 100.0) as f64])
                .collect();
            Plot::new("train_success_plot")
                .height(115.0)
                .include_y(0.0)
                .include_y(100.0)
                .show_axes([true, true])
                .allow_drag(false)
                .allow_zoom(false)
                .y_axis_label("Success %")
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("Success %", succ_pts)
                            .color(theme::accent_nominal())
                            .width(2.0),
                    );
                });

            ui.add_space(8.0);
            ui.label(RichText::new("Console Log Tail").size(12.0).color(theme::ink_secondary()));
            egui::Frame::new()
                .fill(theme::bg_code())
                .stroke(Stroke::new(1.0, theme::border_hairline()))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::same(8))
                .show(ui, |ui| {
                    ScrollArea::vertical()
                        .id_salt("train_log_tail")
                        .max_height(155.0)
                        .stick_to_bottom(self.mcp.follow_agent)
                        .show(ui, |ui| {
                            if self.train.logs.is_empty() {
                                ui.label(
                                    RichText::new("No logs yet. Start a training run via the bridge to stream progress here.")
                                        .monospace()
                                        .size(11.0)
                                        .color(theme::ink_muted()),
                                );
                            } else {
                                for line in &self.train.logs {
                                    ui.label(
                                        RichText::new(line)
                                            .monospace()
                                            .size(11.0)
                                            .color(theme::ink_primary()),
                                    );
                                }
                            }
                        });
                });
        });
    }

    fn render_runtime_policy_card(&mut self, ui: &mut egui::Ui) {
        theme::card_frame().show(ui, |ui| {
            theme::section_heading(ui, "Runtime Residual Policy Gate");
            ui.add_space(6.0);

            match self.transport.residual_policy_status() {
                Some((hybrid_on, has_weights, checksum)) => {
                    ui.horizontal(|ui| {
                        let base_btn = theme::segmented_button(
                            "Baseline Only",
                            !hybrid_on,
                            theme::accent_primary(),
                            Vec2::new(114.0, 30.0),
                        );
                        if ui.add(base_btn).clicked() && hybrid_on {
                            self.transport.set_residual_policy_hybrid(false);
                        }
                        let hyb_btn = theme::segmented_button(
                            "Hybrid Residual",
                            hybrid_on,
                            theme::accent_combo(),
                            Vec2::new(124.0, 30.0),
                        );
                        if ui.add(hyb_btn).clicked() && !hybrid_on {
                            self.transport.set_residual_policy_hybrid(true);
                        }
                    });
                    ui.add_space(6.0);
                    let (w_txt, w_col) = if has_weights {
                        let csum = checksum
                            .map(|c| format!("0x{c:08x}"))
                            .unwrap_or_else(|| "verified".to_string());
                        (
                            format!("WEIGHTS: LOADED (checksum {csum})"),
                            theme::accent_nominal(),
                        )
                    } else {
                        (
                            "WEIGHTS: NOT LOADED (safe baseline fallback)".to_string(),
                            theme::accent_drive(),
                        )
                    };
                    ui.label(RichText::new(w_txt).monospace().strong().size(11.5).color(w_col));
                    theme::muted_caption(
                        ui,
                        if has_weights {
                            "Hybrid Residual runs at 50 Hz over the 200 Hz kernel loop, clamped to ±0.35 rad stand-up / ±0.15 rad hold upstream of all safety limits."
                        } else {
                            "No trained weights are compiled in yet. Even when Hybrid Residual is selected, the control kernel stays a safe no-op until you export a real checkpoint."
                        },
                    );
                }
                None => {
                    ui.label(
                        RichText::new("TRANSPORT: NO LOCAL POLICY STATUS")
                            .monospace()
                            .size(11.5)
                            .color(theme::ink_muted()),
                    );
                    theme::muted_caption(
                        ui,
                        "Connect to the built-in Simulator transport to inspect or toggle the live residual policy gate.",
                    );
                }
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analytic_audit_matches_python_script_numbers() {
        let report = compute_analytic_torque_audit(1.393087, &TORQUE_SWEEP_NM);
        assert_eq!(report.mode, "analytic");
        assert_eq!(report.cases.len(), 5);
        assert_eq!(report.sweep.len(), 4);
        assert_eq!(report.sweep[0].cases_covered, 0);
        assert_eq!(report.sweep[0].status, "UNDER-TORQUED");
        assert_eq!(report.sweep[1].cases_covered, 3);
        assert_eq!(report.sweep[1].status, "MARGINAL");
        assert_eq!(report.sweep[2].cases_covered, 5);
        assert_eq!(report.sweep[2].status, "PASS");
        assert_eq!(report.sweep[3].status, "PASS");
    }

    #[test]
    fn progress_line_parser_matches_trainer_output() {
        let line = "step=  2048000 | reward=  182.45 | success=0.812 |    34210 steps/s";
        let pt = parse_progress_line(line).expect("should parse progress line");
        assert_eq!(pt.step, 2_048_000);
        assert!((pt.reward - 182.45).abs() < 1e-3);
        assert!((pt.success - 0.812).abs() < 1e-3);
        assert!((pt.steps_per_sec - 34210.0).abs() < 1e-1);
    }

    #[test]
    fn bridge_json_parsers_and_validation_work() {
        assert!(validate_train_request("http://127.0.0.1:7799", 0.90, 100_000).is_ok());
        assert!(validate_train_request("ftp://bad", 0.90, 100_000).is_err());
        assert!(validate_train_request("http://127.0.0.1:7799", 99.0, 100_000).is_err());
        assert!(validate_train_request("http://127.0.0.1:7799", 0.90, 10).is_err());

        let health = parse_bridge_health(
            r#"{"os":"Fedora Linux 41","is_fedora":true,"python":"3.12.7","gpu":{"name":"RTX 3050","vram_mb":6144,"driver_version":"560.35"},"recommended_preset":"local-3050-8gb","jax":{"installed":true,"backend":"gpu"},"job_state":"idle"}"#,
        )
        .expect("health json");
        assert!(health.is_fedora);
        assert_eq!(health.gpu.unwrap().vram_mb, 6144);
        assert_eq!(health.jax_backend.as_deref(), Some("gpu"));
        assert!(health.colab.is_none());

        let health_with_colab = parse_bridge_health(
            r#"{"os":"Fedora Linux 41","is_fedora":true,"python":"3.12.7","gpu":null,"recommended_preset":"cloud-t4","jax":{"installed":false,"backend":null},"job_state":"idle","colab":{"available":true,"authenticated":true,"auth_email":"alice@example.com","sessions":[{"name":"rocky-train","endpoint":"gpu-t4-s-abc","hardware":"T4","variant":"GPU","orphaned":false},{"name":null,"endpoint":"gpu-t4-s-orph","hardware":"T4","variant":"GPU","orphaned":true}],"usage":{"balance":12.5,"rate_per_hr":1.32,"active_assignments":2},"allowed_accelerators":["T4","L4","G4","H100","A100"],"default_session":"rocky-train","error":null}}"#,
        )
        .expect("health json with colab");
        let cs = health_with_colab.colab.expect("colab status present");
        assert!(cs.available);
        assert!(cs.authenticated);
        assert_eq!(cs.auth_email.as_deref(), Some("alice@example.com"));
        assert_eq!(cs.sessions.len(), 2);
        assert!(!cs.sessions[0].orphaned);
        assert!(cs.sessions[1].orphaned);
        assert_eq!(cs.sessions[1].endpoint, "gpu-t4-s-orph");
        assert_eq!(cs.usage.as_ref().map(|u| u.active_assignments), Some(2));

        let st = parse_bridge_status(
            r#"{"job_state":"running","elapsed_s":12.5,"metrics":[{"step":1000,"reward":15.2,"success":0.25,"steps_per_sec":800.0,"elapsed_s":12.5}],"logs":["ok"],"audit_running":false}"#,
        )
        .expect("status json");
        assert_eq!(st.job_state, "running");
        assert_eq!(st.metrics.len(), 1);
        assert_eq!(st.logs, vec!["ok".to_string()]);
    }

    #[test]
    fn cli_builder_uses_matching_local_and_cloud_scopes() {
        let mut cfg = TrainConfigForm::default();
        cfg.preset = TrainPreset::Local3050_4Gb;
        let local_cmd = build_cli_command(&cfg, CliSnippetTab::LocalFedora);
        assert!(local_cmd.contains("--preset local-3050-4gb"));
        cfg.preset = TrainPreset::CloudA100;
        let cloud_cmd = build_cli_command(&cfg, CliSnippetTab::CloudGpu);
        assert!(cloud_cmd.contains("--preset cloud-a100"));
    }

    #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
    #[test]
    fn native_bridge_validates_loopback_and_handles_http() {
        use std::io::{Read, Write};
        use std::net::TcpListener;
        use std::thread;

        assert!(native_bridge::validate_bridge_url("http://127.0.0.1:7799").is_ok());
        assert!(native_bridge::validate_bridge_url("http://localhost:7799/").is_ok());
        assert!(native_bridge::validate_bridge_url("http://[::1]:7799").is_ok());
        assert!(native_bridge::validate_bridge_url("https://127.0.0.1:7799").is_err());
        assert!(native_bridge::validate_bridge_url("http://example.com:7799").is_err());
        assert!(native_bridge::validate_bridge_url("http://127.0.0.1:7799/extra").is_err());
        assert!(native_bridge::validate_bridge_url("http://127.0.0.1:0").is_err());

        let listener = TcpListener::bind("127.0.0.1:0").expect("bind mock bridge");
        let port = listener.local_addr().expect("local addr").port();
        let handle = thread::spawn(move || {
            for idx in 0..3 {
                let (mut sock, _) = listener.accept().expect("accept");
                let mut buf = [0u8; 2048];
                let n = sock.read(&mut buf).expect("read");
                let req = String::from_utf8_lossy(&buf[..n]);
                let (status, body) = match idx {
                    0 => {
                        assert!(req.starts_with("GET /health HTTP/1.1"), "{req}");
                        (
                            "200 OK",
                            r#"{"os":"Linux","is_fedora":true,"python":"3.12","gpu":null,"recommended_preset":"auto","jax":{"installed":false,"backend":null},"job_state":"idle"}"#,
                        )
                    }
                    1 => {
                        assert!(req.starts_with("POST /train/start HTTP/1.1"), "{req}");
                        assert!(req.contains(r#""backend":"colab""#), "{req}");
                        ("202 Accepted", r#"{"ok":true}"#)
                    }
                    _ => (
                        "409 Conflict",
                        r#"{"error":"A training job is already running."}"#,
                    ),
                };
                let resp = format!(
                    "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                );
                sock.write_all(resp.as_bytes()).expect("write");
            }
        });

        let url = format!("http://127.0.0.1:{port}");
        let h_txt =
            native_bridge::fetch_text(&url, "GET", "/health", None, native_bridge::DEFAULT_TIMEOUT)
                .expect("health ok");
        let h = parse_bridge_health(&h_txt).expect("parse health");
        assert_eq!(h.job_state, "idle");

        let start = native_bridge::fetch_text(
            &url,
            "POST",
            "/train/start",
            Some(r#"{"backend":"colab"}"#),
            native_bridge::DEFAULT_TIMEOUT,
        )
        .expect("start accepted");
        assert!(start.contains("true"));

        let err = native_bridge::fetch_text(
            &url,
            "POST",
            "/train/start",
            Some("{}"),
            native_bridge::DEFAULT_TIMEOUT,
        )
        .expect_err("conflict should error");
        assert!(err.contains("409") && err.contains("already running"), "{err}");

        handle.join().expect("join mock server");
    }
}
