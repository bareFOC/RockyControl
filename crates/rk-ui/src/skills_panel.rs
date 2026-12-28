//! Compact onboard Skills panel for UVC <-> RL (`.rkskill`) switching.
//!
//! Displays live [`rk_proto::SkillTelemetry`] reported by the MCU/simulator,
//! queues [`ConfigCmd::SelectSkill`] and chunked `SkillUpload*` commands via
//! `rk_link::skill_upload::SkillUploadPlan` (with strict `Teach`-mode guard),
//! and provides quick-pick chips for existing `.rkskill` files on desktop.

use egui::{Color32, CornerRadius, Margin, RichText, Stroke, Vec2};
use rk_proto::{
    ConfigCmd, ControlMode, MAX_SKILL_SLOTS, SKILL_SLOT_BASELINE, SkillFaultCode,
};

use crate::{RockyStudioApp, theme};

const DEFAULT_SKILL_PATH: &str = "training/rkskill_mlp_fixture.rkskill";

/// UI-local state for the Skills switching & upload panel.
#[derive(Clone, Debug)]
pub(crate) struct SkillsUiState {
    pub selected_slot: u8,
    pub blend_ms: u16,
    pub skill_path: String,
    pub upload_status: Option<(bool, String)>,
}

impl Default for SkillsUiState {
    fn default() -> Self {
        Self {
            selected_slot: 0,
            blend_ms: 150,
            skill_path: DEFAULT_SKILL_PATH.to_string(),
            upload_status: None,
        }
    }
}

fn slot_label(slot: u8) -> String {
    if slot == SKILL_SLOT_BASELINE {
        "UVC (Classical)".to_string()
    } else {
        format!("Slot {slot}")
    }
}

fn fault_badge_style(code: SkillFaultCode) -> (&'static str, Color32, Color32) {
    match code {
        SkillFaultCode::None => ("OK", theme::accent_nominal(), theme::accent_nominal_soft()),
        SkillFaultCode::InvalidHeader => (
            "InvalidHeader",
            theme::accent_danger_ink(),
            theme::accent_danger_soft(),
        ),
        SkillFaultCode::BadCrc => (
            "BadCrc",
            theme::accent_danger_ink(),
            theme::accent_danger_soft(),
        ),
        SkillFaultCode::UnsupportedArch => (
            "UnsupportedArch",
            theme::accent_danger_ink(),
            theme::accent_danger_soft(),
        ),
        SkillFaultCode::DimOverflow => (
            "DimOverflow",
            theme::accent_danger_ink(),
            theme::accent_danger_soft(),
        ),
        SkillFaultCode::NonFiniteOutput => (
            "NonFiniteOutput",
            theme::accent_danger_ink(),
            theme::accent_danger_soft(),
        ),
        SkillFaultCode::SlotEmpty => (
            "SlotEmpty",
            theme::accent_drive_ink(),
            theme::accent_drive_soft(),
        ),
        SkillFaultCode::UploadRejectedDriveMode => (
            "RejectedDriveMode",
            theme::accent_drive_ink(),
            theme::accent_drive_soft(),
        ),
        SkillFaultCode::FlashIoError => (
            "FlashIoError",
            theme::accent_danger_ink(),
            theme::accent_danger_soft(),
        ),
    }
}

#[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
fn discover_rkskill_files() -> Vec<(String, String)> {
    let mut out = Vec::new();
    for dir in ["training", "training/checkpoints/cloud"] {
        if let Ok(entries) = std::fs::read_dir(dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.extension().and_then(|e| e.to_str()) == Some("rkskill") {
                    let full = path.to_string_lossy().into_owned();
                    let label = path
                        .file_name()
                        .map(|n| n.to_string_lossy().into_owned())
                        .unwrap_or_else(|| full.clone());
                    out.push((label, full));
                }
            }
        }
    }
    out.sort_by(|a, b| a.1.cmp(&b.1));
    out
}

#[cfg(any(target_arch = "wasm32", target_os = "android"))]
fn discover_rkskill_files() -> Vec<(String, String)> {
    Vec::new()
}

impl RockyStudioApp {
    fn queue_rkskill_upload(&mut self, path: &str, slot: u8) {
        let is_drive =
            self.model.requested_mode == ControlMode::Drive && !self.model.is_estop_active();
        if is_drive {
            self.skills_ui.upload_status = Some((
                false,
                "Switch to Teach mode before uploading a .rkskill file.".to_string(),
            ));
            return;
        }
        #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
        {
            let trimmed = path.trim();
            let bytes = match std::fs::read(trimmed) {
                Ok(b) => b,
                Err(e) => {
                    self.skills_ui.upload_status =
                        Some((false, format!("Failed to read '{trimmed}': {e}")));
                    return;
                }
            };
            match rk_link::skill_upload::SkillUploadPlan::from_blob(&bytes, slot) {
                Ok(plan) => {
                    let chunk_count = plan.chunk_count();
                    let total_bytes = plan.total_bytes();
                    for cmd in plan.into_commands() {
                        self.model.pending_config.push(cmd);
                    }
                    let msg = format!(
                        "Queued {total_bytes} B ({chunk_count} chunks) -> Slot {slot}."
                    );
                    self.skills_ui.upload_status = Some((true, msg.clone()));
                    self.model.status_message = msg;
                }
                Err(err) => {
                    self.skills_ui.upload_status =
                        Some((false, format!("Invalid .rkskill blob: {err:?}")));
                }
            }
        }
        #[cfg(any(target_arch = "wasm32", target_os = "android"))]
        {
            let _ = (path, slot);
            self.skills_ui.upload_status = Some((
                false,
                "File path uploads are supported on desktop builds.".to_string(),
            ));
        }
    }

    pub(crate) fn render_skills_panel(&mut self, ui: &mut egui::Ui) {
        let skill = self.model.latest_telemetry.skill;
        let is_drive =
            self.model.requested_mode == ControlMode::Drive && !self.model.is_estop_active();
        let is_rl_active = skill.active_slot != SKILL_SLOT_BASELINE;
        let (fault_text, fault_fg, fault_bg) = fault_badge_style(skill.fault_code);
        let mut upload_request: Option<(String, u8)> = None;

        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());

            // Header: Title + Control Mode badge + Fault pill
            ui.horizontal_wrapped(|ui| {
                theme::section_heading(ui, "Skills");
                let (mode_txt, mode_fg, mode_bg) = if is_rl_active {
                    (
                        format!("RL Skill (Slot {})", skill.active_slot),
                        theme::accent_combo(),
                        theme::accent_combo_soft(),
                    )
                } else {
                    (
                        "UVC (Classical)".to_string(),
                        theme::accent_nominal(),
                        theme::accent_nominal_soft(),
                    )
                };
                egui::Frame::new()
                    .fill(mode_bg)
                    .stroke(Stroke::new(1.0, mode_fg))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(8, 2))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new(format!("Control Mode: {mode_txt}"))
                                .strong()
                                .size(11.0)
                                .color(mode_fg),
                        );
                    });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    egui::Frame::new()
                        .fill(fault_bg)
                        .stroke(Stroke::new(1.0, fault_fg))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(8, 2))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(fault_text)
                                    .strong()
                                    .size(11.0)
                                    .color(fault_fg),
                            );
                        });
                });
            });

            ui.add_space(6.0);

            // Live runtime metrics
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(10.0, 4.0);
                ui.label(
                    RichText::new(format!("Active: {}", slot_label(skill.active_slot)))
                        .strong()
                        .size(12.0)
                        .color(theme::ink_primary()),
                );
                ui.label(
                    RichText::new(format!("Target: {}", slot_label(skill.target_slot)))
                        .size(12.0)
                        .color(theme::ink_secondary()),
                );
                ui.label(
                    RichText::new(format!("Infer: {} µs", skill.last_inference_us))
                        .monospace()
                        .size(11.5)
                        .color(theme::ink_secondary()),
                );
            });

            ui.add_space(6.0);

            // Blend progress bar (0..=100)
            let blend_pct = skill.blend_progress_pct.min(100);
            let frac = (blend_pct as f32) / 100.0;
            ui.add(
                egui::ProgressBar::new(frac)
                    .desired_width(ui.available_width())
                    .desired_height(16.0)
                    .text(format!("Blend {blend_pct}%")),
            );

            ui.add_space(8.0);

            // Slot indicator strip + metadata cards for occupied slots
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Slots")
                        .size(11.5)
                        .color(theme::ink_secondary()),
                );
                ui.spacing_mut().item_spacing.x = 4.0;
                for slot in 0..(MAX_SKILL_SLOTS as u8) {
                    let occupied = (skill.slot_mask & (1u8 << slot)) != 0;
                    let is_active = skill.active_slot == slot;
                    let is_selected = self.skills_ui.selected_slot == slot;
                    let bg = if is_active {
                        theme::accent_combo()
                    } else if occupied {
                        theme::accent_nominal_soft()
                    } else {
                        theme::bg_subtle()
                    };
                    let fg = if is_active {
                        Color32::WHITE
                    } else if occupied {
                        theme::accent_nominal()
                    } else {
                        theme::ink_muted()
                    };
                    let border = if is_selected {
                        Stroke::new(1.5, theme::accent_primary_dark())
                    } else {
                        Stroke::new(1.0, theme::border_hairline())
                    };
                    let btn = egui::Button::new(
                        RichText::new(format!("{slot}"))
                            .monospace()
                            .strong()
                            .size(11.5)
                            .color(fg),
                    )
                    .fill(bg)
                    .stroke(border)
                    .min_size(Vec2::new(26.0, 26.0))
                    .corner_radius(CornerRadius::same(5));
                    if ui
                        .add(btn)
                        .on_hover_text(if occupied {
                            "Occupied skill slot"
                        } else {
                            "Empty skill slot"
                        })
                        .clicked()
                    {
                        self.skills_ui.selected_slot = slot;
                    }
                }
            });

            let occupied_slots: Vec<u8> = (0..(MAX_SKILL_SLOTS as u8))
                .filter(|&s| (skill.slot_mask & (1u8 << s)) != 0)
                .collect();
            if !occupied_slots.is_empty() {
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
                    for slot in occupied_slots {
                        let active = skill.active_slot == slot;
                        egui::Frame::new()
                            .fill(if active {
                                theme::accent_combo_soft()
                            } else {
                                theme::bg_subtle()
                            })
                            .stroke(Stroke::new(
                                1.0,
                                if active {
                                    theme::accent_combo()
                                } else {
                                    theme::border_hairline()
                                },
                            ))
                            .corner_radius(CornerRadius::same(6))
                            .inner_margin(Margin::symmetric(8, 4))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new(format!(
                                            "Slot {slot}{}",
                                            if active { " · ACTIVE" } else { " · Ready" }
                                        ))
                                        .monospace()
                                        .size(11.0)
                                        .color(if active {
                                            theme::accent_combo()
                                        } else {
                                            theme::ink_primary()
                                        }),
                                    );
                                    if !active
                                        && ui
                                            .add(
                                                egui::Button::new(RichText::new("Use").size(10.5))
                                                    .corner_radius(CornerRadius::same(4)),
                                            )
                                            .clicked()
                                    {
                                        let blend_ms = self.skills_ui.blend_ms;
                                        self.skills_ui.selected_slot = slot;
                                        self.model
                                            .pending_config
                                            .push(ConfigCmd::SelectSkill { slot, blend_ms });
                                    }
                                });
                            });
                    }
                });
            }

            ui.add_space(8.0);

            // Switch controls + Fallback to UVC
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
                ui.add(
                    egui::DragValue::new(&mut self.skills_ui.blend_ms)
                        .speed(10.0)
                        .range(0..=5000)
                        .prefix("Blend ")
                        .suffix(" ms"),
                );

                let select_btn = egui::Button::new(
                    RichText::new(format!("Activate Slot {}", self.skills_ui.selected_slot))
                        .strong()
                        .size(12.0)
                        .color(Color32::WHITE),
                )
                .fill(theme::accent_combo())
                .stroke(Stroke::new(1.0, theme::accent_combo()))
                .min_size(Vec2::new(112.0, 30.0))
                .corner_radius(CornerRadius::same(7));
                if ui.add(select_btn).clicked() {
                    let slot = self.skills_ui.selected_slot;
                    let blend_ms = self.skills_ui.blend_ms;
                    self.model
                        .pending_config
                        .push(ConfigCmd::SelectSkill { slot, blend_ms });
                    self.model.status_message = format!(
                        "Queued ConfigCmd::SelectSkill {{ slot: {slot}, blend_ms: {blend_ms} }}."
                    );
                }

                let fallback_btn = egui::Button::new(
                    RichText::new("Fallback to UVC")
                        .strong()
                        .size(12.0)
                        .color(theme::ink_primary()),
                )
                .fill(theme::bg_panel())
                .stroke(Stroke::new(1.0, theme::border_strong()))
                .min_size(Vec2::new(118.0, 30.0))
                .corner_radius(CornerRadius::same(7));
                if ui
                    .add(fallback_btn)
                    .on_hover_text("Cross-fade back to classical UVC controller (slot 255)")
                    .clicked()
                {
                    let blend_ms = self.skills_ui.blend_ms;
                    self.model.pending_config.push(ConfigCmd::SelectSkill {
                        slot: SKILL_SLOT_BASELINE,
                        blend_ms,
                    });
                    self.model.status_message =
                        format!("Queued fallback to BaselineOnly (UVC) over {blend_ms} ms.");
                }
            });

            ui.add_space(8.0);
            ui.separator();
            ui.add_space(6.0);

            // Upload .rkskill section (Teach mode only)
            ui.label(
                RichText::new("Upload .rkskill")
                    .strong()
                    .size(12.0)
                    .color(theme::ink_secondary()),
            );
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.skills_ui.skill_path)
                        .desired_width((ui.available_width() - 108.0).max(120.0))
                        .font(egui::TextStyle::Monospace),
                );
                let upload_btn = egui::Button::new(
                    RichText::new("Load/Upload")
                        .strong()
                        .size(11.5)
                        .color(if is_drive {
                            theme::ink_muted()
                        } else {
                            Color32::WHITE
                        }),
                )
                .fill(if is_drive {
                    theme::bg_recessed()
                } else {
                    theme::accent_primary()
                })
                .stroke(Stroke::NONE)
                .min_size(Vec2::new(96.0, 26.0))
                .corner_radius(CornerRadius::same(6));
                if ui.add_enabled(!is_drive, upload_btn).clicked() {
                    upload_request = Some((
                        self.skills_ui.skill_path.clone(),
                        self.skills_ui.selected_slot,
                    ));
                }
            });

            let discovered = discover_rkskill_files();
            if !discovered.is_empty() {
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(5.0, 4.0);
                    for (label, full_path) in discovered {
                        if ui
                            .add(
                                egui::Button::new(RichText::new(label).monospace().size(10.5))
                                    .fill(theme::bg_subtle())
                                    .corner_radius(CornerRadius::same(5)),
                            )
                            .on_hover_text(&full_path)
                            .clicked()
                        {
                            self.skills_ui.skill_path = full_path;
                        }
                    }
                });
            }

            if let Some((ok, msg)) = &self.skills_ui.upload_status {
                ui.add_space(4.0);
                ui.label(
                    RichText::new(msg).monospace().size(10.5).color(if *ok {
                        theme::accent_nominal()
                    } else {
                        theme::accent_danger()
                    }),
                );
            }

            ui.add_space(4.0);
            if is_drive {
                ui.label(
                    RichText::new("Skill uploads disabled during Drive mode - switch to Teach first.")
                        .size(11.0)
                        .color(theme::accent_drive_ink()),
                );
            } else {
                theme::muted_caption(
                    ui,
                    "Skill uploads (.rkskill) are allowed in Teach mode only.",
                );
            }
        });

        if let Some((path, slot)) = upload_request {
            self.queue_rkskill_upload(&path, slot);
        }
    }
}
