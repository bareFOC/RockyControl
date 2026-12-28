//! Compact onboard Skills telemetry & slot-selection panel.
//!
//! Displays live [`rk_proto::SkillTelemetry`] reported by the MCU and queues
//! [`ConfigCmd::SelectSkill`] commands through the existing `pending_config`
//! dispatch path (works identically on Desktop, WASM, and Android without `std::fs`).

use egui::{Color32, CornerRadius, RichText, Stroke, Vec2};
use rk_proto::{
    ConfigCmd, ControlMode, MAX_SKILL_SLOTS, SKILL_SLOT_BASELINE, SkillFaultCode,
};

use crate::{RockyStudioApp, theme};

/// UI-local selection state for the compact Skills panel.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SkillsUiState {
    pub selected_slot: u8,
    pub blend_ms: u16,
}

impl Default for SkillsUiState {
    fn default() -> Self {
        Self {
            selected_slot: 0,
            blend_ms: 400,
        }
    }
}

fn slot_label(slot: u8) -> String {
    if slot == SKILL_SLOT_BASELINE {
        "BaselineOnly (UVC)".to_string()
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

impl RockyStudioApp {
    pub(crate) fn render_skills_panel(&mut self, ui: &mut egui::Ui) {
        let skill = self.model.latest_telemetry.skill;
        let is_drive = self.model.requested_mode == ControlMode::Drive && !self.model.is_estop_active();
        let (fault_text, fault_fg, fault_bg) = fault_badge_style(skill.fault_code);

        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::section_heading(ui, "Skills");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    egui::Frame::new()
                        .fill(fault_bg)
                        .stroke(Stroke::new(1.0, fault_fg))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(egui::Margin::symmetric(8, 2))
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

            // Active / target slot and last inference latency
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

            // Occupied slot indicators (bits 0..8)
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
                        theme::accent_primary()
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
                        RichText::new(format!("{slot}")).monospace().strong().size(11.5).color(fg),
                    )
                    .fill(bg)
                    .stroke(border)
                    .min_size(Vec2::new(26.0, 26.0))
                    .corner_radius(CornerRadius::same(5));
                    if ui
                        .add(btn)
                        .on_hover_text(if occupied {
                            "Occupied flash slot"
                        } else {
                            "Empty flash slot"
                        })
                        .clicked()
                    {
                        self.skills_ui.selected_slot = slot;
                    }
                }
            });

            ui.add_space(8.0);

            // SelectSlot controls + Fallback to UVC (Baseline)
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
                    RichText::new(format!("Select Slot {}", self.skills_ui.selected_slot))
                        .strong()
                        .size(12.0)
                        .color(Color32::WHITE),
                )
                .fill(theme::accent_primary())
                .stroke(Stroke::new(1.0, theme::accent_primary_dark()))
                .min_size(Vec2::new(98.0, 32.0))
                .corner_radius(CornerRadius::same(7));
                if ui.add(select_btn).clicked() {
                    let slot = self.skills_ui.selected_slot;
                    let blend_ms = self.skills_ui.blend_ms;
                    self.model
                        .pending_config
                        .push(ConfigCmd::SelectSkill { slot, blend_ms });
                    self.model.status_message =
                        format!("Queued ConfigCmd::SelectSkill {{ slot: {slot}, blend_ms: {blend_ms} }}.");
                }

                let fallback_btn = egui::Button::new(
                    RichText::new("Fallback to UVC (Baseline)")
                        .strong()
                        .size(12.0)
                        .color(theme::ink_primary()),
                )
                .fill(theme::bg_panel())
                .stroke(Stroke::new(1.0, theme::border_strong()))
                .min_size(Vec2::new(0.0, 32.0))
                .corner_radius(CornerRadius::same(7));
                if ui.add(fallback_btn).clicked() {
                    let blend_ms = self.skills_ui.blend_ms;
                    self.model.pending_config.push(ConfigCmd::SelectSkill {
                        slot: SKILL_SLOT_BASELINE,
                        blend_ms,
                    });
                    self.model.status_message =
                        format!("Queued fallback to BaselineOnly (UVC) over {blend_ms} ms.");
                }
            });

            ui.add_space(6.0);

            if is_drive {
                ui.label(
                    RichText::new("Skill uploads disabled during Drive mode — switch to Teach first.")
                        .size(11.0)
                        .color(theme::accent_drive_ink()),
                );
            } else {
                theme::muted_caption(
                    ui,
                    "Skill flash uploads (.rkskill) are allowed in Teach mode only.",
                );
            }
        });
    }
}
