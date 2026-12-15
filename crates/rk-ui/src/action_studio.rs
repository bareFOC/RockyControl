//! Keyframe Action Studio — Combat, Combo & Fall-Recovery Motion Library.

use egui::{Color32, CornerRadius, RichText, Stroke, Vec2};
use rk_proto::ControlMode;

use crate::{RockyStudioApp, theme};

/// Category filter for the Keyframe Action Studio move library.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ActionCategoryFilter {
    #[default]
    All,
    Combat,
    Combo,
    Recovery,
}

impl ActionCategoryFilter {
    pub const fn label(self) -> &'static str {
        match self {
            Self::All => "All",
            Self::Combat => "Combat",
            Self::Combo => "Combos",
            Self::Recovery => "Recovery",
        }
    }

    pub fn matches(self, category: &str) -> bool {
        match self {
            Self::All => true,
            Self::Recovery => category.eq_ignore_ascii_case("Recovery"),
            Self::Combo => category.eq_ignore_ascii_case("Combo"),
            Self::Combat => {
                !category.eq_ignore_ascii_case("Recovery")
                    && !category.eq_ignore_ascii_case("Combo")
            }
        }
    }
}

impl RockyStudioApp {
    /// Renders the Keyframe Action Studio: move library (Combat, Combos & Recovery get-ups),
    /// per-keyframe timeline, live playback bar, pose preview, and pose capture.
    pub(crate) fn render_action_studio_panel(&mut self, ui: &mut egui::Ui, compact: bool) {
        let estop = self.model.is_estop_active();

        // Category filter bar
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
            for filter in [
                ActionCategoryFilter::All,
                ActionCategoryFilter::Combat,
                ActionCategoryFilter::Combo,
                ActionCategoryFilter::Recovery,
            ] {
                let active = self.action_category_filter == filter;
                let accent = match filter {
                    ActionCategoryFilter::Recovery => theme::accent_drive(),
                    ActionCategoryFilter::Combo => theme::accent_combo(),
                    _ => theme::accent_primary(),
                };
                let btn = theme::segmented_button(
                    filter.label(),
                    active,
                    accent,
                    Vec2::new(66.0, 34.0),
                );
                if ui.add(btn).clicked() {
                    self.action_category_filter = filter;
                }
            }
        });

        ui.add_space(10.0);

        // Move selector grid
        let filtered_indices: Vec<usize> = self
            .model
            .moves
            .iter()
            .enumerate()
            .filter(|(_, mv)| self.action_category_filter.matches(&mv.category))
            .map(|(i, _)| i)
            .collect();

        if !filtered_indices.is_empty() && !filtered_indices.contains(&self.model.selected_move) {
            self.model.selected_move = filtered_indices[0];
        }

        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
            for idx in &filtered_indices {
                let mv = &self.model.moves[*idx];
                let is_sel = self.model.selected_move == *idx;
                let is_playing = self
                    .model
                    .playback
                    .as_ref()
                    .is_some_and(|pb| pb.move_idx == *idx);
                let is_recovery = mv.category.eq_ignore_ascii_case("Recovery");
                let is_combo = mv.category.eq_ignore_ascii_case("Combo");

                let (fill, stroke, text_col) = if is_playing {
                    (
                        theme::accent_nominal(),
                        Stroke::new(1.2, theme::accent_nominal()),
                        Color32::WHITE,
                    )
                } else if is_sel {
                    let accent = if is_recovery {
                        theme::accent_drive()
                    } else if is_combo {
                        theme::accent_combo()
                    } else {
                        theme::accent_primary()
                    };
                    (accent, Stroke::new(1.2, accent), Color32::WHITE)
                } else if is_recovery {
                    (
                        theme::accent_drive_soft(),
                        Stroke::new(1.0, theme::accent_drive()),
                        theme::accent_drive_ink(),
                    )
                } else if is_combo {
                    (
                        theme::accent_combo_soft(),
                        Stroke::new(1.0, theme::accent_combo()),
                        theme::accent_combo(),
                    )
                } else {
                    (
                        theme::bg_subtle(),
                        Stroke::new(1.0, theme::border_hairline()),
                        theme::ink_primary(),
                    )
                };

                let btn = egui::Button::new(
                    RichText::new(&mv.name)
                        .strong()
                        .size(12.5)
                        .color(text_col),
                )
                .fill(fill)
                .stroke(stroke)
                .min_size(Vec2::new(0.0, 38.0))
                .corner_radius(CornerRadius::same(8));

                if ui.add(btn).clicked() {
                    self.model.selected_move = *idx;
                }
            }
        });

        ui.add_space(12.0);

        // Selected move detail & keyframe timeline section
        let sel_idx = self
            .model
            .selected_move
            .min(self.model.moves.len().saturating_sub(1));
        let Some(mv_snapshot) = self.model.moves.get(sel_idx).cloned() else {
            return;
        };
        let is_recovery = mv_snapshot.category.eq_ignore_ascii_case("Recovery");
        let total_ms: u32 = mv_snapshot.keyframes.iter().map(|k| k.duration_ms).sum();
        let active_pb = self
            .model
            .playback
            .as_ref()
            .filter(|pb| pb.move_idx == sel_idx)
            .cloned();

        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(&mv_snapshot.name)
                        .strong()
                        .size(14.5)
                        .color(theme::ink_primary()),
                );
                ui.label(
                    RichText::new(format!(
                        "{} · {} kf · {:.2}s",
                        mv_snapshot.category,
                        mv_snapshot.keyframes.len(),
                        total_ms as f32 / 1000.0
                    ))
                    .monospace()
                    .size(11.5)
                    .color(if is_recovery {
                        theme::accent_drive_ink()
                    } else {
                        theme::ink_secondary()
                    }),
                );
            });

            if let Some(pb) = &active_pb {
                ui.add_space(6.0);
                let kf_name = mv_snapshot
                    .keyframes
                    .get(pb.active_keyframe)
                    .map(|k| k.label.as_str())
                    .unwrap_or("Running");
                ui.add(
                    egui::ProgressBar::new(pb.progress.clamp(0.0, 1.0))
                        .desired_height(16.0)
                        .fill(theme::accent_primary())
                        .text(format!(
                            "Step {}/{}: {} ({:.0}%)",
                            pb.active_keyframe + 1,
                            mv_snapshot.keyframes.len().max(1),
                            kf_name,
                            pb.progress * 100.0
                        )),
                );
            }

            ui.add_space(8.0);

            // Transport buttons: Play / Stop + Capture Current Pose
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(8.0, 6.0);
                let playing_any = self.model.playback.is_some();
                if playing_any {
                    let stop_btn = egui::Button::new(
                        RichText::new("Stop Playback")
                            .strong()
                            .size(13.0)
                            .color(Color32::WHITE),
                    )
                    .fill(theme::accent_danger())
                    .stroke(Stroke::new(1.0, theme::accent_danger_ink()))
                    .min_size(Vec2::new(124.0, 40.0))
                    .corner_radius(CornerRadius::same(8));
                    if ui.add(stop_btn).clicked() {
                        self.model.stop_playback();
                    }
                } else {
                    let play_lbl = if estop {
                        "Play (E-Stop)"
                    } else {
                        "Play Sequence"
                    };
                    let play_fill = if estop {
                        theme::bg_subtle()
                    } else if is_recovery {
                        theme::accent_drive()
                    } else {
                        theme::accent_primary()
                    };
                    let play_btn = egui::Button::new(
                        RichText::new(play_lbl)
                            .strong()
                            .size(13.0)
                            .color(if estop {
                                theme::ink_muted()
                            } else {
                                Color32::WHITE
                            }),
                    )
                    .fill(play_fill)
                    .stroke(Stroke::NONE)
                    .min_size(Vec2::new(132.0, 40.0))
                    .corner_radius(CornerRadius::same(8));
                    if ui.add_enabled(!estop, play_btn).clicked() {
                        if self.model.requested_mode == ControlMode::Teach {
                            self.model.set_authority_mode(ControlMode::Drive);
                        }
                        self.model.walk_cmd.walk_enabled = false;
                        self.model.play_move(sel_idx);
                    }
                }

                let cap_btn = egui::Button::new(
                    RichText::new("+ Capture Pose")
                        .strong()
                        .size(12.5)
                        .color(theme::ink_primary()),
                )
                .fill(theme::bg_panel())
                .stroke(Stroke::new(1.0, theme::border_strong()))
                .min_size(Vec2::new(118.0, 40.0))
                .corner_radius(CornerRadius::same(8));
                if ui
                    .add(cap_btn)
                    .on_hover_text("Append live robot joint angles as a new keyframe")
                    .clicked()
                {
                    self.model.capture_keyframe();
                }
            });

            ui.add_space(8.0);
            ui.separator();
            ui.add_space(4.0);

            // Keyframe timeline list with one-click pose preview
            let max_h = if compact {
                ui.available_height().clamp(80.0, 160.0)
            } else {
                260.0
            };
            egui::ScrollArea::vertical()
                .id_salt(if compact {
                    "action_studio_kf_compact"
                } else {
                    "action_studio_kf_drawer"
                })
                .max_height(max_h)
                .show(ui, |ui| {
                    for (kf_idx, kf) in mv_snapshot.keyframes.iter().enumerate() {
                        let is_active_kf = active_pb
                            .as_ref()
                            .is_some_and(|pb| pb.active_keyframe == kf_idx);
                        ui.horizontal(|ui| {
                            let row_col = if is_active_kf {
                                theme::accent_nominal()
                            } else {
                                theme::ink_primary()
                            };
                            ui.label(
                                RichText::new(format!(
                                    "{}. {} ({} ms)",
                                    kf_idx + 1,
                                    kf.label,
                                    kf.duration_ms
                                ))
                                .monospace()
                                .size(12.0)
                                .color(row_col),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    let preview_btn = egui::Button::new(
                                        RichText::new("Preview")
                                            .size(11.5)
                                            .color(theme::ink_primary()),
                                    )
                                    .fill(theme::bg_panel())
                                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                                    .min_size(Vec2::new(66.0, 30.0))
                                    .corner_radius(CornerRadius::same(6));
                                    if ui
                                        .add_enabled(!estop, preview_btn)
                                        .on_hover_text(
                                            "Apply this keyframe's joint angles to Rocky",
                                        )
                                        .clicked()
                                    {
                                        self.apply_keyframe_preview(&kf.angles_rad, &kf.label);
                                    }
                                },
                            );
                        });
                        ui.add_space(2.0);
                    }
                });
        });
    }

    fn apply_keyframe_preview(&mut self, angles_rad: &[f32; rk_proto::MAX_JOINTS], label: &str) {
        if self.model.is_estop_active() {
            return;
        }
        self.model.playback = None;
        self.model.walk_cmd.walk_enabled = false;
        let dof = self.model.rig.joints.len().min(rk_proto::MAX_JOINTS);
        for idx in 0..dof {
            let cal = self.model.calibration[idx];
            let clamped = angles_rad[idx].clamp(cal.min_rad, cal.max_rad);
            self.model.target_rad[idx] = clamped;
            if self.model.requested_mode == ControlMode::Teach {
                let raw = rk_sim::calibrated_joint_to_raw(idx, &cal, clamped);
                self.transport.set_virtual_hand_angle(idx, raw);
            }
        }
        self.model.status_message = format!("Previewing keyframe pose '{label}'.");
    }
}
