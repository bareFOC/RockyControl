//! Joint Calibration, Soft Limits, Precision Nudge, and Limb Jog Sliders.

use egui::{Color32, CornerRadius, RichText, Stroke, Vec2};
use rk_model::LimbGroup;
use rk_proto::{ControlMode, HEAT_TINT_THRESHOLD_MA};

use crate::{RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_calibration_panel(&mut self, ui: &mut egui::Ui) {
        let estop = self.model.is_estop_active();
        let is_drive = self.model.requested_mode == ControlMode::Drive && !estop;

        ui.horizontal_wrapped(|ui| {
            let flash_btn = egui::Button::new(
                RichText::new("Save to Robot")
                    .strong()
                    .size(13.0)
                    .color(Color32::WHITE),
            )
            .fill(theme::accent_primary())
            .stroke(Stroke::new(1.0, theme::accent_primary_dark()))
            .min_size(Vec2::new(124.0, 38.0))
            .corner_radius(CornerRadius::same(8));
            if ui.add(flash_btn).clicked() {
                self.model
                    .pending_config
                    .push(rk_proto::ConfigCmd::CommitFlash);
                self.model.status_message = "Saved calibration to robot.".to_string();
            }
        });

        ui.add_space(10.0);

        // Selected joint detailed calibration card
        let sel = self
            .model
            .selected_joint
            .min(self.model.rig.joints.len().saturating_sub(1));
        if let (Some(jmeta), Some(cal)) = (
            self.model.rig.joints.get(sel).cloned(),
            self.model.calibration.get(sel).copied(),
        ) {
            let measured_rad = self.model.latest_telemetry.measured_rad[sel];
            let applied_rad = self.model.latest_telemetry.applied_target_rad[sel];
            let raw_rad = rk_sim::calibrated_joint_to_raw(sel, &cal, measured_rad);
            let ma = self.model.latest_telemetry.current_ma[sel];
            let temp = self.model.latest_telemetry.temp_c[sel];

            theme::section_frame().show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    let online = (self.model.latest_telemetry.online_mask & (1u64 << sel)) != 0;
                    let dot_col = if online {
                        Color32::from_rgb(34, 197, 94)
                    } else {
                        Color32::from_rgb(130, 138, 150)
                    };
                    let (dot_rect, dot_resp) =
                        ui.allocate_exact_size(Vec2::splat(12.0), egui::Sense::hover());
                    theme::paint_dot(ui.painter(), dot_rect.center(), 4.2, online, dot_col);
                    dot_resp.on_hover_text(if online {
                        "Servo online & mirroring"
                    } else {
                        "Servo offline / unmapped"
                    });
                    ui.label(
                        RichText::new(&jmeta.label)
                            .strong()
                            .size(15.0)
                            .color(theme::accent_primary_dark()),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!("{:+6.1}°", measured_rad.to_degrees()))
                                .monospace()
                                .strong()
                                .size(13.0)
                                .color(if ma >= HEAT_TINT_THRESHOLD_MA {
                                    theme::accent_danger()
                                } else {
                                    theme::ink_secondary()
                                }),
                        );
                    });
                });

                ui.add_space(8.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(8.0, 6.0);
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new("Zero Here")
                                    .strong()
                                    .size(12.5)
                                    .color(theme::ink_primary()),
                            )
                            .fill(theme::bg_panel())
                            .stroke(Stroke::new(1.0, theme::border_strong()))
                            .min_size(Vec2::new(92.0, 36.0))
                            .corner_radius(CornerRadius::same(7)),
                        )
                        .clicked()
                    {
                        self.model.set_current_as_zero(sel);
                    }
                    let mut inv = cal.inverted;
                    if ui.checkbox(&mut inv, "Flip Direction").changed() {
                        self.model.toggle_invert(sel);
                    }
                });

                // Precision Step Nudge bar (works in Drive and Teach virtual posing; blocked in E-Stop)
                ui.add_space(8.0);
                ui.add_enabled_ui(!estop, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = egui::vec2(5.0, 6.0);
                        ui.label(
                            RichText::new("Nudge")
                                .size(12.0)
                                .color(theme::ink_secondary()),
                        );
                        let base_rad = if is_drive {
                            self.model.target_rad[sel]
                        } else {
                            measured_rad
                        };
                        for (label, delta_deg) in [
                            ("-5°", Some(-5.0_f32)),
                            ("-1°", Some(-1.0_f32)),
                            ("0°", None),
                            ("+1°", Some(1.0_f32)),
                            ("+5°", Some(5.0_f32)),
                        ] {
                            let btn = egui::Button::new(
                                RichText::new(label)
                                    .monospace()
                                    .strong()
                                    .size(12.0)
                                    .color(theme::ink_primary()),
                            )
                            .fill(theme::bg_panel())
                            .stroke(Stroke::new(1.0, theme::border_strong()))
                            .min_size(Vec2::new(46.0, 36.0))
                            .corner_radius(CornerRadius::same(7));
                            if ui.add(btn).clicked() {
                                let next = match delta_deg {
                                    Some(d) => base_rad + d.to_radians(),
                                    None => 0.0,
                                };
                                self.apply_direct_joint_angle(sel, next);
                            }
                        }
                    });
                });
            });
        }

        ui.add_space(10.0);
        ui.label(
            RichText::new(if estop {
                "Joints (Locked — E-Stop Active)"
            } else {
                "Move Joints"
            })
            .strong()
            .size(12.5)
            .color(theme::ink_secondary()),
        );
        ui.add_space(4.0);
        ui.separator();
        ui.add_space(4.0);

        for group in LimbGroup::ALL {
            let indices: Vec<usize> = self
                .model
                .rig
                .joints
                .iter()
                .filter(|j| j.group == group)
                .map(|j| j.index)
                .collect();
            if indices.is_empty() {
                continue;
            }
            egui::CollapsingHeader::new(
                RichText::new(group.label())
                    .strong()
                    .size(13.0)
                    .color(theme::ink_primary()),
            )
            .default_open(true)
            .show(ui, |ui| {
                for idx in indices {
                    let label = self.model.rig.joints[idx].label.clone();
                    let cal = self.model.calibration[idx];
                    let measured_deg = self.model.latest_telemetry.measured_rad[idx].to_degrees();
                    let ma = self.model.latest_telemetry.current_ma[idx];
                    let selected = self.model.selected_joint == idx;

                    ui.horizontal(|ui| {
                        let lbl_col = if selected {
                            Color32::WHITE
                        } else {
                            theme::ink_primary()
                        };
                        if ui
                            .selectable_label(
                                selected,
                                RichText::new(label).size(12.5).color(lbl_col),
                            )
                            .clicked()
                        {
                            self.model.selected_joint = idx;
                        }

                        let mut deg = if is_drive {
                            self.model.target_rad[idx].to_degrees()
                        } else {
                            measured_deg
                        };
                        let lo = cal.min_rad.to_degrees();
                        let hi = cal.max_rad.to_degrees();
                        if ui
                            .add_enabled(
                                !estop,
                                egui::Slider::new(&mut deg, lo..=hi)
                                    .suffix("°")
                                    .max_decimals(1),
                            )
                            .changed()
                        {
                            self.apply_direct_joint_angle(idx, deg.to_radians());
                        }
                        if ma >= HEAT_TINT_THRESHOLD_MA {
                            ui.label(
                                RichText::new(format!("{ma}mA"))
                                    .monospace()
                                    .size(11.0)
                                    .color(theme::accent_danger()),
                            );
                        }
                    });
                }
            });
        }
    }
}
