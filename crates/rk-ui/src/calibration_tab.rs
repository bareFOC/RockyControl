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
            ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
            if ui
                .add(
                    egui::Button::new(RichText::new("Save JSON").strong().size(12.5))
                        .min_size(Vec2::new(86.0, 36.0)),
                )
                .clicked()
            {
                match self.model.export_calibration_json() {
                    Ok(json) => {
                        match self.saver.save_file(
                            "rocky_calibration.json",
                            "application/json",
                            json.as_bytes(),
                        ) {
                            Ok(msg) => self.model.status_message = msg,
                            Err(err) => self.model.status_message = err,
                        }
                    }
                    Err(err) => self.model.status_message = err,
                }
            }
            if ui
                .add(
                    egui::Button::new(RichText::new("Import JSON").size(12.5))
                        .min_size(Vec2::new(92.0, 36.0)),
                )
                .clicked()
            {
                self.show_import_dialog = true;
            }
            let flash_btn = egui::Button::new(
                RichText::new("Commit Flash")
                    .strong()
                    .size(12.5)
                    .color(Color32::WHITE),
            )
            .fill(theme::accent_primary())
            .stroke(Stroke::new(1.0, theme::accent_primary_dark()))
            .min_size(Vec2::new(104.0, 36.0))
            .corner_radius(CornerRadius::same(8));
            if ui.add(flash_btn).clicked() {
                self.model
                    .pending_config
                    .push(rk_proto::ConfigCmd::CommitFlash);
                self.model.status_message = "Queued ConfigCmd::CommitFlash to MCU.".to_string();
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
                    ui.label(
                        RichText::new(if online { "●" } else { "○" })
                            .size(13.0)
                            .color(if online {
                                Color32::from_rgb(34, 197, 94)
                            } else {
                                Color32::from_rgb(130, 138, 150)
                            }),
                    )
                    .on_hover_text(if online {
                        "Servo online & mirroring"
                    } else {
                        "Servo offline / unmapped"
                    });
                    ui.label(
                        RichText::new(format!("#{:02} {}", sel, jmeta.label))
                            .strong()
                            .size(14.5)
                            .color(theme::accent_primary_dark()),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!("{} mA · {} °C", ma, temp))
                                .monospace()
                                .size(12.0)
                                .color(if ma >= HEAT_TINT_THRESHOLD_MA {
                                    theme::accent_danger()
                                } else {
                                    theme::ink_secondary()
                                }),
                        );
                    });
                });

                ui.add_space(4.0);
                ui.label(
                    RichText::new(format!(
                        "Cal {:+6.1}° · Raw {:+6.1}° · Applied {:+6.1}°",
                        measured_rad.to_degrees(),
                        raw_rad.to_degrees(),
                        applied_rad.to_degrees()
                    ))
                    .monospace()
                    .size(11.5)
                    .color(theme::ink_primary()),
                );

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
                            .min_size(Vec2::new(86.0, 36.0))
                            .corner_radius(CornerRadius::same(7)),
                        )
                        .clicked()
                    {
                        self.model.set_current_as_zero(sel);
                    }
                    let mut inv = cal.inverted;
                    if ui.checkbox(&mut inv, "Invert Sign").changed() {
                        self.model.toggle_invert(sel);
                    }
                    let mut torque_on = ((self.model.torque_mask >> sel) & 1) == 1;
                    if ui.checkbox(&mut torque_on, "Torque").changed() {
                        self.model.set_joint_torque(sel, torque_on);
                    }
                });

                ui.add_space(8.0);
                let mut min_deg = cal.min_rad.to_degrees();
                let mut max_deg = cal.max_rad.to_degrees();
                let mut lim_changed = false;
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
                    ui.label(
                        RichText::new("Soft Limits")
                            .strong()
                            .size(12.0)
                            .color(theme::accent_drive_ink()),
                    );
                    lim_changed |= ui
                        .add(
                            egui::DragValue::new(&mut min_deg)
                                .speed(1.0)
                                .range(-180.0..=max_deg)
                                .prefix("Min ")
                                .suffix("°"),
                        )
                        .changed();
                    if ui
                        .add(
                            egui::Button::new(RichText::new("Set Min").size(11.5))
                                .min_size(Vec2::new(62.0, 30.0)),
                        )
                        .clicked()
                    {
                        min_deg = measured_rad.to_degrees().min(max_deg - 1.0);
                        lim_changed = true;
                    }
                    lim_changed |= ui
                        .add(
                            egui::DragValue::new(&mut max_deg)
                                .speed(1.0)
                                .range(min_deg..=180.0)
                                .prefix("Max ")
                                .suffix("°"),
                        )
                        .changed();
                    if ui
                        .add(
                            egui::Button::new(RichText::new("Set Max").size(11.5))
                                .min_size(Vec2::new(62.0, 30.0)),
                        )
                        .clicked()
                    {
                        max_deg = measured_rad.to_degrees().max(min_deg + 1.0);
                        lim_changed = true;
                    }
                    if lim_changed {
                        self.model
                            .update_soft_limits(sel, min_deg.to_radians(), max_deg.to_radians());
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
            RichText::new(if is_drive {
                "Joint Jog Sliders (Drive Mode — Active)"
            } else if estop {
                "Joint Angles (Locked — E-Stop Active)"
            } else {
                "Joint Jog Sliders (Teach Mode — Virtual Hand-Posing)"
            })
            .strong()
            .size(12.0)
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
