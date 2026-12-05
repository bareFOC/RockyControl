//! Simulation Fault Injection & Virtual Physical Robot Hand-Posing Workbench Section.

use egui::{CornerRadius, RichText, Stroke, Vec2};
use rk_proto::ControlMode;

use crate::{RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_sim_fault_panel(&mut self, ui: &mut egui::Ui) {
        let sel = self
            .model
            .selected_joint
            .min(self.model.rig.joints.len().saturating_sub(1));
        let sel_label = self
            .model
            .rig
            .joints
            .get(sel)
            .map(|j| j.label.clone())
            .unwrap_or_else(|| "None".to_string());

        // 1. Hardware Fault Injection
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Hardware Fault Injection");
            ui.add_space(6.0);

            if let Some(faults) = self.transport.sim_faults_mut() {
                ui.checkbox(
                    &mut faults.drop_heartbeat,
                    "Drop Heartbeat (Tests 100 ms Watchdog)",
                );
                ui.checkbox(
                    &mut faults.stalled_joints[sel],
                    format!("Inject Joint Stall on '{}' (>2200 mA)", sel_label),
                );
                ui.checkbox(
                    &mut faults.voltage_sag,
                    "Voltage Sag (<10.5 V Under-Voltage)",
                );
                ui.checkbox(&mut faults.servo_bus_error, "Servo Bus Error");
                ui.checkbox(
                    &mut faults.imu_disconnected,
                    "Disable Virtual IMU (Upright Lock)",
                );
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    ui.label("Actuator Response:");
                    ui.add(
                        egui::Slider::new(&mut faults.servo_lag_factor, 0.03..=0.35)
                            .max_decimals(2),
                    );
                });
            } else {
                theme::muted_caption(
                    ui,
                    "Fault injection controls are available on the Simulated Rocky MCU Twin.",
                );
            }

            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(8.0, 6.0);
                let cobs_btn = egui::Button::new(
                    RichText::new("Inject Corrupted COBS Frame")
                        .size(12.0)
                        .color(theme::INK_PRIMARY),
                )
                .fill(theme::BG_PANEL)
                .stroke(Stroke::new(1.0, theme::BORDER_STRONG))
                .min_size(Vec2::new(0.0, 36.0))
                .corner_radius(CornerRadius::same(7));
                if ui.add(cobs_btn).clicked() {
                    self.transport.inject_corrupted_frame();
                    self.model.status_message =
                        "Injected corrupted COBS bytes — silently dropped, link error counter incremented.".to_string();
                }

                let jump_btn = egui::Button::new(
                    RichText::new("Step +90° Jump Test")
                        .size(12.0)
                        .color(theme::INK_PRIMARY),
                )
                .fill(theme::BG_PANEL)
                .stroke(Stroke::new(1.0, theme::BORDER_STRONG))
                .min_size(Vec2::new(0.0, 36.0))
                .corner_radius(CornerRadius::same(7));
                if ui.add(jump_btn).clicked() {
                    if let Some(cal) = self.model.calibration.get(sel) {
                        if self.model.requested_mode == ControlMode::Drive
                            && !self.model.is_estop_active()
                        {
                            self.model.playback = None;
                            self.model.target_rad[sel] =
                                (self.model.target_rad[sel] + std::f32::consts::FRAC_PI_2)
                                    .clamp(cal.min_rad, cal.max_rad);
                            self.model.status_message = format!(
                                "Commanded +90° step on '{}' (MCU slew limiter active).",
                                sel_label
                            );
                        } else {
                            self.model.status_message =
                                "Switch to Drive mode to run the +90° slew-clamp step test."
                                    .to_string();
                        }
                    }
                }
            });
        });

        ui.add_space(10.0);

        // 2. Virtual Physical Robot Hand-Posing (Teach mode Robot -> GUI verification)
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Virtual Robot Hand-Posing (Teach Mode)");
            theme::muted_caption(
                ui,
                "Move simulated physical limbs while Torque is OFF to verify Robot → GUI mirroring.",
            );

            if let Some(faults) = self.transport.sim_faults_mut() {
                ui.add_space(6.0);
                ui.checkbox(
                    &mut faults.external_hand_wave,
                    "External Hand Wave (Sinusoidal Auto-Pose)",
                );
            }

            ui.add_space(6.0);
            let hand_copy = self
                .transport
                .virtual_hand_angles()
                .copied()
                .unwrap_or([0.0; rk_proto::MAX_JOINTS]);

            let is_torque_off = self.model.latest_telemetry.torque_state_mask == 0;
            if !is_torque_off {
                ui.label(
                    RichText::new("Switch to Teach mode (Torque OFF) to hand-pose limbs.")
                        .strong()
                        .size(12.0)
                        .color(theme::ACCENT_DRIVE_INK),
                );
            }

            ui.add_enabled_ui(is_torque_off, |ui| {
                for j in &self.model.rig.joints {
                    let mut deg = hand_copy[j.index].to_degrees();
                    let lo = j.default_min_rad.to_degrees();
                    let hi = j.default_max_rad.to_degrees();
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(&j.label)
                                .size(12.0)
                                .color(theme::INK_PRIMARY),
                        );
                        if ui
                            .add(
                                egui::Slider::new(&mut deg, lo..=hi)
                                    .suffix("°")
                                    .max_decimals(1),
                            )
                            .changed()
                        {
                            self.transport
                                .set_virtual_hand_angle(j.index, deg.to_radians());
                        }
                    });
                }
            });
        });
    }
}
