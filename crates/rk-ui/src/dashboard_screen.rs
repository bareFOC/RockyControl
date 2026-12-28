//! Screen 1 — Home Dashboard (Daylight Engineering Studio Launchpad).
//!
//! Lets the operator pick a connection transport and robot URDF model with a live
//! daylight 3D preview. Connecting launches directly into the unified Control screen
//! in Clean Pilot View (zero intermediate connected-dashboard detour).

use egui::{Align, Color32, CornerRadius, Layout, Margin, RichText, Stroke, Vec2};
use rk_link::TransportKind;
use rk_model::AssetBundle;
use rk_proto::{ControlMode, FaultFlags, estimator_valid};
use rk_viewport::{CameraPreset, ViewportOptions};

use crate::{AppScreen, RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_dashboard_screen(&mut self, ui: &mut egui::Ui) {
        let avail = ui.available_size();
        let max_w = avail.x.min(1140.0).max(320.0);
        let is_stacked = max_w < 820.0 || self.ui_metrics.form_factor.is_portrait();

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.vertical_centered(|ui| {
                    let top_pad = if is_stacked { 14.0 } else { 26.0 };
                    ui.add_space(top_pad);

                    ui.allocate_ui_with_layout(
                        Vec2::new((max_w - 32.0).max(300.0), 0.0),
                        Layout::top_down(Align::LEFT),
                        |ui| {
                            // If the operator navigated back to Home while already connected,
                            // show a single clean Active Session banner with Resume Control / Disconnect.
                            if self.connected {
                                self.render_active_session_banner(ui);
                                ui.add_space(16.0);
                            }

                            if is_stacked {
                                self.render_connection_card(ui);
                                ui.add_space(14.0);
                                self.render_robot_preview_card(ui, 260.0);
                            } else {
                                let gap = 18.0;
                                let left_w = ((ui.available_width() - gap) * 0.54).floor();
                                let right_w = (ui.available_width() - gap - left_w).max(280.0);
                                ui.horizontal_top(|ui| {
                                    ui.spacing_mut().item_spacing.x = gap;
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(left_w, 0.0),
                                        Layout::top_down(Align::LEFT),
                                        |ui| {
                                            self.render_connection_card(ui);
                                        },
                                    );
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(right_w, 0.0),
                                        Layout::top_down(Align::LEFT),
                                        |ui| {
                                            self.render_robot_preview_card(ui, 316.0);
                                        },
                                    );
                                });
                            }

                            #[cfg(not(target_os = "android"))]
                            {
                                ui.add_space(16.0);
                                self.render_home_mcp_bar(ui);
                            }
                        },
                    );

                    ui.add_space(24.0);
                });
            });
    }

    fn render_active_session_banner(&mut self, ui: &mut egui::Ui) {
        let stats = self.transport.stats();
        let telem = self.model.latest_telemetry;
        let volts = (telem.bus_voltage_mv as f32) / 1000.0;
        let pitch_deg = telem.imu.pitch_rad.to_degrees();
        let roll_deg = telem.imu.roll_rad.to_degrees();
        let uptime_s = (telem.uptime_ms as f32) * 0.001;
        let mode_lbl = match telem.active_mode {
            ControlMode::Teach => "Teach (Torque Off)",
            ControlMode::Drive => "Drive (Active)",
            ControlMode::EStop => "E-Stop Latched",
        };

        egui::Frame::new()
            .fill(theme::bg_panel())
            .corner_radius(CornerRadius::same(12))
            .inner_margin(Margin::symmetric(18, 14))
            .stroke(Stroke::new(1.2, theme::accent_primary()))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal_wrapped(|ui| {
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new(format!("Connected · {}", self.model.rig.robot_name))
                                .strong()
                                .size(16.0)
                                .color(theme::ink_primary()),
                        );
                        ui.add_space(2.0);
                        ui.label(
                            RichText::new(format!(
                                "{} · {mode_lbl} · {volts:.2} V · P {pitch_deg:+.1}° R {roll_deg:+.1}° · {:.0} Hz · {:.0}s",
                                self.selected_transport_ui.label(),
                                stats.packet_rate_hz,
                                uptime_s
                            ))
                            .monospace()
                            .size(12.0)
                            .color(theme::ink_secondary()),
                        );
                    });

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 10.0;
                        let resume_btn = egui::Button::new(
                            RichText::new("Resume Control ->")
                                .strong()
                                .size(14.0)
                                .color(Color32::WHITE),
                        )
                        .fill(theme::accent_primary())
                        .stroke(Stroke::new(1.0, theme::accent_primary_dark()))
                        .min_size(Vec2::new(152.0, 44.0))
                        .corner_radius(CornerRadius::same(8));
                        if ui.add(resume_btn).clicked() {
                            self.viewport
                                .apply_preset_for_rig(CameraPreset::Back, &self.model.rig);
                            self.viewport.orbit.apply_preset(CameraPreset::Back);
                            self.active_screen = AppScreen::Control;
                        }

                        let disc_btn = egui::Button::new(
                            RichText::new("Disconnect")
                                .strong()
                                .size(13.5)
                                .color(theme::accent_danger_ink()),
                        )
                        .fill(theme::accent_danger_soft())
                        .stroke(Stroke::new(1.0, theme::accent_danger()))
                        .min_size(Vec2::new(108.0, 44.0))
                        .corner_radius(CornerRadius::same(8));
                        if ui.add(disc_btn).clicked() {
                            self.disconnect_transport();
                        }
                    });
                });
            });
    }

    fn render_connection_card(&mut self, ui: &mut egui::Ui) {
        theme::card_frame()
            .inner_margin(Margin::same(22))
            .corner_radius(CornerRadius::same(12))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(
                    RichText::new("Connect to Rocky")
                        .strong()
                        .size(22.0)
                        .color(theme::ink_primary()),
                );
                ui.add_space(4.0);
                ui.label(
                    RichText::new(
                        "Select your controller transport to open directly into the unified Control workspace in safe Teach mode.",
                    )
                    .size(13.5)
                    .color(theme::ink_secondary()),
                );

                ui.add_space(18.0);
                theme::section_heading(ui, "Controller Link");
                ui.add_space(8.0);

                self.transport_option_row(
                    ui,
                    TransportKind::SimKernel,
                    "Simulated Rocky (MCU Twin)",
                    "Runs the exact no_std RP2350 walk & balance kernel locally at 200 Hz.",
                    true,
                );
                ui.add_space(8.0);

                #[cfg(not(any(target_arch = "wasm32", target_os = "android")))]
                let udp_avail = true;
                #[cfg(any(target_arch = "wasm32", target_os = "android"))]
                let udp_avail = false;
                self.transport_option_row(
                    ui,
                    TransportKind::UsbNetworkingUdp,
                    "RP2350 USB-Net UDP (10.42.0.2:7777)",
                    if udp_avail {
                        "Direct wired Ethernet-over-USB link to physical RP2350 humanoid firmware."
                    } else {
                        "Available on Desktop builds for wired RP2350 hardware."
                    },
                    udp_avail,
                );
                ui.add_space(8.0);

                self.transport_option_row(
                    ui,
                    TransportKind::UsbSerialStage2,
                    "RP2350 USB Serial",
                    "Hardware serial bridge (Stage 2 bring-up — use Sim Twin or UDP now).",
                    false,
                );

                ui.add_space(20.0);

                let cta_label = if self.connected {
                    "Reconnect & Open Control"
                } else {
                    "Connect to Robot"
                };
                let connect_btn = egui::Button::new(
                    RichText::new(cta_label)
                        .strong()
                        .size(15.5)
                        .color(Color32::WHITE),
                )
                .fill(theme::accent_primary())
                .stroke(Stroke::new(1.0, theme::accent_primary_dark()))
                .min_size(Vec2::new(ui.available_width(), 50.0))
                .corner_radius(CornerRadius::same(10));

                if ui.add(connect_btn).clicked() {
                    self.connect_active_transport();
                }
            });
    }

    fn transport_option_row(
        &mut self,
        ui: &mut egui::Ui,
        kind: TransportKind,
        title: &str,
        desc: &str,
        enabled: bool,
    ) {
        let selected = self.selected_transport_ui == kind;
        let fill = if !enabled {
            theme::bg_canvas()
        } else if selected {
            theme::accent_primary_soft()
        } else {
            theme::bg_panel()
        };
        let border = if !enabled {
            theme::border_hairline()
        } else if selected {
            theme::accent_primary()
        } else {
            theme::border_hairline()
        };

        let resp = egui::Frame::new()
            .fill(fill)
            .corner_radius(CornerRadius::same(10))
            .inner_margin(Margin::symmetric(14, 12))
            .stroke(Stroke::new(if selected { 1.6 } else { 1.0 }, border))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 12.0;
                    let (dot_rect, _) =
                        ui.allocate_exact_size(Vec2::splat(18.0), egui::Sense::hover());
                    let ring_col = if !enabled {
                        theme::border_strong()
                    } else if selected {
                        theme::accent_primary()
                    } else {
                        theme::ink_muted()
                    };
                    ui.painter()
                        .circle_stroke(dot_rect.center(), 7.5, Stroke::new(1.8, ring_col));
                    if selected {
                        ui.painter()
                            .circle_filled(dot_rect.center(), 4.2, theme::accent_primary());
                    }

                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new(title)
                                .strong()
                                .size(14.0)
                                .color(if enabled {
                                    theme::ink_primary()
                                } else {
                                    theme::ink_muted()
                                }),
                        );
                        ui.label(
                            RichText::new(desc)
                                .size(12.0)
                                .color(if enabled {
                                    theme::ink_secondary()
                                } else {
                                    theme::ink_muted()
                                }),
                        );
                    });
                });
            })
            .response
            .interact(if enabled {
                egui::Sense::click()
            } else {
                egui::Sense::hover()
            });

        if enabled && resp.hovered() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        if enabled && resp.clicked() {
            self.selected_transport_ui = kind;
        }
    }

    fn render_robot_preview_card(&mut self, ui: &mut egui::Ui, preview_h: f32) {
        theme::card_frame()
            .inner_margin(Margin::same(18))
            .corner_radius(CornerRadius::same(12))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new(&self.model.rig.robot_name)
                                .strong()
                                .size(16.0)
                                .color(theme::ink_primary()),
                        );
                        ui.label(
                            RichText::new(format!(
                                "{} DoF · {} links · {}",
                                self.model.rig.joints.len(),
                                self.model.rig.links.len(),
                                self.model.rig.up_axis.label()
                            ))
                            .monospace()
                            .size(12.0)
                            .color(theme::ink_muted()),
                        );
                    });

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let load_btn = egui::Button::new(
                            RichText::new("Load URDF / ZIP")
                                .strong()
                                .size(12.5)
                                .color(theme::ink_primary()),
                        )
                        .fill(theme::bg_subtle())
                        .stroke(Stroke::new(1.0, theme::border_hairline()))
                        .min_size(Vec2::new(124.0, 40.0))
                        .corner_radius(CornerRadius::same(8));
                        if ui.add(load_btn).clicked() {
                            if let Err(err) = self.saver.request_open_urdf_file() {
                                self.model.status_message = err;
                            }
                        }
                    });
                });

                ui.add_space(12.0);

                // Framed daylight 3D studio preview (scroll-safe on touch devices)
                let preview_w = (ui.available_width() - 2.0).max(200.0);
                egui::Frame::new()
                    .fill(theme::bg_canvas())
                    .corner_radius(CornerRadius::same(10))
                    .inner_margin(Margin::same(1))
                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                    .show(ui, |ui| {
                        let (rect, _) = ui.allocate_exact_size(
                            Vec2::new(preview_w, preview_h),
                            egui::Sense::hover(),
                        );
                        let mut child = ui.new_child(
                            egui::UiBuilder::new()
                                .max_rect(rect)
                                .layout(Layout::top_down(Align::LEFT)),
                        );
                        child.set_clip_rect(rect);
                        let telem = self.model.latest_telemetry;
                        let opts = ViewportOptions {
                            show_ghost: self.show_target_ghost
                                && telem.active_mode == ControlMode::Drive,
                            estop_active: self.model.is_estop_active(),
                            hud_blocked: true,
                            show_protractor: false,
                            interactive_drag: false,
                            imu_available: telem.imu.available,
                            imu_pitch_rad: telem.imu.pitch_rad,
                            imu_roll_rad: telem.imu.roll_rad,
                            fall_event_active: self.fall_event_active
                                || (telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF)
                                    && telem.imu.available),
                            world_offset: telem.world_offset(),
                            world_yaw_rad: telem.imu.yaw_rad,
                            world_valid: telem.estimator.valid_mask & estimator_valid::WORLD != 0,
                            dark_mode: self.resolved_dark_mode,
                        };
                        let _ = self.viewport.show(
                            &mut child,
                            self.last_dt_sec,
                            &self.model.rig,
                            &self.model.bundle,
                            &telem.measured_rad,
                            &self.model.target_rad,
                            &self.model.calibration,
                            &telem.current_ma,
                            self.model.selected_joint,
                            opts,
                        );
                    });

                ui.add_space(12.0);

                // Bundled robot model preset (touch-sized)
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = Vec2::new(8.0, 8.0);
                    let is_rocky = self.model.rig.robot_name == "humanoid";
                    let rocky_btn = theme::segmented_button(
                        "Rocky Mk1 (28-DoF)",
                        is_rocky,
                        theme::accent_primary(),
                        Vec2::new(0.0, 40.0),
                    );
                    if ui.add(rocky_btn).clicked() {
                        self.apply_loaded_bundle(AssetBundle::bundled_humanoid());
                    }
                });
            });
    }
}
