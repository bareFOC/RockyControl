//! Single-row Robo-One Competition HUD Bar shared across Home Dashboard and Control Screen.
//!
//! Keeps competition piloting sharp and legible:
//! - Left: `< Home`, wordmark, segmented `Teach | Drive` authority toggle, and unboxed tabular
//!   gait phase / heading / battery voltage / foot-load / control-rate readouts
//! - Right: `Rear | Front` quick-view snap, `Tools` collapsible drawer button (with fault/playback dot),
//!   and always-pinned high-visibility `E-STOP` (+ `Reset` when active)

use egui::{Color32, CornerRadius, Margin, RichText, Stroke, Vec2, pos2};
use rk_proto::{ControlMode, FaultFlags, estimator_valid, uvc_phase};

use crate::{AppScreen, RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_top_toolbar(&mut self, ui: &mut egui::Ui) {
        let estop = self.model.is_estop_active();
        let telem = self.model.latest_telemetry;
        let volts = (telem.bus_voltage_mv as f32) / 1000.0;
        let m = self.ui_metrics;
        let is_portrait = m.form_factor.is_portrait();

        ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;

            // Left Zone: Navigation + Wordmark + Authority Toggle + Tabular Match Readout
            if self.active_screen == AppScreen::Control {
                let back_btn = egui::Button::new(
                    RichText::new("< Home")
                        .strong()
                        .size(13.0)
                        .color(theme::INK_PRIMARY),
                )
                .fill(theme::BG_SUBTLE)
                .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                .min_size(Vec2::new(74.0, m.authority_btn_height))
                .corner_radius(CornerRadius::same(8));
                if ui.add(back_btn).clicked() {
                    self.active_screen = AppScreen::Dashboard;
                    self.viewport
                        .apply_preset_for_rig(rk_viewport::CameraPreset::Front, &self.model.rig);
                    self.viewport
                        .orbit
                        .apply_preset(rk_viewport::CameraPreset::Front);
                }
            }

            if !is_portrait || self.active_screen == AppScreen::Dashboard {
                ui.label(
                    RichText::new(if m.compact_toolbar {
                        "Rocky"
                    } else {
                        "Rocky Studio"
                    })
                    .strong()
                    .size(15.5)
                    .color(theme::INK_PRIMARY),
                );
            }

            if self.connected && self.active_screen == AppScreen::Control {
                // Segmented Authority Toggle: Teach | Drive
                egui::Frame::new()
                    .fill(theme::BG_SUBTLE)
                    .corner_radius(CornerRadius::same(9))
                    .inner_margin(Margin::same(3))
                    .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                    .show(ui, |ui| {
                        ui.add_enabled_ui(!estop, |ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            let is_teach = self.model.requested_mode == ControlMode::Teach;
                            let is_drive = self.model.requested_mode == ControlMode::Drive;
                            let seg_h = (m.authority_btn_height - 6.0).max(32.0);
                            let seg_w = if is_portrait { 56.0 } else { 66.0 };

                            let teach_btn = egui::Button::new(
                                RichText::new("Teach")
                                    .strong()
                                    .size(12.5)
                                    .color(if is_teach {
                                        Color32::WHITE
                                    } else {
                                        theme::INK_SECONDARY
                                    }),
                            )
                            .fill(if is_teach {
                                theme::ACCENT_PRIMARY
                            } else {
                                Color32::TRANSPARENT
                            })
                            .stroke(Stroke::NONE)
                            .min_size(Vec2::new(seg_w, seg_h))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add(teach_btn).clicked() {
                                self.model.set_authority_mode(ControlMode::Teach);
                            }

                            let drive_btn = egui::Button::new(
                                RichText::new("Drive")
                                    .strong()
                                    .size(12.5)
                                    .color(if is_drive {
                                        Color32::WHITE
                                    } else {
                                        theme::INK_SECONDARY
                                    }),
                            )
                            .fill(if is_drive {
                                theme::ACCENT_DRIVE
                            } else {
                                Color32::TRANSPARENT
                            })
                            .stroke(Stroke::NONE)
                            .min_size(Vec2::new(seg_w, seg_h))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add(drive_btn).clicked() {
                                self.model.set_authority_mode(ControlMode::Drive);
                            }
                        });
                    });

                // Unboxed tabular live match status (Landscape)
                if !is_portrait {
                    ui.separator();

                    let fallen = telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF);
                    let phase = telem.balance.uvc_phase;
                    let (phase_txt, phase_col) = if fallen {
                        ("FALL", theme::ACCENT_DANGER)
                    } else if phase == uvc_phase::FALL_TUCK {
                        ("TUCK", theme::ACCENT_DANGER)
                    } else if phase == uvc_phase::WALKING {
                        ("WALK", theme::ACCENT_PRIMARY)
                    } else if phase == uvc_phase::ACTIVE_CATCH_STEP {
                        ("CATCH", theme::ACCENT_DRIVE)
                    } else if phase == uvc_phase::READY_WATCH {
                        ("READY", theme::ACCENT_NOMINAL)
                    } else {
                        (uvc_phase::label(phase), theme::INK_SECONDARY)
                    };
                    ui.label(
                        RichText::new(phase_txt)
                            .monospace()
                            .strong()
                            .size(12.5)
                            .color(phase_col),
                    );

                    let hdg_deg = if telem.imu.yaw_rad.is_finite() {
                        telem.imu.yaw_rad.to_degrees().rem_euclid(360.0)
                    } else {
                        0.0
                    };
                    ui.label(
                        RichText::new(format!("· HDG {:03.0}°", hdg_deg))
                            .monospace()
                            .size(12.0)
                            .color(theme::INK_SECONDARY),
                    );

                    let under_v = telem.faults.contains(FaultFlags::UNDER_VOLTAGE);
                    let volt_color = if under_v {
                        theme::ACCENT_DANGER
                    } else {
                        theme::ACCENT_NOMINAL
                    };
                    ui.label(
                        RichText::new(format!("· {volts:.1} V"))
                            .monospace()
                            .strong()
                            .size(12.5)
                            .color(volt_color),
                    );

                    if !m.compact_toolbar {
                        let grf_valid = telem.estimator.valid_mask & estimator_valid::GRF != 0;
                        if grf_valid {
                            let l_on = telem.estimator.contact_mask & 0b10 != 0;
                            let r_on = telem.estimator.contact_mask & 0b01 != 0;
                            ui.label(
                                RichText::new(format!(
                                    "· L{} R{}",
                                    if l_on { "●" } else { "○" },
                                    if r_on { "●" } else { "○" }
                                ))
                                .monospace()
                                .size(12.0)
                                .color(theme::INK_SECONDARY),
                            );
                        }

                        let shortfall = self.sim_catchup_cap_hit || self.control_rate_hz < 190.0;
                        let hz_col = if shortfall {
                            theme::ACCENT_DRIVE
                        } else {
                            theme::INK_MUTED
                        };
                        ui.label(
                            RichText::new(format!("· {:.0} Hz", self.control_rate_hz))
                                .monospace()
                                .size(12.0)
                                .color(hz_col),
                        );
                    }
                }
            }

            // Right Zone: Always-pinned E-STOP (+ Reset), Tools Drawer toggle, Front Lock toggle
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 7.0;

                if self.connected || estop {
                    let estop_text = if m.compact_toolbar {
                        "E-STOP"
                    } else {
                        "E-STOP [Space]"
                    };
                    let estop_btn = egui::Button::new(
                        RichText::new(estop_text)
                            .strong()
                            .size(13.0)
                            .color(Color32::WHITE),
                    )
                    .fill(theme::ACCENT_DANGER)
                    .stroke(Stroke::new(1.2, theme::ACCENT_DANGER_INK))
                    .min_size(m.estop_size)
                    .corner_radius(CornerRadius::same(8));

                    if ui.add(estop_btn).clicked() {
                        self.mcp.on_estop_disarm();
                        self.model.trigger_estop();
                    }

                    if estop {
                        let reset_lbl = if is_portrait { "Reset" } else { "Reset → Teach" };
                        let reset_btn = egui::Button::new(
                            RichText::new(reset_lbl)
                                .strong()
                                .size(12.5)
                                .color(Color32::WHITE),
                        )
                        .fill(theme::ACCENT_DRIVE)
                        .stroke(Stroke::new(1.0, theme::ACCENT_DRIVE_INK))
                        .min_size(Vec2::new(
                            if is_portrait { 68.0 } else { 110.0 },
                            m.estop_size.y,
                        ))
                        .corner_radius(CornerRadius::same(8));

                        if ui.add(reset_btn).clicked() {
                            self.manual_reset_upright_and_clear();
                        }
                    }
                }

                // Control Screen quick toggles: Tools Drawer + Front Lock
                if self.connected && self.active_screen == AppScreen::Control {
                    let drawer_open = self.active_tool.is_some();
                    let has_fault =
                        self.fall_event_active || !self.model.latest_telemetry.faults.is_empty();
                    let has_playback = self.model.playback.is_some();
                    let tools_lbl = if drawer_open { "Tools ✕" } else { "Tools" };
                    let tools_btn = egui::Button::new(
                        RichText::new(tools_lbl)
                            .strong()
                            .size(12.5)
                            .color(if drawer_open {
                                Color32::WHITE
                            } else {
                                theme::INK_PRIMARY
                            }),
                    )
                    .fill(if drawer_open {
                        theme::ACCENT_PRIMARY
                    } else {
                        theme::BG_SUBTLE
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if drawer_open {
                            theme::ACCENT_PRIMARY_DARK
                        } else {
                            theme::BORDER_STRONG
                        },
                    ))
                    .min_size(Vec2::new(if is_portrait { 68.0 } else { 82.0 }, m.authority_btn_height))
                    .corner_radius(CornerRadius::same(8));

                    let resp = ui
                        .add(tools_btn)
                        .on_hover_text("Open collapsible engineering drawer (Joints, Moves, Tune, Telemetry, Setup)");
                    if !drawer_open && (has_fault || has_playback) {
                        let dot_col = if has_fault {
                            theme::ACCENT_DANGER
                        } else {
                            theme::ACCENT_NOMINAL
                        };
                        ui.painter().circle_filled(
                            pos2(resp.rect.right() - 8.0, resp.rect.top() + 8.0),
                            4.0,
                            dot_col,
                        );
                    }
                    if resp.clicked() {
                        if drawer_open {
                            self.active_tool = None;
                        } else {
                            self.active_tool = Some(self.last_tool);
                        }
                    }

                    if !is_portrait {
                        let is_rear = self.viewport.orbit.yaw_rad.abs() > std::f32::consts::FRAC_PI_2;
                        egui::Frame::new()
                            .fill(theme::BG_SUBTLE)
                            .corner_radius(CornerRadius::same(9))
                            .inner_margin(Margin::same(3))
                            .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                            .show(ui, |ui| {
                                ui.spacing_mut().item_spacing.x = 3.0;
                                let seg_h = (m.authority_btn_height - 6.0).max(32.0);

                                let front_btn = egui::Button::new(
                                    RichText::new("Front")
                                        .strong()
                                        .size(12.0)
                                        .color(if !is_rear {
                                            theme::ACCENT_PRIMARY_DARK
                                        } else {
                                            theme::INK_SECONDARY
                                        }),
                                )
                                .fill(if !is_rear {
                                    theme::ACCENT_PRIMARY_SOFT
                                } else {
                                    Color32::TRANSPARENT
                                })
                                .stroke(Stroke::NONE)
                                .min_size(Vec2::new(48.0, seg_h))
                                .corner_radius(CornerRadius::same(6));
                                if ui
                                    .add(front_btn)
                                    .on_hover_text("Snap view facing Rocky's front (+Z) — drag viewport freely to rotate")
                                    .clicked()
                                {
                                    self.viewport.apply_preset_for_rig(
                                        rk_viewport::CameraPreset::Front,
                                        &self.model.rig,
                                    );
                                }

                                let rear_btn = egui::Button::new(
                                    RichText::new("Rear")
                                        .strong()
                                        .size(12.0)
                                        .color(if is_rear {
                                            theme::ACCENT_PRIMARY_DARK
                                        } else {
                                            theme::INK_SECONDARY
                                        }),
                                )
                                .fill(if is_rear {
                                    theme::ACCENT_PRIMARY_SOFT
                                } else {
                                    Color32::TRANSPARENT
                                })
                                .stroke(Stroke::NONE)
                                .min_size(Vec2::new(48.0, seg_h))
                                .corner_radius(CornerRadius::same(6));
                                if ui
                                    .add(rear_btn)
                                    .on_hover_text("Snap behind-the-robot game view — drag viewport freely to rotate")
                                    .clicked()
                                {
                                    self.viewport.apply_preset_for_rig(
                                        rk_viewport::CameraPreset::Back,
                                        &self.model.rig,
                                    );
                                }
                            });
                    }
                }

                // Desktop/Web MCP & Fullscreen kept accessible from Home Dashboard (and Setup tab in Control)
                #[cfg(not(target_os = "android"))]
                if self.active_screen == AppScreen::Dashboard {
                    let is_fs = self.saver.is_fullscreen(ui.ctx());
                    let fs_btn = egui::Button::new(
                        RichText::new(if is_fs { "Exit Full" } else { "Fullscreen" })
                            .size(12.5)
                            .color(if is_fs {
                                Color32::WHITE
                            } else {
                                theme::INK_SECONDARY
                            }),
                    )
                    .fill(if is_fs {
                        theme::ACCENT_PRIMARY
                    } else {
                        theme::BG_SUBTLE
                    })
                    .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                    .min_size(Vec2::new(0.0, m.authority_btn_height))
                    .corner_radius(CornerRadius::same(8));
                    if ui
                        .add(fs_btn)
                        .on_hover_text("Toggle fullscreen workstation window")
                        .clicked()
                    {
                        match self.saver.toggle_fullscreen(ui.ctx()) {
                            Ok(now_fs) => {
                                self.model.status_message = if now_fs {
                                    "Entered fullscreen workstation mode.".to_string()
                                } else {
                                    "Exited fullscreen mode.".to_string()
                                };
                            }
                            Err(err) => {
                                self.model.status_message = err;
                            }
                        }
                    }

                    let mcp_enabled = self.mcp.policy.enabled;
                    let mcp_armed = self.mcp.policy.drive_armed;
                    let (mcp_lbl, mcp_txt, mcp_fill, mcp_stroke) = if !mcp_enabled {
                        (
                            "MCP Off",
                            theme::INK_MUTED,
                            theme::BG_SUBTLE,
                            theme::BORDER_HAIRLINE,
                        )
                    } else if mcp_armed {
                        (
                            "MCP Armed",
                            theme::ACCENT_DRIVE_INK,
                            theme::ACCENT_DRIVE_SOFT,
                            theme::ACCENT_DRIVE,
                        )
                    } else {
                        (
                            "MCP Ready",
                            theme::ACCENT_PRIMARY_DARK,
                            theme::ACCENT_PRIMARY_SOFT,
                            theme::ACCENT_PRIMARY,
                        )
                    };
                    let mcp_btn = egui::Button::new(
                        RichText::new(mcp_lbl).strong().size(12.5).color(mcp_txt),
                    )
                    .fill(mcp_fill)
                    .stroke(Stroke::new(1.0, mcp_stroke))
                    .min_size(Vec2::new(0.0, m.authority_btn_height))
                    .corner_radius(CornerRadius::same(8));
                    if ui
                        .add(mcp_btn)
                        .on_hover_text("Open MCP Agent Access panel, setup snippets & live tool log")
                        .clicked()
                    {
                        self.mcp.drawer_open = !self.mcp.drawer_open;
                    }
                }
            });
        });
    }
}
