//! Single-row Daylight Command Bar shared across Home Dashboard and Unified Control Workspace.
//!
//! Keeps tablet piloting uncluttered: `< Home`, wordmark, unboxed tabular voltage/rate,
//! segmented `Teach | Drive` authority toggle, and always-pinned `E-STOP`.

use egui::{Color32, CornerRadius, Margin, RichText, Stroke, Vec2};
use rk_proto::{ControlMode, FaultFlags};

use crate::{AppScreen, RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_top_toolbar(&mut self, ui: &mut egui::Ui) {
        let estop = self.model.is_estop_active();
        let volts = (self.model.latest_telemetry.bus_voltage_mv as f32) / 1000.0;
        let m = self.ui_metrics;
        let is_portrait = m.form_factor.is_portrait();

        ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;

            // Left Zone: Navigation + Wordmark + Tabular Telemetry
            if self.active_screen == AppScreen::Control {
                let back_btn = egui::Button::new(
                    RichText::new("< Home")
                        .strong()
                        .size(13.0)
                        .color(theme::INK_PRIMARY),
                )
                .fill(theme::BG_SUBTLE)
                .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                .min_size(Vec2::new(78.0, m.authority_btn_height))
                .corner_radius(CornerRadius::same(8));
                if ui.add(back_btn).clicked() {
                    self.active_screen = AppScreen::Dashboard;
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
                    .size(16.0)
                    .color(theme::INK_PRIMARY),
                );
            }

            if self.connected && self.active_screen == AppScreen::Control {
                // Unboxed tabular live bus voltage & control rate (zero-pill discipline)
                let under_v = self
                    .model
                    .latest_telemetry
                    .faults
                    .contains(FaultFlags::UNDER_VOLTAGE);
                let volt_color = if under_v {
                    theme::ACCENT_DANGER
                } else {
                    theme::ACCENT_NOMINAL
                };

                if !is_portrait {
                    ui.separator();
                    ui.label(
                        RichText::new(format!("{volts:.1} V"))
                            .monospace()
                            .strong()
                            .size(13.0)
                            .color(volt_color),
                    );
                    if !m.compact_toolbar {
                        let shortfall = self.sim_catchup_cap_hit || self.control_rate_hz < 190.0;
                        let hz_col = if shortfall {
                            theme::ACCENT_DRIVE
                        } else {
                            theme::INK_MUTED
                        };
                        ui.label(
                            RichText::new(format!("· {:.0} Hz", self.control_rate_hz))
                                .monospace()
                                .size(12.5)
                                .color(hz_col),
                        );
                    }
                }

                ui.separator();

                // Segmented Authority Toggle: Teach | Drive (recessed daylight tray)
                egui::Frame::new()
                    .fill(theme::BG_SUBTLE)
                    .corner_radius(CornerRadius::same(9))
                    .inner_margin(Margin::same(3))
                    .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                    .show(ui, |ui| {
                        ui.add_enabled_ui(!estop, |ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            let is_teach = self.model.requested_mode == ControlMode::Teach;
                            let is_drive = self.model.requested_mode == ControlMode::Drive;
                            let seg_h = (m.authority_btn_height - 6.0).max(34.0);
                            let seg_w = if is_portrait { 64.0 } else { 74.0 };

                            let teach_btn = egui::Button::new(
                                RichText::new("Teach")
                                    .strong()
                                    .size(13.0)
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
                                    .size(13.0)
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
            }

            // Right Zone: Always-pinned E-Stop (+ Reset when active) on Control, or utility actions on Home
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 8.0;

                if self.connected || estop {
                    let estop_text = if m.compact_toolbar {
                        "E-STOP"
                    } else {
                        "E-STOP [Space]"
                    };
                    let estop_btn = egui::Button::new(
                        RichText::new(estop_text)
                            .strong()
                            .size(13.5)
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
                        let reset_lbl = if is_portrait {
                            "Reset"
                        } else {
                            "Reset → Teach"
                        };
                        let reset_btn = egui::Button::new(
                            RichText::new(reset_lbl)
                                .strong()
                                .size(13.0)
                                .color(Color32::WHITE),
                        )
                        .fill(theme::ACCENT_DRIVE)
                        .stroke(Stroke::new(1.0, theme::ACCENT_DRIVE_INK))
                        .min_size(Vec2::new(
                            if is_portrait { 76.0 } else { 118.0 },
                            m.estop_size.y,
                        ))
                        .corner_radius(CornerRadius::same(8));

                        if ui.add(reset_btn).clicked() {
                            self.manual_reset_upright_and_clear();
                        }
                    }
                }

                // Desktop/Web MCP button kept accessible from Home Dashboard (and Setup workbench in Control)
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
