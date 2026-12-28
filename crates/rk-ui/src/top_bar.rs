//! Single-row Robo-One Competition HUD Bar shared across Home Dashboard and Control Screen.
//!
//! Keeps competition piloting sharp and legible:
//! - Left: `< Back`, wordmark, segmented `Teach | Drive` authority toggle, and unboxed tabular
//!   gait phase / heading / battery voltage / foot-load / control-rate readouts
//! - Right: `Tools` collapsible drawer button (with fault/playback dot),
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
            if matches!(self.active_screen, AppScreen::Control | AppScreen::Train) {
                let back_btn = egui::Button::new(
                    RichText::new("< Back")
                        .strong()
                        .size(13.0)
                        .color(theme::ink_primary()),
                )
                .fill(theme::bg_subtle())
                .stroke(Stroke::new(1.0, theme::border_hairline()))
                .min_size(Vec2::new(72.0, m.authority_btn_height))
                .corner_radius(CornerRadius::same(8));
                if ui.add(back_btn).on_hover_text("Back to dashboard").clicked() {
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
                    .color(theme::ink_primary()),
                );
            }

            if (self.connected && self.active_screen == AppScreen::Control)
                || self.active_screen == AppScreen::Train
            {
                // Segmented Mode Toggle: Train | Teach | Drive
                egui::Frame::new()
                    .fill(theme::bg_subtle())
                    .corner_radius(CornerRadius::same(9))
                    .inner_margin(Margin::same(3))
                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                    .show(ui, |ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        let is_train = self.active_screen == AppScreen::Train;
                        let is_teach = !is_train && self.model.requested_mode == ControlMode::Teach;
                        let is_drive = !is_train && self.model.requested_mode == ControlMode::Drive;
                        let seg_h = (m.authority_btn_height - 6.0).max(32.0);
                        let seg_w = if is_portrait { 52.0 } else { 62.0 };

                        let train_btn = egui::Button::new(
                            RichText::new("Train")
                                .strong()
                                .size(12.5)
                                .color(if is_train {
                                    Color32::WHITE
                                } else {
                                    theme::ink_secondary()
                                }),
                        )
                        .fill(if is_train {
                            theme::accent_combo()
                        } else {
                            Color32::TRANSPARENT
                        })
                        .stroke(Stroke::NONE)
                        .min_size(Vec2::new(seg_w, seg_h))
                        .corner_radius(CornerRadius::same(6));
                        if ui
                            .add(train_btn)
                            .on_hover_text("Open training workbench (torque audit, presets, live bridge, policy gate)")
                            .clicked()
                        {
                            self.open_train_screen();
                        }

                        ui.add_enabled_ui(self.connected && !estop, |ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            let teach_btn = egui::Button::new(
                                RichText::new("Teach")
                                    .strong()
                                    .size(12.5)
                                    .color(if is_teach {
                                        Color32::WHITE
                                    } else {
                                        theme::ink_secondary()
                                    }),
                            )
                            .fill(if is_teach {
                                theme::accent_primary()
                            } else {
                                Color32::TRANSPARENT
                            })
                            .stroke(Stroke::NONE)
                            .min_size(Vec2::new(seg_w, seg_h))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add(teach_btn).clicked() {
                                self.active_screen = AppScreen::Control;
                                self.model.set_authority_mode(ControlMode::Teach);
                            }

                            let drive_btn = egui::Button::new(
                                RichText::new("Drive")
                                    .strong()
                                    .size(12.5)
                                    .color(if is_drive {
                                        Color32::WHITE
                                    } else {
                                        theme::ink_secondary()
                                    }),
                            )
                            .fill(if is_drive {
                                theme::accent_drive()
                            } else {
                                Color32::TRANSPARENT
                            })
                            .stroke(Stroke::NONE)
                            .min_size(Vec2::new(seg_w, seg_h))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add(drive_btn).clicked() {
                                self.active_screen = AppScreen::Control;
                                self.model.set_authority_mode(ControlMode::Drive);
                            }
                        });
                    });

                // Unboxed tabular live match status (Landscape, Control view only)
                if !is_portrait && self.connected && self.active_screen == AppScreen::Control {
                    ui.separator();

                    let fallen = telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF);
                    let phase = telem.balance.uvc_phase;
                    let is_supine_rest = telem.active_mode == ControlMode::Teach
                        && !fallen
                        && telem.imu.available
                        && telem.imu.pitch_rad <= -1.25
                        && telem.imu.roll_rad.abs() < 0.75;
                    let is_jogging = phase == uvc_phase::WALKING
                        && self.model.walk_cmd.locomotion_mode == rk_proto::LocomotionMode::Walk
                        && self.model.walk_cmd.vx.abs() > 0.65_f32;
                    let (phase_txt, phase_col) = if fallen {
                        ("FALL", theme::accent_danger())
                    } else if uvc_phase::is_standup_active(phase) {
                        (uvc_phase::label(phase), theme::accent_drive())
                    } else if uvc_phase::is_park_active(phase) {
                        ("PARK", theme::accent_drive())
                    } else if is_supine_rest {
                        ("SUPINE", theme::accent_primary())
                    } else if phase == uvc_phase::FALL_TUCK {
                        ("TUCK", theme::accent_danger())
                    } else if uvc_phase::is_crawl_active(phase) {
                        (uvc_phase::label(phase), theme::accent_drive())
                    } else if is_jogging {
                        ("JOG", theme::accent_primary())
                    } else if phase == uvc_phase::WALKING {
                        ("WALK", theme::accent_primary())
                    } else if phase == uvc_phase::ACTIVE_CATCH_STEP {
                        ("CATCH", theme::accent_drive())
                    } else if phase == uvc_phase::READY_WATCH {
                        ("READY", theme::accent_nominal())
                    } else {
                        (uvc_phase::label(phase), theme::ink_secondary())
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
                            .color(theme::ink_secondary()),
                    );

                    let under_v = telem.faults.contains(FaultFlags::UNDER_VOLTAGE);
                    let volt_color = if under_v {
                        theme::accent_danger()
                    } else {
                        theme::accent_nominal()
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
                                .color(theme::ink_secondary()),
                            );
                        }

                        let shortfall = self.sim_catchup_cap_hit || self.control_rate_hz < 190.0;
                        let hz_col = if shortfall {
                            theme::accent_drive()
                        } else {
                            theme::ink_muted()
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

            // Right Zone: Always-pinned E-STOP (+ Reset) and Tools Drawer toggle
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
                    .fill(theme::accent_danger())
                    .stroke(Stroke::new(1.2, theme::accent_danger_ink()))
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
                        .fill(theme::accent_drive())
                        .stroke(Stroke::new(1.0, theme::accent_drive_ink()))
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

                // Control Screen quick toggle: Tools Drawer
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
                                theme::ink_primary()
                            }),
                    )
                    .fill(if drawer_open {
                        theme::accent_primary()
                    } else {
                        theme::bg_subtle()
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if drawer_open {
                            theme::accent_primary_dark()
                        } else {
                            theme::border_strong()
                        },
                    ))
                    .min_size(Vec2::new(if is_portrait { 68.0 } else { 82.0 }, m.authority_btn_height))
                    .corner_radius(CornerRadius::same(8));

                    let resp = ui
                        .add(tools_btn)
                        .on_hover_text("Open collapsible engineering drawer (Joints, Moves, Tune, Telemetry, Setup)");
                    if !drawer_open && (has_fault || has_playback) {
                        let dot_col = if has_fault {
                            theme::accent_danger()
                        } else {
                            theme::accent_nominal()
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
                }

                // Dashboard quick-entry button to the dedicated Train tab
                if self.active_screen == AppScreen::Dashboard {
                    let train_btn = egui::Button::new(
                        RichText::new("Train")
                            .strong()
                            .size(12.5)
                            .color(theme::accent_combo()),
                    )
                    .fill(theme::accent_combo_soft())
                    .stroke(Stroke::new(1.0, theme::accent_combo()))
                    .min_size(Vec2::new(if is_portrait { 58.0 } else { 70.0 }, m.authority_btn_height))
                    .corner_radius(CornerRadius::same(8));
                    if ui
                        .add(train_btn)
                        .on_hover_text("Open dedicated Train tab (torque audit, presets, live Fedora bridge)")
                        .clicked()
                    {
                        self.open_train_screen();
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
                                theme::ink_secondary()
                            }),
                    )
                    .fill(if is_fs {
                        theme::accent_primary()
                    } else {
                        theme::bg_subtle()
                    })
                    .stroke(Stroke::new(1.0, theme::border_hairline()))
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
                            theme::ink_muted(),
                            theme::bg_subtle(),
                            theme::border_hairline(),
                        )
                    } else if mcp_armed {
                        (
                            "MCP Armed",
                            theme::accent_drive_ink(),
                            theme::accent_drive_soft(),
                            theme::accent_drive(),
                        )
                    } else {
                        (
                            "MCP Ready",
                            theme::accent_primary_dark(),
                            theme::accent_primary_soft(),
                            theme::accent_primary(),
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

                // Always-accessible Follow Agent toggle (auto-follows MCP training calls & logs)
                #[cfg(not(target_os = "android"))]
                {
                    let following = self.mcp.follow_agent;
                    let follow_lbl = if m.compact_toolbar || is_portrait {
                        if following { "Follow ●" } else { "Follow" }
                    } else if following {
                        "Follow ON"
                    } else {
                        "Follow"
                    };
                    let follow_btn = egui::Button::new(
                        RichText::new(follow_lbl).strong().size(12.0).color(if following {
                            Color32::WHITE
                        } else {
                            theme::ink_secondary()
                        }),
                    )
                    .fill(if following {
                        theme::accent_combo()
                    } else {
                        theme::bg_subtle()
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if following {
                            theme::accent_combo()
                        } else {
                            theme::border_hairline()
                        },
                    ))
                    .min_size(Vec2::new(
                        if m.compact_toolbar || is_portrait {
                            58.0
                        } else {
                            78.0
                        },
                        m.authority_btn_height,
                    ))
                    .corner_radius(CornerRadius::same(8));
                    let follow_resp = ui.add(follow_btn).on_hover_text(
                        "Follow agentic MCP actions: auto-switch to Train for training_* calls and auto-scroll logs & activity feed",
                    );
                    if follow_resp.clicked() {
                        self.mcp.set_follow_agent(!following);
                    }
                }

                // Always-accessible Theme toggle: cycles System (Auto) -> Dark -> Light
                let theme_lbl = if m.compact_toolbar || is_portrait {
                    self.theme_preference.short_label().to_string()
                } else {
                    format!("Theme: {}", self.theme_preference.short_label())
                };
                let resolved_name = if self.resolved_dark_mode {
                    "Dark"
                } else {
                    "Light"
                };
                let theme_tip = match self.theme_preference {
                    theme::ThemePreference::System => format!(
                        "Theme: System ({resolved_name}) — Click to switch to Dark, Light, or System"
                    ),
                    theme::ThemePreference::Dark => {
                        "Theme: Dark — Click to switch to Light, System, or Dark".to_string()
                    }
                    theme::ThemePreference::Light => {
                        "Theme: Light — Click to switch to System, Dark, or Light".to_string()
                    }
                };
                let theme_btn = egui::Button::new(
                    RichText::new(theme_lbl)
                        .strong()
                        .size(12.0)
                        .color(theme::ink_primary()),
                )
                .fill(theme::bg_subtle())
                .stroke(Stroke::new(1.0, theme::border_hairline()))
                .min_size(Vec2::new(
                    if m.compact_toolbar || is_portrait {
                        54.0
                    } else {
                        94.0
                    },
                    m.authority_btn_height,
                ))
                .corner_radius(CornerRadius::same(8));
                if ui.add(theme_btn).on_hover_text(theme_tip).clicked() {
                    self.theme_preference = self.theme_preference.next();
                }
            });
        });
    }
}
