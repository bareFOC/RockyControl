//! Single-row unified top bar shared across Home, Train, Teach, and Drive.
//!
//! Keeps navigation consistent in the exact same position on every screen:
//! - Left: Wordmark + persistent segmented nav (`Home | Train` when disconnected,
//!   `Home | Train | Teach | Drive` when connected) + tabular live telemetry strip
//!   (landscape Control view only)
//! - Right: `Tools` (Control), `Follow`, `MCP` / `Fullscreen` (Home, desktop/web),
//!   `Theme`, and always-pinned `E-STOP` (+ `Reset -> Teach` when latched)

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

            // Left Zone: Wordmark + Universal Segmented Nav + Tabular Match Readout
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

            // Persistent Unified Navigation Pill: Home | Train (| Teach | Drive when connected)
            egui::Frame::new()
                .fill(theme::bg_subtle())
                .corner_radius(CornerRadius::same(9))
                .inner_margin(Margin::same(3))
                .stroke(Stroke::new(1.0, theme::border_hairline()))
                .show(ui, |ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    let is_home = self.active_screen == AppScreen::Dashboard;
                    let is_hw = self.active_screen == AppScreen::Hardware;
                    let is_train = self.active_screen == AppScreen::Train;
                    let is_teach = self.active_screen == AppScreen::Control
                        && self.model.requested_mode == ControlMode::Teach;
                    let is_drive = self.active_screen == AppScreen::Control
                        && self.model.requested_mode == ControlMode::Drive;
                    let seg_h = (m.authority_btn_height - 6.0).max(32.0);
                    let seg_w = if is_portrait { 64.0 } else { 76.0 };

                    let home_fg = if is_home {
                        Color32::WHITE
                    } else {
                        theme::ink_secondary()
                    };
                    if theme::icon_button(
                        ui,
                        "Home",
                        home_fg,
                        if is_home {
                            theme::accent_primary()
                        } else {
                            Color32::TRANSPARENT
                        },
                        Stroke::NONE,
                        Vec2::new(seg_w, seg_h),
                        CornerRadius::same(6),
                        12.5,
                        13.0,
                        theme::paint_home_icon,
                    )
                    .on_hover_text("Home dashboard & transport connection")
                    .clicked()
                    {
                        self.active_screen = AppScreen::Dashboard;
                        self.viewport
                            .apply_preset_for_rig(rk_viewport::CameraPreset::Front, &self.model.rig);
                        self.viewport
                            .orbit
                            .apply_preset(rk_viewport::CameraPreset::Front);
                    }

                    let hw_fg = if is_hw {
                        Color32::WHITE
                    } else {
                        theme::ink_secondary()
                    };
                    if theme::icon_button(
                        ui,
                        "Hardware",
                        hw_fg,
                        if is_hw {
                            theme::accent_primary()
                        } else {
                            Color32::TRANSPARENT
                        },
                        Stroke::NONE,
                        Vec2::new(seg_w + 12.0, seg_h),
                        CornerRadius::same(6),
                        12.5,
                        13.0,
                        theme::paint_tools_icon,
                    )
                    .on_hover_text("Hardware setup (Boards & Sensors, Joints & Zero, Health, OTA)")
                    .clicked()
                    {
                        self.active_screen = AppScreen::Hardware;
                    }

                    let train_fg = if is_train {
                        Color32::WHITE
                    } else {
                        theme::ink_secondary()
                    };
                    if theme::icon_button(
                        ui,
                        "Train",
                        train_fg,
                        if is_train {
                            theme::accent_combo()
                        } else {
                            Color32::TRANSPARENT
                        },
                        Stroke::NONE,
                        Vec2::new(seg_w, seg_h),
                        CornerRadius::same(6),
                        12.5,
                        13.0,
                        theme::paint_train_icon,
                    )
                    .on_hover_text("Open training dashboard (Colab live status, plots, logs)")
                    .clicked()
                    {
                        self.open_train_screen();
                    }

                    if self.connected {
                        ui.add_enabled_ui(!estop, |ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            let teach_fg = if is_teach {
                                Color32::WHITE
                            } else {
                                theme::ink_secondary()
                            };
                            if theme::icon_button(
                                ui,
                                "Teach",
                                teach_fg,
                                if is_teach {
                                    theme::accent_primary()
                                } else {
                                    Color32::TRANSPARENT
                                },
                                Stroke::NONE,
                                Vec2::new(seg_w, seg_h),
                                CornerRadius::same(6),
                                12.5,
                                13.0,
                                theme::paint_teach_icon,
                            )
                            .clicked()
                            {
                                self.active_screen = AppScreen::Control;
                                self.model.set_authority_mode(ControlMode::Teach);
                            }

                            let drive_fg = if is_drive {
                                Color32::WHITE
                            } else {
                                theme::ink_secondary()
                            };
                            if theme::icon_button(
                                ui,
                                "Drive",
                                drive_fg,
                                if is_drive {
                                    theme::accent_drive()
                                } else {
                                    Color32::TRANSPARENT
                                },
                                Stroke::NONE,
                                Vec2::new(seg_w, seg_h),
                                CornerRadius::same(6),
                                12.5,
                                12.0,
                                theme::paint_drive_icon,
                            )
                            .clicked()
                            {
                                self.active_screen = AppScreen::Control;
                                self.model.set_authority_mode(ControlMode::Drive);
                            }
                        });
                    }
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
                        ui.spacing_mut().item_spacing.x = 3.0;
                        ui.label(
                            RichText::new("· L")
                                .monospace()
                                .size(12.0)
                                .color(theme::ink_secondary()),
                        );
                        theme::inline_icon(ui, 10.0, |p, c| {
                            theme::paint_dot(p, c, 3.4, l_on, if l_on { theme::accent_nominal() } else { theme::ink_muted() });
                        });
                        ui.label(
                            RichText::new("R")
                                .monospace()
                                .size(12.0)
                                .color(theme::ink_secondary()),
                        );
                        theme::inline_icon(ui, 10.0, |p, c| {
                            theme::paint_dot(p, c, 3.4, r_on, if r_on { theme::accent_nominal() } else { theme::ink_muted() });
                        });
                        ui.spacing_mut().item_spacing.x = 8.0;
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

            // Right Zone: Theme icon at far right corner, E-STOP (+ Reset), Tools, Follow, MCP/Fullscreen
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 7.0;

                // Rightmost corner: crisp vector Theme icon cycling System -> Dark -> Light -> System
                let resolved_name = if self.resolved_dark_mode {
                    "Dark"
                } else {
                    "Light"
                };
                let theme_tip = match self.theme_preference {
                    theme::ThemePreference::System => {
                        format!("Theme: System ({resolved_name}) - Click to switch to Dark")
                    }
                    theme::ThemePreference::Dark => {
                        "Theme: Dark - Click to switch to Light".to_string()
                    }
                    theme::ThemePreference::Light => {
                        "Theme: Light - Click to switch to System".to_string()
                    }
                };
                let theme_fill = theme::bg_subtle();
                let theme_btn = egui::Button::new("")
                    .fill(theme_fill)
                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                    .min_size(Vec2::new(m.authority_btn_height, m.authority_btn_height))
                    .corner_radius(CornerRadius::same(8));
                let theme_resp = ui.add(theme_btn).on_hover_text(theme_tip);
                theme::paint_theme_icon(
                    ui.painter(),
                    theme_resp.rect.center(),
                    17.0,
                    self.theme_preference,
                    theme::ink_primary(),
                    theme_fill,
                );
                if theme_resp.clicked() {
                    self.theme_preference = self.theme_preference.next();
                }

                // Immediately left of Theme icon: icon-only Fullscreen toggle (desktop/web)
                #[cfg(not(target_os = "android"))]
                {
                    let is_fs = self.saver.is_fullscreen(ui.ctx());
                    let fs_fill = if is_fs {
                        theme::accent_primary()
                    } else {
                        theme::bg_subtle()
                    };
                    let fs_fg = if is_fs {
                        Color32::WHITE
                    } else {
                        theme::ink_primary()
                    };
                    let fs_btn = egui::Button::new("")
                        .fill(fs_fill)
                        .stroke(Stroke::new(1.0, theme::border_hairline()))
                        .min_size(Vec2::new(m.authority_btn_height, m.authority_btn_height))
                        .corner_radius(CornerRadius::same(8));
                    let fs_resp = ui.add(fs_btn).on_hover_text(if is_fs {
                        "Exit fullscreen"
                    } else {
                        "Enter fullscreen"
                    });
                    theme::paint_fullscreen_icon(
                        ui.painter(),
                        fs_resp.rect.center(),
                        17.0,
                        is_fs,
                        fs_fg,
                    );
                    if fs_resp.clicked() {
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
                }

                if self.connected || estop {
                    let estop_text = if m.compact_toolbar {
                        "E-STOP"
                    } else {
                        "E-STOP [Space]"
                    };
                    if theme::icon_button(
                        ui,
                        estop_text,
                        Color32::WHITE,
                        theme::accent_danger(),
                        Stroke::new(1.2, theme::accent_danger_ink()),
                        m.estop_size,
                        CornerRadius::same(8),
                        12.5,
                        12.0,
                        theme::paint_stop_icon,
                    )
                    .clicked()
                    {
                        self.mcp.on_estop_disarm();
                        self.model.trigger_estop();
                    }

                    if estop {
                        let reset_lbl = if is_portrait { "Reset" } else { "Reset -> Teach" };
                        if theme::icon_button(
                            ui,
                            reset_lbl,
                            Color32::WHITE,
                            theme::accent_drive(),
                            Stroke::new(1.0, theme::accent_drive_ink()),
                            Vec2::new(
                                if is_portrait { 76.0 } else { 122.0 },
                                m.estop_size.y,
                            ),
                            CornerRadius::same(8),
                            12.5,
                            12.0,
                            |p, c, s, col| theme::paint_rotate_arrow(p, c, s * 0.40, true, col),
                        )
                        .clicked()
                        {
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
                    let tools_fg = if drawer_open {
                        Color32::WHITE
                    } else {
                        theme::ink_primary()
                    };
                    let tools_fill = if drawer_open {
                        theme::accent_primary()
                    } else {
                        theme::bg_subtle()
                    };
                    let tools_stroke = Stroke::new(
                        1.0,
                        if drawer_open {
                            theme::accent_primary_dark()
                        } else {
                            theme::border_strong()
                        },
                    );
                    let resp = theme::icon_button(
                        ui,
                        "Tools",
                        tools_fg,
                        tools_fill,
                        tools_stroke,
                        Vec2::new(if is_portrait { 76.0 } else { 86.0 }, m.authority_btn_height),
                        CornerRadius::same(8),
                        12.5,
                        12.5,
                        if drawer_open {
                            theme::paint_close_x
                        } else {
                            theme::paint_tools_icon
                        },
                    )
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

                // Desktop/Web MCP button kept accessible from Home Dashboard (and Setup tab in Control)
                #[cfg(not(target_os = "android"))]
                if self.active_screen == AppScreen::Dashboard {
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
                    if theme::icon_button(
                        ui,
                        mcp_lbl,
                        mcp_txt,
                        mcp_fill,
                        Stroke::new(1.0, mcp_stroke),
                        Vec2::new(0.0, m.authority_btn_height),
                        CornerRadius::same(8),
                        12.5,
                        12.5,
                        theme::paint_mcp_icon,
                    )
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
                        "Follow"
                    } else if following {
                        "Follow ON"
                    } else {
                        "Follow"
                    };
                    let follow_fg = if following {
                        Color32::WHITE
                    } else {
                        theme::ink_secondary()
                    };
                    let follow_resp = theme::icon_button(
                        ui,
                        follow_lbl,
                        follow_fg,
                        if following {
                            theme::accent_combo()
                        } else {
                            theme::bg_subtle()
                        },
                        Stroke::new(
                            1.0,
                            if following {
                                theme::accent_combo()
                            } else {
                                theme::border_hairline()
                            },
                        ),
                        Vec2::new(
                            if m.compact_toolbar || is_portrait {
                                70.0
                            } else {
                                92.0
                            },
                            m.authority_btn_height,
                        ),
                        CornerRadius::same(8),
                        12.0,
                        13.0,
                        theme::paint_eye_icon,
                    )
                    .on_hover_text(
                        "Follow agentic MCP actions: auto-switch to Train for training_* calls and auto-scroll logs & activity feed",
                    );
                    if follow_resp.clicked() {
                        self.mcp.set_follow_agent(!following);
                    }
                }
            });
        });
    }
}
