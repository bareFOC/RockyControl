//! Single-row unified top bar shared across Home, Hardware, Train, and Control.
//!
//! - Left: Wordmark + tabular live telemetry strip (landscape Control view only)
//! - Right: `Follow`, `MCP` / `Fullscreen` (Home, desktop/web), `Theme`, and always-pinned `E-STOP`

use egui::{Color32, CornerRadius, RichText, Stroke, Vec2};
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
                    ("Fallen", theme::accent_danger())
                } else if uvc_phase::is_standup_active(phase) {
                    ("Getting Up", theme::accent_drive())
                } else if uvc_phase::is_park_active(phase) {
                    ("Resting", theme::accent_drive())
                } else if is_supine_rest {
                    ("Lying Down", theme::accent_primary())
                } else if phase == uvc_phase::FALL_TUCK {
                    ("Protected", theme::accent_danger())
                } else if uvc_phase::is_crawl_active(phase) {
                    ("Crawling", theme::accent_drive())
                } else if is_jogging {
                    ("Running", theme::accent_primary())
                } else if phase == uvc_phase::WALKING {
                    ("Walking", theme::accent_primary())
                } else if phase == uvc_phase::ACTIVE_CATCH_STEP {
                    ("Balancing", theme::accent_drive())
                } else if phase == uvc_phase::READY_WATCH {
                    ("Ready", theme::accent_nominal())
                } else {
                    ("Ready", theme::ink_secondary())
                };
                ui.label(
                    RichText::new(phase_txt)
                        .strong()
                        .size(12.5)
                        .color(phase_col),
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
                    if theme::icon_button(
                        ui,
                        "STOP",
                        Color32::WHITE,
                        theme::accent_danger(),
                        Stroke::new(1.2, theme::accent_danger_ink()),
                        m.estop_size,
                        CornerRadius::same(8),
                        12.5,
                        12.0,
                        theme::paint_stop_icon,
                    )
                    .on_hover_text("Emergency Stop (Space)")
                    .clicked()
                    {
                        self.mcp.on_estop_disarm();
                        self.model.trigger_estop();
                    }

                    if estop {
                        if theme::icon_button(
                            ui,
                            "Reset",
                            Color32::WHITE,
                            theme::accent_drive(),
                            Stroke::new(1.0, theme::accent_drive_ink()),
                            Vec2::new(82.0, m.estop_size.y),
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

                // Control Tools live in the left sidebar (`sidebar.rs`).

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
                {
                    let following = self.mcp.follow_agent;
                    let follow_lbl = if m.compact_toolbar {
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
                            if m.compact_toolbar {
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
