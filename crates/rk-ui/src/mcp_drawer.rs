//! Home-screen MCP Access bar and slide-over Daylight MCP Agent Drawer.

use egui::{
    Align, Color32, CornerRadius, Layout, Margin, Rect, RichText, Stroke, Vec2, pos2, vec2,
};
use rk_mcp::McpCallOutcome;
use serde_json::json;

use crate::mcp_bridge::McpSnippetTab;
use crate::{RockyStudioApp, theme};

const QUICK_TEST_PRESETS: &[(&str, &str)] = &[
    ("telemetry_snapshot", "Read Telemetry"),
    ("robot_connect", "Connect Sim"),
    ("balance_get_gains", "Get UVC Gains"),
    ("mode_set_drive", "Try Drive Mode"),
    ("sim_push_shove", "Push Shove"),
    ("safety_estop", "Trigger E-Stop"),
];

impl RockyStudioApp {
    /// Compact MCP Agent Access bar displayed on the Desktop/Web Home Dashboard.
    pub(crate) fn render_home_mcp_bar(&mut self, ui: &mut egui::Ui) {
        let enabled = self.mcp.policy.enabled;
        let armed = self.mcp.policy.drive_armed;
        let (status_label, status_col, border_col) = if !enabled {
            ("Off", theme::ink_muted(), theme::border_hairline())
        } else if armed {
            ("Armed", theme::accent_drive(), theme::accent_drive())
        } else {
            ("Ready", theme::accent_primary(), theme::border_hairline())
        };

        egui::Frame::new()
            .fill(theme::bg_panel())
            .corner_radius(CornerRadius::same(10))
            .inner_margin(Margin::symmetric(16, 12))
            .stroke(Stroke::new(1.0, border_col))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal_wrapped(|ui| {
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 8.0;
                            let (dot_rect, _) =
                                ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                            ui.painter().circle_filled(dot_rect.center(), 4.2, status_col);

                            ui.label(
                                RichText::new("MCP Agent Access")
                                    .strong()
                                    .size(13.5)
                                    .color(theme::ink_primary()),
                            );
                            ui.label(
                                RichText::new(format!("· {status_label}"))
                                    .strong()
                                    .size(12.5)
                                    .color(status_col),
                            );
                        });

                        let sub = if !enabled {
                            "Autonomous agent tools disabled".to_string()
                        } else {
                            format!(
                                "{} · {}",
                                self.mcp.endpoint_status(),
                                if armed {
                                    "Drive armed (E-Stop overrides)"
                                } else {
                                    "Safe Teach mode (no auth required)"
                                }
                            )
                        };
                        ui.label(
                            RichText::new(sub)
                                .size(12.0)
                                .color(theme::ink_secondary()),
                        );
                    });

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;
                        let panel_btn = egui::Button::new(
                            RichText::new(if self.mcp.drawer_open {
                                "Close Panel"
                            } else {
                                "Open MCP Panel"
                            })
                            .strong()
                            .size(12.5)
                            .color(theme::ink_primary()),
                        )
                        .fill(theme::bg_subtle())
                        .stroke(Stroke::new(1.0, theme::border_hairline()))
                        .min_size(Vec2::new(120.0, 38.0))
                        .corner_radius(CornerRadius::same(8));
                        if ui.add(panel_btn).clicked() {
                            self.mcp.drawer_open = !self.mcp.drawer_open;
                        }

                        let toggle_label = if enabled { "Disable MCP" } else { "Enable MCP" };
                        let toggle_btn = egui::Button::new(
                            RichText::new(toggle_label)
                                .strong()
                                .size(12.5)
                                .color(if enabled {
                                    theme::accent_danger_ink()
                                } else {
                                    Color32::WHITE
                                }),
                        )
                        .fill(if enabled {
                            theme::accent_danger_soft()
                        } else {
                            theme::accent_primary()
                        })
                        .stroke(Stroke::new(
                            1.0,
                            if enabled {
                                theme::accent_danger()
                            } else {
                                theme::accent_primary_dark()
                            },
                        ))
                        .min_size(Vec2::new(104.0, 38.0))
                        .corner_radius(CornerRadius::same(8));
                        if ui.add(toggle_btn).clicked() {
                            let next = !enabled;
                            self.mcp.set_enabled(next);
                            self.model.status_message = if next {
                                format!("MCP Agent Access enabled · {}.", self.mcp.endpoint_status())
                            } else {
                                "MCP Agent Access disabled. External agent calls will be rejected."
                                    .to_string()
                            };
                        }
                    });
                });
            });
    }

    /// Slide-over right-hand MCP Agent Drawer.
    pub(crate) fn render_mcp_drawer(&mut self, ctx: &egui::Context) {
        if !self.mcp.drawer_open {
            self.mcp.drawer_rect = Rect::NOTHING;
            return;
        }

        let screen = ctx.content_rect();
        let top_y = self.ui_metrics.top_bar_height + 2.0;
        let bottom_y =
            (screen.bottom() - self.ui_metrics.status_bar_height - 2.0).max(top_y + 120.0);
        let drawer_w = 392.0_f32.min((screen.width() - 20.0).max(280.0));
        let drawer_h = (bottom_y - top_y).max(200.0);
        let drawer_rect = Rect::from_min_size(
            pos2(screen.right() - drawer_w, top_y),
            vec2(drawer_w, drawer_h),
        );
        self.mcp.drawer_rect = drawer_rect;

        egui::Area::new(egui::Id::unique("rocky_mcp_slideover_drawer"))
            .order(egui::Order::Foreground)
            .fixed_pos(drawer_rect.min)
            .interactable(true)
            .show(ctx, |ui| {
                egui::Frame::new()
                    .fill(theme::bg_panel())
                    .stroke(Stroke::new(1.2, theme::border_strong()))
                    .inner_margin(Margin::same(14))
                    .show(ui, |ui| {
                        ui.set_min_size(vec2(drawer_w - 28.0, drawer_h - 28.0));
                        ui.set_max_size(vec2(drawer_w - 28.0, drawer_h - 28.0));

                        // 1. Header
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("MCP Agent Control")
                                    .strong()
                                    .size(15.5)
                                    .color(theme::ink_primary()),
                            );
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                if ui
                                    .add(
                                        egui::Button::new(RichText::new("Close").size(12.5))
                                            .min_size(Vec2::new(62.0, 34.0)),
                                    )
                                    .clicked()
                                {
                                    self.mcp.drawer_open = false;
                                }
                                let following = self.mcp.follow_agent;
                                let follow_btn = egui::Button::new(
                                    RichText::new(if following { "Follow ON" } else { "Follow" })
                                        .strong()
                                        .size(11.5)
                                        .color(if following {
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
                                .min_size(Vec2::new(72.0, 30.0))
                                .corner_radius(CornerRadius::same(6));
                                if ui
                                    .add(follow_btn)
                                    .on_hover_text("Auto-follow MCP training calls and scroll activity/log feeds")
                                    .clicked()
                                {
                                    self.mcp.set_follow_agent(!following);
                                }
                                let bridge_tag = if self.mcp.bridge_connected {
                                    ("Bridge Live", theme::accent_nominal())
                                } else {
                                    ("Local", theme::ink_muted())
                                };
                                ui.label(
                                    RichText::new(bridge_tag.0)
                                        .strong()
                                        .monospace()
                                        .size(11.0)
                                        .color(bridge_tag.1),
                                );
                            });
                        });
                        theme::muted_caption(
                            ui,
                            &format!(
                                "MCP 2025-06-18 · {} · No auth required",
                                self.mcp.endpoint_status()
                            ),
                        );

                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(8.0);

                        egui::ScrollArea::vertical()
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                // 2. Policy Switches
                                theme::section_frame().show(ui, |ui| {
                                    ui.set_width(ui.available_width());
                                    let mut enabled = self.mcp.policy.enabled;
                                    if ui
                                        .checkbox(
                                            &mut enabled,
                                            RichText::new("Enable MCP Agent Access")
                                                .strong()
                                                .size(13.0)
                                                .color(theme::ink_primary()),
                                        )
                                        .changed()
                                    {
                                        self.mcp.set_enabled(enabled);
                                    }
                                    theme::muted_caption(
                                        ui,
                                        "Allows agents to inspect telemetry, load URDFs, calibrate joints, tune UVC balance, and pose in Teach mode.",
                                    );

                                    ui.add_space(8.0);
                                    ui.add_enabled_ui(self.mcp.policy.enabled, |ui| {
                                        let mut armed = self.mcp.policy.drive_armed;
                                        let arm_label = if armed {
                                            "Allow Agent Drive (Armed)"
                                        } else {
                                            "Allow Agent Drive (Disarmed)"
                                        };
                                        let arm_color = if armed {
                                            theme::accent_drive_ink()
                                        } else {
                                            theme::ink_primary()
                                        };
                                        if ui
                                            .checkbox(
                                                &mut armed,
                                                RichText::new(arm_label)
                                                    .strong()
                                                    .size(13.0)
                                                    .color(arm_color),
                                            )
                                            .changed()
                                        {
                                            self.mcp.set_drive_armed(armed);
                                        }
                                        theme::muted_caption(
                                            ui,
                                            "Guarded Autonomy: Required for energized Drive mode, walking velocity, and combat moves. E-Stop always cuts torque and disarms.",
                                        );
                                    });
                                });

                                ui.add_space(12.0);

                                // 3. Client Setup Snippets
                                ui.horizontal(|ui| {
                                    theme::section_heading(ui, "Agent Setup Snippets");
                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        let copied =
                                            self.sim_time_sec < self.mcp.copied_notice_until;
                                        let copy_lbl = if copied { "Copied" } else { "Copy" };
                                        if ui
                                            .add(
                                                egui::Button::new(
                                                    RichText::new(copy_lbl).size(12.0),
                                                )
                                                .min_size(Vec2::new(60.0, 30.0)),
                                            )
                                            .clicked()
                                        {
                                            let snippet = build_snippet(
                                                self.mcp.snippet_tab,
                                                &self.mcp.http_url(),
                                            );
                                            ui.ctx().copy_text(snippet);
                                            self.mcp.copied_notice_until = self.sim_time_sec + 2.0;
                                            self.model.status_message =
                                                "Copied MCP setup snippet to clipboard."
                                                    .to_string();
                                        }
                                    });
                                });
                                ui.add_space(6.0);
                                ui.horizontal_wrapped(|ui| {
                                    for tab in [
                                        McpSnippetTab::Http,
                                        McpSnippetTab::ClaudeCursor,
                                        McpSnippetTab::GeminiCurl,
                                    ] {
                                        let active = self.mcp.snippet_tab == tab;
                                        let btn = theme::segmented_button(
                                            tab.label(),
                                            active,
                                            theme::accent_primary(),
                                            Vec2::new(0.0, 32.0),
                                        );
                                        if ui.add(btn).clicked() {
                                            self.mcp.snippet_tab = tab;
                                        }
                                    }
                                });
                                ui.add_space(6.0);
                                let snippet_text =
                                    build_snippet(self.mcp.snippet_tab, &self.mcp.http_url());
                                egui::Frame::new()
                                    .fill(theme::bg_code())
                                    .corner_radius(CornerRadius::same(8))
                                    .inner_margin(Margin::same(10))
                                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                                    .show(ui, |ui| {
                                        ui.set_width(ui.available_width());
                                        ui.label(
                                            RichText::new(snippet_text)
                                                .monospace()
                                                .size(11.0)
                                                .color(theme::ink_primary()),
                                        );
                                    });

                                ui.add_space(12.0);

                                // 4. Quick Test Tool Runner
                                theme::section_heading(ui, "Quick Test Call");
                                ui.add_space(6.0);
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
                                    for (idx, (_key, label)) in QUICK_TEST_PRESETS.iter().enumerate()
                                    {
                                        let active = self.mcp.test_preset_idx == idx;
                                        let btn = theme::segmented_button(
                                            label,
                                            active,
                                            theme::accent_primary(),
                                            Vec2::new(0.0, 34.0),
                                        );
                                        if ui.add(btn).clicked() {
                                            self.mcp.test_preset_idx = idx;
                                            self.execute_quick_test_preset(idx);
                                        }
                                    }
                                });
                                if !self.mcp.last_test_output.is_empty() {
                                    ui.add_space(6.0);
                                    egui::Frame::new()
                                        .fill(theme::bg_code())
                                        .corner_radius(CornerRadius::same(8))
                                        .inner_margin(Margin::same(10))
                                        .stroke(Stroke::new(1.0, theme::border_hairline()))
                                        .show(ui, |ui| {
                                            ui.set_width(ui.available_width());
                                            let preview: String = self
                                                .mcp
                                                .last_test_output
                                                .chars()
                                                .take(420)
                                                .collect();
                                            ui.label(
                                                RichText::new(preview)
                                                    .monospace()
                                                    .size(10.5)
                                                    .color(theme::ink_primary()),
                                            );
                                        });
                                }

                                ui.add_space(12.0);

                                // 5. Live Activity Log
                                ui.horizontal(|ui| {
                                    theme::section_heading(
                                        ui,
                                        &format!("Live Activity Log ({})", self.mcp.activity.len()),
                                    );
                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        if !self.mcp.activity.is_empty()
                                            && ui
                                                .add(
                                                    egui::Button::new(
                                                        RichText::new("Clear").size(11.5),
                                                    )
                                                    .min_size(Vec2::new(56.0, 28.0)),
                                                )
                                                .clicked()
                                        {
                                            self.mcp.activity.clear();
                                        }
                                    });
                                });
                                ui.add_space(6.0);
                                if self.mcp.activity.is_empty() {
                                    theme::muted_caption(
                                        ui,
                                        "No MCP calls yet. Connect an external agent to /mcp or run a Quick Test Call above.",
                                    );
                                } else {
                                    for (idx, entry) in
                                        self.mcp.activity.iter().rev().take(24).enumerate()
                                    {
                                        let is_latest = idx == 0 && self.mcp.follow_agent;
                                        let badge_col = match entry.outcome {
                                            McpCallOutcome::Ok => theme::accent_nominal(),
                                            McpCallOutcome::Guarded => theme::accent_drive_ink(),
                                            McpCallOutcome::Error => theme::accent_danger(),
                                        };
                                        let frame_resp = egui::Frame::new()
                                            .fill(if is_latest {
                                                theme::accent_combo_soft()
                                            } else {
                                                theme::bg_canvas()
                                            })
                                            .corner_radius(CornerRadius::same(7))
                                            .inner_margin(Margin::symmetric(10, 7))
                                            .stroke(Stroke::new(
                                                if is_latest { 1.4 } else { 1.0 },
                                                if is_latest {
                                                    theme::accent_combo()
                                                } else {
                                                    theme::border_hairline()
                                                },
                                            ))
                                            .show(ui, |ui| {
                                                ui.set_width(ui.available_width());
                                                ui.horizontal(|ui| {
                                                    ui.label(
                                                        RichText::new(format!("#{}", entry.seq))
                                                            .monospace()
                                                            .size(10.5)
                                                            .color(theme::ink_muted()),
                                                    );
                                                    ui.label(
                                                        RichText::new(entry.outcome.label())
                                                            .strong()
                                                            .monospace()
                                                            .size(10.5)
                                                            .color(badge_col),
                                                    );
                                                    ui.label(
                                                        RichText::new(&entry.method)
                                                            .strong()
                                                            .monospace()
                                                            .size(11.0)
                                                            .color(theme::ink_primary()),
                                                    );
                                                });
                                                if !entry.detail.is_empty() {
                                                    ui.label(
                                                        RichText::new(&entry.detail)
                                                            .size(11.0)
                                                            .color(theme::ink_secondary()),
                                                    );
                                                }
                                            });
                                        if is_latest {
                                            frame_resp.response.scroll_to_me(Some(Align::TOP));
                                        }
                                        ui.add_space(5.0);
                                    }
                                }
                            });
                    });
            });
    }

    fn execute_quick_test_preset(&mut self, idx: usize) {
        match idx {
            0 => self.run_inline_mcp_tool("telemetry_snapshot", json!({})),
            1 => self.run_inline_mcp_tool("robot_connect", json!({ "transport": "sim" })),
            2 => self.run_inline_mcp_tool("balance_get_gains", json!({})),
            3 => self.run_inline_mcp_tool("mode_set", json!({ "mode": "drive" })),
            4 => self.run_inline_mcp_tool(
                "sim_push_shove",
                json!({
                    "pitch_impulse_rad_s": 2.4,
                    "roll_impulse_rad_s": -0.9,
                    "step_ticks": 260,
                }),
            ),
            5 => self.run_inline_mcp_tool("safety_estop", json!({})),
            _ => {}
        }
    }
}

fn build_snippet(tab: McpSnippetTab, http_url: &str) -> String {
    match tab {
        McpSnippetTab::Http => format!(
            "{{\n  \"mcpServers\": {{\n    \"rocky-studio\": {{\n      \"type\": \"streamable-http\",\n      \"url\": \"{http_url}\"\n    }}\n  }}\n}}"
        ),
        McpSnippetTab::ClaudeCursor => format!(
            "// Native stdio (Claude Desktop / Cursor):\n{{\n  \"mcpServers\": {{\n    \"rocky-studio\": {{\n      \"command\": \"rk-mcp\",\n      \"args\": [\"--transport\", \"sim\"]\n    }}\n  }}\n}}\n// Or live browser sync HTTP:\n// url: {http_url}"
        ),
        McpSnippetTab::GeminiCurl => format!(
            "curl -s {http_url} \\\n  -H \"Content-Type: application/json\" \\\n  -d '{{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\",\"params\":{{}}}}'"
        ),
    }
}
