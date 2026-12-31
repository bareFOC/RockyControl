//! Screen 1 — Home Dashboard (Daylight Engineering Studio Launchpad).
//!
//! Lets the operator pick a connection transport and robot URDF model with a live
//! daylight 3D preview. Connecting launches directly into the unified Control screen
//! in Clean Pilot View (zero intermediate connected-dashboard detour).

use egui::{Align, Color32, CornerRadius, Layout, Margin, RichText, Stroke, Vec2};
use rk_link::{DiscoveredDevice, LinkMedium, PairState, TransportKind, WifiHint};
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

        // DJI-style modal bottom sheet for discovering and pairing a new nearby robot
        if self.pair_sheet_open {
            self.render_pairing_bottom_sheet(ui);
        }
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
                        "Pick a nearby robot to connect automatically in safe Teach mode, or launch the local simulator.",
                    )
                    .size(13.5)
                    .color(theme::ink_secondary()),
                );

                ui.add_space(16.0);

                // 1. Header row: Nearby Robots + animated scan dot + Rescan/Stop pill
                let scanning = self.discovery.is_scanning();
                ui.horizontal(|ui| {
                    theme::section_heading(ui, "Nearby Robots");
                    if scanning {
                        ui.add_space(6.0);
                        let t = ui.input(|i| i.time);
                        let pulse = (0.45 + 0.55 * (t * 4.5).sin().abs()) as f32;
                        let (dot_rect, _) =
                            ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                        ui.painter().circle_filled(
                            dot_rect.center(),
                            4.0,
                            theme::accent_primary().gamma_multiply(pulse),
                        );
                        ui.label(
                            RichText::new("Scanning…")
                                .size(12.0)
                                .color(theme::accent_primary()),
                        );
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;
                        let scan_label = if scanning { "Stop" } else { "Rescan" };
                        let scan_btn = egui::Button::new(
                            RichText::new(scan_label)
                                .strong()
                                .size(12.5)
                                .color(if scanning {
                                    theme::ink_secondary()
                                } else {
                                    theme::accent_primary()
                                }),
                        )
                        .fill(if scanning {
                            theme::bg_canvas()
                        } else {
                            theme::accent_primary_soft()
                        })
                        .stroke(Stroke::new(
                            1.0,
                            if scanning {
                                theme::border_strong()
                            } else {
                                theme::accent_primary()
                            },
                        ))
                        .min_size(Vec2::new(72.0, 32.0))
                        .corner_radius(CornerRadius::same(16));
                        if ui.add(scan_btn).clicked() {
                            if scanning {
                                self.discovery.stop_scan();
                                self.scan_started_at_sec = None;
                            } else {
                                self.scan_started_at_sec = Some(ui.input(|i| i.time));
                                self.discovery.start_scan();
                            }
                        }

                        let pair_btn = egui::Button::new(
                            RichText::new("Pair Sheet")
                                .strong()
                                .size(12.5)
                                .color(Color32::WHITE),
                        )
                        .fill(theme::accent_primary())
                        .min_size(Vec2::new(82.0, 32.0))
                        .corner_radius(CornerRadius::same(16));
                        if ui.add(pair_btn).clicked() {
                            self.pair_sheet_open = true;
                            if !self.discovery.is_scanning() {
                                self.scan_started_at_sec = Some(ui.input(|i| i.time));
                                self.discovery.start_scan();
                            }
                        }
                    });
                });
                ui.add_space(8.0);

                // 2. Conditional permission / Bluetooth-off banner
                if let Some(hint) = self.discovery.permission_hint() {
                    egui::Frame::new()
                        .fill(theme::accent_drive_soft())
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(12, 10))
                        .stroke(Stroke::new(1.0, theme::accent_drive()))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.horizontal_wrapped(|ui| {
                                ui.label(
                                    RichText::new(hint)
                                        .size(12.5)
                                        .color(theme::ink_primary()),
                                );
                            });
                        });
                    ui.add_space(8.0);
                }

                // 3. Inline Pairing Progress Strip (when active)
                let pair_state = self.discovery.pair_state().clone();
                if pair_state.is_active_strip() {
                    self.render_pair_progress_strip(ui, &pair_state);
                    ui.add_space(10.0);
                }

                // 4. Discovered Device Rows (or Empty State)
                let devices: Vec<DiscoveredDevice> = self.discovery.devices().to_vec();
                let now_sec = ui.input(|i| i.time);
                let scan_elapsed = self
                    .scan_started_at_sec
                    .map(|s| (now_sec - s).max(0.0))
                    .unwrap_or(0.0);

                if devices.is_empty() {
                    self.render_empty_discovery_state(ui, scanning, scan_elapsed);
                } else {
                    let mut pair_req: Option<DiscoveredDevice> = None;
                    for dev in &devices {
                        if self.render_discovered_device_row(ui, dev, pair_state.is_busy()) {
                            pair_req = Some(dev.clone());
                        }
                        ui.add_space(6.0);
                    }
                    if let Some(dev) = pair_req {
                        self.trigger_device_connect(&dev);
                    }
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(10.0);

                // 5. Always-visible Sim Twin fallback row
                theme::section_heading(ui, "Offline / Simulator");
                ui.add_space(6.0);
                self.transport_option_row(
                    ui,
                    TransportKind::SimKernel,
                    "Simulated Rocky (MCU Twin)",
                    "Runs the exact no_std walk & balance kernel locally at 200 Hz.",
                    true,
                );
                ui.add_space(8.0);
                let sim_btn = egui::Button::new(
                    RichText::new(if self.connected {
                        "Reconnect & Open Control"
                    } else {
                        "Launch Sim Twin"
                    })
                    .strong()
                    .size(14.0)
                    .color(Color32::WHITE),
                )
                .fill(theme::accent_primary())
                .stroke(Stroke::new(1.0, theme::accent_primary_dark()))
                .min_size(Vec2::new(ui.available_width(), 44.0))
                .corner_radius(CornerRadius::same(10));
                if ui.add(sim_btn).clicked() {
                    self.selected_transport_ui = TransportKind::SimKernel;
                    self.connect_active_transport();
                }

                ui.add_space(12.0);

                // 6. Collapsed Manual IP / Settings disclosure
                let toggle_text = if self.manual_settings_open {
                    "Hide Manual IP / Settings"
                } else {
                    "Manual IP / Settings"
                };
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(toggle_text)
                                .size(12.5)
                                .color(theme::ink_secondary()),
                        )
                        .frame(false),
                    )
                    .clicked()
                {
                    self.manual_settings_open = !self.manual_settings_open;
                }

                if self.manual_settings_open {
                    ui.add_space(6.0);
                    egui::Frame::new()
                        .fill(theme::bg_canvas())
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(12))
                        .stroke(Stroke::new(1.0, theme::border_hairline()))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.label(
                                RichText::new("Wi-Fi Pairing Mode")
                                    .size(12.0)
                                    .color(theme::ink_secondary()),
                            );
                            ui.horizontal(|ui| {
                                for hint in [WifiHint::Auto, WifiHint::Ap, WifiHint::Sta] {
                                    ui.selectable_value(&mut self.wifi_hint, hint, hint.label());
                                }
                            });
                            if self.wifi_hint == WifiHint::Sta {
                                ui.add_space(6.0);
                                ui.horizontal(|ui| {
                                    ui.label("SSID:");
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.sta_ssid_input)
                                            .hint_text("Router SSID")
                                            .desired_width(150.0),
                                    );
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Pass:");
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.sta_pass_input)
                                            .password(true)
                                            .hint_text("WPA2 password")
                                            .desired_width(150.0),
                                    );
                                });
                            }
                            ui.add_space(8.0);
                            ui.label(
                                RichText::new("Direct UDP Endpoint (ip:port)")
                                    .size(12.0)
                                    .color(theme::ink_secondary()),
                            );
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.manual_udp_endpoint)
                                        .hint_text("192.168.4.1:7777")
                                        .desired_width((ui.available_width() - 108.0).max(120.0)),
                                );
                                #[cfg(not(target_arch = "wasm32"))]
                                let udp_enabled = true;
                                #[cfg(target_arch = "wasm32")]
                                let udp_enabled = false;
                                if ui
                                    .add_enabled(
                                        udp_enabled,
                                        egui::Button::new("Connect UDP").min_size(Vec2::new(96.0, 32.0)),
                                    )
                                    .clicked()
                                {
                                    let ep = self.manual_udp_endpoint.trim().to_string();
                                    #[cfg(not(target_arch = "wasm32"))]
                                    {
                                        let kind = if ep.starts_with("10.42.") {
                                            TransportKind::UsbNetworkingUdp
                                        } else {
                                            TransportKind::WifiUdp
                                        };
                                        let _ = self.connect_udp_endpoint(&ep, kind);
                                    }
                                }
                            });
                        });
                }
            });
    }

    fn render_pairing_bottom_sheet(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let screen = ctx.content_rect();
        let scrim_col = Color32::from_black_alpha(140);

        // 1. Dimmed backdrop scrim (click outside the sheet to dismiss)
        let mut close_requested = false;
        egui::Area::new(egui::Id::unique("rocky_pair_sheet_scrim"))
            .order(egui::Order::Foreground)
            .fixed_pos(screen.min)
            .show(&ctx, |ui| {
                let (rect, resp) = ui.allocate_exact_size(screen.size(), egui::Sense::click());
                ui.painter().rect_filled(rect, 0.0, scrim_col);
                if resp.clicked() {
                    close_requested = true;
                }
            });

        // 2. Rounded bottom sheet anchored at the bottom with safe-area padding
        let sheet_w = screen.width().min(600.0).max(300.0);
        let sheet_x = screen.center().x - sheet_w * 0.5;
        let max_sheet_h = (screen.height() * 0.62).max(260.0);
        let bottom_pad = 22.0_f32;
        let scanning = self.discovery.is_scanning();
        let pair_state = self.discovery.pair_state().clone();
        let devices: Vec<DiscoveredDevice> = self.discovery.devices().to_vec();
        let now_sec = ctx.input(|i| i.time);
        let scan_elapsed = self
            .scan_started_at_sec
            .map(|s| (now_sec - s).max(0.0))
            .unwrap_or(0.0);

        let mut pair_req: Option<DiscoveredDevice> = None;

        egui::Area::new(egui::Id::unique("rocky_pair_sheet"))
            .order(egui::Order::Tooltip)
            .anchor(egui::Align2::CENTER_BOTTOM, egui::vec2(0.0, -bottom_pad))
            .show(&ctx, |ui| {
                let _ = sheet_x;
                egui::Frame::new()
                    .fill(theme::bg_panel())
                    .corner_radius(CornerRadius {
                        nw: 20,
                        ne: 20,
                        sw: 16,
                        se: 16,
                    })
                    .inner_margin(Margin {
                        left: 20,
                        right: 20,
                        top: 12,
                        bottom: 20,
                    })
                    .stroke(Stroke::new(1.2, theme::border_strong()))
                    .show(ui, |ui| {
                        ui.set_width((sheet_w - 40.0).max(260.0));
                        ui.set_max_height(max_sheet_h);

                        // Drag handle pill
                        ui.vertical_centered(|ui| {
                            let (handle, _) = ui.allocate_exact_size(
                                Vec2::new(42.0, 5.0),
                                egui::Sense::hover(),
                            );
                            ui.painter().rect_filled(
                                handle,
                                3.0,
                                theme::border_strong(),
                            );
                        });
                        ui.add_space(10.0);

                        // Header row: title + scanning pulse + Rescan/Stop + Close
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("Connect a Nearby Robot")
                                    .strong()
                                    .size(17.5)
                                    .color(theme::ink_primary()),
                            );
                            if scanning {
                                ui.add_space(4.0);
                                let pulse = (0.45 + 0.55 * (now_sec * 4.5).sin().abs()) as f32;
                                let (dot_rect, _) =
                                    ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                                ui.painter().circle_filled(
                                    dot_rect.center(),
                                    4.0,
                                    theme::accent_primary().gamma_multiply(pulse),
                                );
                            }
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                ui.spacing_mut().item_spacing.x = 6.0;
                                if ui
                                    .add(
                                        egui::Button::new(RichText::new("Close").size(12.5))
                                            .min_size(Vec2::new(62.0, 32.0))
                                            .corner_radius(CornerRadius::same(16)),
                                    )
                                    .clicked()
                                {
                                    close_requested = true;
                                }
                                let scan_lbl = if scanning { "Stop" } else { "Rescan" };
                                if ui
                                    .add(
                                        egui::Button::new(
                                            RichText::new(scan_lbl)
                                                .strong()
                                                .size(12.5)
                                                .color(theme::accent_primary()),
                                        )
                                        .fill(theme::accent_primary_soft())
                                        .stroke(Stroke::new(1.0, theme::accent_primary()))
                                        .min_size(Vec2::new(72.0, 32.0))
                                        .corner_radius(CornerRadius::same(16)),
                                    )
                                    .clicked()
                                {
                                    if scanning {
                                        self.discovery.stop_scan();
                                        self.scan_started_at_sec = None;
                                    } else {
                                        self.scan_started_at_sec = Some(now_sec);
                                        self.discovery.start_scan();
                                    }
                                }
                            });
                        });
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new(
                                "Choose Wi-Fi mode (STA keeps your current network & internet), then tap Connect on your robot.",
                            )
                            .size(12.5)
                            .color(theme::ink_secondary()),
                        );
                        ui.add_space(8.0);

                        // STA-first Wi-Fi mode chooser directly in the Pair Sheet
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            if ui
                                .add(theme::segmented_button(
                                    "Current Wi-Fi (STA)",
                                    self.wifi_hint != WifiHint::Ap,
                                    theme::accent_primary(),
                                    Vec2::new(0.0, 32.0),
                                ))
                                .clicked()
                            {
                                self.wifi_hint = WifiHint::Sta;
                            }
                            if ui
                                .add(theme::segmented_button(
                                    "Robot Hotspot (AP)",
                                    self.wifi_hint == WifiHint::Ap,
                                    theme::accent_primary(),
                                    Vec2::new(0.0, 32.0),
                                ))
                                .clicked()
                            {
                                self.wifi_hint = WifiHint::Ap;
                            }
                        });
                        if self.wifi_hint != WifiHint::Ap {
                            ui.add_space(6.0);
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
                                ui.label(RichText::new("SSID:").size(12.0).color(theme::ink_secondary()));
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.sta_ssid_input)
                                        .hint_text("Same Wi-Fi as tablet")
                                        .desired_width(170.0),
                                );
                                ui.label(RichText::new("Pass:").size(12.0).color(theme::ink_secondary()));
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.sta_pass_input)
                                        .password(true)
                                        .hint_text("WPA2 password")
                                        .desired_width(150.0),
                                );
                            });
                        }
                        ui.add_space(10.0);

                        // Permission hint banner
                        if let Some(hint) = self.discovery.permission_hint() {
                            egui::Frame::new()
                                .fill(theme::accent_drive_soft())
                                .corner_radius(CornerRadius::same(8))
                                .inner_margin(Margin::symmetric(12, 8))
                                .stroke(Stroke::new(1.0, theme::accent_drive()))
                                .show(ui, |ui| {
                                    ui.set_width(ui.available_width());
                                    ui.label(
                                        RichText::new(hint).size(12.0).color(theme::ink_primary()),
                                    );
                                });
                            ui.add_space(10.0);
                        }

                        // Inline 3-step pairing progress strip
                        if pair_state.is_active_strip() {
                            self.render_pair_progress_strip(ui, &pair_state);
                            ui.add_space(10.0);
                        }

                        // Scrollable discovered devices list
                        if devices.is_empty() {
                            self.render_empty_discovery_state(ui, scanning, scan_elapsed);
                        } else {
                            egui::ScrollArea::vertical()
                                .id_salt("rocky_pair_sheet_devices")
                                .max_height((max_sheet_h - 160.0).max(120.0))
                                .show(ui, |ui| {
                                    for dev in &devices {
                                        if self.render_discovered_device_row(
                                            ui,
                                            dev,
                                            pair_state.is_busy(),
                                        ) {
                                            pair_req = Some(dev.clone());
                                        }
                                        ui.add_space(8.0);
                                    }
                                });
                        }
                    });
            });

        if let Some(dev) = pair_req {
            self.trigger_device_connect(&dev);
        }
        if close_requested {
            self.pair_sheet_open = false;
        }
    }

    fn trigger_device_connect(&mut self, dev: &DiscoveredDevice) {
        match dev.medium {
            LinkMedium::Ble => {
                // STA-first: if no SSID is configured and AP wasn't explicitly selected,
                // open the Pair Sheet so the user clarifies STA vs AP instead of silently
                // disconnecting the tablet from its current Wi-Fi network.
                if self.wifi_hint != WifiHint::Ap && self.sta_ssid_input.trim().is_empty() {
                    self.pair_sheet_open = true;
                    return;
                }
                let ssid = (!self.sta_ssid_input.trim().is_empty())
                    .then_some(self.sta_ssid_input.trim());
                let pass = (!self.sta_pass_input.is_empty())
                    .then_some(self.sta_pass_input.as_str());
                self.discovery
                    .request_pair(&dev.id, self.wifi_hint, ssid, pass);
            }
            LinkMedium::WifiUdp => {
                if let Some(addr) = dev.udp_addr() {
                    #[cfg(not(target_arch = "wasm32"))]
                    {
                        self.connect_udp_endpoint(&addr, TransportKind::WifiUdp);
                    }
                    #[cfg(target_arch = "wasm32")]
                    {
                        let _ = addr;
                    }
                }
            }
            LinkMedium::UsbNetUdp => {
                let addr = dev
                    .udp_addr()
                    .unwrap_or_else(|| "10.42.0.2:7777".to_string());
                #[cfg(not(target_arch = "wasm32"))]
                {
                    self.connect_udp_endpoint(&addr, TransportKind::UsbNetworkingUdp);
                }
                #[cfg(target_arch = "wasm32")]
                {
                    let _ = addr;
                }
            }
            LinkMedium::UsbSerial => {
                self.selected_transport_ui = TransportKind::UsbSerialStage2;
                self.connect_active_transport();
            }
        }
    }

    fn render_pair_progress_strip(&mut self, ui: &mut egui::Ui, state: &PairState) {
        let is_failed = matches!(state, PairState::Failed { .. });
        let fill = if is_failed {
            theme::accent_danger_soft()
        } else {
            theme::accent_primary_soft()
        };
        let border = if is_failed {
            theme::accent_danger()
        } else {
            theme::accent_primary()
        };
        let step_idx = match state {
            PairState::PairingBle { .. } => 1,
            PairState::NegotiatingWifi { .. } | PairState::JoiningHotspot { .. } => 2,
            PairState::Ready { .. } => 3,
            _ => 0,
        };

        egui::Frame::new()
            .fill(fill)
            .corner_radius(CornerRadius::same(10))
            .inner_margin(Margin::symmetric(14, 10))
            .stroke(Stroke::new(1.2, border))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.vertical(|ui| {
                        match state {
                            PairState::Failed {
                                reason,
                                fallback_hint,
                            } => {
                                ui.label(
                                    RichText::new(format!("Pairing failed: {reason}"))
                                        .strong()
                                        .size(13.0)
                                        .color(theme::accent_danger_ink()),
                                );
                                if let Some(hint) = fallback_hint {
                                    ui.label(
                                        RichText::new(hint)
                                            .size(12.0)
                                            .color(theme::ink_secondary()),
                                    );
                                }
                            }
                            PairState::Ready {
                                device_name,
                                addr,
                                mode,
                            } => {
                                ui.label(
                                    RichText::new(format!(
                                        "Ready · {device_name} ({mode}) → {addr}"
                                    ))
                                    .strong()
                                    .size(13.0)
                                    .color(theme::ink_primary()),
                                );
                            }
                            _ => {
                                let render_step = |ui: &mut egui::Ui, idx: u8, text: &str| {
                                    let (dot_rect, _) = ui.allocate_exact_size(
                                        Vec2::splat(10.0),
                                        egui::Sense::hover(),
                                    );
                                    let col = if step_idx > idx {
                                        theme::accent_nominal()
                                    } else if step_idx == idx {
                                        theme::accent_primary()
                                    } else {
                                        theme::border_strong()
                                    };
                                    if step_idx >= idx {
                                        ui.painter().circle_filled(dot_rect.center(), 4.0, col);
                                    } else {
                                        ui.painter().circle_stroke(
                                            dot_rect.center(),
                                            3.5,
                                            Stroke::new(1.2, col),
                                        );
                                    }
                                    ui.label(
                                        RichText::new(text)
                                            .strong()
                                            .size(12.0)
                                            .color(if step_idx >= idx {
                                                theme::ink_primary()
                                            } else {
                                                theme::ink_muted()
                                            }),
                                    );
                                };
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing.x = 6.0;
                                    render_step(ui, 1, "Bluetooth");
                                    ui.add_space(6.0);
                                    render_step(ui, 2, "Wi-Fi (STA/AP)");
                                    ui.add_space(6.0);
                                    render_step(ui, 3, "UDP :7777");
                                });
                            }
                        }
                    });
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let btn_text = if is_failed { "Dismiss" } else { "Cancel" };
                        if ui
                            .add(
                                egui::Button::new(RichText::new(btn_text).size(12.0))
                                    .min_size(Vec2::new(68.0, 28.0))
                                    .corner_radius(CornerRadius::same(14)),
                            )
                            .clicked()
                        {
                            self.discovery.cancel_pair();
                        }
                    });
                });
            });
    }

    fn render_empty_discovery_state(
        &mut self,
        ui: &mut egui::Ui,
        scanning: bool,
        scan_elapsed_sec: f64,
    ) {
        let msg = if scanning && scan_elapsed_sec < 8.0 {
            "Looking for nearby Rocky robots over BLE & USB…"
        } else {
            "No robots found yet. Power on your robot and keep it within 2 m."
        };
        egui::Frame::new()
            .fill(theme::bg_canvas())
            .corner_radius(CornerRadius::same(10))
            .inner_margin(Margin::symmetric(14, 16))
            .stroke(Stroke::new(1.0, theme::border_hairline()))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.vertical_centered(|ui| {
                    ui.label(RichText::new(msg).size(13.0).color(theme::ink_secondary()));
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if ui.button("Rescan").clicked() {
                            self.scan_started_at_sec = Some(ui.input(|i| i.time));
                            self.discovery.start_scan();
                        }
                        if ui.button("Try Sim Twin").clicked() {
                            self.selected_transport_ui = TransportKind::SimKernel;
                            self.connect_active_transport();
                        }
                    });
                });
            });
    }

    fn render_discovered_device_row(
        &self,
        ui: &mut egui::Ui,
        dev: &DiscoveredDevice,
        busy: bool,
    ) -> bool {
        let mut clicked = false;
        egui::Frame::new()
            .fill(theme::bg_panel())
            .corner_radius(CornerRadius::same(10))
            .inner_margin(Margin::symmetric(12, 10))
            .stroke(Stroke::new(1.0, theme::border_hairline()))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    // Chip badge
                    egui::Frame::new()
                        .fill(theme::accent_primary_soft())
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(6, 3))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(dev.board.badge_label())
                                    .strong()
                                    .size(11.0)
                                    .color(theme::accent_primary()),
                            );
                        });
                    ui.add_space(6.0);

                    // Name + transport pill
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(&dev.name)
                                    .strong()
                                    .size(13.5)
                                    .color(theme::ink_primary()),
                            );
                            ui.label(
                                RichText::new(dev.medium.pill_label())
                                    .size(11.0)
                                    .color(theme::ink_muted()),
                            );
                        });
                        if let Some(addr) = dev.udp_addr() {
                            ui.label(
                                RichText::new(addr)
                                    .monospace()
                                    .size(11.0)
                                    .color(theme::ink_secondary()),
                            );
                        }
                    });

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let btn = egui::Button::new(
                            RichText::new("Connect")
                                .strong()
                                .size(12.5)
                                .color(Color32::WHITE),
                        )
                        .fill(theme::accent_primary())
                        .min_size(Vec2::new(78.0, 34.0))
                        .corner_radius(CornerRadius::same(8));
                        if ui.add_enabled(!busy, btn).clicked() {
                            clicked = true;
                        }

                        // 4-bar RSSI strength meter
                        ui.add_space(8.0);
                        let bars = dev.rssi_bars();
                        let (rect, _) =
                            ui.allocate_exact_size(Vec2::new(22.0, 16.0), egui::Sense::hover());
                        for i in 0..4u8 {
                            let h = 4.0 + (i as f32) * 3.5;
                            let x = rect.left() + (i as f32) * 5.5;
                            let bar = egui::Rect::from_min_max(
                                egui::pos2(x, rect.bottom() - h),
                                egui::pos2(x + 3.5, rect.bottom()),
                            );
                            let col = if i < bars {
                                theme::accent_primary()
                            } else {
                                theme::border_strong()
                            };
                            ui.painter().rect_filled(bar, 1.0, col);
                        }
                    });
                });
            });
        clicked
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
                            fall_event_active: telem.active_mode != ControlMode::Teach
                                && (self.fall_event_active
                                    || (telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF)
                                        && telem.imu.available)),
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
