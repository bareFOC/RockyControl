//! Integrated `bareConfig`-style Hardware commissioning screen.
//!
//! Layout:
//! - Left sidebar: compact transport selector (USB `if02` / Wi-Fi UDP `:7779`),
//!   bus ID, `Scan Bus`, and the 4 workbench tabs:
//!   `Boards & Sensors`, `Joints & Zero`, `Health & Power`, `Firmware (OTA)`.
//! - Main pane: the active tab backed by `rk_link::hardware_setup::HardwareSetupState`.

use egui::{Color32, CornerRadius, Margin, RichText, Stroke, Vec2};
use rk_link::hardware_setup::{
    DEFAULT_PASSTHROUGH_UDP_ENDPOINT, HardwareCommand, HardwareEndpointKind, HardwareTab,
    normalize_passthrough_endpoint,
};

use crate::{RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_hardware_screen(&mut self, ui: &mut egui::Ui) {
        self.hardware.poll();
        if self.hardware.busy {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(50));
        }

        let panel_bg = theme::bg_panel();
        let canvas_bg = theme::bg_canvas();
        let border = theme::border_hairline();

        ui.horizontal_top(|ui| {
            // ── Left Sidebar (bareConfig-style navigation) ──────────────────
            let sidebar_w = 228.0_f32;
            let avail_h = ui.available_height().max(320.0);
            egui::Frame::new()
                .fill(panel_bg)
                .stroke(Stroke::new(1.0, border))
                .inner_margin(Margin::same(12))
                .show(ui, |ui| {
                    ui.set_width(sidebar_w - 24.0);
                    ui.set_min_height(avail_h - 24.0);

                    ui.label(
                        RichText::new("Hardware Setup")
                            .strong()
                            .size(15.0)
                            .color(theme::ink_primary()),
                    );
                    ui.label(
                        RichText::new("bareboot-passthrough v1.1")
                            .size(11.0)
                            .color(theme::ink_muted()),
                    );
                    ui.add_space(10.0);

                    // Transport toggle: USB if02 | Wi-Fi :7779
                    ui.label(
                        RichText::new("Passthrough Link")
                            .size(11.5)
                            .strong()
                            .color(theme::ink_secondary()),
                    );
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        let usb_sel = self.hardware.endpoint_kind == HardwareEndpointKind::UsbSerial;
                        if ui
                            .selectable_label(usb_sel, "USB if02")
                            .clicked()
                        {
                            self.hardware.endpoint_kind = HardwareEndpointKind::UsbSerial;
                            self.hardware.refresh_ports();
                            if let Some(p) = self.hardware.detected_ports.first() {
                                self.hardware.endpoint = p.clone();
                            }
                        }
                        let wifi_sel = self.hardware.endpoint_kind == HardwareEndpointKind::WifiUdp;
                        if ui
                            .selectable_label(wifi_sel, "Wi-Fi :7779")
                            .clicked()
                        {
                            self.hardware.endpoint_kind = HardwareEndpointKind::WifiUdp;
                            if !self.hardware.endpoint.starts_with("udp://") {
                                self.hardware.endpoint =
                                    DEFAULT_PASSTHROUGH_UDP_ENDPOINT.to_string();
                            }
                        }
                    });
                    ui.add_space(6.0);

                    if self.hardware.endpoint_kind == HardwareEndpointKind::UsbSerial {
                        ui.horizontal(|ui| {
                            if ui.small_button("Refresh Ports").clicked() {
                                self.hardware.refresh_ports();
                                if let Some(p) = self.hardware.detected_ports.first() {
                                    self.hardware.endpoint = p.clone();
                                }
                            }
                        });
                        if !self.hardware.detected_ports.is_empty() {
                            egui::ComboBox::from_id_salt("hw_usb_port_combo")
                                .width(sidebar_w - 30.0)
                                .selected_text(short_endpoint(&self.hardware.endpoint))
                                .show_ui(ui, |ui| {
                                    for port in &self.hardware.detected_ports {
                                        ui.selectable_value(
                                            &mut self.hardware.endpoint,
                                            port.clone(),
                                            short_endpoint(port),
                                        );
                                    }
                                });
                        }
                    }

                    ui.add(
                        egui::TextEdit::singleline(&mut self.hardware.endpoint)
                            .desired_width(sidebar_w - 30.0)
                            .hint_text("udp://192.168.4.1:7779 or /dev/ttyACM1"),
                    );
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Bus")
                                .size(11.5)
                                .color(theme::ink_secondary()),
                        );
                        ui.add(egui::DragValue::new(&mut self.hardware.bus_id).range(0..=15));
                        let can_scan = !self.hardware.busy;
                        if ui
                            .add_enabled(can_scan, egui::Button::new("Scan Bus"))
                            .clicked()
                        {
                            let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                            let bus_id = self.hardware.bus_id;
                            self.hardware.dispatch(HardwareCommand::ScanBoards {
                                endpoint: ep,
                                bus_id,
                            });
                        }
                    });

                    ui.add_space(14.0);
                    ui.separator();
                    ui.add_space(8.0);

                    // Sidebar workbench tabs
                    for tab in HardwareTab::ALL {
                        let active = self.hardware.active_tab == tab;
                        let fill = if active {
                            theme::accent_primary()
                        } else {
                            Color32::TRANSPARENT
                        };
                        let fg = if active {
                            Color32::WHITE
                        } else {
                            theme::ink_primary()
                        };
                        let btn = egui::Button::new(RichText::new(tab.label()).size(13.0).color(fg))
                            .fill(fill)
                            .corner_radius(CornerRadius::same(7))
                            .min_size(Vec2::new(sidebar_w - 28.0, 34.0));
                        if ui.add(btn).clicked() {
                            self.hardware.active_tab = tab;
                            if tab == HardwareTab::HealthPower
                                && !self.hardware.busy
                                && self.hardware.bridge_health.is_none()
                            {
                                let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                                self.hardware
                                    .dispatch(HardwareCommand::ReadBridgeHealth { endpoint: ep });
                            }
                        }
                        ui.add_space(4.0);
                    }

                    ui.add_space(12.0);
                    ui.separator();
                    ui.add_space(8.0);
                    ui.label(
                        RichText::new(format!("Boards: {}", self.hardware.boards.len()))
                            .size(11.5)
                            .color(theme::ink_secondary()),
                    );
                    let total_sensors: usize = self
                        .hardware
                        .boards
                        .iter()
                        .map(|b| b.active_sensor_count as usize)
                        .sum();
                    ui.label(
                        RichText::new(format!("Active Hall sensors: {total_sensors}"))
                            .size(11.5)
                            .color(theme::ink_secondary()),
                    );
                    if self.hardware.busy {
                        ui.add_space(6.0);
                        ui.horizontal(|ui| {
                            ui.spinner();
                            ui.label(
                                RichText::new("Working…")
                                    .size(11.5)
                                    .color(theme::accent_primary()),
                            );
                        });
                    }
                });

            // ── Main Content Pane ───────────────────────────────────────────
            egui::Frame::new()
                .fill(canvas_bg)
                .inner_margin(Margin::same(16))
                .show(ui, |ui| {
                    let content_w = ui.available_width().max(320.0);
                    ui.set_min_width(content_w);

                    // Status banner
                    let banner_color = if self.hardware.last_error.is_some() {
                        Color32::from_rgb(185, 45, 45)
                    } else {
                        theme::ink_secondary()
                    };
                    ui.label(
                        RichText::new(&self.hardware.status_message)
                            .size(12.5)
                            .color(banner_color),
                    );
                    ui.add_space(10.0);

                    egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
                        match self.hardware.active_tab {
                            HardwareTab::BoardsSensors => self.render_hw_boards_tab(ui),
                            HardwareTab::JointsZero => self.render_hw_joints_tab(ui),
                            HardwareTab::HealthPower => self.render_hw_health_tab(ui),
                            HardwareTab::FirmwareOta => self.render_hw_firmware_tab(ui),
                        }
                    });
                });
        });
    }

    fn render_hw_boards_tab(&mut self, ui: &mut egui::Ui) {
        ui.heading("Connected Boards & Sensors");
        ui.add_space(6.0);

        if self.hardware.boards.is_empty() {
            ui.label(
                RichText::new("No boards scanned yet. Pick USB if02 or Wi-Fi :7779 and click Scan Bus.")
                    .color(theme::ink_muted()),
            );
            return;
        }

        let mut clicked_node: Option<u8> = None;
        egui::Grid::new("hw_boards_sensor_grid")
            .striped(true)
            .spacing([14.0, 8.0])
            .show(ui, |ui| {
                for h in [
                    "Addr",
                    "Board",
                    "Joints",
                    "Sensor Map",
                    "S0..S3 |B| (mT)",
                    "Active",
                    "Status",
                ] {
                    ui.label(RichText::new(h).strong().color(theme::ink_primary()));
                }
                ui.end_row();

                for row in &self.hardware.boards {
                    let sel = self.hardware.selected_node == Some(row.addr);
                    if ui
                        .selectable_label(sel, format!("0x{:02X}", row.addr))
                        .clicked()
                    {
                        clicked_node = Some(row.addr);
                    }
                    ui.label(if row.board_name.is_empty() {
                        "—"
                    } else {
                        &row.board_name
                    });
                    let jlist: Vec<&str> = row
                        .joint_names
                        .iter()
                        .filter(|s| !s.is_empty())
                        .map(String::as_str)
                        .collect();
                    ui.label(if jlist.is_empty() {
                        "—".to_string()
                    } else {
                        jlist.join(", ")
                    });
                    ui.label(match row.sensor_map {
                        Some(m) => format!("[{},{},{},{}]", m[0], m[1], m[2], m[3]),
                        None => "—".to_string(),
                    });
                    let mag_txt: Vec<String> = row
                        .mag_slots
                        .iter()
                        .enumerate()
                        .map(|(i, s)| {
                            if s.active {
                                format!("S{i}:{:.1}", s.norm_mt)
                            } else {
                                format!("S{i}:—")
                            }
                        })
                        .collect();
                    ui.label(RichText::new(mag_txt.join("  ")).monospace().size(11.5));
                    let count_color = if row.active_sensor_count > 0 {
                        Color32::from_rgb(24, 134, 75)
                    } else {
                        theme::ink_muted()
                    };
                    ui.label(
                        RichText::new(format!("{}", row.active_sensor_count))
                            .strong()
                            .color(count_color),
                    );
                    ui.label(&row.status_note);
                    ui.end_row();
                }
            });

        if let Some(addr) = clicked_node {
            self.hardware.select_node(addr);
        }
    }

    fn render_hw_joints_tab(&mut self, ui: &mut egui::Ui) {
        ui.heading("Joints, Sensor Map & NVM Save");
        ui.add_space(6.0);

        let Some(addr) = self.hardware.selected_node else {
            ui.label(
                RichText::new("Scan the bus and select a board row first.").color(theme::ink_muted()),
            );
            return;
        };
        ui.label(RichText::new(format!("Selected Node: 0x{addr:02X}")).strong());
        ui.add_space(8.0);

        // Joint slot name editor
        ui.horizontal(|ui| {
            ui.label("Joint slot:");
            for s in 0u8..4 {
                if ui
                    .selectable_label(self.hardware.edit_joint_slot == s, format!("J{s}"))
                    .clicked()
                {
                    self.hardware.edit_joint_slot = s;
                    if let Some(row) = self.hardware.boards.iter().find(|r| r.addr == addr) {
                        self.hardware.edit_joint_name = row.joint_names[s as usize].clone();
                    }
                }
            }
        });
        ui.horizontal(|ui| {
            ui.label("Name (max 11 chars):");
            ui.add(
                egui::TextEdit::singleline(&mut self.hardware.edit_joint_name)
                    .desired_width(180.0),
            );
            if ui
                .add_enabled(!self.hardware.busy, egui::Button::new("Write Name"))
                .clicked()
            {
                let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                self.hardware.dispatch(HardwareCommand::SetJointName {
                    endpoint: ep,
                    bus_id: self.hardware.bus_id,
                    addr,
                    slot: self.hardware.edit_joint_slot,
                    name: self.hardware.edit_joint_name.clone(),
                });
            }
        });

        ui.add_space(10.0);
        ui.horizontal(|ui| {
            ui.label("REG_SENSOR_MAP [M0..M3 -> slot]:");
            for i in 0..4 {
                ui.add(egui::DragValue::new(&mut self.hardware.edit_sensor_map[i]).range(0..=3));
            }
            if ui
                .add_enabled(!self.hardware.busy, egui::Button::new("Write Map"))
                .clicked()
            {
                let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                self.hardware.dispatch(HardwareCommand::SetSensorMap {
                    endpoint: ep,
                    bus_id: self.hardware.bus_id,
                    addr,
                    map: self.hardware.edit_sensor_map,
                });
            }
        });

        ui.add_space(14.0);
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!self.hardware.busy, egui::Button::new("Save to NVM"))
                .clicked()
            {
                let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                self.hardware.dispatch(HardwareCommand::SaveConfigNvm {
                    endpoint: ep,
                    bus_id: self.hardware.bus_id,
                    addr,
                });
            }
            if ui
                .add_enabled(!self.hardware.busy, egui::Button::new("Reboot Node"))
                .clicked()
            {
                let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                self.hardware.dispatch(HardwareCommand::RebootApp {
                    endpoint: ep,
                    bus_id: self.hardware.bus_id,
                    addr,
                });
            }
        });
    }

    fn render_hw_health_tab(&mut self, ui: &mut egui::Ui) {
        ui.heading("Bridge & Power Health");
        ui.add_space(6.0);

        ui.horizontal(|ui| {
            if ui
                .add_enabled(!self.hardware.busy, egui::Button::new("Refresh Health"))
                .clicked()
            {
                let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                self.hardware
                    .dispatch(HardwareCommand::ReadBridgeHealth { endpoint: ep });
            }
            if ui
                .add_enabled(
                    !self.hardware.busy,
                    egui::Button::new("Bridge → Download Mode"),
                )
                .clicked()
            {
                let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
                self.hardware
                    .dispatch(HardwareCommand::RebootBridgeDownload { endpoint: ep });
            }
        });
        ui.add_space(10.0);

        if let Some(snap) = &self.hardware.bridge_health {
            egui::Grid::new("hw_bridge_health_grid")
                .striped(true)
                .spacing([18.0, 6.0])
                .show(ui, |ui| {
                    ui.label("Firmware Version");
                    ui.label(format!("0x{:08X}", snap.fw_version));
                    ui.end_row();
                    ui.label("Last Reset Reason");
                    ui.label(format!("{}", snap.reset_reason));
                    ui.end_row();
                    ui.label("Consecutive Boot Failures");
                    ui.label(format!("{}", snap.boot_failures));
                    ui.end_row();
                    ui.label("Control Ticks");
                    ui.label(format!("{}", snap.control_ticks));
                    ui.end_row();
                    ui.label("Max Control Step");
                    ui.label(format!("{} µs", snap.max_step_us));
                    ui.end_row();
                    ui.label("Crash Dump Length");
                    ui.label(format!("{} B", snap.crash_len));
                    ui.end_row();
                });
        } else {
            ui.label(
                RichText::new("Click Refresh Health to read BUS_LOCAL diagnostics from the bridge MCU.")
                    .color(theme::ink_muted()),
            );
        }
    }

    fn render_hw_firmware_tab(&mut self, ui: &mut egui::Ui) {
        ui.heading("Firmware Update (BareBoot OTA)");
        ui.add_space(6.0);
        ui.label(
            RichText::new(
                "Torque must be OFF (Teach mode) before flashing. BareBoot OTA executes safely over the active passthrough link (USB if02 or Wi-Fi UDP :7779).",
            )
            .color(theme::ink_secondary()),
        );
        ui.add_space(10.0);
        ui.horizontal(|ui| {
            ui.label("Firmware .bin:");
            ui.add(
                egui::TextEdit::singleline(&mut self.hardware.firmware_path)
                    .desired_width(320.0)
                    .hint_text("/path/to/fishyservo-app.bin"),
            );
        });
        ui.add_space(6.0);
        ui.label(
            RichText::new(
                "Note: Full BareBoot chunked flashing uses bareconfig-core::services::flash; use standalone bareConfig for first-time SWD bootloader bring-up.",
            )
            .size(11.5)
            .color(theme::ink_muted()),
        );
    }
}

fn short_endpoint(ep: &str) -> &str {
    ep.rsplit('/').next().unwrap_or(ep)
}
