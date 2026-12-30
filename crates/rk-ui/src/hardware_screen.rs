//! Integrated `bareConfig`-style Hardware commissioning screen.
//!
//! Renders the **exact same** 4 shared panel functions from `bareconfig-panels`
//! (`Boards & Sensors`, `Joints & Zero`, `Health & Power`, `Firmware (OTA)`) while
//! keeping advanced FOC bench tools (oscilloscope, vector scope, hex inspector,
//! traffic sniffer, BSP pin editor, SWD bootloader flasher) exclusively in `bareConfig`.
//!
//! Connection is inherited automatically from **Home** (single active robot link).

use bareconfig_panels::{
    BoardSensorView, BridgeHealthView, MagSlotView, PanelAction, PanelPalette, PanelState,
    render_boards_sensors_panel, render_firmware_ota_panel, render_health_power_panel,
    render_joints_zero_panel,
};
use egui::{Color32, CornerRadius, Margin, RichText, Stroke, Vec2};
use rk_link::hardware_setup::{HardwareCommand, HardwareTab, normalize_passthrough_endpoint};

use crate::{RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_hardware_screen(&mut self, ui: &mut egui::Ui) {
        self.hardware.poll();
        if self.hardware.busy {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(50));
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
                    ui.vertical(|ui| {
                        ui.set_width(sidebar_w - 24.0);
                        ui.set_min_height(avail_h - 24.0);

                        ui.label(
                            RichText::new("Hardware Setup")
                                .strong()
                                .size(15.0)
                                .color(theme::ink_primary()),
                        );
                        ui.add_space(6.0);

                        // Single source of truth: reuse the active robot connection from Home.
                        if self.connected {
                            ui.label(
                                RichText::new(format!(
                                    "Link: {}",
                                    short_endpoint(&self.hardware.endpoint)
                                ))
                                .size(11.5)
                                .color(Color32::from_rgb(24, 134, 75)),
                            );
                        } else {
                            ui.label(
                                RichText::new("Not connected — pair on Home")
                                    .size(11.5)
                                    .color(theme::ink_muted()),
                            );
                        }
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
                            let btn = egui::Button::new(
                                RichText::new(tab.label()).size(13.0).color(fg),
                            )
                            .fill(fill)
                            .corner_radius(CornerRadius::same(7))
                            .min_size(Vec2::new(sidebar_w - 28.0, 34.0));
                            if ui.add(btn).clicked() {
                                self.hardware.active_tab = tab;
                                if tab == HardwareTab::HealthPower
                                    && !self.hardware.busy
                                    && self.hardware.bridge_health.is_none()
                                {
                                    let ep =
                                        normalize_passthrough_endpoint(&self.hardware.endpoint);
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
                });

            // ── Main Content Pane (delegated verbatim to bareconfig-panels) ─
            egui::Frame::new()
                .fill(canvas_bg)
                .inner_margin(Margin::same(16))
                .show(ui, |ui| {
                    ui.vertical(|ui| {
                        let content_w = ui.available_width().max(320.0);
                        ui.set_min_width(content_w);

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

                        let board_views: Vec<BoardSensorView> = self
                            .hardware
                            .boards
                            .iter()
                            .map(|r| BoardSensorView {
                                addr: r.addr,
                                board_name: r.board_name.clone(),
                                joint_names: r.joint_names.clone(),
                                sensor_map: r.sensor_map,
                                mag_slots: r.mag_slots.map(|m| MagSlotView {
                                    norm_mt: m.norm_mt,
                                    active: m.active,
                                }),
                                active_sensor_count: r.active_sensor_count,
                                status_note: r.status_note.clone(),
                            })
                            .collect();
                        let health_view = self.hardware.bridge_health.as_ref().map(|h| {
                            BridgeHealthView {
                                fw_version: h.fw_version,
                                reset_reason: h.reset_reason,
                                boot_failures: h.boot_failures,
                                control_ticks: h.control_ticks,
                                max_step_us: h.max_step_us,
                                crash_len: h.crash_len,
                            }
                        });
                        let palette = PanelPalette {
                            ink_primary: theme::ink_primary(),
                            ink_secondary: theme::ink_secondary(),
                            ink_muted: theme::ink_muted(),
                            ok_green: Color32::from_rgb(24, 134, 75),
                        };

                        let mut action = None;
                        egui::ScrollArea::both()
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                let mut pstate = PanelState {
                                    boards: &board_views,
                                    selected_node: self.hardware.selected_node,
                                    busy: self.hardware.busy,
                                    edit_joint_slot: &mut self.hardware.edit_joint_slot,
                                    edit_joint_name: &mut self.hardware.edit_joint_name,
                                    edit_sensor_map: &mut self.hardware.edit_sensor_map,
                                    bridge_health: health_view.as_ref(),
                                    firmware_path: &mut self.hardware.firmware_path,
                                    palette,
                                };
                                action = match self.hardware.active_tab {
                                    HardwareTab::BoardsSensors => {
                                        render_boards_sensors_panel(ui, &mut pstate)
                                    }
                                    HardwareTab::JointsZero => {
                                        render_joints_zero_panel(ui, &mut pstate)
                                    }
                                    HardwareTab::HealthPower => {
                                        render_health_power_panel(ui, &mut pstate)
                                    }
                                    HardwareTab::FirmwareOta => {
                                        render_firmware_ota_panel(ui, &mut pstate)
                                    }
                                };
                            });

                        if let Some(act) = action {
                            self.handle_hardware_panel_action(act);
                        }
                    });
                });
        });
    }

    fn handle_hardware_panel_action(&mut self, action: PanelAction) {
        let ep = normalize_passthrough_endpoint(&self.hardware.endpoint);
        let bus_id = self.hardware.bus_id;
        match action {
            PanelAction::SelectNode(addr) => {
                self.hardware.select_node(addr);
            }
            PanelAction::SelectJointSlot(slot) => {
                if let Some(addr) = self.hardware.selected_node
                    && let Some(row) = self.hardware.boards.iter().find(|r| r.addr == addr)
                {
                    self.hardware.edit_joint_name = row.joint_names[slot as usize].clone();
                }
            }
            PanelAction::WriteJointName { addr, slot, name } => {
                self.hardware.dispatch(HardwareCommand::SetJointName {
                    endpoint: ep,
                    bus_id,
                    addr,
                    slot,
                    name,
                });
            }
            PanelAction::WriteSensorMap { addr, map } => {
                self.hardware.dispatch(HardwareCommand::SetSensorMap {
                    endpoint: ep,
                    bus_id,
                    addr,
                    map,
                });
            }
            PanelAction::SaveConfigNvm { addr } => {
                self.hardware.dispatch(HardwareCommand::SaveConfigNvm {
                    endpoint: ep,
                    bus_id,
                    addr,
                });
            }
            PanelAction::RebootNode { addr } => {
                self.hardware.dispatch(HardwareCommand::RebootApp {
                    endpoint: ep,
                    bus_id,
                    addr,
                });
            }
            PanelAction::RefreshBridgeHealth => {
                self.hardware
                    .dispatch(HardwareCommand::ReadBridgeHealth { endpoint: ep });
            }
            PanelAction::RebootBridgeDownload => {
                self.hardware
                    .dispatch(HardwareCommand::RebootBridgeDownload { endpoint: ep });
            }
        }
    }
}

fn short_endpoint(ep: &str) -> &str {
    ep.rsplit('/').next().unwrap_or(ep)
}
