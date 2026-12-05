//! Screen 2 — Unified Tablet-First Control Workspace (Daylight Engineering Studio).
//!
//! Opens immediately after connecting to the robot in **Clean Pilot View** (`active_tool = None`):
//! - Unobstructed daylight 3D robot canvas with ViewCube, foot contact telemetry, and direct FK/IK drag
//! - Ultra-compact Top-Left Attitude & Balance strip
//! - Event-driven Fall Recovery banner (appears only during a latched fall or active recovery)
//! - Large touch-first Bottom-Left Walk Pad (`vx`/`vy` analog dish + `↺`/`↻` turn pads + `Walk`/`Stand`)
//! - Bottom-Right Quick Moves bar (4 primary moves or live playback progress + `Stop`)
//! - Adaptive Tool Rail (Right-edge vertical rail on Landscape, Bottom thumb bar on Portrait) that
//!   toggles a collapsible **docked** Inspector Sheet (`Joints`, `Actions`, `Tune`, `Telemetry`, `Setup`)
//!   which cleanly resizes the 3D viewport instead of overlapping the robot.

use egui::{
    Align, Color32, CornerRadius, Layout, Margin, Pos2, Rect, RichText, Sense, Stroke, UiBuilder,
    Vec2, pos2, vec2,
};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use rk_fw_core::replay::verify_deterministic_replay;
use rk_proto::{BalanceGains, ControlMode, FallOrientation, FaultFlags, estimator_valid};
use rk_viewport::{DragMode, FootContactState, ViewportOptions};

use crate::{ControlTool, PushStrength, RecoveryState, RockyStudioApp, theme};

impl RockyStudioApp {
    /// Renders the adaptive Tool Rail (Landscape right edge / Portrait bottom thumb bar)
    /// and the conditional docked Inspector Sheet BEFORE `CentralPanel` so the 3D viewport
    /// automatically shrinks and re-centers cleanly when a workbench is open.
    pub(crate) fn render_control_tool_chrome(&mut self, ui: &mut egui::Ui, viewport_h: f32) {
        let m = self.ui_metrics;
        let is_portrait = m.form_factor.is_portrait();

        if is_portrait {
            // Bottom-most thumb Tool Bar (above status ribbon)
            egui::Panel::bottom("rocky_bottom_tool_bar")
                .exact_size(m.bottom_rail_height)
                .frame(
                    egui::Frame::new()
                        .fill(theme::BG_PANEL)
                        .inner_margin(Margin::symmetric(8, 5))
                        .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE)),
                )
                .show(ui, |ui| {
                    let count = ControlTool::ALL.len() as f32;
                    let gap = 6.0;
                    let btn_w = ((ui.available_width() - gap * (count - 1.0)) / count)
                        .floor()
                        .max(52.0);
                    let btn_h = (m.bottom_rail_height - 10.0).max(46.0);
                    ui.horizontal_centered(|ui| {
                        ui.spacing_mut().item_spacing.x = gap;
                        for tool in ControlTool::ALL {
                            let active = self.active_tool == Some(tool);
                            let alert = self.tool_has_alert_dot(tool);
                            if paint_rail_button(ui, tool, active, alert, Vec2::new(btn_w, btn_h))
                                .clicked()
                            {
                                self.active_tool = if active { None } else { Some(tool) };
                            }
                        }
                    });
                });

            // Collapsible docked Bottom Inspector Sheet
            if let Some(tool) = self.active_tool {
                let sheet_h = (viewport_h * 0.44).clamp(240.0, 420.0);
                egui::Panel::bottom("rocky_bottom_inspector_sheet")
                    .exact_size(sheet_h)
                    .frame(
                        egui::Frame::new()
                            .fill(theme::BG_PANEL)
                            .inner_margin(Margin::symmetric(14, 10))
                            .stroke(Stroke::new(1.0, theme::BORDER_STRONG)),
                    )
                    .show(ui, |ui| {
                        self.render_inspector_sheet_body(ui, tool);
                    });
            }
        } else {
            // Right-most vertical Tool Rail (Landscape tablets & desktop)
            egui::Panel::right("rocky_right_tool_rail")
                .exact_size(m.tool_rail_width)
                .frame(
                    egui::Frame::new()
                        .fill(theme::BG_PANEL)
                        .inner_margin(Margin::symmetric(6, 10))
                        .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE)),
                )
                .show(ui, |ui| {
                    ui.vertical_centered(|ui| {
                        ui.spacing_mut().item_spacing.y = 8.0;
                        let btn_size = Vec2::new((m.tool_rail_width - 12.0).max(52.0), 54.0);
                        for tool in ControlTool::ALL {
                            let active = self.active_tool == Some(tool);
                            let alert = self.tool_has_alert_dot(tool);
                            if paint_rail_button(ui, tool, active, alert, btn_size).clicked() {
                                self.active_tool = if active { None } else { Some(tool) };
                            }
                        }
                    });
                });

            // Collapsible docked Right Side Inspector Sheet
            if let Some(tool) = self.active_tool {
                egui::Panel::right("rocky_right_inspector_sheet")
                    .exact_size(m.side_sheet_width)
                    .frame(
                        egui::Frame::new()
                            .fill(theme::BG_PANEL)
                            .inner_margin(Margin::symmetric(14, 12))
                            .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE)),
                    )
                    .show(ui, |ui| {
                        self.render_inspector_sheet_body(ui, tool);
                    });
            }
        }
    }

    fn tool_has_alert_dot(&self, tool: ControlTool) -> Option<Color32> {
        match tool {
            ControlTool::Telemetry => {
                if self.fall_event_active || !self.model.latest_telemetry.faults.is_empty() {
                    Some(theme::ACCENT_DANGER)
                } else {
                    None
                }
            }
            ControlTool::Actions => {
                if self.model.playback.is_some() {
                    Some(theme::ACCENT_NOMINAL)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    fn render_inspector_sheet_body(&mut self, ui: &mut egui::Ui, tool: ControlTool) {
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(tool.title())
                    .strong()
                    .size(15.5)
                    .color(theme::INK_PRIMARY),
            );
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let close_btn = egui::Button::new(
                    RichText::new("Close")
                        .strong()
                        .size(12.5)
                        .color(theme::INK_SECONDARY),
                )
                .fill(theme::BG_SUBTLE)
                .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                .min_size(Vec2::new(64.0, 34.0))
                .corner_radius(CornerRadius::same(7));
                if ui.add(close_btn).clicked() {
                    self.active_tool = None;
                }
            });
        });

        ui.add_space(6.0);
        ui.separator();
        ui.add_space(6.0);

        egui::ScrollArea::vertical()
            .id_salt(("control_workbench_scroll", tool as u8))
            .auto_shrink([false, false])
            .show(ui, |ui| match tool {
                ControlTool::Joints => self.render_joints_workbench(ui),
                ControlTool::Actions => self.render_action_studio_panel(ui, false),
                ControlTool::Tune => self.render_tune_workbench(ui),
                ControlTool::Telemetry => self.render_telemetry_workbench(ui),
                ControlTool::Setup => self.render_setup_workbench(ui),
            });
    }

    /// Renders the 3D daylight viewport and Clean Pilot HUD overlays inside `CentralPanel`.
    pub(crate) fn render_control_screen(&mut self, ui: &mut egui::Ui) {
        let pointer_pos = ui
            .ctx()
            .input(|i| i.pointer.interact_pos().or(i.pointer.hover_pos()));
        let hud_blocked = self.show_paste_urdf_dialog
            || self.show_import_dialog
            || (self.mcp.drawer_open
                && pointer_pos.is_some_and(|p| self.mcp.drawer_rect.contains(p)))
            || pointer_pos.is_some_and(|p| self.viewport_hud_rects.iter().any(|r| r.contains(p)));

        let telem = self.model.latest_telemetry;
        let estop = self.model.is_estop_active();
        let show_ghost = telem.active_mode == ControlMode::Drive;

        // Gate per-foot contact visualization on simulator/sensor GRF validity.
        let grf_valid = telem.estimator.valid_mask & estimator_valid::GRF != 0;
        self.viewport.set_foot_contact_state(FootContactState {
            contact_mask: if grf_valid {
                telem.estimator.contact_mask
            } else {
                0
            },
            grf_left_n: if grf_valid {
                telem.estimator.grf_left_n
            } else {
                0.0
            },
            grf_right_n: if grf_valid {
                telem.estimator.grf_right_n
            } else {
                0.0
            },
        });

        let interaction = self.viewport.show(
            ui,
            self.last_dt_sec,
            &self.model.rig,
            &self.model.bundle,
            &telem.measured_rad,
            &self.model.target_rad,
            &self.model.calibration,
            &telem.current_ma,
            self.model.selected_joint,
            ViewportOptions {
                show_ghost,
                estop_active: estop,
                hud_blocked,
                show_view_cube: self.show_view_cube,
                show_protractor: self.active_tool == Some(ControlTool::Joints),
                interactive_drag: !estop,
                imu_available: telem.imu.available,
                imu_pitch_rad: telem.imu.pitch_rad,
                imu_roll_rad: telem.imu.roll_rad,
                fall_event_active: self.fall_event_active
                    || (telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF)
                        && telem.imu.available),
                world_offset: telem.world_offset(),
            },
        );
        self.apply_viewport_interaction(&interaction);

        self.render_control_floating_hud(ui, interaction.rect);
    }

    fn render_control_floating_hud(&mut self, ui: &mut egui::Ui, vp_rect: Rect) {
        self.viewport_hud_rects = [Rect::NOTHING; 6];
        if vp_rect.width() < 220.0 || vp_rect.height() < 180.0 {
            return;
        }

        let pad = 12.0;
        let compact_vp = vp_rect.width() < 560.0 || vp_rect.height() < 420.0;

        // ── Slot 0: Top-Left Ultra-Compact Attitude & Balance Strip ───────────
        let view_cube_reserve = if self.show_view_cube { 150.0 } else { 12.0 };
        let att_w = (if compact_vp { 206.0_f32 } else { 234.0_f32 })
            .min((vp_rect.width() - view_cube_reserve - pad * 2.0).max(176.0));
        let att_area = Rect::from_min_size(
            pos2(vp_rect.left() + pad, vp_rect.top() + pad),
            vec2(att_w, 180.0),
        );
        let mut att_ui = ui.new_child(
            UiBuilder::new()
                .max_rect(att_area)
                .layout(Layout::top_down(Align::LEFT)),
        );
        att_ui.set_clip_rect(vp_rect);
        let att_resp = theme::hud_frame()
            .inner_margin(Margin::symmetric(11, 9))
            .show(&mut att_ui, |ui| {
                ui.set_width(att_w - 22.0);
                let telem = self.model.latest_telemetry;
                let pitch_deg = telem.imu.pitch_rad.to_degrees();
                let roll_deg = telem.imu.roll_rad.to_degrees();
                let fallen = telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF);
                let phase = telem.balance.uvc_phase;
                let phase_label = rk_proto::uvc_phase::label(phase);

                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Balance")
                            .strong()
                            .size(12.5)
                            .color(theme::INK_PRIMARY),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let (badge, col) = if fallen {
                            ("Fall Cutoff", theme::ACCENT_DANGER)
                        } else if phase == rk_proto::uvc_phase::FALL_TUCK {
                            ("Tuck", theme::ACCENT_DANGER)
                        } else if phase == rk_proto::uvc_phase::ACTIVE_CATCH_STEP {
                            ("Catch Step", theme::ACCENT_DRIVE)
                        } else if phase == rk_proto::uvc_phase::POST_STEP_SETTLE
                            || phase == rk_proto::uvc_phase::RETURN_TO_NEUTRAL
                            || phase == rk_proto::uvc_phase::RECOVERY_SETTLE
                        {
                            (phase_label, theme::ACCENT_PRIMARY)
                        } else if phase == rk_proto::uvc_phase::READY_WATCH {
                            ("Ready", theme::ACCENT_NOMINAL)
                        } else {
                            (phase_label, theme::INK_MUTED)
                        };
                        ui.label(RichText::new(badge).strong().size(11.5).color(col));

                        let sup_lbl = if telem.balance.support_foot == 1 {
                            "L ·"
                        } else {
                            "R ·"
                        };
                        ui.label(
                            RichText::new(sup_lbl)
                                .monospace()
                                .size(11.0)
                                .color(theme::INK_MUTED),
                        );
                    });
                });

                ui.add_space(5.0);
                if telem.imu.available {
                    paint_tilt_bar(ui, "Pitch", pitch_deg, 38.0);
                    ui.add_space(3.0);
                    paint_tilt_bar(ui, "Roll ", roll_deg, 38.0);
                } else {
                    ui.label(
                        RichText::new("No IMU · Upright Lock")
                            .monospace()
                            .size(11.5)
                            .color(theme::INK_MUTED),
                    );
                }

                ui.add_space(7.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    let bal_on = self.model.walk_cmd.balance_enabled;
                    let bal_w = (ui.available_width() - 68.0).max(88.0);
                    let bal_btn = egui::Button::new(
                        RichText::new(if bal_on { "Balance ON" } else { "Balance OFF" })
                            .strong()
                            .size(12.0)
                            .color(if bal_on {
                                Color32::WHITE
                            } else {
                                theme::INK_SECONDARY
                            }),
                    )
                    .fill(if bal_on {
                        theme::ACCENT_PRIMARY
                    } else {
                        theme::BG_SUBTLE
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if bal_on {
                            theme::ACCENT_PRIMARY_DARK
                        } else {
                            theme::BORDER_HAIRLINE
                        },
                    ))
                    .min_size(Vec2::new(bal_w, 34.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui.add(bal_btn).clicked() {
                        self.model.walk_cmd.balance_enabled = !bal_on;
                        self.model.status_message = if self.model.walk_cmd.balance_enabled {
                            "MCU upper-body vertical balance enabled.".to_string()
                        } else {
                            "MCU upper-body vertical balance disabled.".to_string()
                        };
                    }

                    let reset_btn = egui::Button::new(
                        RichText::new("Reset")
                            .strong()
                            .size(12.0)
                            .color(theme::INK_PRIMARY),
                    )
                    .fill(theme::BG_SUBTLE)
                    .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                    .min_size(Vec2::new(62.0, 34.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui.add(reset_btn).clicked() {
                        self.manual_reset_upright_and_clear();
                        self.model.status_message =
                            "Reset Rocky upright at 0° pitch/roll.".to_string();
                    }
                });

                if self.model.requested_mode == ControlMode::Teach && !self.model.is_estop_active()
                {
                    ui.add_space(6.0);
                    let drive_cta = egui::Button::new(
                        RichText::new("Engage Drive")
                            .strong()
                            .size(12.5)
                            .color(Color32::WHITE),
                    )
                    .fill(theme::ACCENT_DRIVE)
                    .stroke(Stroke::new(1.0, theme::ACCENT_DRIVE_INK))
                    .min_size(Vec2::new(ui.available_width(), 36.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui.add(drive_cta).clicked() {
                        self.model.set_authority_mode(ControlMode::Drive);
                    }
                }
            });
        self.viewport_hud_rects[0] = att_resp.response.rect.expand(3.0);

        // ── Slot 1: Event-Driven Fall Recovery Banner (ONLY on active fall / recovery) ──
        if self.fall_event_active || self.recovery_state != RecoveryState::Idle {
            let banner_w = 276.0_f32.min((vp_rect.width() - pad * 2.0).max(210.0));
            let banner_x = if vp_rect.width() >= att_w + banner_w + view_cube_reserve + pad * 4.0 {
                vp_rect.left() + att_w + pad * 2.0
            } else {
                vp_rect.left() + pad
            };
            let banner_y = if vp_rect.width() >= att_w + banner_w + view_cube_reserve + pad * 4.0 {
                vp_rect.top() + pad
            } else {
                att_resp.response.rect.bottom() + 8.0
            };
            let banner_area = Rect::from_min_size(pos2(banner_x, banner_y), vec2(banner_w, 168.0));
            let mut banner_ui = ui.new_child(
                UiBuilder::new()
                    .max_rect(banner_area)
                    .layout(Layout::top_down(Align::LEFT)),
            );
            banner_ui.set_clip_rect(vp_rect);
            let is_recovering = matches!(
                self.recovery_state,
                RecoveryState::PlayingGetUp
                    | RecoveryState::ClearingFault
                    | RecoveryState::ArmingDrive
            );
            let (fill, stroke, badge_txt, badge_col) = if is_recovering {
                (
                    theme::ACCENT_DRIVE_SOFT,
                    theme::ACCENT_DRIVE,
                    "Recovering",
                    theme::ACCENT_DRIVE_INK,
                )
            } else {
                (
                    theme::ACCENT_DANGER_SOFT,
                    theme::ACCENT_DANGER,
                    "Fall Detected",
                    theme::ACCENT_DANGER_INK,
                )
            };

            let banner_resp = egui::Frame::new()
                .fill(fill)
                .corner_radius(CornerRadius::same(12))
                .inner_margin(Margin::symmetric(12, 10))
                .stroke(Stroke::new(1.5, stroke))
                .show(&mut banner_ui, |ui| {
                    ui.set_width(banner_w - 24.0);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!(
                                "{badge_txt} ({})",
                                self.fall_orientation.label()
                            ))
                            .strong()
                            .size(13.0)
                            .color(badge_col),
                        );
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            ui.label(
                                RichText::new(self.recovery_state.label())
                                    .monospace()
                                    .size(11.0)
                                    .color(theme::INK_SECONDARY),
                            );
                        });
                    });

                    if self.recovery_state == RecoveryState::PlayingGetUp {
                        if let Some(pb) = &self.model.playback {
                            ui.add_space(6.0);
                            let step_lbl = self
                                .model
                                .moves
                                .get(pb.move_idx)
                                .and_then(|mv| mv.keyframes.get(pb.active_keyframe))
                                .map(|kf| kf.label.as_str())
                                .unwrap_or("Standing up");
                            ui.add(
                                egui::ProgressBar::new(pb.progress.clamp(0.0, 1.0))
                                    .desired_height(16.0)
                                    .fill(theme::ACCENT_DRIVE)
                                    .text(format!("{step_lbl} ({:.0}%)", pb.progress * 100.0)),
                            );
                        }
                    }

                    ui.add_space(6.0);
                    ui.checkbox(&mut self.operator_confirmed, "Operator confirmed safe");
                    ui.add_space(6.0);

                    let can_get_up = self.fall_event_active
                        && self.recovery_state == RecoveryState::FallLatched;
                    let get_up_lbl = if can_get_up {
                        format!("Get Up ({})", self.fall_orientation.label())
                    } else if is_recovering {
                        "Getting Up...".to_string()
                    } else {
                        "Verifying Upright...".to_string()
                    };
                    let get_up_btn = egui::Button::new(
                        RichText::new(get_up_lbl)
                            .strong()
                            .size(13.5)
                            .color(if can_get_up {
                                Color32::WHITE
                            } else {
                                theme::INK_MUTED
                            }),
                    )
                    .fill(if can_get_up {
                        theme::ACCENT_PRIMARY
                    } else {
                        theme::BG_SUBTLE
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if can_get_up {
                            theme::ACCENT_PRIMARY_DARK
                        } else {
                            theme::BORDER_HAIRLINE
                        },
                    ))
                    .min_size(Vec2::new(ui.available_width(), 42.0))
                    .corner_radius(CornerRadius::same(8));
                    if ui.add_enabled(can_get_up, get_up_btn).clicked() {
                        self.operator_confirmed = true;
                        self.get_up_requested = true;
                        self.model.status_message = format!(
                            "Get Up ({}) initiated — clearing fault and running recovery sequence.",
                            self.fall_orientation.label()
                        );
                    }
                });
            self.viewport_hud_rects[1] = banner_resp.response.rect.expand(3.0);
        }

        // ── Slot 4: Direct Pose Strip (ONLY when Joints workbench is open) ────
        if self.active_tool == Some(ControlTool::Joints) && !self.fall_event_active {
            let strip_w = 244.0_f32.min((vp_rect.width() - pad * 2.0).max(196.0));
            let fits_next_to_att =
                vp_rect.width() >= att_w + strip_w + view_cube_reserve + pad * 4.0;
            let strip_pos = if fits_next_to_att {
                pos2(vp_rect.left() + att_w + pad * 2.0, vp_rect.top() + pad)
            } else {
                pos2(vp_rect.left() + pad, att_resp.response.rect.bottom() + 8.0)
            };
            let strip_area = Rect::from_min_size(strip_pos, vec2(strip_w, 72.0));
            let mut strip_ui = ui.new_child(
                UiBuilder::new()
                    .max_rect(strip_area)
                    .layout(Layout::top_down(Align::LEFT)),
            );
            strip_ui.set_clip_rect(vp_rect);
            let strip_resp = theme::hud_frame()
                .inner_margin(Margin::symmetric(10, 8))
                .show(&mut strip_ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;
                        ui.label(
                            RichText::new("Drag")
                                .strong()
                                .size(12.0)
                                .color(theme::INK_SECONDARY),
                        );
                        for mode in [DragMode::Auto, DragMode::FkJoint, DragMode::LimbIk] {
                            let active = self.viewport.drag_mode == mode;
                            let btn = theme::segmented_button(
                                mode.label(),
                                active,
                                theme::ACCENT_PRIMARY,
                                Vec2::new(50.0, 32.0),
                            );
                            if ui.add(btn).clicked() {
                                self.viewport.drag_mode = mode;
                            }
                        }
                    });
                });
            self.viewport_hud_rects[4] = strip_resp.response.rect.expand(3.0);
        }

        // Skip bottom piloting HUDs only if the viewport is extremely short (e.g. tiny portrait split)
        if vp_rect.height() < 260.0 {
            return;
        }

        // ── Slot 2: Bottom-Left Touch Walk Pad ────────────────────────────────
        let pad_diam = if compact_vp {
            104.0
        } else {
            self.ui_metrics.walk_pad_diam
        };
        let walk_w = (pad_diam + 124.0).min((vp_rect.width() - pad * 2.0).max(204.0));
        let walk_h = pad_diam + 62.0;
        let walk_area = Rect::from_min_size(
            pos2(vp_rect.left() + pad, vp_rect.bottom() - walk_h - pad),
            vec2(walk_w, walk_h),
        );
        let mut walk_ui = ui.new_child(
            UiBuilder::new()
                .max_rect(walk_area)
                .layout(Layout::top_down(Align::LEFT)),
        );
        walk_ui.set_clip_rect(vp_rect);
        let walk_resp = theme::hud_frame()
            .inner_margin(Margin::symmetric(11, 9))
            .show(&mut walk_ui, |ui| {
                ui.set_width(walk_w - 22.0);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Walk Pad")
                            .strong()
                            .size(12.5)
                            .color(theme::INK_PRIMARY),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let walking = self.model.walk_cmd.walk_enabled;
                        let w_btn = theme::segmented_button(
                            if walking { "Walk ON" } else { "Stand" },
                            walking,
                            theme::ACCENT_PRIMARY,
                            Vec2::new(78.0, 32.0),
                        );
                        if ui.add(w_btn).clicked() {
                            if !walking
                                && self.model.requested_mode == ControlMode::Teach
                                && !self.model.is_estop_active()
                            {
                                self.model.set_authority_mode(ControlMode::Drive);
                            }
                            self.model.walk_cmd.walk_enabled = !walking;
                            if !self.model.walk_cmd.walk_enabled {
                                self.pad_vx = 0.0;
                                self.pad_vy = 0.0;
                                self.pad_yaw = 0.0;
                            }
                        }
                    });
                });

                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    // Interactive Circular Daylight Analog Walk Stick (touch & mouse drag)
                    let (stick_rect, stick_resp) =
                        ui.allocate_exact_size(Vec2::splat(pad_diam), Sense::click_and_drag());
                    let center = stick_rect.center();
                    let radius = pad_diam * 0.46;

                    if stick_resp.dragged() {
                        if let Some(pos) = stick_resp.interact_pointer_pos() {
                            let delta = pos - center;
                            let clamped = if delta.length() > radius {
                                delta.normalized() * radius
                            } else {
                                delta
                            };
                            self.pad_vx = (-clamped.y / radius).clamp(-1.0, 1.0);
                            self.pad_vy = (-clamped.x / radius).clamp(-1.0, 1.0);
                            if !self.model.walk_cmd.walk_enabled {
                                self.model.walk_cmd.walk_enabled = true;
                            }
                            if self.model.requested_mode == ControlMode::Teach
                                && !self.model.is_estop_active()
                            {
                                self.model.set_authority_mode(ControlMode::Drive);
                            }
                        }
                    } else {
                        self.pad_vx = 0.0;
                        self.pad_vy = 0.0;
                    }

                    let p = ui.painter();
                    p.circle_filled(center, radius, theme::BG_SUBTLE);
                    p.circle_stroke(center, radius, Stroke::new(1.4, theme::BORDER_STRONG));
                    p.line_segment(
                        [
                            pos2(center.x - radius + 10.0, center.y),
                            pos2(center.x + radius - 10.0, center.y),
                        ],
                        Stroke::new(1.0, theme::BORDER_HAIRLINE),
                    );
                    p.line_segment(
                        [
                            pos2(center.x, center.y - radius + 10.0),
                            pos2(center.x, center.y + radius - 10.0),
                        ],
                        Stroke::new(1.0, theme::BORDER_HAIRLINE),
                    );
                    let knob_pos = pos2(
                        center.x - self.model.walk_cmd.vy * radius * 0.82,
                        center.y - self.model.walk_cmd.vx * radius * 0.82,
                    );
                    let knob_r = (pad_diam * 0.16).clamp(16.0, 22.0);
                    p.circle_filled(knob_pos, knob_r, theme::ACCENT_PRIMARY);
                    p.circle_stroke(knob_pos, knob_r, Stroke::new(2.0, Color32::WHITE));

                    // Turn hold pads + tabular velocity readout
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new("Turn")
                                .strong()
                                .size(11.0)
                                .color(theme::INK_MUTED),
                        );
                        let mut yaw_hold = 0.0_f32;
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            let turn_size = Vec2::new(42.0, 40.0);
                            let ql = ui
                                .add(
                                    egui::Button::new(
                                        RichText::new("↺")
                                            .strong()
                                            .size(16.0)
                                            .color(theme::INK_PRIMARY),
                                    )
                                    .fill(theme::BG_SUBTLE)
                                    .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                                    .min_size(turn_size)
                                    .corner_radius(CornerRadius::same(8)),
                                )
                                .on_hover_text("Hold to turn left (Q)");
                            let qr = ui
                                .add(
                                    egui::Button::new(
                                        RichText::new("↻")
                                            .strong()
                                            .size(16.0)
                                            .color(theme::INK_PRIMARY),
                                    )
                                    .fill(theme::BG_SUBTLE)
                                    .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                                    .min_size(turn_size)
                                    .corner_radius(CornerRadius::same(8)),
                                )
                                .on_hover_text("Hold to turn right (E)");
                            if ql.is_pointer_button_down_on() {
                                yaw_hold = 0.85;
                            } else if qr.is_pointer_button_down_on() {
                                yaw_hold = -0.85;
                            }
                        });
                        self.pad_yaw = yaw_hold;
                        if yaw_hold.abs() > 0.01 {
                            self.model.walk_cmd.walk_enabled = true;
                            if self.model.requested_mode == ControlMode::Teach
                                && !self.model.is_estop_active()
                            {
                                self.model.set_authority_mode(ControlMode::Drive);
                            }
                        }

                        ui.add_space(6.0);
                        ui.label(
                            RichText::new(format!(
                                "vx {:+.2}\nvy {:+.2}",
                                self.model.walk_cmd.vx, self.model.walk_cmd.vy
                            ))
                            .monospace()
                            .size(11.5)
                            .color(theme::INK_SECONDARY),
                        );
                        if self.active_gamepad_name.is_some() {
                            ui.label(
                                RichText::new("Gamepad active")
                                    .size(10.5)
                                    .color(theme::ACCENT_PRIMARY_DARK),
                            );
                        }
                    });
                });
            });
        self.viewport_hud_rects[2] = walk_resp.response.rect.expand(3.0);

        // ── Slot 3: Bottom-Right Quick Moves Bar ──────────────────────────────
        let avail_right_w = vp_rect.width() - walk_w - pad * 3.0;
        if avail_right_w >= 176.0 {
            let moves_w = avail_right_w.min(284.0);
            let moves_h = 138.0;
            let moves_area = Rect::from_min_size(
                pos2(vp_rect.right() - moves_w - pad, vp_rect.bottom() - moves_h - pad),
                vec2(moves_w, moves_h),
            );
            let mut moves_ui = ui.new_child(
                UiBuilder::new()
                    .max_rect(moves_area)
                    .layout(Layout::bottom_up(Align::RIGHT)),
            );
            moves_ui.set_clip_rect(vp_rect);
            let moves_resp = theme::hud_frame()
                .inner_margin(Margin::symmetric(11, 9))
                .show(&mut moves_ui, |ui| {
                    ui.set_width(moves_w - 22.0);
                    ui.with_layout(Layout::top_down(Align::LEFT), |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("Quick Moves")
                                    .strong()
                                    .size(12.5)
                                    .color(theme::INK_PRIMARY),
                            );
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                let open_actions = egui::Button::new(
                                    RichText::new("All →")
                                        .strong()
                                        .size(11.5)
                                        .color(theme::ACCENT_PRIMARY_DARK),
                                )
                                .fill(theme::ACCENT_PRIMARY_SOFT)
                                .stroke(Stroke::NONE)
                                .min_size(Vec2::new(50.0, 26.0))
                                .corner_radius(CornerRadius::same(6));
                                if ui.add(open_actions).clicked() {
                                    self.active_tool = Some(ControlTool::Actions);
                                }
                            });
                        });

                        ui.add_space(6.0);
                        if let Some(pb) = self.model.playback.clone() {
                            let mv_name = self
                                .model
                                .moves
                                .get(pb.move_idx)
                                .map(|m| m.name.as_str())
                                .unwrap_or("Sequence");
                            ui.label(
                                RichText::new(mv_name)
                                    .strong()
                                    .size(12.5)
                                    .color(theme::ACCENT_PRIMARY_DARK),
                            );
                            ui.add_space(4.0);
                            ui.add(
                                egui::ProgressBar::new(pb.progress.clamp(0.0, 1.0))
                                    .desired_height(16.0)
                                    .fill(theme::ACCENT_PRIMARY)
                                    .text(format!("{:.0}%", pb.progress * 100.0)),
                            );
                            ui.add_space(6.0);
                            let stop_btn = egui::Button::new(
                                RichText::new("Stop Move")
                                    .strong()
                                    .size(13.0)
                                    .color(Color32::WHITE),
                            )
                            .fill(theme::ACCENT_DANGER)
                            .stroke(Stroke::new(1.0, theme::ACCENT_DANGER_INK))
                            .min_size(Vec2::new(ui.available_width(), 40.0))
                            .corner_radius(CornerRadius::same(8));
                            if ui.add(stop_btn).clicked() {
                                self.model.stop_playback();
                            }
                        } else {
                            let move_count = self.model.moves.len().min(4);
                            let cell_w = ((ui.available_width() - 6.0) * 0.5).floor().max(72.0);
                            egui::Grid::new("quick_moves_2x2")
                                .num_columns(2)
                                .spacing([6.0, 6.0])
                                .show(ui, |ui| {
                                    for idx in 0..move_count {
                                        let name = self.model.moves[idx].name.clone();
                                        let b = egui::Button::new(
                                            RichText::new(name)
                                                .strong()
                                                .size(12.0)
                                                .color(theme::INK_PRIMARY),
                                        )
                                        .fill(theme::BG_SUBTLE)
                                        .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
                                        .min_size(Vec2::new(cell_w, 40.0))
                                        .corner_radius(CornerRadius::same(8));
                                        if ui.add(b).clicked() {
                                            if self.model.requested_mode == ControlMode::Teach
                                                && !self.model.is_estop_active()
                                            {
                                                self.model.set_authority_mode(ControlMode::Drive);
                                            }
                                            self.model.walk_cmd.walk_enabled = false;
                                            self.model.play_move(idx);
                                        }
                                        if idx % 2 == 1 {
                                            ui.end_row();
                                        }
                                    }
                                });
                        }
                    });
                });
            self.viewport_hud_rects[3] = moves_resp.response.rect.expand(3.0);
        }
    }

    // ── Workbench 1: Joints ───────────────────────────────────────────────────
    fn render_joints_workbench(&mut self, ui: &mut egui::Ui) {
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "3D Direct Manipulation");
            theme::muted_caption(
                ui,
                "Drag any joint or limb in the 3D viewport to pose with the live protractor arc.",
            );
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                let btn_w = ((ui.available_width() - 12.0) / 3.0).floor().max(72.0);
                for mode in [DragMode::Auto, DragMode::FkJoint, DragMode::LimbIk] {
                    let active = self.viewport.drag_mode == mode;
                    let btn = theme::segmented_button(
                        mode.label(),
                        active,
                        theme::ACCENT_PRIMARY,
                        Vec2::new(btn_w, 38.0),
                    );
                    if ui.add(btn).clicked() {
                        self.viewport.drag_mode = mode;
                    }
                }
            });
        });

        ui.add_space(10.0);
        self.render_calibration_panel(ui);
    }

    // ── Workbench 3: Tune (UVC Balance, Gait, Combat Shove, Live Plots) ───────
    fn render_tune_workbench(&mut self, ui: &mut egui::Ui) {
        // 1. MCU Geometric UVC Balance Gains
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "UVC Vertical Balance");
            theme::muted_caption(
                ui,
                "Deterministic no_std f32 controller with 6-DoF analytic leg IK on MCU.",
            );
            ui.add_space(8.0);

            let mut g = self.model.balance_gains;
            let mut changed = false;
            changed |= ui
                .add(egui::Slider::new(&mut g.uvc_gain_pitch, 0.0..=0.80).text("UVC Pitch Gain"))
                .changed();
            changed |= ui
                .add(egui::Slider::new(&mut g.uvc_gain_roll, 0.0..=0.80).text("UVC Roll Gain"))
                .changed();
            let mut deadband_deg = g.tilt_deadband_rad.to_degrees();
            if ui
                .add(
                    egui::Slider::new(&mut deadband_deg, 0.5..=6.0)
                        .suffix("°")
                        .text("Deadband"),
                )
                .changed()
            {
                g.tilt_deadband_rad = deadband_deg.to_radians();
                changed = true;
            }
            changed |= ui
                .add(egui::Slider::new(&mut g.gyro_damp_pitch, 0.0..=0.35).text("Gyro Pitch Damp"))
                .changed();
            changed |= ui
                .add(egui::Slider::new(&mut g.gyro_damp_roll, 0.0..=0.35).text("Gyro Roll Damp"))
                .changed();
            changed |= ui
                .add(egui::Slider::new(&mut g.arm_assist, 0.0..=1.5).text("Arm Assist"))
                .changed();
            changed |= ui
                .add(
                    egui::Slider::new(&mut g.h_com_m, 0.12..=0.80)
                        .suffix(" m")
                        .text("CoM Height"),
                )
                .changed();
            let mut cutoff_deg = g.fall_cutoff_rad.to_degrees();
            if ui
                .add(
                    egui::Slider::new(&mut cutoff_deg, 20.0..=65.0)
                        .suffix("°")
                        .text("Fall Cutoff"),
                )
                .changed()
            {
                g.fall_cutoff_rad = cutoff_deg.to_radians();
                changed = true;
            }
            if changed {
                self.model.update_balance_gains(g);
            }

            ui.add_space(6.0);
            if ui
                .add(
                    egui::Button::new(RichText::new("Reset Default UVC Gains").size(12.5))
                        .min_size(Vec2::new(0.0, 36.0)),
                )
                .clicked()
            {
                self.model.update_balance_gains(BalanceGains::default());
            }
        });

        ui.add_space(10.0);

        // 2. Walking Gait Parameters + Collapsible Runtime UVC & Impact
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Walking Gait Parameters");
            ui.add_space(6.0);
            ui.add(
                egui::Slider::new(&mut self.model.walk_cmd.stance_crouch, 0.0..=1.0)
                    .text("Combat Crouch"),
            );
            ui.add(
                egui::Slider::new(&mut self.model.walk_cmd.step_height, 0.1..=1.0)
                    .text("Step Height"),
            );
            ui.add(
                egui::Slider::new(&mut self.model.walk_cmd.cadence_hz, 0.6..=2.8)
                    .suffix(" Hz")
                    .text("Cadence"),
            );

            ui.add_space(6.0);
            ui.collapsing("Runtime UVC Gait & Impact", |ui| {
                let mut ug = self.model.uvc_gait;
                let mut ug_changed = false;
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.max_foot_lift, 0.005..=0.15)
                            .text("Max Foot Lift (m)"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(egui::Slider::new(&mut ug.max_sway, 0.005..=0.12).text("Max Sway (m)"))
                    .changed();
                ug_changed |= ui
                    .add(egui::Slider::new(&mut ug.max_dx, 0.01..=0.25).text("Max dx (m)"))
                    .changed();
                ug_changed |= ui
                    .add(egui::Slider::new(&mut ug.max_dy, 0.01..=0.25).text("Max dy (m)"))
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.max_swing_dx, 0.01..=0.30)
                            .text("Max Swing dx (m)"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.max_swing_dy, 0.01..=0.30)
                            .text("Max Swing dy (m)"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.step_duration_s, 0.16..=0.45)
                            .text("Step Duration (s)"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.toe_push_off_gain, 0.0..=0.60)
                            .text("Toe Push Gain"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.waist_balance_gain, 0.0..=1.0)
                            .text("Waist Bal Gain"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.arm_swing_gain, 0.0..=2.0).text("Arm Swing Gain"),
                    )
                    .changed();
                if ug_changed {
                    self.model.update_uvc_gait(ug);
                }

                ui.separator();
                let mut ic = self.model.impact_config;
                let mut ic_changed = false;
                ic_changed |= ui
                    .add(egui::Slider::new(&mut ic.k_o, 1.0..=200.0).text("Impact K_O"))
                    .changed();
                ic_changed |= ui
                    .add(
                        egui::Slider::new(&mut ic.threshold_nm, 0.01..=5.0)
                            .text("Impact Thresh (Nm)"),
                    )
                    .changed();
                ic_changed |= ui
                    .add(
                        egui::Slider::new(&mut ic.refractory_s, 0.0..=1.0).text("Refractory (s)"),
                    )
                    .changed();
                ic_changed |= ui
                    .add(
                        egui::Slider::new(&mut ic.current_spike_ma, 1.0..=3000.0)
                            .text("Spike (mA)"),
                    )
                    .changed();
                if ic_changed {
                    self.model.update_impact_config(ic);
                }
            });
        });

        ui.add_space(10.0);

        // 3. Combat Shove Impulse Tester
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::section_heading(ui, "Combat Shove Test");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    for strength in [PushStrength::Heavy, PushStrength::Shove, PushStrength::Jab] {
                        let active = self.push_strength == strength;
                        let b = theme::segmented_button(
                            strength.label(),
                            active,
                            theme::ACCENT_DRIVE,
                            Vec2::new(54.0, 30.0),
                        );
                        if ui.add(b).clicked() {
                            self.push_strength = strength;
                        }
                    }
                });
            });
            ui.add_space(8.0);
            let imp = self.push_strength.impulse_rad_s();
            let btn_w = ((ui.available_width() - 18.0) / 4.0).floor().max(58.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                for (lbl, dp, dr) in [
                    ("Push F", imp, 0.0),
                    ("Push B", -imp, 0.0),
                    ("Push L", 0.0, -imp * 0.85),
                    ("Push R", 0.0, imp * 0.85),
                ] {
                    let b = egui::Button::new(
                        RichText::new(lbl)
                            .strong()
                            .size(12.5)
                            .color(theme::INK_PRIMARY),
                    )
                    .fill(theme::BG_PANEL)
                    .stroke(Stroke::new(1.0, theme::BORDER_STRONG))
                    .min_size(Vec2::new(btn_w, 40.0))
                    .corner_radius(CornerRadius::same(8));
                    if ui.add(b).clicked() {
                        if self.model.requested_mode == ControlMode::Teach
                            && !self.model.is_estop_active()
                        {
                            self.model.set_authority_mode(ControlMode::Drive);
                        }
                        self.transport.apply_push_impulse(dp, dr);
                        self.model.status_message = format!(
                            "Injected {} ({}) into simulated torso.",
                            lbl,
                            self.push_strength.label()
                        );
                    }
                }
            });
        });

        ui.add_space(10.0);

        // 4. Live Daylight Telemetry Plots
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Live Balance & Contact Plots");
            ui.add_space(6.0);

            ui.label(
                RichText::new("IMU Pitch / Roll (deg)")
                    .strong()
                    .size(12.0)
                    .color(theme::INK_SECONDARY),
            );
            let pitch_pts = history_points(&self.history, |p| p.pitch_deg);
            let roll_pts = history_points(&self.history, |p| p.roll_deg);
            Plot::new("balance_imu_plot")
                .height(136.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("Pitch (deg)", pitch_pts)
                            .color(theme::ACCENT_PRIMARY)
                            .width(2.0),
                    );
                    plot_ui.line(
                        Line::new("Roll (deg)", roll_pts)
                            .color(theme::ACCENT_DRIVE)
                            .width(2.0),
                    );
                });

            ui.add_space(8.0);
            ui.label(
                RichText::new("Achieved CoM — Ground Frame (m)")
                    .strong()
                    .size(12.0)
                    .color(theme::INK_SECONDARY),
            );
            let com_x_pts = history_points(&self.history, |p| p.com_x_m);
            let com_z_pts = history_points(&self.history, |p| p.com_z_m);
            Plot::new("com_achieved_plot")
                .height(106.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("CoM X (m)", com_x_pts)
                            .color(theme::INK_SECONDARY)
                            .width(1.8),
                    );
                    plot_ui.line(
                        Line::new("CoM Z (m)", com_z_pts)
                            .color(theme::ACCENT_PRIMARY)
                            .width(1.8),
                    );
                });

            ui.add_space(8.0);
            ui.label(
                RichText::new("Achieved GRF (N) & Contact Mask")
                    .strong()
                    .size(12.0)
                    .color(theme::INK_SECONDARY),
            );
            let grf_l_pts = history_points(&self.history, |p| p.grf_left_n);
            let grf_r_pts = history_points(&self.history, |p| p.grf_right_n);
            let contact_pts = history_points(&self.history, |p| p.contact_mask as f64 * 10.0);
            Plot::new("grf_contact_plot")
                .height(106.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("GRF Left (N)", grf_l_pts)
                            .color(theme::ACCENT_NOMINAL)
                            .width(1.8),
                    );
                    plot_ui.line(
                        Line::new("GRF Right (N)", grf_r_pts)
                            .color(theme::ACCENT_DRIVE)
                            .width(1.8),
                    );
                    plot_ui.line(
                        Line::new("Contact ×10", contact_pts)
                            .color(theme::ACCENT_COMBO)
                            .width(1.4),
                    );
                });
            theme::muted_caption(ui, "Contact mask: 0 none · 10 right · 20 left · 30 both");

            ui.add_space(8.0);
            ui.label(
                RichText::new("Torso Tilt Rate (deg/s)")
                    .strong()
                    .size(12.0)
                    .color(theme::INK_SECONDARY),
            );
            let tilt_rate_pts = history_points(&self.history, |p| p.tilt_rate_dps);
            Plot::new("tilt_rate_plot")
                .height(96.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("Tilt rate (deg/s)", tilt_rate_pts)
                            .color(theme::ACCENT_DRIVE)
                            .width(1.8),
                    );
                });
        });
    }

    // ── Workbench 4: Telemetry, Fall Recovery Settings, Replay & Faults ───────
    fn render_telemetry_workbench(&mut self, ui: &mut egui::Ui) {
        let sim_led_on = self.transport.sim_led_on();
        let ctrl_hz = self.transport.stats().packet_rate_hz;
        let telem = self.model.latest_telemetry;
        let bal = telem.balance;
        let est = telem.estimator;
        let valid = est.valid_mask;
        let com_ok = valid & estimator_valid::COM != 0;
        let dcm_ok = valid & estimator_valid::DCM != 0;
        let world_ok = valid & estimator_valid::WORLD != 0;
        let world_ms = |v: f32| fmt_signed_ms(if world_ok { v } else { f32::NAN });
        let world_m = |v: f32| fmt_signed_m(if world_ok { v } else { f32::NAN });

        // 1. Gait & Estimator Telemetry
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::section_heading(ui, "Gait & Estimator");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let led_col = if sim_led_on {
                        theme::ACCENT_NOMINAL
                    } else {
                        theme::BORDER_STRONG
                    };
                    ui.label(
                        RichText::new("LED")
                            .monospace()
                            .size(10.5)
                            .color(theme::INK_MUTED),
                    );
                    let (led_rect, _) = ui.allocate_exact_size(vec2(9.0, 9.0), Sense::hover());
                    ui.painter().circle_filled(led_rect.center(), 4.5, led_col);

                    let (badge, col) = if bal.walk_active {
                        ("Walk", theme::ACCENT_PRIMARY)
                    } else if bal.balance_active {
                        ("Balance", theme::ACCENT_NOMINAL)
                    } else {
                        ("Idle", theme::INK_MUTED)
                    };
                    ui.label(RichText::new(badge).strong().size(12.0).color(col));
                });
            });

            ui.add_space(6.0);
            let phase_deg = bal.gait_phase_rad.to_degrees().rem_euclid(360.0);
            let phase_frac = if bal.gait_phase_rad.is_finite() {
                bal.gait_phase_rad.rem_euclid(std::f32::consts::TAU) / std::f32::consts::TAU
            } else {
                0.0
            };
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("φ {phase_deg:5.0}°  ({phase_frac:.2})"))
                        .monospace()
                        .size(12.0)
                        .color(theme::INK_PRIMARY),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let sup = if bal.support_foot == 1 {
                        "Support Left"
                    } else {
                        "Support Right"
                    };
                    let col = if bal.support_foot == 1 {
                        theme::ACCENT_PRIMARY_DARK
                    } else {
                        theme::ACCENT_DRIVE_INK
                    };
                    ui.label(RichText::new(sup).strong().size(11.5).color(col));
                });
            });
            paint_gait_phase_bar(ui, phase_frac, bal.support_foot);

            let cadence = self.model.walk_cmd.cadence_hz;
            let step_txt = if cadence.is_finite() && cadence > 0.1 {
                format!("{:.2}s", 0.5 / cadence)
            } else {
                "—".to_string()
            };
            ui.label(
                RichText::new(format!(
                    "UVC {} · Tst {step_txt} · dX {:+.0} dY {:+.0} H {:.0} mm",
                    rk_proto::uvc_phase::label(bal.uvc_phase),
                    bal.foot_dx_m * 1000.0,
                    bal.foot_dy_m * 1000.0,
                    bal.hip_height_m * 1000.0,
                ))
                .monospace()
                .size(11.0)
                .color(theme::INK_SECONDARY),
            );

            ui.add_space(6.0);
            ui.separator();
            ui.add_space(4.0);

            let active_ink = theme::INK_PRIMARY;
            let dim_ink = theme::INK_MUTED;
            let com_col = if com_ok { active_ink } else { dim_ink };
            let dcm_col = if dcm_ok { active_ink } else { dim_ink };

            ui.label(
                RichText::new(format!(
                    "CoM  {}/{}/{} mm",
                    fmt_signed_mm(est.com_pos_m[0]),
                    fmt_signed_mm(est.com_pos_m[1]),
                    fmt_signed_mm(est.com_pos_m[2])
                ))
                .monospace()
                .size(11.5)
                .color(com_col),
            );
            ui.label(
                RichText::new(format!(
                    "Vel  {}/{}/{} m/s",
                    fmt_signed_ms(est.com_vel_m_s[0]),
                    fmt_signed_ms(est.com_vel_m_s[1]),
                    fmt_signed_ms(est.com_vel_m_s[2])
                ))
                .monospace()
                .size(11.5)
                .color(com_col),
            );
            ui.label(
                RichText::new(format!(
                    "DCM  {}/{} mm · ZMP {}/{} mm",
                    fmt_signed_mm(est.dcm_xy_m[0]),
                    fmt_signed_mm(est.dcm_xy_m[1]),
                    fmt_signed_mm(est.zmp_xy_m[0]),
                    fmt_signed_mm(est.zmp_xy_m[1])
                ))
                .monospace()
                .size(11.5)
                .color(dcm_col),
            );
            let margin_col = if est.foot_margin_m < 0.0 {
                theme::ACCENT_DANGER
            } else {
                theme::ACCENT_NOMINAL
            };
            ui.label(
                RichText::new(format!("Foot Margin {} mm", fmt_signed_mm(est.foot_margin_m)))
                    .monospace()
                    .size(11.5)
                    .color(if est.foot_margin_m.is_finite() {
                        margin_col
                    } else {
                        dim_ink
                    }),
            );
            ui.label(
                RichText::new(format!(
                    "World x/z {}/{} m · vz {} m/s",
                    world_m(bal.world_pos_m[0]),
                    world_m(bal.world_pos_m[2]),
                    world_ms(bal.world_vel_m_s[2]),
                ))
                .monospace()
                .size(11.5)
                .color(if world_ok { active_ink } else { dim_ink }),
            );
            let cmd_vx = self.model.walk_cmd.vx;
            ui.label(
                RichText::new(format!(
                    "Cmd vx {:+.2} ({:+.2} m/s) → Ach {} m/s",
                    cmd_vx,
                    cmd_vx * 0.5,
                    world_ms(bal.world_vel_m_s[2]),
                ))
                .monospace()
                .size(11.5)
                .color(if world_ok { active_ink } else { dim_ink }),
            );

            let contact = match est.contact_mask & 0b11 {
                0b01 => "R",
                0b10 => "L",
                0b11 => "R+L",
                _ => "—",
            };
            let left = if est.contact_mask & 0b10 != 0 {
                "ON"
            } else {
                "--"
            };
            let right = if est.contact_mask & 0b01 != 0 {
                "ON"
            } else {
                "--"
            };
            ui.label(
                RichText::new(format!(
                    "Contact L:{left} R:{right} ({contact}) · {ctrl_hz:.0} Hz"
                ))
                .monospace()
                .size(11.0)
                .color(theme::INK_SECONDARY),
            );
        });

        ui.add_space(10.0);

        // 2. Fall Recovery Settings & Sim Fall Triggers
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::section_heading(ui, "Fall Recovery");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let (st, col) = if self.fall_event_active {
                        ("Fall Active", theme::ACCENT_DANGER)
                    } else {
                        ("Stable", theme::ACCENT_NOMINAL)
                    };
                    ui.label(RichText::new(st).strong().size(12.0).color(col));
                });
            });
            ui.label(
                RichText::new(format!(
                    "Pose: {} · State: {}",
                    self.fall_orientation.label(),
                    self.recovery_state.label()
                ))
                .monospace()
                .size(11.5)
                .color(theme::INK_SECONDARY),
            );
            ui.add_space(6.0);
            ui.checkbox(
                &mut self.auto_recovery_enabled,
                "Auto recovery (opt-in autonomous stand-up)",
            );
            ui.checkbox(&mut self.operator_confirmed, "Operator confirmed safe");
            ui.add_space(6.0);

            let can_get_up =
                self.fall_event_active && self.recovery_state == RecoveryState::FallLatched;
            let get_up_btn = egui::Button::new(
                RichText::new(if can_get_up {
                    format!("Get Up ({})", self.fall_orientation.label())
                } else {
                    "Get Up (No Fall Latched)".to_string()
                })
                .strong()
                .size(12.5)
                .color(if can_get_up {
                    Color32::WHITE
                } else {
                    theme::INK_MUTED
                }),
            )
            .fill(if can_get_up {
                theme::ACCENT_PRIMARY
            } else {
                theme::BG_SUBTLE
            })
            .min_size(Vec2::new(ui.available_width(), 38.0))
            .corner_radius(CornerRadius::same(8));
            if ui.add_enabled(can_get_up, get_up_btn).clicked() {
                self.operator_confirmed = true;
                self.get_up_requested = true;
                self.model.status_message = format!(
                    "Get Up ({}) initiated — clearing fault and running recovery sequence.",
                    self.fall_orientation.label()
                );
            }

            ui.add_space(8.0);
            theme::muted_caption(ui, "Simulate Fall Test");
            ui.add_space(4.0);
            let btn_w = ((ui.available_width() - 18.0) / 4.0).floor().max(54.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                for (lbl, orient) in [
                    ("Front", FallOrientation::Prone),
                    ("Back", FallOrientation::Supine),
                    ("Left", FallOrientation::SideLeft),
                    ("Right", FallOrientation::SideRight),
                ] {
                    let fb = egui::Button::new(
                        RichText::new(lbl)
                            .strong()
                            .size(12.0)
                            .color(theme::ACCENT_DANGER_INK),
                    )
                    .fill(theme::ACCENT_DANGER_SOFT)
                    .stroke(Stroke::new(1.0, theme::ACCENT_DANGER))
                    .min_size(Vec2::new(btn_w, 36.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui
                        .add_enabled(!self.fall_event_active, fb)
                        .on_hover_text(format!(
                            "Simulate {} fall to test IMU alarm and get-up recovery",
                            orient.label()
                        ))
                        .clicked()
                    {
                        self.trigger_simulated_fall(orient);
                    }
                }
            });
        });

        ui.add_space(10.0);

        // 3. Deterministic Copper Replay Verification
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Deterministic Copper Replay");
            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                let rec = self.transport.is_recording();
                let rec_btn = egui::Button::new(
                    RichText::new(if rec {
                        "Stop Recording"
                    } else {
                        "Record .copper"
                    })
                    .strong()
                    .size(12.5)
                    .color(if rec {
                        Color32::WHITE
                    } else {
                        theme::INK_PRIMARY
                    }),
                )
                .fill(if rec {
                    theme::ACCENT_DANGER
                } else {
                    theme::BG_PANEL
                })
                .stroke(Stroke::new(1.0, theme::BORDER_STRONG))
                .min_size(Vec2::new(124.0, 38.0))
                .corner_radius(CornerRadius::same(8));
                if ui.add(rec_btn).clicked() {
                    if rec {
                        if let Some(log) = self.transport.stop_recording() {
                            self.replay_result = Some(verify_deterministic_replay(&log));
                            self.copper_export_json = serde_json::to_string_pretty(&log).ok();
                        }
                    } else {
                        self.replay_result = None;
                        self.copper_export_json = None;
                        self.transport.start_recording();
                    }
                }
                if let Some(json) = self.copper_export_json.clone() {
                    if ui
                        .add(
                            egui::Button::new(RichText::new("Export .copper").size(12.5))
                                .min_size(Vec2::new(112.0, 38.0)),
                        )
                        .clicked()
                    {
                        match self.saver.save_file(
                            "rocky_replay.copper",
                            "application/json",
                            json.as_bytes(),
                        ) {
                            Ok(msg) => self.model.status_message = msg,
                            Err(e) => {
                                self.model.status_message = format!("Replay export failed: {e}")
                            }
                        }
                    }
                }
                if let Some(ver) = self.replay_result {
                    ui.label(
                        RichText::new(if ver.exact_match {
                            format!("Exact {}/{}", ver.matched_ticks, ver.total_ticks)
                        } else {
                            format!("Diff {}/{}", ver.matched_ticks, ver.total_ticks)
                        })
                        .monospace()
                        .strong()
                        .color(if ver.exact_match {
                            theme::ACCENT_NOMINAL
                        } else {
                            theme::ACCENT_DANGER
                        }),
                    );
                }
            });
        });

        ui.add_space(10.0);

        // 4. Simulation Fault Injection & Hand-Posing
        self.render_sim_fault_panel(ui);
    }

    // ── Workbench 5: Setup (Speed, Viewport Display, URDF & MCU Sync, Tools) ─
    fn render_setup_workbench(&mut self, ui: &mut egui::Ui) {
        // 1. Motion Speed & Viewport Display
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Speed & Viewport Display");
            ui.add_space(6.0);
            let mut spd = self.model.speed_limit_pct as u32;
            if ui
                .add(
                    egui::Slider::new(&mut spd, 10..=100)
                        .suffix("%")
                        .text("Global Speed Limit"),
                )
                .changed()
            {
                self.model.speed_limit_pct = spd as u8;
            }

            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(format!("Up-Axis: {}", self.model.rig.up_axis.label()))
                                .size(12.5),
                        )
                        .min_size(Vec2::new(0.0, 36.0)),
                    )
                    .clicked()
                {
                    self.toggle_urdf_up_axis();
                }
                ui.checkbox(&mut self.viewport.show_grid, "Floor Grid");
                ui.checkbox(&mut self.viewport.show_joint_markers, "Joint Markers");
                ui.checkbox(&mut self.show_view_cube, "ViewCube");
            });
        });

        ui.add_space(10.0);

        // 2. URDF Loader, MCU Flash Sync & Kinematics Tree
        self.render_urdf_mcu_panel(ui);

        ui.add_space(10.0);

        // 3. Session & Workstation Actions
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Session & Workstation");
            ui.add_space(8.0);

            #[cfg(not(target_os = "android"))]
            {
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = vec2(8.0, 8.0);
                    let is_fs = self.saver.is_fullscreen(ui.ctx());
                    let fs_btn = egui::Button::new(
                        RichText::new(if is_fs {
                            "Exit Fullscreen"
                        } else {
                            "Fullscreen"
                        })
                        .size(12.5),
                    )
                    .min_size(Vec2::new(112.0, 38.0));
                    if ui.add(fs_btn).clicked() {
                        match self.saver.toggle_fullscreen(ui.ctx()) {
                            Ok(now_fs) => {
                                self.model.status_message = if now_fs {
                                    "Entered fullscreen workstation mode.".to_string()
                                } else {
                                    "Exited fullscreen mode.".to_string()
                                };
                            }
                            Err(err) => self.model.status_message = err,
                        }
                    }

                    let mcp_btn = egui::Button::new(
                        RichText::new(if self.mcp.drawer_open {
                            "Close MCP Panel"
                        } else {
                            "Open MCP Panel"
                        })
                        .strong()
                        .size(12.5)
                        .color(theme::ACCENT_PRIMARY_DARK),
                    )
                    .fill(theme::ACCENT_PRIMARY_SOFT)
                    .stroke(Stroke::new(1.0, theme::ACCENT_PRIMARY))
                    .min_size(Vec2::new(134.0, 38.0))
                    .corner_radius(CornerRadius::same(8));
                    if ui.add(mcp_btn).clicked() {
                        self.mcp.drawer_open = !self.mcp.drawer_open;
                    }
                });
                ui.add_space(10.0);
            }

            let disc_btn = egui::Button::new(
                RichText::new("Disconnect Robot")
                    .strong()
                    .size(13.5)
                    .color(theme::ACCENT_DANGER_INK),
            )
            .fill(theme::ACCENT_DANGER_SOFT)
            .stroke(Stroke::new(1.0, theme::ACCENT_DANGER))
            .min_size(Vec2::new(ui.available_width(), 42.0))
            .corner_radius(CornerRadius::same(8));
            if ui.add(disc_btn).clicked() {
                self.disconnect_transport();
            }
        });
    }
}

/// Custom touch-sized Tool Rail / Thumb Bar button with crisp architectural vector icon.
fn paint_rail_button(
    ui: &mut egui::Ui,
    tool: ControlTool,
    active: bool,
    alert_dot: Option<Color32>,
    size: Vec2,
) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    if resp.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }

    let p = ui.painter();
    let (fill, stroke, fg) = if active {
        (
            theme::ACCENT_PRIMARY_SOFT,
            Stroke::new(1.4, theme::ACCENT_PRIMARY),
            theme::ACCENT_PRIMARY_DARK,
        )
    } else if resp.hovered() {
        (
            theme::BG_SUBTLE,
            Stroke::new(1.0, theme::BORDER_STRONG),
            theme::INK_PRIMARY,
        )
    } else {
        (Color32::TRANSPARENT, Stroke::NONE, theme::INK_SECONDARY)
    };

    p.rect_filled(rect, CornerRadius::same(10), fill);
    if stroke != Stroke::NONE {
        p.rect_stroke(rect, CornerRadius::same(10), stroke, egui::StrokeKind::Inside);
    }

    let icon_center = pos2(rect.center().x, rect.top() + rect.height() * 0.36);
    paint_tool_icon(p, tool, icon_center, fg);

    p.text(
        pos2(rect.center().x, rect.bottom() - 10.0),
        egui::Align2::CENTER_CENTER,
        tool.label(),
        egui::FontId::proportional(11.0),
        fg,
    );

    if let Some(dot_col) = alert_dot {
        p.circle_filled(pos2(rect.right() - 9.0, rect.top() + 9.0), 4.0, dot_col);
    }

    resp
}

/// Draws a crisp 16x16 monochrome geometric vector icon for each Control workbench.
fn paint_tool_icon(p: &egui::Painter, tool: ControlTool, c: Pos2, col: Color32) {
    let s = Stroke::new(1.7, col);
    match tool {
        ControlTool::Joints => {
            // Hinged joint articulation icon: two segments meeting at a pivot ring
            p.line_segment([pos2(c.x - 7.0, c.y + 5.0), pos2(c.x - 1.0, c.y - 2.0)], s);
            p.line_segment([pos2(c.x + 1.0, c.y - 2.0), pos2(c.x + 7.0, c.y + 3.0)], s);
            p.circle_stroke(pos2(c.x, c.y - 2.5), 3.2, s);
        }
        ControlTool::Actions => {
            // Play triangle inside a timeline bracket
            p.add(egui::Shape::convex_polygon(
                vec![
                    pos2(c.x - 4.5, c.y - 6.0),
                    pos2(c.x + 6.5, c.y),
                    pos2(c.x - 4.5, c.y + 6.0),
                ],
                col,
                Stroke::NONE,
            ));
        }
        ControlTool::Tune => {
            // Three horizontal engineering fader sliders
            for (dy, knob_x) in [(-5.0_f32, -2.5_f32), (0.0, 3.0), (5.0, -1.0)] {
                p.line_segment([pos2(c.x - 7.5, c.y + dy), pos2(c.x + 7.5, c.y + dy)], s);
                p.circle_filled(pos2(c.x + knob_x, c.y + dy), 2.5, col);
            }
        }
        ControlTool::Telemetry => {
            // Live oscilloscope / pulse waveform
            let pts = [
                pos2(c.x - 8.0, c.y + 1.0),
                pos2(c.x - 4.0, c.y + 1.0),
                pos2(c.x - 1.5, c.y - 6.0),
                pos2(c.x + 2.0, c.y + 6.0),
                pos2(c.x + 4.5, c.y - 1.0),
                pos2(c.x + 8.0, c.y - 1.0),
            ];
            for w in pts.windows(2) {
                p.line_segment([w[0], w[1]], s);
            }
        }
        ControlTool::Setup => {
            // Clean architectural hexagon nut / settings ring
            p.circle_stroke(c, 5.5, s);
            p.circle_filled(c, 2.0, col);
        }
    }
}

fn paint_tilt_bar(ui: &mut egui::Ui, label: &str, deg: f32, max_deg: f32) {
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("{label} {:+5.1}°", deg))
                .monospace()
                .size(11.5)
                .color(theme::INK_PRIMARY),
        );
        let bar_w = ui.available_width().max(58.0);
        let (rect, _) = ui.allocate_exact_size(vec2(bar_w, 10.0), Sense::hover());
        let p = ui.painter();
        p.rect_filled(rect, CornerRadius::same(4), theme::BG_SUBTLE);
        p.rect_stroke(
            rect,
            CornerRadius::same(4),
            Stroke::new(0.8, theme::BORDER_HAIRLINE),
            egui::StrokeKind::Inside,
        );
        let mid_x = rect.center().x;
        p.line_segment(
            [Pos2::new(mid_x, rect.top()), Pos2::new(mid_x, rect.bottom())],
            Stroke::new(1.0, theme::BORDER_STRONG),
        );
        let norm = (deg / max_deg.max(1.0)).clamp(-1.0, 1.0);
        let fill_col = if deg.abs() > 26.0 {
            theme::ACCENT_DANGER
        } else if deg.abs() > 9.0 {
            theme::ACCENT_DRIVE
        } else {
            theme::ACCENT_PRIMARY
        };
        let x0 = mid_x.min(mid_x + norm * (rect.width() * 0.5));
        let x1 = mid_x.max(mid_x + norm * (rect.width() * 0.5));
        if (x1 - x0) > 1.0 {
            p.rect_filled(
                Rect::from_min_max(pos2(x0, rect.top() + 1.5), pos2(x1, rect.bottom() - 1.5)),
                CornerRadius::same(2),
                fill_col,
            );
        }
    });
}

/// Builds an owned `(t_sec, value)` plot series from the telemetry history.
fn history_points(
    history: &std::collections::VecDeque<crate::TelemetryPoint>,
    value: impl Fn(&crate::TelemetryPoint) -> f64,
) -> PlotPoints<'static> {
    history.iter().map(|p| [p.t_sec, value(p)]).collect()
}

/// Signed metric-to-millimetres formatter for estimator rows. An invalid / absent
/// wire channel renders as an em dash instead of a misleading physical `0.0`.
fn fmt_signed_mm(v: f32) -> String {
    if v.is_finite() {
        format!("{:+5.0}", v * 1.0e3)
    } else {
        "    —".to_string()
    }
}

/// Signed m/s formatter for the CoM velocity row (same invalid-channel convention).
fn fmt_signed_ms(v: f32) -> String {
    if v.is_finite() {
        format!("{:+5.2}", v)
    } else {
        "    —".to_string()
    }
}

/// Signed metres formatter for world displacement rows (invalid -> em dash).
fn fmt_signed_m(v: f32) -> String {
    if v.is_finite() {
        format!("{:+5.2}", v)
    } else {
        "    —".to_string()
    }
}

/// Thin daylight gait-phase progress bar with a mid-cycle support-swap tick.
fn paint_gait_phase_bar(ui: &mut egui::Ui, phase_frac: f32, support_foot: u8) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 9.0), Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, CornerRadius::same(4), theme::BG_RECESSED);
    p.line_segment(
        [
            pos2(rect.center().x, rect.top()),
            pos2(rect.center().x, rect.bottom()),
        ],
        Stroke::new(1.0, theme::BORDER_STRONG),
    );
    let col = if support_foot == 1 {
        theme::ACCENT_PRIMARY
    } else {
        theme::ACCENT_DRIVE
    };
    if phase_frac.is_finite() {
        let frac = phase_frac.clamp(0.0, 1.0);
        let x1 = rect.left() + 1.0 + (rect.width() - 2.0) * frac;
        if x1 > rect.left() + 1.0 {
            p.rect_filled(
                Rect::from_min_max(
                    pos2(rect.left() + 1.0, rect.top() + 1.0),
                    pos2(x1, rect.bottom() - 1.0),
                ),
                CornerRadius::same(3),
                col,
            );
        }
    }
}

#[cfg(test)]
mod gait_hud_tests {
    use super::{fmt_signed_m, fmt_signed_mm, fmt_signed_ms};

    #[test]
    fn estimator_rows_format_finite_and_invalid_channels() {
        assert_eq!(fmt_signed_mm(0.007), "   +7");
        assert_eq!(fmt_signed_mm(-0.024), "  -24");
        assert_eq!(fmt_signed_mm(f32::NAN), "    —");
        assert_eq!(fmt_signed_ms(0.08), "+0.08");
        assert_eq!(fmt_signed_ms(-1.5), "-1.50");
        assert_eq!(fmt_signed_ms(f32::INFINITY), "    —");
        assert_eq!(fmt_signed_m(1.75), "+1.75");
        assert_eq!(fmt_signed_m(-0.2), "-0.20");
        assert_eq!(fmt_signed_m(f32::NAN), "    —");
    }
}
