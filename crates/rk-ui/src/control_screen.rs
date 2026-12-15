//! Screen 2 — Robo-One Competition Game Control View & Collapsible Engineering Tools Drawer.
//!
//! Opens immediately after connecting to the robot in **Game Control Mode** (`active_tool = None`):
//! - Full-bleed daylight 3D Robo-One arena where the robot stays centered and torso-aligned to
//!   Front (`+Z`) on the world grid while the floor grid scrolls underneath during walking and
//!   dragging the viewport freely rotates the entire grid + robot 360° horizontally
//! - Top-Left Arena Attitude & Balance card (`WALK`/`READY`/`CATCH`/`FALL`, pitch/roll bars,
//!   Balance ON/OFF, Reset, Engage Drive)
//! - Event-driven Top-Center Fall Recovery banner (appears only during a latched fall or recovery)
//! - Bottom-Left Gamepad Left Stick (`HEIGHT · STRAFE`: vertical spring-back standing
//!   height/crouch + horizontal lateral strafe + tabular readout)
//! - Bottom-Right Gamepad Right Stick (`WALK · TURN`: vertical forward/back + horizontal yaw turn
//!   + tabular readout) with floating 2×3 Robo-One Combat Action Pad stacked directly above it
//! - Single unified collapsible **Tools Drawer** toggled from the Top HUD Bar with 5 tabs
//!   (`Joints | Moves | Tune | Tele | Setup`) and overflow-safe responsive layout.

use egui::{
    Align, Color32, CornerRadius, FontId, Layout, Margin, Pos2, Rect, RichText, Sense, Stroke,
    UiBuilder, Vec2, pos2, vec2,
};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use rk_fw_core::replay::verify_deterministic_replay;
use rk_proto::{
    BalanceGains, ControlMode, FallOrientation, FaultFlags, LocomotionMode, SurfacePreset,
    UvcGaitConfig, estimator_valid, uvc_phase,
};
use rk_viewport::{CameraPreset, CogOverlayState, DragMode, FootContactState, ViewportOptions};

use crate::{ControlTool, PushStrength, RecoveryState, RockyStudioApp, theme};

#[derive(Clone, Copy)]
enum CombatRole {
    Defense,
    Strike,
    Combo,
    Recovery,
}

struct CombatSlot {
    label: String,
    move_idx: Option<usize>,
    role: CombatRole,
    pad_hint: &'static str,
    is_get_up: bool,
}

impl RockyStudioApp {
    fn tool_has_alert_dot(&self, tool: ControlTool) -> Option<Color32> {
        match tool {
            ControlTool::Telemetry => {
                if self.fall_event_active || !self.model.latest_telemetry.faults.is_empty() {
                    Some(theme::accent_danger())
                } else {
                    None
                }
            }
            ControlTool::Actions => {
                if self.model.playback.is_some() {
                    Some(theme::accent_nominal())
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// Renders the full-bleed 3D Robo-One arena viewport, Game Control HUD, and optional
    /// slide-over Tools Drawer inside `CentralPanel`.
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
        let show_ghost = self.show_target_ghost && telem.active_mode == ControlMode::Drive;

        // Gate per-foot contact, CoG load, and slip vector visualization on telemetry validity.
        let grf_valid = telem.estimator.valid_mask & estimator_valid::GRF != 0;
        let slip_valid = telem.estimator.valid_mask & estimator_valid::SLIP != 0;
        let world_valid = telem.estimator.valid_mask & estimator_valid::WORLD != 0;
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
            left_slip_vel_xz_m_s: if slip_valid {
                telem.estimator.slip_vel_left_xz
            } else {
                [0.0; 2]
            },
            right_slip_vel_xz_m_s: if slip_valid {
                telem.estimator.slip_vel_right_xz
            } else {
                [0.0; 2]
            },
            left_spin_slip_rad_s: if slip_valid {
                telem.estimator.spin_slip_left_rad_s
            } else {
                0.0
            },
            right_spin_slip_rad_s: if slip_valid {
                telem.estimator.spin_slip_right_rad_s
            } else {
                0.0
            },
            left_friction_util: if slip_valid {
                telem.estimator.friction_util_left
            } else {
                0.0
            },
            right_friction_util: if slip_valid {
                telem.estimator.friction_util_right
            } else {
                0.0
            },
            show_slip_visualizer: self.show_slip_visualizer,
            body_weight_n: 13.67,
        });
        let cog_overlay = self.transport.cog_support_snapshot().map(|snap| CogOverlayState {
            show: self.show_cog_overlay,
            com_pelvis_body_m: snap.com_pelvis_body_m,
            dcm_body_rel_xz_m: snap.dcm_body_rel_xz_m,
            cop_body_rel_xz_m: snap.cop_body_rel_xz_m,
            support_hull_body_rel_xz: snap.support_hull_body_rel_xz,
            support_hull_len: snap.support_hull_body_len,
            margin_m: snap.margin_m,
            grounded_contacts_mask: snap.grounded_contacts_mask,
        });
        self.viewport.set_cog_overlay_state(cog_overlay);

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
                show_protractor: self.active_tool == Some(ControlTool::Joints),
                interactive_drag: !estop,
                imu_available: telem.imu.available,
                imu_pitch_rad: telem.imu.pitch_rad,
                imu_roll_rad: telem.imu.roll_rad,
                fall_event_active: self.fall_event_active
                    || (telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF)
                        && telem.imu.available),
                world_offset: telem.world_offset(),
                world_yaw_rad: telem.imu.yaw_rad,
                world_valid,
                dark_mode: self.resolved_dark_mode,
            },
        );
        self.apply_viewport_interaction(&interaction);

        self.render_control_floating_hud(ui, interaction.rect);
    }

    fn resolve_combat_slots(&self) -> Vec<CombatSlot> {
        let mut used = Vec::new();
        let find_move = |used: &mut Vec<usize>, needles: &[&str], allow_fallback: bool| -> Option<usize> {
            for needle in needles {
                if let Some((idx, _)) = self.model.moves.iter().enumerate().find(|(i, mv)| {
                    !used.contains(i)
                        && mv
                            .name
                            .to_ascii_lowercase()
                            .contains(&needle.to_ascii_lowercase())
                }) {
                    used.push(idx);
                    return Some(idx);
                }
            }
            if allow_fallback {
                let next = (0..self.model.moves.len()).find(|i| !used.contains(i));
                if let Some(idx) = next {
                    used.push(idx);
                }
                return next;
            }
            None
        };

        let mut slots = Vec::with_capacity(6);
        let presets: [(&str, &[&str], CombatRole, &str); 5] = [
            ("Guard", &["guard", "ready"], CombatRole::Defense, "A"),
            ("Left Jab", &["left jab", "jab"], CombatRole::Strike, "X"),
            ("Right Cross", &["right cross", "cross"], CombatRole::Strike, "B"),
            ("Front Kick", &["front kick", "kick"], CombatRole::Strike, "Y"),
            ("Combo", &["combo: jab", "combo"], CombatRole::Combo, "RB"),
        ];

        for (fallback_lbl, needles, role, hint) in presets {
            let found = find_move(&mut used, needles, true);
            let label = match found {
                Some(idx) => {
                    let raw = self.model.moves[idx].name.as_str();
                    if raw.starts_with("Combo:") {
                        "Combo".to_string()
                    } else {
                        raw.to_string()
                    }
                }
                None => fallback_lbl.to_string(),
            };
            slots.push(CombatSlot {
                label,
                move_idx: found,
                role,
                pad_hint: hint,
                is_get_up: false,
            });
        }

        let getup_idx = find_move(&mut used, &["get up", "neutral zero"], false);
        slots.push(CombatSlot {
            label: if self.fall_event_active {
                format!("Get Up ({})", self.fall_orientation.label())
            } else {
                "Get Up / Stand".to_string()
            },
            move_idx: getup_idx,
            role: CombatRole::Recovery,
            pad_hint: "LB",
            is_get_up: true,
        });
        slots
    }

    fn render_control_floating_hud(&mut self, ui: &mut egui::Ui, vp_rect: Rect) {
        self.viewport_hud_rects = [Rect::NOTHING; 8];
        if vp_rect.width() < 220.0 || vp_rect.height() < 180.0 {
            return;
        }

        let pad = 12.0;
        let is_portrait = self.ui_metrics.form_factor.is_portrait();
        let drawer_open = self.active_tool.is_some();
        let compact_vp = vp_rect.width() < 640.0 || vp_rect.height() < 440.0;

        // ── Slot 0: Top-Left Arena Attitude & Balance Card ───────────────────
        let right_reserve = if drawer_open && !is_portrait {
            self.ui_metrics.side_sheet_width.min(vp_rect.width() - 24.0) + pad
        } else {
            24.0
        };
        let att_w = (if compact_vp { 206.0_f32 } else { 236.0_f32 })
            .min((vp_rect.width() - right_reserve - pad * 2.0).max(176.0));
        let att_area = Rect::from_min_size(
            pos2(vp_rect.left() + pad, vp_rect.top() + pad),
            vec2(att_w, 224.0),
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
                let phase_label = uvc_phase::label(phase);

                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("ARENA HUD")
                            .strong()
                            .size(11.5)
                            .color(theme::ink_secondary()),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let is_supine_rest = telem.active_mode == ControlMode::Teach
                            && !fallen
                            && telem.imu.available
                            && telem.imu.pitch_rad <= -1.25
                            && telem.imu.roll_rad.abs() < 0.75;
                        let is_jogging = phase == uvc_phase::WALKING
                            && self.model.walk_cmd.locomotion_mode == LocomotionMode::Walk
                            && self.model.walk_cmd.vx.abs() > 0.65_f32;
                        let (badge, col) = if fallen {
                            ("FALL", theme::accent_danger())
                        } else if uvc_phase::is_standup_active(phase) {
                            (phase_label, theme::accent_drive())
                        } else if uvc_phase::is_park_active(phase) {
                            ("PARK", theme::accent_drive())
                        } else if is_supine_rest {
                            ("SUPINE", theme::accent_primary())
                        } else if phase == uvc_phase::FALL_TUCK {
                            ("TUCK", theme::accent_danger())
                        } else if uvc_phase::is_crawl_active(phase) {
                            (phase_label, theme::accent_drive())
                        } else if is_jogging {
                            ("JOG", theme::accent_primary())
                        } else if phase == uvc_phase::WALKING {
                            ("WALK", theme::accent_primary())
                        } else if phase == uvc_phase::ACTIVE_CATCH_STEP {
                            ("CATCH", theme::accent_drive())
                        } else if phase == uvc_phase::POST_STEP_SETTLE
                            || phase == uvc_phase::RETURN_TO_NEUTRAL
                            || phase == uvc_phase::RECOVERY_SETTLE
                        {
                            (phase_label, theme::accent_primary())
                        } else if phase == uvc_phase::READY_WATCH {
                            ("READY", theme::accent_nominal())
                        } else {
                            (phase_label, theme::ink_muted())
                        };
                        ui.label(RichText::new(badge).monospace().strong().size(11.5).color(col));

                        let mask = telem.estimator.contact_mask & 0b11;
                        let sup_lbl = if mask == 0b11 {
                            "L+R ·"
                        } else if mask == 0 && telem.imu.pitch_rad <= -1.25 {
                            "BACK ·"
                        } else if telem.balance.support_foot == 1 {
                            "L ·"
                        } else {
                            "R ·"
                        };
                        ui.label(
                            RichText::new(sup_lbl)
                                .monospace()
                                .size(11.0)
                                .color(theme::ink_muted()),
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
                            .color(theme::ink_muted()),
                    );
                }

                // Live CoG normal-load split (%) & peak sole slip speed (cm/s)
                let grf_ok = telem.estimator.valid_mask & estimator_valid::GRF != 0;
                let slip_ok = telem.estimator.valid_mask & estimator_valid::SLIP != 0;
                if grf_ok || slip_ok {
                    ui.add_space(4.0);
                    let gl = telem.estimator.grf_left_n.max(0.0);
                    let gr = telem.estimator.grf_right_n.max(0.0);
                    let gsum = (gl + gr).max(1.0e-3);
                    let l_pct = if grf_ok && (gl + gr) > 0.1 {
                        (gl / gsum * 100.0).round() as u32
                    } else {
                        0
                    };
                    let r_pct = if grf_ok && (gl + gr) > 0.1 {
                        (gr / gsum * 100.0).round() as u32
                    } else {
                        0
                    };
                    let slip_l = telem.estimator.slip_vel_left_xz[0]
                        .hypot(telem.estimator.slip_vel_left_xz[1]);
                    let slip_r = telem.estimator.slip_vel_right_xz[0]
                        .hypot(telem.estimator.slip_vel_right_xz[1]);
                    let slip_cm_s = slip_l.max(slip_r) * 100.0;
                    let max_util = telem
                        .estimator
                        .friction_util_left
                        .max(telem.estimator.friction_util_right);
                    let slip_col = if max_util >= 0.98 {
                        theme::accent_danger()
                    } else if max_util >= 0.65 {
                        theme::accent_drive_ink()
                    } else {
                        theme::ink_secondary()
                    };
                    ui.label(
                        RichText::new(format!(
                            "L {:2}% · R {:2}% · Slip {:4.1} cm/s",
                            l_pct, r_pct, slip_cm_s
                        ))
                        .monospace()
                        .size(10.5)
                        .color(slip_col),
                    );
                }

                ui.add_space(7.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    let bal_on = self.model.walk_cmd.balance_enabled;
                    let bal_w = (ui.available_width() - 104.0).max(86.0);
                    let bal_btn = egui::Button::new(
                        RichText::new(if bal_on { "Balance ON" } else { "Balance OFF" })
                            .strong()
                            .size(12.0)
                            .color(if bal_on {
                                Color32::WHITE
                            } else {
                                theme::ink_secondary()
                            }),
                    )
                    .fill(if bal_on {
                        theme::accent_primary()
                    } else {
                        theme::bg_subtle()
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if bal_on {
                            theme::accent_primary_dark()
                        } else {
                            theme::border_hairline()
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
                        RichText::new("Stand Upright")
                            .strong()
                            .size(11.5)
                            .color(theme::ink_primary()),
                    )
                    .fill(theme::bg_subtle())
                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                    .min_size(Vec2::new(98.0, 34.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui
                        .add(reset_btn)
                        .on_hover_text("Quick-test shortcut: snap Rocky upright at 0° pitch/roll")
                        .clicked()
                    {
                        self.manual_reset_upright_and_clear();
                        self.model.status_message =
                            "Reset Rocky upright at 0° pitch/roll.".to_string();
                    }
                });

                if self.model.requested_mode == ControlMode::Teach && !self.model.is_estop_active()
                {
                    ui.add_space(6.0);
                    let cta_label = if uvc_phase::is_park_active(phase) {
                        "PARKING · RESUME DRIVE"
                    } else if telem.imu.available
                        && telem.imu.pitch_rad <= -1.25
                        && telem.imu.roll_rad.abs() < 0.75
                    {
                        "ENGAGE DRIVE · STAND UP"
                    } else {
                        "ENGAGE DRIVE"
                    };
                    let drive_cta = egui::Button::new(
                        RichText::new(cta_label)
                            .strong()
                            .size(12.5)
                            .color(Color32::WHITE),
                    )
                    .fill(theme::accent_drive())
                    .stroke(Stroke::new(1.0, theme::accent_drive_ink()))
                    .min_size(Vec2::new(ui.available_width(), 38.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui.add(drive_cta).clicked() {
                        self.model.set_authority_mode(ControlMode::Drive);
                    }
                }
            });
        self.viewport_hud_rects[0] = att_resp.response.rect.expand(3.0);

        // ── Slot 4: Direct-Pose Drag Strip (Joints Mode only) ────────────────
        if self.active_tool == Some(ControlTool::Joints) && !self.fall_event_active {
            let strip_w = 248.0_f32.min((vp_rect.width() - pad * 2.0).max(196.0));
            let strip_pos = pos2(vp_rect.left() + pad, att_resp.response.rect.bottom() + 8.0);
            let strip_area = Rect::from_min_size(strip_pos, vec2(strip_w, 60.0));
            let mut strip_ui = ui.new_child(
                UiBuilder::new()
                    .max_rect(strip_area)
                    .layout(Layout::top_down(Align::LEFT)),
            );
            strip_ui.set_clip_rect(vp_rect);
            let strip_resp = theme::hud_frame()
                .inner_margin(Margin::symmetric(10, 7))
                .show(&mut strip_ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;
                        ui.label(
                            RichText::new("Drag")
                                .strong()
                                .size(11.5)
                                .color(theme::ink_secondary()),
                        );
                        for mode in [DragMode::Auto, DragMode::FkJoint, DragMode::LimbIk] {
                            let active = self.viewport.drag_mode == mode;
                            let btn = theme::segmented_button(
                                mode.label(),
                                active,
                                theme::accent_primary(),
                                Vec2::new(50.0, 30.0),
                            );
                            if ui.add(btn).clicked() {
                                self.viewport.drag_mode = mode;
                            }
                        }
                    });
                });
            self.viewport_hud_rects[4] = strip_resp.response.rect.expand(3.0);
        }

        // ── Slot 1: Event-Driven Fall Recovery Banner (ONLY on active fall / recovery) ──
        if self.fall_event_active || self.recovery_state != RecoveryState::Idle {
            let banner_w = 276.0_f32.min((vp_rect.width() - pad * 2.0).max(210.0));
            let fits_center = vp_rect.width() >= att_w + banner_w + right_reserve + pad * 4.0;
            let banner_x = if fits_center {
                vp_rect.left() + att_w + pad * 2.0
            } else {
                vp_rect.left() + pad
            };
            let banner_y = if fits_center {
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
                    theme::accent_drive_soft(),
                    theme::accent_drive(),
                    "Recovering",
                    theme::accent_drive_ink(),
                )
            } else {
                (
                    theme::accent_danger_soft(),
                    theme::accent_danger(),
                    "Fall Detected",
                    theme::accent_danger_ink(),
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
                                    .color(theme::ink_secondary()),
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
                                    .fill(theme::accent_drive())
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
                        format!("GET UP ({})", self.fall_orientation.label())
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
                                theme::ink_muted()
                            }),
                    )
                    .fill(if can_get_up {
                        theme::accent_primary()
                    } else {
                        theme::bg_subtle()
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if can_get_up {
                            theme::accent_primary_dark()
                        } else {
                            theme::border_hairline()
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

        // Bottom two-handed dual-stick gamepad HUD + floating combat action pad
        // (suppressed cleanly if portrait drawer occupies the bottom half).
        let suppress_bottom_hud = (drawer_open && is_portrait) || vp_rect.height() < 260.0;
        if !suppress_bottom_hud {
            let stick_diam = if compact_vp {
                108.0_f32
            } else {
                self.ui_metrics.walk_pad_diam.clamp(124.0, 144.0)
            };
            let pod_w = (stick_diam + 34.0)
                .max(166.0)
                .min((vp_rect.width() * 0.45 - pad).max(146.0));
            let pod_h = stick_diam + 74.0;

            // ── Slot 2: Bottom-Left Thumbstick (Height / Crouch Y + Strafe X) ─
            let left_area = Rect::from_min_size(
                pos2(vp_rect.left() + pad, vp_rect.bottom() - pod_h - pad),
                vec2(pod_w, pod_h),
            );
            let mut left_ui = ui.new_child(
                UiBuilder::new()
                    .max_rect(left_area)
                    .layout(Layout::top_down(Align::LEFT)),
            );
            left_ui.set_clip_rect(vp_rect);
            let left_resp = theme::hud_frame()
                .inner_margin(Margin::symmetric(12, 9))
                .show(&mut left_ui, |ui| {
                    let inner_w = pod_w - 24.0;
                    ui.set_width(inner_w);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("HEIGHT · STRAFE")
                                .strong()
                                .size(11.0)
                                .color(theme::ink_secondary()),
                        );
                    });

                    ui.add_space(5.0);
                    ui.vertical_centered(|ui| {
                        let (stick_rect, stick_resp) =
                            ui.allocate_exact_size(Vec2::splat(stick_diam), Sense::click_and_drag());
                        let center = stick_rect.center();
                        let radius = stick_diam * 0.47;

                        if stick_resp.dragged() {
                            if let Some(pos) = stick_resp.interact_pointer_pos() {
                                let delta = pos - center;
                                let clamped = if delta.length() > radius {
                                    delta.normalized() * radius
                                } else {
                                    delta
                                };
                                self.pad_vy = (-clamped.x / radius).clamp(-1.0, 1.0);
                                self.pad_height = (-clamped.y / radius).clamp(-1.0, 1.0);
                                if self.pad_vy.abs() > 0.12 && !self.model.walk_cmd.walk_enabled {
                                    self.model.walk_cmd.walk_enabled = true;
                                }
                                if self.model.requested_mode == ControlMode::Teach
                                    && !self.model.is_estop_active()
                                {
                                    self.model.set_authority_mode(ControlMode::Drive);
                                }
                            }
                        } else {
                            self.pad_vy = 0.0;
                            self.pad_height = 0.0;
                        }

                        let height_active = self.model.walk_cmd.height_offset.abs() > 0.05;
                        let strafe_active = self.model.walk_cmd.vy.abs() > 0.05;
                        paint_game_joystick(
                            ui.painter(),
                            center,
                            radius,
                            -self.model.walk_cmd.vy,
                            self.model.walk_cmd.height_offset,
                            stick_resp.dragged() || height_active || strafe_active,
                            if height_active && !strafe_active {
                                theme::accent_drive()
                            } else {
                                theme::accent_primary()
                            },
                            ["▲", "▼", "◄", "►"],
                        );
                    });

                    ui.add_space(4.0);
                    ui.vertical_centered(|ui| {
                        let delta_mm = rk_control::uvc::humanoid_height_delta_mm(
                            self.model.walk_cmd.stance_crouch,
                            self.model.walk_cmd.height_offset,
                        );
                        ui.label(
                            RichText::new(format!(
                                "HGT {:+.0}mm · STR {:+.2}",
                                delta_mm,
                                self.model.walk_cmd.vy
                            ))
                            .monospace()
                            .size(10.5)
                            .color(theme::ink_secondary()),
                        );
                    });
                });
            self.viewport_hud_rects[2] = left_resp.response.rect.expand(3.0);

            // ── Slot 3: Bottom-Right Thumbstick (Walk Fwd/Back Y + Turn X) ───
            // Hidden cleanly whenever the right-side Landscape Tools Drawer is open.
            let avail_right_w = vp_rect.width() - pod_w - pad * 3.0;
            if !drawer_open && avail_right_w >= pod_w {
                let right_area = Rect::from_min_size(
                    pos2(
                        vp_rect.right() - pod_w - pad,
                        vp_rect.bottom() - pod_h - pad,
                    ),
                    vec2(pod_w, pod_h),
                );
                let mut right_ui = ui.new_child(
                    UiBuilder::new()
                        .max_rect(right_area)
                        .layout(Layout::top_down(Align::LEFT)),
                );
                right_ui.set_clip_rect(vp_rect);
                let right_resp = theme::hud_frame()
                    .inner_margin(Margin::symmetric(12, 9))
                    .show(&mut right_ui, |ui| {
                        let inner_w = pod_w - 24.0;
                        ui.set_width(inner_w);
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("WALK · TURN")
                                    .strong()
                                    .size(11.0)
                                    .color(theme::ink_secondary()),
                            );
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                if let Some(gp) = &self.active_gamepad_name {
                                    ui.label(
                                        RichText::new("PAD")
                                            .monospace()
                                            .strong()
                                            .size(10.0)
                                            .color(theme::accent_primary_dark()),
                                    )
                                    .on_hover_text(gp);
                                }
                            });
                        });

                        ui.add_space(5.0);
                        ui.vertical_centered(|ui| {
                            let (stick_rect, stick_resp) = ui.allocate_exact_size(
                                Vec2::splat(stick_diam),
                                Sense::click_and_drag(),
                            );
                            let center = stick_rect.center();
                            let radius = stick_diam * 0.47;

                            if stick_resp.dragged() {
                                if let Some(pos) = stick_resp.interact_pointer_pos() {
                                    let delta = pos - center;
                                    let clamped = if delta.length() > radius {
                                        delta.normalized() * radius
                                    } else {
                                        delta
                                    };
                                    self.pad_vx = (-clamped.y / radius).clamp(-1.0, 1.0);
                                    self.pad_yaw = (-clamped.x / radius).clamp(-1.0, 1.0);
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
                                self.pad_yaw = 0.0;
                            }

                            let drive_active = self.model.walk_cmd.vx.abs() > 0.05
                                || self.model.walk_cmd.yaw_rate.abs() > 0.05;
                            paint_game_joystick(
                                ui.painter(),
                                center,
                                radius,
                                -self.model.walk_cmd.yaw_rate,
                                self.model.walk_cmd.vx,
                                stick_resp.dragged() || drive_active,
                                theme::accent_primary(),
                                ["▲", "▼", "↺", "↻"],
                            );
                        });

                        ui.add_space(4.0);
                        ui.vertical_centered(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "FWD {:+.2} · YAW {:+.2}",
                                    self.model.walk_cmd.vx, self.model.walk_cmd.yaw_rate
                                ))
                                .monospace()
                                .size(10.5)
                                .color(theme::ink_secondary()),
                            );
                        });
                    });
                self.viewport_hud_rects[3] = right_resp.response.rect.expand(3.0);

                // ── Slot 6: Floating Combat Action Pad (Stacked Above Right Stick) ──
                let combat_top = vp_rect.top() + pad;
                let combat_bottom = right_resp.response.rect.top() - 8.0;
                let avail_combat_h = combat_bottom - combat_top;
                if avail_combat_h >= 122.0 {
                    let combat_w = (pod_w.max(216.0))
                        .min((vp_rect.width() - pod_w - pad * 3.0).max(196.0))
                        .min(256.0);
                    let btn_h = if avail_combat_h >= 164.0 { 36.0 } else { 29.0 };
                    let combat_area = Rect::from_min_max(
                        pos2(vp_rect.right() - combat_w - pad, combat_top),
                        pos2(vp_rect.right() - pad, combat_bottom),
                    );
                    let mut moves_ui = ui.new_child(
                        UiBuilder::new()
                            .max_rect(combat_area)
                            .layout(Layout::bottom_up(Align::RIGHT)),
                    );
                    moves_ui.set_clip_rect(vp_rect);
                    let slots = self.resolve_combat_slots();
                    let show_pad_hints = self.active_gamepad_name.is_some();

                    let moves_resp = theme::hud_frame()
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(&mut moves_ui, |ui| {
                            ui.set_width(combat_w - 20.0);
                            ui.with_layout(Layout::top_down(Align::LEFT), |ui| {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new("COMBAT PAD")
                                            .strong()
                                            .size(11.0)
                                            .color(theme::ink_secondary()),
                                    );
                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        let open_actions = egui::Button::new(
                                            RichText::new("Moves →")
                                                .strong()
                                                .size(11.0)
                                                .color(theme::accent_primary_dark()),
                                        )
                                        .fill(theme::accent_primary_soft())
                                        .stroke(Stroke::NONE)
                                        .min_size(Vec2::new(62.0, 22.0))
                                        .corner_radius(CornerRadius::same(6));
                                        if ui.add(open_actions).clicked() {
                                            self.last_tool = ControlTool::Actions;
                                            self.active_tool = Some(ControlTool::Actions);
                                        }
                                    });
                                });

                                ui.add_space(5.0);
                                if let Some(pb) = self.model.playback.clone() {
                                    let mv_name = self
                                        .model
                                        .moves
                                        .get(pb.move_idx)
                                        .map(|m| m.name.as_str())
                                        .unwrap_or("Sequence");
                                    let kf_lbl = self
                                        .model
                                        .moves
                                        .get(pb.move_idx)
                                        .and_then(|m| m.keyframes.get(pb.active_keyframe))
                                        .map(|k| k.label.as_str())
                                        .unwrap_or("Executing");
                                    ui.label(
                                        RichText::new(mv_name)
                                            .strong()
                                            .size(13.0)
                                            .color(theme::ink_primary()),
                                    );
                                    ui.label(
                                        RichText::new(kf_lbl)
                                            .size(11.0)
                                            .color(theme::ink_secondary()),
                                    );
                                    ui.add_space(4.0);
                                    ui.add(
                                        egui::ProgressBar::new(pb.progress.clamp(0.0, 1.0))
                                            .desired_height(16.0)
                                            .fill(theme::accent_drive())
                                            .text(format!("{:.0}%", pb.progress * 100.0)),
                                    );
                                    ui.add_space(6.0);
                                    let stop_btn = egui::Button::new(
                                        RichText::new("CANCEL MOVE")
                                            .strong()
                                            .size(12.5)
                                            .color(Color32::WHITE),
                                    )
                                    .fill(theme::accent_danger())
                                    .stroke(Stroke::new(1.2, theme::accent_danger_ink()))
                                    .min_size(Vec2::new(ui.available_width(), 36.0))
                                    .corner_radius(CornerRadius::same(8));
                                    if ui.add(stop_btn).clicked() {
                                        self.model.stop_playback();
                                    }
                                } else {
                                    let cell_w =
                                        ((ui.available_width() - 5.0) * 0.5).floor().max(76.0);
                                    egui::Grid::new("robo_one_combat_pad_2x3")
                                        .num_columns(2)
                                        .spacing([5.0, 5.0])
                                        .show(ui, |ui| {
                                            for (idx, slot) in slots.iter().enumerate() {
                                                let (fill, stroke, text_col) = match slot.role {
                                                    CombatRole::Defense => (
                                                        theme::accent_primary_soft(),
                                                        theme::accent_primary(),
                                                        theme::accent_primary_dark(),
                                                    ),
                                                    CombatRole::Strike => (
                                                        theme::accent_drive_soft(),
                                                        theme::accent_drive(),
                                                        theme::accent_drive_ink(),
                                                    ),
                                                    CombatRole::Combo => (
                                                        theme::accent_combo_soft(),
                                                        theme::accent_combo(),
                                                        theme::accent_combo(),
                                                    ),
                                                    CombatRole::Recovery => (
                                                        theme::accent_nominal_soft(),
                                                        theme::accent_nominal(),
                                                        theme::accent_nominal(),
                                                    ),
                                                };
                                                let caption = if show_pad_hints {
                                                    format!("{} [{}]", slot.label, slot.pad_hint)
                                                } else {
                                                    slot.label.clone()
                                                };
                                                let b = egui::Button::new(
                                                    RichText::new(caption)
                                                        .strong()
                                                        .size(11.5)
                                                        .color(text_col),
                                                )
                                                .fill(fill)
                                                .stroke(Stroke::new(1.0, stroke))
                                                .min_size(Vec2::new(cell_w, btn_h))
                                                .corner_radius(CornerRadius::same(7));

                                                if ui.add(b).clicked() {
                                                    if slot.is_get_up && self.fall_event_active {
                                                        self.operator_confirmed = true;
                                                        self.get_up_requested = true;
                                                    } else if let Some(move_idx) = slot.move_idx {
                                                        if self.model.requested_mode
                                                            == ControlMode::Teach
                                                            && !self.model.is_estop_active()
                                                        {
                                                            self.model.set_authority_mode(
                                                                ControlMode::Drive,
                                                            );
                                                        }
                                                        self.model.walk_cmd.walk_enabled = false;
                                                        self.model.play_move(move_idx);
                                                    } else {
                                                        self.manual_reset_upright_and_clear();
                                                    }
                                                }
                                                if idx % 2 == 1 {
                                                    ui.end_row();
                                                }
                                            }
                                        });
                                }
                            });
                        });
                    self.viewport_hud_rects[6] = moves_resp.response.rect.expand(3.0);
                }
            }

            // ── Slot 7: Bottom-Center Locomotion Mode & Floor Surface Dock ───
            let center_left = left_resp.response.rect.right() + 10.0;
            let center_right = if drawer_open && !is_portrait {
                vp_rect.right() - right_reserve - 10.0
            } else {
                vp_rect.right() - pod_w - pad - 10.0
            };
            let center_avail_w = center_right - center_left;
            if !self.fall_event_active && center_avail_w >= 232.0 {
                let dock_w = center_avail_w.min(316.0);
                let dock_h = 84.0;
                let dock_x = center_left + (center_avail_w - dock_w) * 0.5;
                let dock_area = Rect::from_min_size(
                    pos2(dock_x, vp_rect.bottom() - dock_h - pad),
                    vec2(dock_w, dock_h),
                );
                let mut dock_ui = ui.new_child(
                    UiBuilder::new()
                        .max_rect(dock_area)
                        .layout(Layout::bottom_up(Align::Center)),
                );
                dock_ui.set_clip_rect(vp_rect);
                let dock_resp = theme::hud_frame()
                    .inner_margin(Margin::symmetric(9, 7))
                    .show(&mut dock_ui, |ui| {
                        let inner_w = dock_w - 18.0;
                        ui.set_width(inner_w);
                        ui.with_layout(Layout::top_down(Align::LEFT), |ui| {
                            // Row 1: Locomotion Modes (Walk | Crouch | Crawl)
                            let mode_gap = 4.0;
                            let mode_w = ((inner_w - mode_gap * 2.0) / 3.0).floor().max(64.0);
                            let cur_mode = self.model.walk_cmd.locomotion_mode;
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = mode_gap;
                                for mode in LocomotionMode::ALL {
                                    let active = cur_mode == mode;
                                    let accent = if mode == LocomotionMode::Crawl {
                                        theme::accent_drive()
                                    } else {
                                        theme::accent_primary()
                                    };
                                    let btn = theme::segmented_button(
                                        mode.label(),
                                        active,
                                        accent,
                                        Vec2::new(mode_w, 30.0),
                                    );
                                    if ui.add(btn).clicked() {
                                        self.set_locomotion_mode(mode);
                                    }
                                }
                            });

                            ui.add_space(5.0);

                            // Row 2: Surface Friction Presets (Mat | Desk | Ice) + CoG + Slip Toggles
                            let cur_mu = self
                                .transport
                                .sim_faults_mut()
                                .map(|f| f.foot_friction_mu)
                                .unwrap_or(SurfacePreset::Mat.friction_mu());
                            let gap = 4.0;
                            let cog_w = 42.0;
                            let slip_w = 42.0;
                            let surf_w = ((inner_w - cog_w - slip_w - gap * 4.0) / 3.0)
                                .floor()
                                .max(42.0);
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = gap;
                                for preset in [
                                    SurfacePreset::Mat,
                                    SurfacePreset::Desk,
                                    SurfacePreset::Ice,
                                ] {
                                    let active = (cur_mu - preset.friction_mu()).abs() < 0.04;
                                    let lbl = format!("{} {:.2}", preset.label(), preset.friction_mu());
                                    let active_bg = theme::accent_primary();
                                    let btn = egui::Button::new(
                                        RichText::new(lbl)
                                            .strong()
                                            .size(10.0)
                                            .color(if active {
                                                Color32::WHITE
                                            } else {
                                                theme::ink_secondary()
                                            }),
                                    )
                                    .fill(if active {
                                        active_bg
                                    } else {
                                        theme::bg_subtle()
                                    })
                                    .stroke(Stroke::new(
                                        1.0,
                                        if active {
                                            active_bg
                                        } else {
                                            theme::border_hairline()
                                        },
                                    ))
                                    .min_size(Vec2::new(surf_w, 26.0))
                                    .corner_radius(CornerRadius::same(6));
                                    if ui.add(btn).clicked() {
                                        if let Some(faults) = self.transport.sim_faults_mut() {
                                            faults.foot_friction_mu = preset.friction_mu();
                                            self.model.status_message = format!(
                                                "Floor surface set to {} (mu = {:.2}).",
                                                preset.label(),
                                                preset.friction_mu()
                                            );
                                        }
                                    }
                                }

                                let cog_on = self.show_cog_overlay;
                                let cog_btn = egui::Button::new(
                                    RichText::new("CoG")
                                        .strong()
                                        .size(10.0)
                                        .color(if cog_on {
                                            Color32::WHITE
                                        } else {
                                            theme::ink_secondary()
                                        }),
                                )
                                .fill(if cog_on {
                                    theme::accent_primary()
                                } else {
                                    theme::bg_subtle()
                                })
                                .stroke(Stroke::new(
                                    1.0,
                                    if cog_on {
                                        theme::accent_primary()
                                    } else {
                                        theme::border_hairline()
                                    },
                                ))
                                .min_size(Vec2::new(cog_w, 26.0))
                                .corner_radius(CornerRadius::same(6));
                                if ui
                                    .add(cog_btn)
                                    .on_hover_text("Toggle 3D CoG plumb-line, DCM capture point & support polygon")
                                    .clicked()
                                {
                                    self.show_cog_overlay = !self.show_cog_overlay;
                                }

                                let slip_on = self.show_slip_visualizer;
                                let slip_btn = egui::Button::new(
                                    RichText::new("Slip")
                                        .strong()
                                        .size(10.0)
                                        .color(if slip_on {
                                            Color32::WHITE
                                        } else {
                                            theme::ink_secondary()
                                        }),
                                )
                                .fill(if slip_on {
                                    theme::accent_nominal()
                                } else {
                                    theme::bg_subtle()
                                })
                                .stroke(Stroke::new(
                                    1.0,
                                    if slip_on {
                                        theme::accent_nominal()
                                    } else {
                                        theme::border_hairline()
                                    },
                                ))
                                .min_size(Vec2::new(slip_w, 26.0))
                                .corner_radius(CornerRadius::same(6));
                                if ui
                                    .add(slip_btn)
                                    .on_hover_text("Toggle 3D foot contact rings, slip arrows & spin arcs")
                                    .clicked()
                                {
                                    self.show_slip_visualizer = !self.show_slip_visualizer;
                                }
                            });
                        });
                    });
                self.viewport_hud_rects[7] = dock_resp.response.rect.expand(3.0);
            }
        }

        // ── Slot 5: Unified Collapsible Tools Drawer (Slide-Over, Zero Clipping) ──
        if let Some(tool) = self.active_tool {
            self.render_tools_drawer_overlay(ui, vp_rect, tool, is_portrait);
        }
    }

    fn render_tools_drawer_overlay(
        &mut self,
        ui: &mut egui::Ui,
        vp_rect: Rect,
        tool: ControlTool,
        is_portrait: bool,
    ) {
        let pad = 10.0;
        let drawer_rect = if is_portrait {
            let h = (vp_rect.height() * 0.54).clamp(260.0, (vp_rect.height() - 80.0).max(260.0));
            Rect::from_min_max(
                pos2(vp_rect.left() + pad, vp_rect.bottom() - h - pad),
                pos2(vp_rect.right() - pad, vp_rect.bottom() - pad),
            )
        } else {
            let w = self
                .ui_metrics
                .side_sheet_width
                .min((vp_rect.width() - pad * 2.0).max(280.0));
            Rect::from_min_max(
                pos2(vp_rect.right() - w - pad, vp_rect.top() + pad),
                pos2(vp_rect.right() - pad, vp_rect.bottom() - pad),
            )
        };

        let mut drawer_ui = ui.new_child(
            UiBuilder::new()
                .max_rect(drawer_rect)
                .layout(Layout::top_down(Align::LEFT)),
        );
        drawer_ui.set_clip_rect(vp_rect);

        let frame = egui::Frame::new()
            .fill(theme::bg_panel())
            .corner_radius(CornerRadius::same(12))
            .inner_margin(Margin::symmetric(12, 10))
            .stroke(Stroke::new(1.2, theme::border_strong()))
            .shadow(egui::epaint::Shadow {
                offset: [-2, 4],
                blur: 18,
                spread: 0,
                color: Color32::from_black_alpha(30),
            });

        let resp = frame.show(&mut drawer_ui, |ui| {
            let inner_w = (drawer_rect.width() - 24.0).max(240.0);
            ui.set_width(inner_w);
            ui.set_height((drawer_rect.height() - 20.0).max(160.0));

            // 1. Clean Drawer Header: Active Title + Close Button
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(tool.title())
                        .strong()
                        .size(14.5)
                        .color(theme::ink_primary()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let close_btn = egui::Button::new(
                        RichText::new("✕")
                            .strong()
                            .size(13.5)
                            .color(theme::ink_secondary()),
                    )
                    .fill(theme::bg_subtle())
                    .stroke(Stroke::new(1.0, theme::border_hairline()))
                    .min_size(Vec2::new(34.0, 32.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui.add(close_btn).on_hover_text("Close Tools Drawer").clicked() {
                        self.active_tool = None;
                    }
                });
            });

            ui.add_space(6.0);

            // 2. Single Overflow-Safe 5-Tab Segmented Bar (no second rail!)
            let tab_gap = 4.0;
            let tab_w = ((inner_w - tab_gap * 4.0) / 5.0).floor().max(46.0);
            let use_short = tab_w < 68.0;
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = tab_gap;
                for candidate in ControlTool::ALL {
                    let active = self.active_tool == Some(candidate);
                    let lbl = if use_short {
                        candidate.short_label()
                    } else {
                        candidate.label()
                    };
                    let btn = egui::Button::new(
                        RichText::new(lbl)
                            .strong()
                            .size(11.5)
                            .color(if active {
                                Color32::WHITE
                            } else {
                                theme::ink_secondary()
                            }),
                    )
                    .fill(if active {
                        theme::accent_primary()
                    } else {
                        theme::bg_subtle()
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if active {
                            theme::accent_primary_dark()
                        } else {
                            theme::border_hairline()
                        },
                    ))
                    .min_size(Vec2::new(tab_w, 34.0))
                    .corner_radius(CornerRadius::same(7));
                    let tab_resp = ui.add(btn);
                    if let Some(dot_col) = self.tool_has_alert_dot(candidate) {
                        ui.painter().circle_filled(
                            pos2(tab_resp.rect.right() - 6.0, tab_resp.rect.top() + 6.0),
                            3.5,
                            dot_col,
                        );
                    }
                    if tab_resp.clicked() {
                        self.last_tool = candidate;
                        self.active_tool = Some(candidate);
                    }
                }
            });

            ui.add_space(6.0);
            ui.separator();
            ui.add_space(6.0);

            // 3. Scrollable Workbench Body with Drawer-Safe Slider Width (ZERO horizontal clipping)
            ui.spacing_mut().slider_width = (inner_w * 0.42).clamp(96.0, 146.0);
            egui::ScrollArea::vertical()
                .id_salt(("control_workbench_scroll", tool as u8))
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    ui.set_max_width(inner_w - 14.0);
                    match tool {
                        ControlTool::Joints => self.render_joints_workbench(ui),
                        ControlTool::Actions => self.render_action_studio_panel(ui, false),
                        ControlTool::Tune => self.render_tune_workbench(ui),
                        ControlTool::Telemetry => self.render_telemetry_workbench(ui),
                        ControlTool::Setup => self.render_setup_workbench(ui),
                    }
                });
        });

        self.viewport_hud_rects[5] = resp.response.rect.expand(4.0);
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
                        theme::accent_primary(),
                        Vec2::new(btn_w, 38.0),
                    );
                    if ui.add(btn).clicked() {
                        self.viewport.drag_mode = mode;
                    }
                }
            });
            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = vec2(12.0, 6.0);
                ui.checkbox(&mut self.show_target_ghost, "Target Ghost");
                ui.checkbox(&mut self.viewport.show_joint_markers, "Joint Markers");
            });
        });

        ui.add_space(10.0);
        self.render_calibration_panel(ui);
    }

    // ── Workbench 3: Tune (UVC Balance, Natural Human Gait, Combat Shove, Live Plots) ──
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
                .add(egui::Slider::new(&mut g.uvc_gain_pitch, 0.0..=0.80).text("Pitch Gain"))
                .changed();
            changed |= ui
                .add(egui::Slider::new(&mut g.uvc_gain_roll, 0.0..=0.80).text("Roll Gain"))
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
                .add(egui::Slider::new(&mut g.gyro_damp_pitch, 0.0..=0.35).text("Gyro Pitch"))
                .changed();
            changed |= ui
                .add(egui::Slider::new(&mut g.gyro_damp_roll, 0.0..=0.35).text("Gyro Roll"))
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
                    egui::Button::new(RichText::new("Reset Default UVC Gains").size(12.0))
                        .min_size(Vec2::new(0.0, 34.0)),
                )
                .clicked()
            {
                self.model.update_balance_gains(BalanceGains::default());
            }
        });

        ui.add_space(10.0);

        // 2. Natural Human Walking Gait Parameters + Runtime UVC & Impact
        theme::section_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_heading(ui, "Natural Human Walking Gait");
            theme::muted_caption(
                ui,
                "Flat-ground toes, adaptive walk-to-jog (>65% speed), double-gated knee + backbone deep squat, and safe 3-stage low crawl.",
            );
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                let mw = ((ui.available_width() - 10.0) / 3.0).floor().max(64.0);
                for mode in LocomotionMode::ALL {
                    let active = self.model.walk_cmd.locomotion_mode == mode;
                    let accent = if mode == LocomotionMode::Crawl {
                        theme::accent_drive()
                    } else {
                        theme::accent_primary()
                    };
                    if ui
                        .add(theme::segmented_button(mode.label(), active, accent, Vec2::new(mw, 32.0)))
                        .clicked()
                    {
                        self.set_locomotion_mode(mode);
                    }
                }
            });
            ui.add_space(6.0);
            ui.add(
                egui::Slider::new(&mut self.model.walk_cmd.stance_crouch, 0.0..=1.0)
                    .text("Stance Crouch"),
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
            let mut ug = self.model.uvc_gait;
            let mut ug_changed = false;
            ug_changed |= ui
                .add(
                    egui::Slider::new(&mut ug.double_support_ratio, 0.05..=0.40)
                        .text("Double Support"),
                )
                .changed();

            let mut heel_deg = ug.heel_strike_rad.to_degrees();
            if ui
                .add(
                    egui::Slider::new(&mut heel_deg, 0.0..=20.0)
                        .suffix("°")
                        .text("Heel Strike"),
                )
                .changed()
            {
                ug.heel_strike_rad = heel_deg.to_radians();
                ug_changed = true;
            }

            let mut toe_deg = ug.toe_off_rad.to_degrees();
            if ui
                .add(
                    egui::Slider::new(&mut toe_deg, 0.0..=25.0)
                        .suffix("°")
                        .text("Toe Off"),
                )
                .changed()
            {
                ug.toe_off_rad = toe_deg.to_radians();
                ug_changed = true;
            }

            let mut vault_mm = ug.vertical_vault_m * 1000.0;
            if ui
                .add(
                    egui::Slider::new(&mut vault_mm, 0.0..=15.0)
                        .suffix(" mm")
                        .text("Hip Vault"),
                )
                .changed()
            {
                ug.vertical_vault_m = vault_mm / 1000.0;
                ug_changed = true;
            }

            ug_changed |= ui
                .add(egui::Slider::new(&mut ug.arm_swing_gain, 0.0..=2.0).text("Arm Swing"))
                .changed();
            ug_changed |= ui
                .add(egui::Slider::new(&mut ug.elbow_swing_gain, 0.0..=1.2).text("Elbow Swing"))
                .changed();
            ug_changed |= ui
                .add(
                    egui::Slider::new(&mut ug.head_stabilize_gain, 0.0..=1.0).text("Head Gaze"),
                )
                .changed();

            ui.add_space(4.0);
            ui.collapsing("Advanced UVC Limits & Impact", |ui| {
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.max_foot_lift, 0.005..=0.15)
                            .text("Max Lift (m)"),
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
                        egui::Slider::new(&mut ug.max_swing_dx, 0.01..=0.30).text("Swing dx (m)"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.max_swing_dy, 0.01..=0.30).text("Swing dy (m)"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.step_duration_s, 0.16..=0.45)
                            .text("Step Dur (s)"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.toe_push_off_gain, 0.0..=0.60)
                            .text("Toe Push"),
                    )
                    .changed();
                ug_changed |= ui
                    .add(
                        egui::Slider::new(&mut ug.waist_balance_gain, 0.0..=1.0)
                            .text("Waist Twist"),
                    )
                    .changed();

                ui.separator();
                let mut ic = self.model.impact_config;
                let mut ic_changed = false;
                ic_changed |= ui
                    .add(egui::Slider::new(&mut ic.k_o, 1.0..=200.0).text("Impact K_O"))
                    .changed();
                ic_changed |= ui
                    .add(
                        egui::Slider::new(&mut ic.threshold_nm, 0.01..=5.0)
                            .text("Thresh (Nm)"),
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

            if ug_changed {
                self.model.update_uvc_gait(ug);
            }

            ui.add_space(6.0);
            if ui
                .add(
                    egui::Button::new(RichText::new("Reset Natural Gait Defaults").size(12.0))
                        .min_size(Vec2::new(0.0, 34.0)),
                )
                .clicked()
            {
                self.model.walk_cmd.stance_crouch = 0.12;
                self.model.walk_cmd.step_height = 0.45;
                self.model.walk_cmd.cadence_hz = 1.65;
                self.model.update_uvc_gait(UvcGaitConfig::default());
            }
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
                            theme::accent_drive(),
                            Vec2::new(50.0, 30.0),
                        );
                        if ui.add(b).clicked() {
                            self.push_strength = strength;
                        }
                    }
                });
            });
            ui.add_space(8.0);
            let imp = self.push_strength.impulse_rad_s();
            let btn_w = ((ui.available_width() - 18.0) / 4.0).floor().max(54.0);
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
                            .size(12.0)
                            .color(theme::ink_primary()),
                    )
                    .fill(theme::bg_panel())
                    .stroke(Stroke::new(1.0, theme::border_strong()))
                    .min_size(Vec2::new(btn_w, 38.0))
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
                    .color(theme::ink_secondary()),
            );
            let pitch_pts = history_points(&self.history, |p| p.pitch_deg);
            let roll_pts = history_points(&self.history, |p| p.roll_deg);
            Plot::new("balance_imu_plot")
                .height(126.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("Pitch (deg)", pitch_pts)
                            .color(theme::accent_primary())
                            .width(2.0),
                    );
                    plot_ui.line(
                        Line::new("Roll (deg)", roll_pts)
                            .color(theme::accent_drive())
                            .width(2.0),
                    );
                });

            ui.add_space(8.0);
            ui.label(
                RichText::new("Achieved CoM — Ground Frame (m)")
                    .strong()
                    .size(12.0)
                    .color(theme::ink_secondary()),
            );
            let com_x_pts = history_points(&self.history, |p| p.com_x_m);
            let com_z_pts = history_points(&self.history, |p| p.com_z_m);
            Plot::new("com_achieved_plot")
                .height(100.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("CoM X (m)", com_x_pts)
                            .color(theme::ink_secondary())
                            .width(1.8),
                    );
                    plot_ui.line(
                        Line::new("CoM Z (m)", com_z_pts)
                            .color(theme::accent_primary())
                            .width(1.8),
                    );
                });

            ui.add_space(8.0);
            ui.label(
                RichText::new("Achieved GRF (N) & Contact Mask")
                    .strong()
                    .size(12.0)
                    .color(theme::ink_secondary()),
            );
            let grf_l_pts = history_points(&self.history, |p| p.grf_left_n);
            let grf_r_pts = history_points(&self.history, |p| p.grf_right_n);
            let contact_pts = history_points(&self.history, |p| p.contact_mask as f64 * 10.0);
            Plot::new("grf_contact_plot")
                .height(100.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("GRF Left (N)", grf_l_pts)
                            .color(theme::accent_nominal())
                            .width(1.8),
                    );
                    plot_ui.line(
                        Line::new("GRF Right (N)", grf_r_pts)
                            .color(theme::accent_drive())
                            .width(1.8),
                    );
                    plot_ui.line(
                        Line::new("Contact ×10", contact_pts)
                            .color(theme::accent_combo())
                            .width(1.4),
                    );
                });
            theme::muted_caption(ui, "Contact mask: 0 none · 10 right · 20 left · 30 both");

            ui.add_space(8.0);
            ui.label(
                RichText::new("Torso Tilt Rate (deg/s)")
                    .strong()
                    .size(12.0)
                    .color(theme::ink_secondary()),
            );
            let tilt_rate_pts = history_points(&self.history, |p| p.tilt_rate_dps);
            Plot::new("tilt_rate_plot")
                .height(92.0)
                .legend(Legend::default())
                .show_axes(true)
                .show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new("Tilt rate (deg/s)", tilt_rate_pts)
                            .color(theme::accent_drive())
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
                        theme::accent_nominal()
                    } else {
                        theme::border_strong()
                    };
                    ui.label(
                        RichText::new("LED")
                            .monospace()
                            .size(10.5)
                            .color(theme::ink_muted()),
                    );
                    let (led_rect, _) = ui.allocate_exact_size(vec2(9.0, 9.0), Sense::hover());
                    ui.painter().circle_filled(led_rect.center(), 4.5, led_col);

                    let (badge, col) = if bal.walk_active {
                        ("Walk", theme::accent_primary())
                    } else if bal.balance_active {
                        ("Balance", theme::accent_nominal())
                    } else {
                        ("Idle", theme::ink_muted())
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
                        .color(theme::ink_primary()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let sup = if bal.support_foot == 1 {
                        "Support Left"
                    } else {
                        "Support Right"
                    };
                    let col = if bal.support_foot == 1 {
                        theme::accent_primary_dark()
                    } else {
                        theme::accent_drive_ink()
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
                    uvc_phase::label(bal.uvc_phase),
                    bal.foot_dx_m * 1000.0,
                    bal.foot_dy_m * 1000.0,
                    bal.hip_height_m * 1000.0,
                ))
                .monospace()
                .size(11.0)
                .color(theme::ink_secondary()),
            );

            ui.add_space(6.0);
            ui.separator();
            ui.add_space(4.0);

            let active_ink = theme::ink_primary();
            let dim_ink = theme::ink_muted();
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
                theme::accent_danger()
            } else {
                theme::accent_nominal()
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
                    cmd_vx * rk_proto::WALK_SPEED_SCALE_M_S,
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
                .color(theme::ink_secondary()),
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
                        ("Fall Active", theme::accent_danger())
                    } else {
                        ("Stable", theme::accent_nominal())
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
                .color(theme::ink_secondary()),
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
                    theme::ink_muted()
                }),
            )
            .fill(if can_get_up {
                theme::accent_primary()
            } else {
                theme::bg_subtle()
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
                            .color(theme::accent_danger_ink()),
                    )
                    .fill(theme::accent_danger_soft())
                    .stroke(Stroke::new(1.0, theme::accent_danger()))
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
                        theme::ink_primary()
                    }),
                )
                .fill(if rec {
                    theme::accent_danger()
                } else {
                    theme::bg_panel()
                })
                .stroke(Stroke::new(1.0, theme::border_strong()))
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
                            theme::accent_nominal()
                        } else {
                            theme::accent_danger()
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
            theme::section_heading(ui, "Speed & Arena Camera");
            ui.add_space(6.0);
            let mut spd = self.model.speed_limit_pct as u32;
            if ui
                .add(
                    egui::Slider::new(&mut spd, 10..=100)
                        .suffix("%")
                        .text("Speed Limit"),
                )
                .changed()
            {
                self.model.speed_limit_pct = spd as u8;
            }

            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = vec2(8.0, 8.0);
                for (lbl, preset) in [
                    ("Rear View", CameraPreset::Back),
                    ("Front View", CameraPreset::Front),
                    ("Iso View", CameraPreset::Iso),
                ] {
                    if ui
                        .add(
                            egui::Button::new(RichText::new(lbl).size(12.0))
                                .min_size(Vec2::new(0.0, 32.0)),
                        )
                        .clicked()
                    {
                        self.viewport.apply_preset_for_rig(preset, &self.model.rig);
                    }
                }
            });

            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                ui.checkbox(&mut self.viewport.show_grid, "Arena Floor");
                ui.checkbox(&mut self.show_cog_overlay, "CoG / Support Hull");
                ui.checkbox(&mut self.show_slip_visualizer, "Slip Vectors");
                ui.checkbox(&mut self.viewport.show_joint_markers, "Joint Markers");
                ui.checkbox(&mut self.show_target_ghost, "Target Ghost");
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(format!("Up-Axis: {}", self.model.rig.up_axis.label()))
                                .size(12.0),
                        )
                        .min_size(Vec2::new(0.0, 34.0)),
                    )
                    .clicked()
                {
                    self.toggle_urdf_up_axis();
                }
            });

            ui.add_space(10.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Appearance")
                        .strong()
                        .size(12.5)
                        .color(theme::ink_primary()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let active_txt = if self.resolved_dark_mode {
                        "Active: Dark"
                    } else {
                        "Active: Light"
                    };
                    ui.label(
                        RichText::new(active_txt)
                            .monospace()
                            .size(11.0)
                            .color(theme::ink_muted()),
                    );
                });
            });
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                let bw = ((ui.available_width() - 12.0) / 3.0).floor().max(64.0);
                for pref in theme::ThemePreference::ALL {
                    let active = self.theme_preference == pref;
                    if ui
                        .add(theme::segmented_button(
                            pref.label(),
                            active,
                            theme::accent_primary(),
                            Vec2::new(bw, 34.0),
                        ))
                        .clicked()
                    {
                        self.theme_preference = pref;
                    }
                }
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
                        .color(theme::accent_primary_dark()),
                    )
                    .fill(theme::accent_primary_soft())
                    .stroke(Stroke::new(1.0, theme::accent_primary()))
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
                    .color(theme::accent_danger_ink()),
            )
            .fill(theme::accent_danger_soft())
            .stroke(Stroke::new(1.0, theme::accent_danger()))
            .min_size(Vec2::new(ui.available_width(), 42.0))
            .corner_radius(CornerRadius::same(8));
            if ui.add(disc_btn).clicked() {
                self.disconnect_transport();
            }
        });
    }
}


/// Paints a tactile Robo-One virtual analog thumbstick with deadzone ring,
/// directional markers, live command vector, and illuminated thumbstick cap.
///
/// `stick_x` (`-1..+1`) shifts the knob horizontally (`+1` = right);
/// `stick_y` (`-1..+1`) shifts the knob vertically (`+1` = up).
#[allow(clippy::too_many_arguments)]
fn paint_game_joystick(
    p: &egui::Painter,
    center: Pos2,
    radius: f32,
    stick_x: f32,
    stick_y: f32,
    active: bool,
    accent: Color32,
    axis_glyphs: [&str; 4],
) {
    // Outer bezel & recessed dish
    p.circle_filled(center, radius, theme::bg_subtle());
    p.circle_stroke(
        center,
        radius,
        Stroke::new(
            1.8,
            if active {
                accent
            } else {
                theme::border_strong()
            },
        ),
    );
    // Concentric 38% deadzone ring
    p.circle_stroke(
        center,
        radius * 0.38,
        Stroke::new(1.0, theme::border_hairline()),
    );
    // Subtle crosshairs
    p.line_segment(
        [
            pos2(center.x - radius + 12.0, center.y),
            pos2(center.x + radius - 12.0, center.y),
        ],
        Stroke::new(1.0, theme::border_hairline()),
    );
    p.line_segment(
        [
            pos2(center.x, center.y - radius + 12.0),
            pos2(center.x, center.y + radius - 12.0),
        ],
        Stroke::new(1.0, theme::border_hairline()),
    );
    // Directional axis markers around perimeter: [top, bottom, left, right]
    let chev_r = radius - 9.0;
    for (dir, sym) in [
        (vec2(0.0, -chev_r), axis_glyphs[0]),
        (vec2(0.0, chev_r), axis_glyphs[1]),
        (vec2(-chev_r, 0.0), axis_glyphs[2]),
        (vec2(chev_r, 0.0), axis_glyphs[3]),
    ] {
        p.text(
            center + dir,
            egui::Align2::CENTER_CENTER,
            sym,
            FontId::proportional(10.0),
            theme::ink_muted(),
        );
    }

    let knob_pos = pos2(
        center.x + stick_x.clamp(-1.0, 1.0) * radius * 0.78,
        center.y - stick_y.clamp(-1.0, 1.0) * radius * 0.78,
    );
    if (knob_pos - center).length() > 4.0 {
        p.line_segment([center, knob_pos], Stroke::new(3.0, accent.linear_multiply(0.35)));
    }

    let knob_r = (radius * 0.36).clamp(16.0, 23.0);
    p.circle_filled(
        knob_pos,
        knob_r,
        if active {
            accent
        } else {
            theme::accent_primary_dark()
        },
    );
    p.circle_stroke(knob_pos, knob_r, Stroke::new(2.2, Color32::WHITE));
    p.circle_stroke(
        knob_pos,
        knob_r * 0.48,
        Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 130)),
    );
}

fn paint_tilt_bar(ui: &mut egui::Ui, label: &str, deg: f32, max_deg: f32) {
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("{label} {:+5.1}°", deg))
                .monospace()
                .size(11.5)
                .color(theme::ink_primary()),
        );
        let bar_w = ui.available_width().max(58.0);
        let (rect, _) = ui.allocate_exact_size(vec2(bar_w, 10.0), Sense::hover());
        let p = ui.painter();
        p.rect_filled(rect, CornerRadius::same(4), theme::bg_subtle());
        p.rect_stroke(
            rect,
            CornerRadius::same(4),
            Stroke::new(0.8, theme::border_hairline()),
            egui::StrokeKind::Inside,
        );
        let mid_x = rect.center().x;
        p.line_segment(
            [Pos2::new(mid_x, rect.top()), Pos2::new(mid_x, rect.bottom())],
            Stroke::new(1.0, theme::border_strong()),
        );
        let norm = (deg / max_deg.max(1.0)).clamp(-1.0, 1.0);
        let fill_col = if deg.abs() > 26.0 {
            theme::accent_danger()
        } else if deg.abs() > 9.0 {
            theme::accent_drive()
        } else {
            theme::accent_primary()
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
    p.rect_filled(rect, CornerRadius::same(4), theme::bg_recessed());
    p.line_segment(
        [
            pos2(rect.center().x, rect.top()),
            pos2(rect.center().x, rect.bottom()),
        ],
        Stroke::new(1.0, theme::border_strong()),
    );
    let col = if support_foot == 1 {
        theme::accent_primary()
    } else {
        theme::accent_drive()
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
