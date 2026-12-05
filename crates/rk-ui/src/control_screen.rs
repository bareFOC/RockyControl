//! Screen 2 — Robo-One Competition Game Control View & Collapsible Engineering Tools Drawer.
//!
//! Opens immediately after connecting to the robot in **Game Control Mode** (`active_tool = None`):
//! - Full-bleed daylight 3D Robo-One arena where the robot ALWAYS faces Front (`+Z`) in Control
//!   world coordinates while the circular arena mat & Top-Right Heading Compass rotate smoothly
//!   with the robot's live yaw heading
//! - Top-Left Arena Attitude & Balance card (`WALK`/`READY`/`CATCH`/`FALL`, pitch/roll bars,
//!   Balance ON/OFF, Reset, Engage Drive)
//! - Top-Right Tactical Heading Compass (`HDG 000°`, rotating N/E/S/W dial, fixed Front arrow)
//! - Event-driven Top-Center Fall Recovery banner (appears only during a latched fall or recovery)
//! - Bottom-Left Gamepad Movement Cluster (virtual analog joystick + `↺ L`/`↻ R` spin triggers +
//!   `WALK`/`STAND` toggle + tabular velocity readout)
//! - Bottom-Right 2×3 Robo-One Combat Action Pad (`Guard`, `Left Jab`, `Right Cross`, `Front Kick`,
//!   `Combo`, `Get Up`, swapping into a live progress gauge + `CANCEL MOVE` during playback)
//! - Single unified collapsible **Tools Drawer** toggled from the Top HUD Bar with 5 tabs
//!   (`Joints | Moves | Tune | Tele | Setup`) and overflow-safe responsive layout.

use egui::{
    Align, Color32, CornerRadius, FontId, Layout, Margin, Pos2, Rect, RichText, Sense, Stroke,
    UiBuilder, Vec2, pos2, vec2,
};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use rk_fw_core::replay::verify_deterministic_replay;
use rk_proto::{
    BalanceGains, ControlMode, FallOrientation, FaultFlags, UvcGaitConfig, estimator_valid,
    uvc_phase,
};
use rk_viewport::{CameraPreset, DragMode, FootContactState, ViewportOptions};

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
                show_view_cube: self.show_view_cube && self.active_tool.is_none(),
                show_protractor: self.active_tool == Some(ControlTool::Joints),
                interactive_drag: !estop,
                imu_available: telem.imu.available,
                imu_pitch_rad: telem.imu.pitch_rad,
                imu_roll_rad: telem.imu.roll_rad,
                imu_yaw_rad: telem.imu.yaw_rad,
                front_lock: self.front_lock,
                fall_event_active: self.fall_event_active
                    || (telem.faults.contains(FaultFlags::TILT_FALL_CUTOFF)
                        && telem.imu.available),
                world_offset: telem.world_offset(),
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
        self.viewport_hud_rects = [Rect::NOTHING; 6];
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
        } else if !self.front_lock && self.show_view_cube {
            152.0
        } else {
            124.0
        };
        let att_w = (if compact_vp { 206.0_f32 } else { 236.0_f32 })
            .min((vp_rect.width() - right_reserve - pad * 2.0).max(176.0));
        let att_area = Rect::from_min_size(
            pos2(vp_rect.left() + pad, vp_rect.top() + pad),
            vec2(att_w, 196.0),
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
                            .color(theme::INK_SECONDARY),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let (badge, col) = if fallen {
                            ("FALL", theme::ACCENT_DANGER)
                        } else if phase == uvc_phase::FALL_TUCK {
                            ("TUCK", theme::ACCENT_DANGER)
                        } else if phase == uvc_phase::WALKING {
                            ("WALK", theme::ACCENT_PRIMARY)
                        } else if phase == uvc_phase::ACTIVE_CATCH_STEP {
                            ("CATCH", theme::ACCENT_DRIVE)
                        } else if phase == uvc_phase::POST_STEP_SETTLE
                            || phase == uvc_phase::RETURN_TO_NEUTRAL
                            || phase == uvc_phase::RECOVERY_SETTLE
                        {
                            (phase_label, theme::ACCENT_PRIMARY)
                        } else if phase == uvc_phase::READY_WATCH {
                            ("READY", theme::ACCENT_NOMINAL)
                        } else {
                            (phase_label, theme::INK_MUTED)
                        };
                        ui.label(RichText::new(badge).monospace().strong().size(11.5).color(col));

                        let mask = telem.estimator.contact_mask & 0b11;
                        let sup_lbl = if mask == 0b11 {
                            "L+R ·"
                        } else if telem.balance.support_foot == 1 {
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
                    let bal_w = (ui.available_width() - 68.0).max(86.0);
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
                        RichText::new("ENGAGE DRIVE")
                            .strong()
                            .size(12.5)
                            .color(Color32::WHITE),
                    )
                    .fill(theme::ACCENT_DRIVE)
                    .stroke(Stroke::new(1.0, theme::ACCENT_DRIVE_INK))
                    .min_size(Vec2::new(ui.available_width(), 38.0))
                    .corner_radius(CornerRadius::same(7));
                    if ui.add(drive_cta).clicked() {
                        self.model.set_authority_mode(ControlMode::Drive);
                    }
                }
            });
        self.viewport_hud_rects[0] = att_resp.response.rect.expand(3.0);

        // ── Slot 4: Top-Right Heading Compass (Front-Lock Mode) OR Drag Strip (Joints Mode) ──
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
                                .color(theme::INK_SECONDARY),
                        );
                        for mode in [DragMode::Auto, DragMode::FkJoint, DragMode::LimbIk] {
                            let active = self.viewport.drag_mode == mode;
                            let btn = theme::segmented_button(
                                mode.label(),
                                active,
                                theme::ACCENT_PRIMARY,
                                Vec2::new(50.0, 30.0),
                            );
                            if ui.add(btn).clicked() {
                                self.viewport.drag_mode = mode;
                            }
                        }
                    });
                });
            self.viewport_hud_rects[4] = strip_resp.response.rect.expand(3.0);
        } else if self.front_lock && (!drawer_open || is_portrait) {
            let compass_w = 104.0;
            let compass_h = 114.0;
            let compass_area = Rect::from_min_size(
                pos2(vp_rect.right() - compass_w - pad, vp_rect.top() + pad),
                vec2(compass_w, compass_h),
            );
            let mut comp_ui = ui.new_child(
                UiBuilder::new()
                    .max_rect(compass_area)
                    .layout(Layout::top_down(Align::Center)),
            );
            comp_ui.set_clip_rect(vp_rect);
            let heading_rad = self.model.latest_telemetry.imu.yaw_rad;
            let comp_resp = theme::hud_frame()
                .inner_margin(Margin::symmetric(8, 7))
                .show(&mut comp_ui, |ui| {
                    ui.set_width(compass_w - 16.0);
                    let dial_resp = paint_heading_compass(ui, heading_rad);
                    if dial_resp
                        .on_hover_text(
                            "Robot locked facing Front (+Z) — click to unlock Free Camera",
                        )
                        .clicked()
                    {
                        self.front_lock = false;
                    }
                    let deg = if heading_rad.is_finite() {
                        heading_rad.to_degrees().rem_euclid(360.0)
                    } else {
                        0.0
                    };
                    ui.label(
                        RichText::new(format!("HDG {:03.0}°", deg))
                            .monospace()
                            .strong()
                            .size(11.5)
                            .color(theme::INK_PRIMARY),
                    );
                    ui.label(
                        RichText::new("FRONT LOCK")
                            .strong()
                            .size(9.5)
                            .color(theme::ACCENT_PRIMARY_DARK),
                    );
                });
            self.viewport_hud_rects[4] = comp_resp.response.rect.expand(3.0);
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

        // Bottom piloting HUDs (suppressed cleanly if portrait drawer occupies the bottom half)
        let suppress_bottom_hud = (drawer_open && is_portrait) || vp_rect.height() < 260.0;
        if !suppress_bottom_hud {
            // ── Slot 2: Bottom-Left Robo-One Gamepad Movement Cluster ────────
            let pad_diam = if compact_vp {
                114.0
            } else {
                self.ui_metrics.walk_pad_diam
            };
            let walk_w = (pad_diam + 146.0).min((vp_rect.width() - pad * 2.0).max(228.0));
            let walk_h = pad_diam + 56.0;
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
                .inner_margin(Margin::symmetric(12, 10))
                .show(&mut walk_ui, |ui| {
                    ui.set_width(walk_w - 24.0);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("DRIVE STICK")
                                .strong()
                                .size(11.5)
                                .color(theme::INK_SECONDARY),
                        );
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if let Some(gp) = &self.active_gamepad_name {
                                ui.label(
                                    RichText::new(format!(
                                        "PAD · {}",
                                        gp.chars().take(12).collect::<String>()
                                    ))
                                    .monospace()
                                    .size(10.0)
                                    .color(theme::ACCENT_PRIMARY_DARK),
                                );
                            }
                        });
                    });

                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 12.0;

                        // Interactive Circular Gamepad Analog Stick
                        let (stick_rect, stick_resp) =
                            ui.allocate_exact_size(Vec2::splat(pad_diam), Sense::click_and_drag());
                        let center = stick_rect.center();
                        let radius = pad_diam * 0.47;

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

                        paint_game_joystick(
                            ui.painter(),
                            center,
                            radius,
                            self.model.walk_cmd.vx,
                            self.model.walk_cmd.vy,
                            stick_resp.dragged() || self.model.walk_cmd.walk_enabled,
                        );

                        // Right Column: Spin Trigger Pads + Walk/Stand + Readouts
                        ui.vertical(|ui| {
                            let col_w = ui.available_width().max(112.0);
                            let mut yaw_hold = 0.0_f32;
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 6.0;
                                let trig_w = ((col_w - 6.0) * 0.5).floor().max(52.0);
                                let trig_size = Vec2::new(trig_w, 44.0);
                                let ql_active = self.pad_yaw > 0.05;
                                let qr_active = self.pad_yaw < -0.05;

                                let ql = ui
                                    .add(
                                        egui::Button::new(
                                            RichText::new("↺ L")
                                                .strong()
                                                .size(14.0)
                                                .color(if ql_active {
                                                    Color32::WHITE
                                                } else {
                                                    theme::INK_PRIMARY
                                                }),
                                        )
                                        .fill(if ql_active {
                                            theme::ACCENT_PRIMARY
                                        } else {
                                            theme::BG_SUBTLE
                                        })
                                        .stroke(Stroke::new(
                                            1.0,
                                            if ql_active {
                                                theme::ACCENT_PRIMARY_DARK
                                            } else {
                                                theme::BORDER_STRONG
                                            },
                                        ))
                                        .min_size(trig_size)
                                        .corner_radius(CornerRadius::same(8)),
                                    )
                                    .on_hover_text("Hold to spin left (Q) — arena rotates while Rocky stays facing Front");

                                let qr = ui
                                    .add(
                                        egui::Button::new(
                                            RichText::new("↻ R")
                                                .strong()
                                                .size(14.0)
                                                .color(if qr_active {
                                                    Color32::WHITE
                                                } else {
                                                    theme::INK_PRIMARY
                                                }),
                                        )
                                        .fill(if qr_active {
                                            theme::ACCENT_PRIMARY
                                        } else {
                                            theme::BG_SUBTLE
                                        })
                                        .stroke(Stroke::new(
                                            1.0,
                                            if qr_active {
                                                theme::ACCENT_PRIMARY_DARK
                                            } else {
                                                theme::BORDER_STRONG
                                            },
                                        ))
                                        .min_size(trig_size)
                                        .corner_radius(CornerRadius::same(8)),
                                    )
                                    .on_hover_text("Hold to spin right (E) — arena rotates while Rocky stays facing Front");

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
                            let walking = self.model.walk_cmd.walk_enabled;
                            let w_btn = theme::segmented_button(
                                if walking { "WALK ON" } else { "STAND" },
                                walking,
                                theme::ACCENT_NOMINAL,
                                Vec2::new(col_w, 38.0),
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

                            ui.add_space(5.0);
                            ui.label(
                                RichText::new(format!(
                                    "FWD {:+.2} · STR {:+.2}\nYAW {:+.2}",
                                    self.model.walk_cmd.vx,
                                    self.model.walk_cmd.vy,
                                    self.model.walk_cmd.yaw_rate
                                ))
                                .monospace()
                                .size(11.0)
                                .color(theme::INK_SECONDARY),
                            );
                        });
                    });
                });
            self.viewport_hud_rects[2] = walk_resp.response.rect.expand(3.0);

            // ── Slot 3: Bottom-Right 2×3 Robo-One Combat Action Pad ──────────
            // Hidden cleanly whenever the right-side Landscape Tools Drawer is open so they never collide.
            let avail_right_w = vp_rect.width() - walk_w - pad * 3.0;
            if !drawer_open && avail_right_w >= 210.0 {
                let moves_w = avail_right_w.min(324.0);
                let moves_h = 204.0;
                let moves_area = Rect::from_min_size(
                    pos2(
                        vp_rect.right() - moves_w - pad,
                        vp_rect.bottom() - moves_h - pad,
                    ),
                    vec2(moves_w, moves_h),
                );
                let mut moves_ui = ui.new_child(
                    UiBuilder::new()
                        .max_rect(moves_area)
                        .layout(Layout::bottom_up(Align::RIGHT)),
                );
                moves_ui.set_clip_rect(vp_rect);
                let slots = self.resolve_combat_slots();
                let show_pad_hints = self.active_gamepad_name.is_some();

                let moves_resp = theme::hud_frame()
                    .inner_margin(Margin::symmetric(12, 10))
                    .show(&mut moves_ui, |ui| {
                        ui.set_width(moves_w - 24.0);
                        ui.with_layout(Layout::top_down(Align::LEFT), |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new("COMBAT PAD")
                                        .strong()
                                        .size(11.5)
                                        .color(theme::INK_SECONDARY),
                                );
                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                    let open_actions = egui::Button::new(
                                        RichText::new("All Moves →")
                                            .strong()
                                            .size(11.5)
                                            .color(theme::ACCENT_PRIMARY_DARK),
                                    )
                                    .fill(theme::ACCENT_PRIMARY_SOFT)
                                    .stroke(Stroke::NONE)
                                    .min_size(Vec2::new(76.0, 26.0))
                                    .corner_radius(CornerRadius::same(6));
                                    if ui.add(open_actions).clicked() {
                                        self.last_tool = ControlTool::Actions;
                                        self.active_tool = Some(ControlTool::Actions);
                                    }
                                });
                            });

                            ui.add_space(7.0);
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
                                        .size(14.0)
                                        .color(theme::INK_PRIMARY),
                                );
                                ui.label(
                                    RichText::new(kf_lbl)
                                        .size(11.5)
                                        .color(theme::INK_SECONDARY),
                                );
                                ui.add_space(6.0);
                                ui.add(
                                    egui::ProgressBar::new(pb.progress.clamp(0.0, 1.0))
                                        .desired_height(20.0)
                                        .fill(theme::ACCENT_DRIVE)
                                        .text(format!("{:.0}%", pb.progress * 100.0)),
                                );
                                ui.add_space(8.0);
                                let stop_btn = egui::Button::new(
                                    RichText::new("CANCEL MOVE")
                                        .strong()
                                        .size(13.5)
                                        .color(Color32::WHITE),
                                )
                                .fill(theme::ACCENT_DANGER)
                                .stroke(Stroke::new(1.2, theme::ACCENT_DANGER_INK))
                                .min_size(Vec2::new(ui.available_width(), 44.0))
                                .corner_radius(CornerRadius::same(8));
                                if ui.add(stop_btn).clicked() {
                                    self.model.stop_playback();
                                }
                            } else {
                                let cell_w = ((ui.available_width() - 6.0) * 0.5).floor().max(86.0);
                                egui::Grid::new("robo_one_combat_pad_2x3")
                                    .num_columns(2)
                                    .spacing([6.0, 6.0])
                                    .show(ui, |ui| {
                                        for (idx, slot) in slots.iter().enumerate() {
                                            let (fill, stroke, text_col) = match slot.role {
                                                CombatRole::Defense => (
                                                    theme::ACCENT_PRIMARY_SOFT,
                                                    theme::ACCENT_PRIMARY,
                                                    theme::ACCENT_PRIMARY_DARK,
                                                ),
                                                CombatRole::Strike => (
                                                    theme::ACCENT_DRIVE_SOFT,
                                                    theme::ACCENT_DRIVE,
                                                    theme::ACCENT_DRIVE_INK,
                                                ),
                                                CombatRole::Combo => (
                                                    theme::ACCENT_COMBO_SOFT,
                                                    theme::ACCENT_COMBO,
                                                    theme::ACCENT_COMBO,
                                                ),
                                                CombatRole::Recovery => (
                                                    theme::ACCENT_NOMINAL_SOFT,
                                                    theme::ACCENT_NOMINAL,
                                                    theme::ACCENT_NOMINAL,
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
                                                    .size(12.0)
                                                    .color(text_col),
                                            )
                                            .fill(fill)
                                            .stroke(Stroke::new(1.0, stroke))
                                            .min_size(Vec2::new(cell_w, 44.0))
                                            .corner_radius(CornerRadius::same(8));

                                            if ui.add(b).clicked() {
                                                if slot.is_get_up && self.fall_event_active {
                                                    self.operator_confirmed = true;
                                                    self.get_up_requested = true;
                                                } else if let Some(move_idx) = slot.move_idx {
                                                    if self.model.requested_mode
                                                        == ControlMode::Teach
                                                        && !self.model.is_estop_active()
                                                    {
                                                        self.model
                                                            .set_authority_mode(ControlMode::Drive);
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
                self.viewport_hud_rects[3] = moves_resp.response.rect.expand(3.0);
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
            .fill(theme::BG_PANEL)
            .corner_radius(CornerRadius::same(12))
            .inner_margin(Margin::symmetric(12, 10))
            .stroke(Stroke::new(1.2, theme::BORDER_STRONG))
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
                        .color(theme::INK_PRIMARY),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let close_btn = egui::Button::new(
                        RichText::new("✕")
                            .strong()
                            .size(13.5)
                            .color(theme::INK_SECONDARY),
                    )
                    .fill(theme::BG_SUBTLE)
                    .stroke(Stroke::new(1.0, theme::BORDER_HAIRLINE))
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
                                theme::INK_SECONDARY
                            }),
                    )
                    .fill(if active {
                        theme::ACCENT_PRIMARY
                    } else {
                        theme::BG_SUBTLE
                    })
                    .stroke(Stroke::new(
                        1.0,
                        if active {
                            theme::ACCENT_PRIMARY_DARK
                        } else {
                            theme::BORDER_HAIRLINE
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
                "Straighter stance, double-support transfer, heel-to-toe foot roll, contralateral arm swing & head gaze lock.",
            );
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
                            theme::ACCENT_DRIVE,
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
                            .color(theme::INK_PRIMARY),
                    )
                    .fill(theme::BG_PANEL)
                    .stroke(Stroke::new(1.0, theme::BORDER_STRONG))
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
                    .color(theme::INK_SECONDARY),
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
                .height(100.0)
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
                .height(100.0)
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
                .height(92.0)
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
                    uvc_phase::label(bal.uvc_phase),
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
                ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                if ui
                    .checkbox(&mut self.front_lock, "Front Lock (+Z)")
                    .changed()
                    && self.front_lock
                {
                    self.viewport
                        .apply_preset_for_rig(CameraPreset::Front, &self.model.rig);
                }
                ui.checkbox(&mut self.viewport.show_grid, "Arena Floor");
                ui.checkbox(&mut self.viewport.show_joint_markers, "Joint Markers");
                ui.checkbox(&mut self.show_view_cube, "ViewCube");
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

/// Paints the circular Robo-One tactical heading compass.
/// Because the robot stays locked facing Front (`+Z`), the cardinal ring rotates by `-heading_yaw_rad`
/// around a fixed orange Front chevron (`▲`) so turning is immediately readable.
fn paint_heading_compass(ui: &mut egui::Ui, heading_yaw_rad: f32) -> egui::Response {
    let dial_size = 64.0;
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(dial_size), Sense::click());
    if resp.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }

    let p = ui.painter();
    let c = rect.center();
    let r = dial_size * 0.45;
    let heading = if heading_yaw_rad.is_finite() {
        heading_yaw_rad
    } else {
        0.0
    };

    p.circle_filled(c, r, theme::BG_SUBTLE);
    p.circle_stroke(c, r, Stroke::new(1.5, theme::BORDER_STRONG));
    p.circle_stroke(c, r * 0.62, Stroke::new(0.8, theme::BORDER_HAIRLINE));

    // Rotating arena cardinal ticks (N highlighted in arena orange)
    for (k, lbl) in [(0, "N"), (1, "E"), (2, "S"), (3, "W")] {
        let base_a = k as f32 * std::f32::consts::FRAC_PI_2;
        let a = base_a - heading;
        let dir = vec2(a.sin(), -a.cos());
        let p_outer = c + dir * r;
        let p_inner = c + dir * (r - if k == 0 { 7.0 } else { 5.0 });
        let col = if k == 0 {
            Color32::from_rgb(234, 88, 12)
        } else {
            theme::INK_MUTED
        };
        p.line_segment(
            [p_inner, p_outer],
            Stroke::new(if k == 0 { 2.2 } else { 1.2 }, col),
        );
        let p_txt = c + dir * (r - 12.5);
        p.text(
            p_txt,
            egui::Align2::CENTER_CENTER,
            lbl,
            FontId::monospace(if k == 0 { 9.5 } else { 8.5 }),
            col,
        );
    }

    // Fixed forward robot arrow pointing UP (Front +Z)
    p.add(egui::Shape::convex_polygon(
        vec![
            pos2(c.x, c.y - 9.0),
            pos2(c.x + 6.0, c.y + 6.0),
            pos2(c.x, c.y + 2.5),
            pos2(c.x - 6.0, c.y + 6.0),
        ],
        theme::ACCENT_PRIMARY,
        Stroke::new(1.0, Color32::WHITE),
    ));

    resp
}

/// Paints the tactile Robo-One virtual analog joystick with deadzone ring, directional chevrons,
/// live command vector, and illuminated thumbstick cap.
fn paint_game_joystick(
    p: &egui::Painter,
    center: Pos2,
    radius: f32,
    vx: f32,
    vy: f32,
    active: bool,
) {
    // Outer bezel & recessed dish
    p.circle_filled(center, radius, theme::BG_SUBTLE);
    p.circle_stroke(
        center,
        radius,
        Stroke::new(
            1.8,
            if active {
                theme::ACCENT_PRIMARY
            } else {
                theme::BORDER_STRONG
            },
        ),
    );
    // Concentric 38% deadzone ring
    p.circle_stroke(
        center,
        radius * 0.38,
        Stroke::new(1.0, theme::BORDER_HAIRLINE),
    );
    // Subtle crosshairs
    p.line_segment(
        [
            pos2(center.x - radius + 12.0, center.y),
            pos2(center.x + radius - 12.0, center.y),
        ],
        Stroke::new(1.0, theme::BORDER_HAIRLINE),
    );
    p.line_segment(
        [
            pos2(center.x, center.y - radius + 12.0),
            pos2(center.x, center.y + radius - 12.0),
        ],
        Stroke::new(1.0, theme::BORDER_HAIRLINE),
    );
    // Directional chevrons around perimeter
    let chev_r = radius - 9.0;
    for (dir, sym) in [
        (vec2(0.0, -chev_r), "▲"),
        (vec2(0.0, chev_r), "▼"),
        (vec2(-chev_r, 0.0), "◄"),
        (vec2(chev_r, 0.0), "►"),
    ] {
        p.text(
            center + dir,
            egui::Align2::CENTER_CENTER,
            sym,
            FontId::proportional(9.5),
            theme::INK_MUTED,
        );
    }

    let knob_pos = pos2(
        center.x - vy.clamp(-1.0, 1.0) * radius * 0.78,
        center.y - vx.clamp(-1.0, 1.0) * radius * 0.78,
    );
    if (knob_pos - center).length() > 4.0 {
        p.line_segment(
            [center, knob_pos],
            Stroke::new(3.0, theme::ACCENT_PRIMARY_SOFT),
        );
    }

    let knob_r = (radius * 0.36).clamp(17.0, 24.0);
    p.circle_filled(
        knob_pos,
        knob_r,
        if active {
            theme::ACCENT_PRIMARY
        } else {
            theme::ACCENT_PRIMARY_DARK
        },
    );
    p.circle_stroke(knob_pos, knob_r, Stroke::new(2.2, Color32::WHITE));
    p.circle_stroke(
        knob_pos,
        knob_r * 0.48,
        Stroke::new(1.0, theme::ACCENT_PRIMARY_SOFT),
    );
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
