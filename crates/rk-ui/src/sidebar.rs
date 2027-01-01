//! Collapsible Left Navigation Sidebar for Rocky Studio (Landscape).
//!
//! Starts collapsed to a sleek icon-only rail (`56 px`) and expands to
//! icons + labels (`168 px`). Houses:
//! - Primary navigation (`Home`, `Train` on non-Android)
//! - Connected-only navigation (`Hardware`, `Telemetry`, `Teach`, `Drive`)
//! - Connected-only `Tools` section (`Joints`, `Vision`, `Actions`)
//! - Bottom-pinned `Connect` button (plus icon) when disconnected.
//!   Disconnecting is done exclusively from the Home page.
//!
//! All icons are drawn as crisp vector geometry (no Unicode glyph characters).

use egui::{Align, Color32, CornerRadius, Layout, Painter, Pos2, RichText, Stroke, Vec2, pos2};
use rk_proto::ControlMode;

use crate::{AppScreen, ControlTool, RockyStudioApp, theme};

impl RockyStudioApp {
    pub(crate) fn render_sidebar(&mut self, ui: &mut egui::Ui) {
        let expanded = self.sidebar_expanded;
        let btn_w = ui.available_width();

        ui.vertical(|ui| {
            ui.add_space(4.0);

            // Expand / collapse toggle row + brand dot
            ui.horizontal(|ui| {
                let (rect, resp) =
                    ui.allocate_exact_size(Vec2::new(36.0, 34.0), egui::Sense::click());
                let bg = if resp.hovered() {
                    theme::bg_canvas()
                } else {
                    theme::bg_subtle()
                };
                ui.painter().rect_filled(rect, CornerRadius::same(8), bg);
                ui.painter().rect_stroke(
                    rect,
                    CornerRadius::same(8),
                    Stroke::new(1.0, theme::border_hairline()),
                    egui::StrokeKind::Inside,
                );
                if expanded {
                    paint_chevron_left_icon(
                        ui.painter(),
                        rect.center(),
                        14.0,
                        theme::ink_secondary(),
                    );
                } else {
                    paint_menu_icon(ui.painter(), rect.center(), 15.0, theme::ink_secondary());
                }
                if resp
                    .on_hover_text(if expanded {
                        "Collapse sidebar"
                    } else {
                        "Expand sidebar"
                    })
                    .clicked()
                {
                    self.sidebar_expanded = !self.sidebar_expanded;
                }

                if expanded {
                    ui.add_space(4.0);
                    let (dot, _) = ui.allocate_exact_size(Vec2::splat(9.0), egui::Sense::hover());
                    let dot_color = if self.connected {
                        Color32::from_rgb(34, 197, 94)
                    } else {
                        theme::ink_secondary()
                    };
                    ui.painter().circle_filled(dot.center(), 4.0, dot_color);
                    ui.label(
                        RichText::new("Rocky")
                            .strong()
                            .size(14.5)
                            .color(theme::ink_primary()),
                    );
                }
            });

            ui.add_space(10.0);
            ui.separator();
            ui.add_space(8.0);

            let active_screen = self.active_screen;
            let active_mode = self.model.requested_mode;
            let estop = self.model.is_estop_active();

            if sidebar_item(
                ui,
                "Home",
                active_screen == AppScreen::Dashboard,
                expanded,
                btn_w,
                theme::accent_primary(),
                theme::paint_home_icon,
            ) {
                self.active_screen = AppScreen::Dashboard;
            }
            #[cfg(not(target_os = "android"))]
            {
                ui.add_space(4.0);
                if sidebar_item(
                    ui,
                    "Train",
                    active_screen == AppScreen::Train,
                    expanded,
                    btn_w,
                    theme::accent_combo(),
                    theme::paint_train_icon,
                ) {
                    self.open_train_screen();
                }
            }

            if self.connected {
                ui.add_space(8.0);
                ui.separator();
                ui.add_space(6.0);
                if sidebar_item(
                    ui,
                    "Hardware",
                    active_screen == AppScreen::Hardware,
                    expanded,
                    btn_w,
                    theme::accent_primary(),
                    paint_chip_icon,
                ) {
                    self.active_screen = AppScreen::Hardware;
                }
                ui.add_space(4.0);
                if sidebar_item(
                    ui,
                    "Telemetry",
                    active_screen == AppScreen::Telemetry,
                    expanded,
                    btn_w,
                    theme::accent_primary(),
                    paint_pulse_icon,
                ) {
                    self.active_screen = AppScreen::Telemetry;
                }
                ui.add_space(8.0);
                ui.separator();
                ui.add_space(6.0);
                ui.add_enabled_ui(!estop, |ui| {
                    let teach_active =
                        active_screen == AppScreen::Control && active_mode == ControlMode::Teach;
                    if sidebar_item(
                        ui,
                        "Teach",
                        teach_active,
                        expanded,
                        btn_w,
                        theme::accent_primary(),
                        theme::paint_teach_icon,
                    ) {
                        self.active_screen = AppScreen::Control;
                        self.model.set_authority_mode(ControlMode::Teach);
                    }
                    ui.add_space(4.0);
                    let drive_active =
                        active_screen == AppScreen::Control && active_mode == ControlMode::Drive;
                    if sidebar_item(
                        ui,
                        "Drive",
                        drive_active,
                        expanded,
                        btn_w,
                        theme::accent_drive(),
                        paint_gamepad_icon,
                    ) {
                        self.active_screen = AppScreen::Control;
                        self.model.set_authority_mode(ControlMode::Drive);
                    }
                });

                // Dedicated Tools section (Joints split-page, Vision split-page, Actions drawer).
                // Telemetry sits next to Hardware; Setup is merged into Hardware.
                ui.add_space(8.0);
                ui.separator();
                ui.add_space(6.0);
                if expanded {
                    ui.label(
                        RichText::new("TOOLS")
                            .strong()
                            .size(10.5)
                            .color(theme::ink_secondary()),
                    );
                    ui.add_space(4.0);
                }
                if sidebar_item(
                    ui,
                    "Joints",
                    active_screen == AppScreen::Joints,
                    expanded,
                    btn_w,
                    theme::accent_primary(),
                    paint_sliders_icon,
                ) {
                    self.active_screen = AppScreen::Joints;
                }
                ui.add_space(3.0);
                if sidebar_item(
                    ui,
                    "Camera",
                    active_screen == AppScreen::Vision,
                    expanded,
                    btn_w,
                    theme::accent_primary(),
                    paint_camera_icon,
                ) {
                    self.auto_map_ui.expanded = true;
                    self.active_screen = AppScreen::Vision;
                }
                ui.add_space(3.0);
                let actions_open = active_screen == AppScreen::Control
                    && self.active_tool == Some(ControlTool::Actions);
                if sidebar_item(
                    ui,
                    "Actions",
                    actions_open,
                    expanded,
                    btn_w,
                    theme::accent_primary(),
                    paint_play_icon,
                ) {
                    if actions_open {
                        self.active_tool = None;
                    } else {
                        self.active_screen = AppScreen::Control;
                        self.last_tool = ControlTool::Actions;
                        self.active_tool = Some(ControlTool::Actions);
                    }
                }
            }

            // Bottom-pinned Connect button (plus vector icon) when disconnected only.
            // Disconnecting is performed exclusively from the Home page.
            if !self.connected {
                ui.with_layout(Layout::bottom_up(Align::LEFT), |ui| {
                    ui.add_space(4.0);
                    if sidebar_item(
                        ui,
                        "Connect",
                        true,
                        expanded,
                        btn_w,
                        theme::accent_primary(),
                        paint_plus_icon,
                    ) {
                        self.pair_sheet_open = true;
                        if !self.discovery.is_scanning() {
                            self.scan_started_at_sec = Some(ui.input(|i| i.time));
                            self.discovery.start_scan();
                        }
                    }
                    ui.add_space(6.0);
                    ui.separator();
                });
            }
        });
    }
}

fn sidebar_item(
    ui: &mut egui::Ui,
    label: &str,
    selected: bool,
    expanded: bool,
    width: f32,
    accent: Color32,
    paint_icon: fn(&Painter, Pos2, f32, Color32),
) -> bool {
    let fg = if selected {
        Color32::WHITE
    } else {
        theme::ink_secondary()
    };
    let fill = if selected { accent } else { Color32::TRANSPARENT };
    let resp = if expanded {
        theme::icon_button(
            ui,
            label,
            fg,
            fill,
            Stroke::NONE,
            Vec2::new(width, 36.0),
            CornerRadius::same(9),
            13.0,
            14.0,
            paint_icon,
        )
    } else {
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, 36.0), egui::Sense::click());
        let bg = if selected {
            accent
        } else if resp.hovered() {
            theme::bg_subtle()
        } else {
            Color32::TRANSPARENT
        };
        ui.painter().rect_filled(rect, CornerRadius::same(9), bg);
        paint_icon(ui.painter(), rect.center(), 15.5, fg);
        resp.on_hover_text(label)
    };
    resp.clicked()
}

/// Crisp 3-bar hamburger menu vector icon.
fn paint_menu_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let hw = size * 0.45;
    let dy = size * 0.28;
    let stroke = Stroke::new(1.8, color);
    for y_off in [-dy, 0.0, dy] {
        painter.line_segment(
            [
                pos2(center.x - hw, center.y + y_off),
                pos2(center.x + hw, center.y + y_off),
            ],
            stroke,
        );
    }
}

/// Crisp left-pointing chevron vector icon.
fn paint_chevron_left_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let r = size * 0.34;
    let stroke = Stroke::new(1.9, color);
    painter.line_segment(
        [
            pos2(center.x + r * 0.5, center.y - r),
            pos2(center.x - r * 0.6, center.y),
        ],
        stroke,
    );
    painter.line_segment(
        [
            pos2(center.x - r * 0.6, center.y),
            pos2(center.x + r * 0.5, center.y + r),
        ],
        stroke,
    );
}

/// Crisp plus (`+`) vector icon for the Connect button.
fn paint_plus_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let r = size * 0.40;
    let stroke = Stroke::new(2.0, color);
    painter.line_segment(
        [pos2(center.x - r, center.y), pos2(center.x + r, center.y)],
        stroke,
    );
    painter.line_segment(
        [pos2(center.x, center.y - r), pos2(center.x, center.y + r)],
        stroke,
    );
}

/// Joints sliders icon (3 vertical stems with knobs).
fn paint_sliders_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let r = size * 0.42;
    let stroke = Stroke::new(1.5, color);
    let xs = [-r * 0.72, 0.0, r * 0.72];
    let knobs = [-r * 0.25, r * 0.3, -r * 0.1];
    for (x, k) in xs.iter().zip(knobs.iter()) {
        painter.line_segment(
            [pos2(center.x + x, center.y - r), pos2(center.x + x, center.y + r)],
            stroke,
        );
        painter.circle_filled(pos2(center.x + x, center.y + k), size * 0.13, color);
    }
}

/// Actions play-triangle vector icon.
fn paint_play_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let r = size * 0.38;
    let pts = vec![
        pos2(center.x - r * 0.6, center.y - r),
        pos2(center.x + r * 0.9, center.y),
        pos2(center.x - r * 0.6, center.y + r),
    ];
    painter.add(egui::Shape::convex_polygon(pts, color, Stroke::NONE));
}

/// Telemetry pulse waveform vector icon.
fn paint_pulse_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let r = size * 0.46;
    let pts = vec![
        pos2(center.x - r, center.y),
        pos2(center.x - r * 0.42, center.y),
        pos2(center.x - r * 0.16, center.y - r * 0.72),
        pos2(center.x + r * 0.16, center.y + r * 0.68),
        pos2(center.x + r * 0.42, center.y),
        pos2(center.x + r, center.y),
    ];
    painter.add(egui::Shape::line(pts, Stroke::new(1.7, color)));
}

/// Vision calibration camera vector icon.
fn paint_camera_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let body = egui::Rect::from_center_size(
        pos2(center.x, center.y + size * 0.06),
        Vec2::new(size * 0.78, size * 0.54),
    );
    let stroke = Stroke::new(1.6, color);
    painter.rect_stroke(body, egui::CornerRadius::same(3), stroke, egui::StrokeKind::Middle);
    // Top viewfinder bump
    let bump = egui::Rect::from_center_size(
        pos2(center.x, body.top() - size * 0.06),
        Vec2::new(size * 0.30, size * 0.14),
    );
    painter.rect_stroke(bump, egui::CornerRadius::same(2), stroke, egui::StrokeKind::Middle);
    // Lens
    painter.circle_stroke(body.center(), size * 0.15, stroke);
}

/// Hardware chip/board vector icon (distinct from hamburger menu).
fn paint_chip_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let r = size * 0.28;
    let body = egui::Rect::from_center_size(center, Vec2::splat(r * 2.0));
    let stroke = Stroke::new(1.5, color);
    painter.rect_stroke(body, egui::CornerRadius::same(2), stroke, egui::StrokeKind::Middle);
    let pin_len = size * 0.14;
    for off in [-r * 0.48, r * 0.48] {
        painter.line_segment([pos2(center.x + off, body.top()), pos2(center.x + off, body.top() - pin_len)], stroke);
        painter.line_segment([pos2(center.x + off, body.bottom()), pos2(center.x + off, body.bottom() + pin_len)], stroke);
        painter.line_segment([pos2(body.left(), center.y + off), pos2(body.left() - pin_len, center.y + off)], stroke);
        painter.line_segment([pos2(body.right(), center.y + off), pos2(body.right() + pin_len, center.y + off)], stroke);
    }
    painter.circle_filled(center, size * 0.08, color);
}

/// Drive joystick/gamepad vector icon (distinct from Actions play triangle).
fn paint_gamepad_icon(painter: &Painter, center: Pos2, size: f32, color: Color32) {
    let stroke = Stroke::new(1.5, color);
    let base = egui::Rect::from_center_size(
        pos2(center.x, center.y + size * 0.22),
        Vec2::new(size * 0.66, size * 0.24),
    );
    painter.rect_stroke(base, egui::CornerRadius::same(3), stroke, egui::StrokeKind::Middle);
    painter.line_segment(
        [pos2(center.x, base.top()), pos2(center.x, center.y - size * 0.14)],
        stroke,
    );
    painter.circle_filled(pos2(center.x, center.y - size * 0.22), size * 0.14, color);
}
