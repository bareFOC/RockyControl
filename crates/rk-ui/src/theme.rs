//! Dual-theme Studio design tokens (`Daylight Engineering Studio` + `Obsidian Robotics Studio`),
//! `egui::Visuals` theme installer, and shared UI primitives.
//!
//! Defaults to [`ThemePreference::System`] (following OS / browser `prefers-color-scheme`)
//! with explicit `Dark` and `Light` overrides:
//! - Light: Daylight alabaster canvas, paper-white panels, crisp hairline borders, slate ink
//! - Dark: Deep obsidian-slate studio backdrop for high contrast around Rocky's white chassis,
//!   graphite surfaces, luminous cerulean/amber/crimson semantic accents

use std::sync::atomic::{AtomicBool, Ordering};

use craft_ui::theme::WidgetPalette;
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Vec2};

/// User-selectable appearance mode. Defaults to following the host OS / browser setting.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ThemePreference {
    #[default]
    System,
    Dark,
    Light,
}

impl ThemePreference {
    pub const ALL: [Self; 3] = [Self::System, Self::Dark, Self::Light];

    pub const fn label(self) -> &'static str {
        match self {
            Self::System => "System",
            Self::Dark => "Dark",
            Self::Light => "Light",
        }
    }

    pub const fn short_label(self) -> &'static str {
        match self {
            Self::System => "Auto",
            Self::Dark => "Dark",
            Self::Light => "Light",
        }
    }

    /// Cycles `System -> Dark -> Light -> System` for single-tap toolbar switching.
    pub const fn next(self) -> Self {
        match self {
            Self::System => Self::Dark,
            Self::Dark => Self::Light,
            Self::Light => Self::System,
        }
    }

    pub const fn to_egui(self) -> egui::ThemePreference {
        match self {
            Self::System => egui::ThemePreference::System,
            Self::Dark => egui::ThemePreference::Dark,
            Self::Light => egui::ThemePreference::Light,
        }
    }
}

/// Complete semantic color palette for a single theme mode.
#[derive(Clone, Copy, Debug)]
pub struct ThemePalette {
    // 60% Neutral Canvas
    pub bg_canvas: Color32,
    pub bg_code: Color32,
    pub bg_drop_overlay: Color32,

    // 30% Structural Surfaces & Borders
    pub bg_panel: Color32,
    pub bg_subtle: Color32,
    pub bg_recessed: Color32,
    pub bg_hud: Color32,

    pub border_hairline: Color32,
    pub border_strong: Color32,
    pub border_hud: Color32,

    // High-Contrast Typography Ink
    pub ink_primary: Color32,
    pub ink_secondary: Color32,
    pub ink_muted: Color32,

    // 10% Semantic & Action Accents
    pub accent_primary: Color32,
    pub accent_primary_dark: Color32,
    pub accent_primary_soft: Color32,

    pub accent_drive: Color32,
    pub accent_drive_soft: Color32,
    pub accent_drive_ink: Color32,

    pub accent_danger: Color32,
    pub accent_danger_soft: Color32,
    pub accent_danger_ink: Color32,

    pub accent_nominal: Color32,
    pub accent_nominal_soft: Color32,

    pub accent_combo: Color32,
    pub accent_combo_soft: Color32,
}

const LIGHT_PALETTE: ThemePalette = ThemePalette {
    bg_canvas: Color32::from_rgb(244, 246, 249),
    bg_code: Color32::from_rgb(241, 245, 249),
    bg_drop_overlay: Color32::from_rgba_premultiplied(222, 224, 227, 232),

    bg_panel: Color32::from_rgb(255, 255, 255),
    bg_subtle: Color32::from_rgb(236, 240, 246),
    bg_recessed: Color32::from_rgb(226, 232, 240),
    bg_hud: Color32::from_rgba_premultiplied(238, 238, 238, 238),

    border_hairline: Color32::from_rgb(209, 218, 229),
    border_strong: Color32::from_rgb(176, 190, 208),
    border_hud: Color32::from_rgba_premultiplied(168, 179, 193, 230),

    ink_primary: Color32::from_rgb(15, 23, 42),
    ink_secondary: Color32::from_rgb(71, 85, 105),
    ink_muted: Color32::from_rgb(100, 116, 139),

    accent_primary: Color32::from_rgb(2, 132, 199),
    accent_primary_dark: Color32::from_rgb(3, 105, 161),
    accent_primary_soft: Color32::from_rgb(224, 242, 254),

    accent_drive: Color32::from_rgb(217, 119, 6),
    accent_drive_soft: Color32::from_rgb(254, 243, 199),
    accent_drive_ink: Color32::from_rgb(146, 64, 14),

    accent_danger: Color32::from_rgb(220, 38, 38),
    accent_danger_soft: Color32::from_rgb(254, 226, 226),
    accent_danger_ink: Color32::from_rgb(153, 27, 27),

    accent_nominal: Color32::from_rgb(21, 128, 61),
    accent_nominal_soft: Color32::from_rgb(220, 252, 231),

    accent_combo: Color32::from_rgb(109, 40, 217),
    accent_combo_soft: Color32::from_rgb(237, 233, 254),
};

const DARK_PALETTE: ThemePalette = ThemePalette {
    bg_canvas: Color32::from_rgb(15, 20, 28),
    bg_code: Color32::from_rgb(11, 15, 22),
    bg_drop_overlay: Color32::from_rgba_premultiplied(14, 18, 25, 232),

    bg_panel: Color32::from_rgb(22, 29, 40),
    bg_subtle: Color32::from_rgb(31, 41, 56),
    bg_recessed: Color32::from_rgb(42, 54, 73),
    bg_hud: Color32::from_rgba_premultiplied(18, 24, 34, 234),

    border_hairline: Color32::from_rgb(44, 57, 78),
    border_strong: Color32::from_rgb(66, 84, 110),
    border_hud: Color32::from_rgba_premultiplied(56, 72, 95, 225),

    ink_primary: Color32::from_rgb(241, 245, 249),
    ink_secondary: Color32::from_rgb(163, 179, 198),
    ink_muted: Color32::from_rgb(122, 140, 163),

    accent_primary: Color32::from_rgb(2, 136, 209),
    accent_primary_dark: Color32::from_rgb(56, 189, 248),
    accent_primary_soft: Color32::from_rgb(19, 47, 70),

    accent_drive: Color32::from_rgb(217, 119, 6),
    accent_drive_soft: Color32::from_rgb(59, 40, 13),
    accent_drive_ink: Color32::from_rgb(251, 191, 36),

    accent_danger: Color32::from_rgb(220, 38, 38),
    accent_danger_soft: Color32::from_rgb(63, 21, 25),
    accent_danger_ink: Color32::from_rgb(252, 165, 165),

    accent_nominal: Color32::from_rgb(22, 163, 74),
    accent_nominal_soft: Color32::from_rgb(18, 51, 34),

    accent_combo: Color32::from_rgb(139, 92, 246),
    accent_combo_soft: Color32::from_rgb(43, 30, 74),
};

static DARK_MODE_ACTIVE: AtomicBool = AtomicBool::new(false);

pub fn set_dark_mode(dark: bool) {
    DARK_MODE_ACTIVE.store(dark, Ordering::Relaxed);
}

pub fn is_dark() -> bool {
    DARK_MODE_ACTIVE.load(Ordering::Relaxed)
}

#[inline]
pub fn palette() -> &'static ThemePalette {
    if is_dark() {
        &DARK_PALETTE
    } else {
        &LIGHT_PALETTE
    }
}

#[inline]
pub fn bg_canvas() -> Color32 {
    palette().bg_canvas
}
#[inline]
pub fn bg_code() -> Color32 {
    palette().bg_code
}
#[inline]
pub fn bg_drop_overlay() -> Color32 {
    palette().bg_drop_overlay
}
#[inline]
pub fn bg_panel() -> Color32 {
    palette().bg_panel
}
#[inline]
pub fn bg_subtle() -> Color32 {
    palette().bg_subtle
}
#[inline]
pub fn bg_recessed() -> Color32 {
    palette().bg_recessed
}
#[inline]
pub fn bg_hud() -> Color32 {
    palette().bg_hud
}
#[inline]
pub fn border_hairline() -> Color32 {
    palette().border_hairline
}
#[inline]
pub fn border_strong() -> Color32 {
    palette().border_strong
}
#[inline]
pub fn border_hud() -> Color32 {
    palette().border_hud
}
#[inline]
pub fn ink_primary() -> Color32 {
    palette().ink_primary
}
#[inline]
pub fn ink_secondary() -> Color32 {
    palette().ink_secondary
}
#[inline]
pub fn ink_muted() -> Color32 {
    palette().ink_muted
}
#[inline]
pub fn accent_primary() -> Color32 {
    palette().accent_primary
}
#[inline]
pub fn accent_primary_dark() -> Color32 {
    palette().accent_primary_dark
}
#[inline]
pub fn accent_primary_soft() -> Color32 {
    palette().accent_primary_soft
}
#[inline]
pub fn accent_drive() -> Color32 {
    palette().accent_drive
}
#[inline]
pub fn accent_drive_soft() -> Color32 {
    palette().accent_drive_soft
}
#[inline]
pub fn accent_drive_ink() -> Color32 {
    palette().accent_drive_ink
}
#[inline]
pub fn accent_danger() -> Color32 {
    palette().accent_danger
}
#[inline]
pub fn accent_danger_soft() -> Color32 {
    palette().accent_danger_soft
}
#[inline]
pub fn accent_danger_ink() -> Color32 {
    palette().accent_danger_ink
}
#[inline]
pub fn accent_nominal() -> Color32 {
    palette().accent_nominal
}
#[inline]
pub fn accent_nominal_soft() -> Color32 {
    palette().accent_nominal_soft
}
#[inline]
pub fn accent_combo() -> Color32 {
    palette().accent_combo
}
#[inline]
pub fn accent_combo_soft() -> Color32 {
    palette().accent_combo_soft
}

fn build_visuals(dark: bool) -> egui::Visuals {
    let p = if dark { &DARK_PALETTE } else { &LIGHT_PALETTE };
    let mut visuals = if dark {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };
    visuals.panel_fill = p.bg_panel;
    visuals.window_fill = p.bg_panel;
    visuals.extreme_bg_color = p.bg_code;
    visuals.faint_bg_color = p.bg_canvas;
    visuals.override_text_color = Some(p.ink_primary);
    visuals.selection.bg_fill = p.accent_primary;
    visuals.selection.stroke = Stroke::new(1.0, Color32::WHITE);
    visuals.window_stroke = Stroke::new(1.0, p.border_strong);
    visuals.window_corner_radius = CornerRadius::same(10);
    visuals.popup_shadow = egui::epaint::Shadow {
        offset: [0, 4],
        blur: 14,
        spread: 0,
        color: Color32::from_black_alpha(if dark { 110 } else { 26 }),
    };
    visuals.window_shadow = egui::epaint::Shadow {
        offset: [0, 8],
        blur: 24,
        spread: 0,
        color: Color32::from_black_alpha(if dark { 140 } else { 32 }),
    };

    let wp = WidgetPalette {
        noninteractive: p.bg_panel,
        inactive: p.bg_subtle,
        hovered: p.bg_recessed,
        active: p.accent_primary,
        open: p.accent_primary_soft,
    };
    wp.apply_to(
        &mut visuals.widgets,
        CornerRadius::same(8),
        Stroke::new(1.0, p.ink_primary),
    );
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0, p.border_hairline);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, p.ink_primary);
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0, p.border_hairline);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0, p.ink_primary);
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.2, p.accent_primary);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.2, p.ink_primary);
    visuals.widgets.active.bg_stroke = Stroke::new(1.2, p.accent_primary_dark);
    visuals.widgets.active.fg_stroke = Stroke::new(1.5, Color32::WHITE);
    visuals.widgets.open.bg_stroke = Stroke::new(1.0, p.accent_primary);
    visuals.widgets.open.fg_stroke = Stroke::new(1.0, p.ink_primary);
    visuals
}

/// Registers both Light and Dark studio visuals with `egui::Context`.
pub fn install_themes(ctx: &egui::Context) {
    ctx.set_visuals_of(egui::Theme::Light, build_visuals(false));
    ctx.set_visuals_of(egui::Theme::Dark, build_visuals(true));
}

/// Applies the user's [`ThemePreference`] to `egui::Context`, updates the active
/// token palette, and returns whether dark mode is currently resolved.
pub fn sync_theme(ctx: &egui::Context, pref: ThemePreference) -> bool {
    ctx.set_theme(pref.to_egui());
    let dark = ctx.theme() == egui::Theme::Dark;
    set_dark_mode(dark);
    dark
}

/// Standard frosted HUD container layered over the 3D studio viewport.
pub fn hud_frame() -> Frame {
    Frame::new()
        .fill(bg_hud())
        .corner_radius(CornerRadius::same(12))
        .inner_margin(Margin::same(12))
        .stroke(Stroke::new(1.0, border_hud()))
}

/// Clean flat card frame for panels and modals with a 1 px architectural hairline border.
pub fn card_frame() -> Frame {
    Frame::new()
        .fill(bg_panel())
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::same(14))
        .stroke(Stroke::new(1.0, border_hairline()))
}

/// Subtle recessed section surface inside docked workbenches (avoids nested-card clutter).
pub fn section_frame() -> Frame {
    Frame::new()
        .fill(bg_canvas())
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(12))
        .stroke(Stroke::new(1.0, border_hairline()))
}

/// Clean Title Case section heading inside workbenches.
pub fn section_heading(ui: &mut egui::Ui, title: &str) {
    ui.label(
        RichText::new(title)
            .strong()
            .size(14.0)
            .color(ink_primary()),
    );
}

/// Quiet secondary subtitle text.
pub fn muted_caption(ui: &mut egui::Ui, text: &str) {
    ui.label(RichText::new(text).size(12.0).color(ink_secondary()));
}

/// Touch-friendly segmented toggle button with active accent fill.
pub fn segmented_button<'a>(
    label: &'a str,
    active: bool,
    active_fill: Color32,
    min_size: Vec2,
) -> egui::Button<'a> {
    egui::Button::new(
        RichText::new(label)
            .strong()
            .size(13.0)
            .color(if active { Color32::WHITE } else { ink_secondary() }),
    )
    .fill(if active { active_fill } else { bg_subtle() })
    .stroke(Stroke::new(
        1.0,
        if active {
            active_fill
        } else {
            border_hairline()
        },
    ))
    .min_size(min_size)
    .corner_radius(CornerRadius::same(8))
}

// ---------------------------------------------------------------------------
// Vector icon helpers (guaranteed crisp rendering with zero font dependency)
// ---------------------------------------------------------------------------

/// Draws a filled or hollow status dot centered at `center`.
pub fn paint_dot(painter: &egui::Painter, center: egui::Pos2, radius: f32, filled: bool, color: Color32) {
    if filled {
        painter.circle_filled(center, radius, color);
    } else {
        painter.circle_stroke(center, radius, Stroke::new(1.4, color));
    }
}

/// Draws a crisp checkmark centered at `center` within a square of side `size`.
pub fn paint_check(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let s = size * 0.45;
    let stroke = Stroke::new((size * 0.17).clamp(1.4, 2.4), color);
    let p0 = egui::pos2(center.x - s * 0.85, center.y + s * 0.05);
    let p1 = egui::pos2(center.x - s * 0.18, center.y + s * 0.72);
    let p2 = egui::pos2(center.x + s * 0.90, center.y - s * 0.65);
    painter.line_segment([p0, p1], stroke);
    painter.line_segment([p1, p2], stroke);
}

/// Draws a crisp right-pointing arrow centered at `center` within width `size`.
pub fn paint_arrow_right(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let half = size * 0.44;
    let head = size * 0.28;
    let stroke = Stroke::new((size * 0.14).clamp(1.2, 2.0), color);
    let left = egui::pos2(center.x - half, center.y);
    let right = egui::pos2(center.x + half, center.y);
    painter.line_segment([left, right], stroke);
    painter.line_segment([right, egui::pos2(right.x - head, center.y - head)], stroke);
    painter.line_segment([right, egui::pos2(right.x - head, center.y + head)], stroke);
}

/// Draws a crisp close (`X`) icon centered at `center` within a square of side `size`.
pub fn paint_close_x(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let r = size * 0.36;
    let stroke = Stroke::new((size * 0.15).clamp(1.3, 2.2), color);
    painter.line_segment(
        [egui::pos2(center.x - r, center.y - r), egui::pos2(center.x + r, center.y + r)],
        stroke,
    );
    painter.line_segment(
        [egui::pos2(center.x + r, center.y - r), egui::pos2(center.x - r, center.y + r)],
        stroke,
    );
}

/// Draws a solid directional triangle centered at `center`, pointing along `angle_rad`
/// (`0` = right, `PI/2` = down, `PI` = left, `-PI/2` = up).
pub fn paint_triangle_arrow(
    painter: &egui::Painter,
    center: egui::Pos2,
    radius: f32,
    angle_rad: f32,
    color: Color32,
) {
    let cos = angle_rad.cos();
    let sin = angle_rad.sin();
    let tip = egui::pos2(center.x + cos * radius, center.y + sin * radius);
    let back_x = center.x - cos * radius * 0.72;
    let back_y = center.y - sin * radius * 0.72;
    let perp_x = -sin * radius * 0.76;
    let perp_y = cos * radius * 0.76;
    let bl = egui::pos2(back_x + perp_x, back_y + perp_y);
    let br = egui::pos2(back_x - perp_x, back_y - perp_y);
    painter.add(egui::Shape::convex_polygon(vec![tip, bl, br], color, Stroke::NONE));
}

/// Draws a compact circular rotation arrow (`cw = true` for clockwise, `false` for counter-clockwise).
pub fn paint_rotate_arrow(
    painter: &egui::Painter,
    center: egui::Pos2,
    radius: f32,
    cw: bool,
    color: Color32,
) {
    let segments = 12usize;
    let start = if cw { -std::f32::consts::FRAC_PI_2 - 0.5 } else { -std::f32::consts::FRAC_PI_2 + 0.5 };
    let sweep = if cw { 4.3 } else { -4.3 };
    let stroke = Stroke::new((radius * 0.28).clamp(1.2, 1.8), color);
    let pts: Vec<egui::Pos2> = (0..=segments)
        .map(|i| {
            let t = i as f32 / segments as f32;
            let a = start + sweep * t;
            egui::pos2(center.x + a.cos() * radius, center.y + a.sin() * radius)
        })
        .collect();
    painter.add(egui::Shape::line(pts.clone(), stroke));
    if let Some(&tip) = pts.last() {
        let end_angle = start + sweep;
        let tangent = if cw {
            end_angle + std::f32::consts::FRAC_PI_2
        } else {
            end_angle - std::f32::consts::FRAC_PI_2
        };
        paint_triangle_arrow(painter, tip, radius * 0.52, tangent, color);
    }
}

/// Allocates a small square widget slot and lets `paint` draw a vector icon inside it.
pub fn inline_icon(ui: &mut egui::Ui, size: f32, paint: impl FnOnce(&egui::Painter, egui::Pos2)) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(size), egui::Sense::hover());
    paint(ui.painter(), rect.center());
}

/// Draws a crisp vector icon representing `ThemePreference`:
/// - `System`: half-filled circle (auto day/night contrast)
/// - `Dark`: crescent moon (using `bg_cutout` to carve the inner arc)
/// - `Light`: sun with 8 rays
pub fn paint_theme_icon(
    painter: &egui::Painter,
    center: egui::Pos2,
    size: f32,
    pref: ThemePreference,
    color: Color32,
    bg_cutout: Color32,
) {
    let r = size * 0.34;
    match pref {
        ThemePreference::System => {
            let stroke = Stroke::new((size * 0.10).clamp(1.2, 1.8), color);
            let segments = 16usize;
            let pts: Vec<egui::Pos2> = (0..=segments)
                .map(|i| {
                    let a = -std::f32::consts::FRAC_PI_2
                        + std::f32::consts::PI * (i as f32 / segments as f32);
                    egui::pos2(center.x + a.cos() * r, center.y + a.sin() * r)
                })
                .collect();
            painter.add(egui::Shape::convex_polygon(pts, color, Stroke::NONE));
            painter.circle_stroke(center, r, stroke);
        }
        ThemePreference::Dark => {
            let moon_r = r * 1.05;
            painter.circle_filled(center, moon_r, color);
            painter.circle_filled(
                egui::pos2(center.x + moon_r * 0.48, center.y - moon_r * 0.32),
                moon_r * 0.86,
                bg_cutout,
            );
        }
        ThemePreference::Light => {
            let core_r = r * 0.56;
            painter.circle_filled(center, core_r, color);
            let inner = r * 0.88;
            let outer = r * 1.32;
            let stroke = Stroke::new((size * 0.095).clamp(1.2, 1.7), color);
            for i in 0..8 {
                let a = i as f32 * std::f32::consts::FRAC_PI_4;
                let dir = egui::vec2(a.cos(), a.sin());
                painter.line_segment([center + dir * inner, center + dir * outer], stroke);
            }
        }
    }
}

/// Draws a crisp fullscreen enter/exit icon using 4 corner brackets.
pub fn paint_fullscreen_icon(
    painter: &egui::Painter,
    center: egui::Pos2,
    size: f32,
    is_fullscreen: bool,
    color: Color32,
) {
    let r = size * 0.36;
    let arm = r * 0.62;
    let stroke = Stroke::new((size * 0.10).clamp(1.3, 1.8), color);
    for (sx, sy) in [(-1.0_f32, -1.0_f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        if !is_fullscreen {
            let corner = egui::pos2(center.x + sx * r, center.y + sy * r);
            painter.line_segment([corner, egui::pos2(corner.x - sx * arm, corner.y)], stroke);
            painter.line_segment([corner, egui::pos2(corner.x, corner.y - sy * arm)], stroke);
        } else {
            let inner = egui::pos2(center.x + sx * r * 0.42, center.y + sy * r * 0.42);
            painter.line_segment([inner, egui::pos2(inner.x + sx * arm * 0.9, inner.y)], stroke);
            painter.line_segment([inner, egui::pos2(inner.x, inner.y + sy * arm * 0.9)], stroke);
        }
    }
}

/// Draws a crisp house icon for Home navigation.
pub fn paint_home_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let r = size * 0.40;
    let stroke = Stroke::new((size * 0.105).clamp(1.2, 1.7), color);
    let apex = egui::pos2(center.x, center.y - r * 0.88);
    let roof_l = egui::pos2(center.x - r, center.y - r * 0.04);
    let roof_r = egui::pos2(center.x + r, center.y - r * 0.04);
    painter.line_segment([roof_l, apex], stroke);
    painter.line_segment([apex, roof_r], stroke);
    let wall_l = egui::pos2(center.x - r * 0.72, center.y - r * 0.16);
    let wall_r = egui::pos2(center.x + r * 0.72, center.y - r * 0.16);
    let base_l = egui::pos2(center.x - r * 0.72, center.y + r * 0.85);
    let base_r = egui::pos2(center.x + r * 0.72, center.y + r * 0.85);
    painter.line_segment([wall_l, base_l], stroke);
    painter.line_segment([wall_r, base_r], stroke);
    painter.line_segment([base_l, base_r], stroke);
}

/// Draws a crisp training/trend-line chart icon for Train navigation.
pub fn paint_train_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let r = size * 0.40;
    let stroke = Stroke::new((size * 0.11).clamp(1.2, 1.8), color);
    let pts = vec![
        egui::pos2(center.x - r, center.y + r * 0.55),
        egui::pos2(center.x - r * 0.30, center.y - r * 0.05),
        egui::pos2(center.x + r * 0.18, center.y + r * 0.25),
        egui::pos2(center.x + r, center.y - r * 0.62),
    ];
    painter.add(egui::Shape::line(pts, stroke));
    // Small tip dot at peak
    painter.circle_filled(egui::pos2(center.x + r, center.y - r * 0.62), (size * 0.11).max(1.4), color);
}

/// Draws a crisp dual-slider icon representing Teach / hand-posing control.
pub fn paint_teach_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let r = size * 0.40;
    let stroke = Stroke::new((size * 0.10).clamp(1.2, 1.6), color);
    let y_top = center.y - r * 0.44;
    let y_bot = center.y + r * 0.44;
    painter.line_segment([egui::pos2(center.x - r, y_top), egui::pos2(center.x + r, y_top)], stroke);
    painter.line_segment([egui::pos2(center.x - r, y_bot), egui::pos2(center.x + r, y_bot)], stroke);
    painter.circle_filled(egui::pos2(center.x - r * 0.25, y_top), (size * 0.16).max(2.0), color);
    painter.circle_filled(egui::pos2(center.x + r * 0.32, y_bot), (size * 0.16).max(2.0), color);
}

/// Draws a crisp forward play-triangle icon representing Drive mode.
pub fn paint_drive_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    paint_triangle_arrow(painter, egui::pos2(center.x + size * 0.04, center.y), size * 0.40, 0.0, color);
}

/// Draws a crisp 3-bar/settings icon representing Tools drawer.
pub fn paint_tools_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let r = size * 0.38;
    let stroke = Stroke::new((size * 0.115).clamp(1.2, 1.8), color);
    for dy in [-r * 0.65, 0.0, r * 0.65] {
        painter.line_segment([egui::pos2(center.x - r, center.y + dy), egui::pos2(center.x + r, center.y + dy)], stroke);
    }
}

/// Draws a crisp eye icon representing Follow Agent observation mode.
pub fn paint_eye_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let rx = size * 0.44;
    let ry = size * 0.28;
    let stroke = Stroke::new((size * 0.10).clamp(1.2, 1.7), color);
    let top: Vec<egui::Pos2> = (0..=10)
        .map(|i| {
            let t = i as f32 / 10.0;
            let x = -rx + 2.0 * rx * t;
            let y = -ry * (std::f32::consts::PI * t).sin();
            egui::pos2(center.x + x, center.y + y)
        })
        .collect();
    let bot: Vec<egui::Pos2> = (0..=10)
        .map(|i| {
            let t = i as f32 / 10.0;
            let x = -rx + 2.0 * rx * t;
            let y = ry * (std::f32::consts::PI * t).sin();
            egui::pos2(center.x + x, center.y + y)
        })
        .collect();
    painter.add(egui::Shape::line(top, stroke));
    painter.add(egui::Shape::line(bot, stroke));
    painter.circle_filled(center, (size * 0.15).max(1.8), color);
}

/// Draws a crisp connected-nodes icon representing MCP Agent link.
pub fn paint_mcp_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let r = size * 0.36;
    let stroke = Stroke::new((size * 0.095).clamp(1.1, 1.6), color);
    let p_top = egui::pos2(center.x, center.y - r * 0.85);
    let p_bl = egui::pos2(center.x - r * 0.85, center.y + r * 0.65);
    let p_br = egui::pos2(center.x + r * 0.85, center.y + r * 0.65);
    painter.line_segment([p_top, p_bl], stroke);
    painter.line_segment([p_top, p_br], stroke);
    painter.line_segment([p_bl, p_br], stroke);
    let nr = (size * 0.14).max(1.8);
    painter.circle_filled(p_top, nr, color);
    painter.circle_filled(p_bl, nr, color);
    painter.circle_filled(p_br, nr, color);
}

/// Draws a crisp solid stop square icon for E-STOP.
pub fn paint_stop_icon(painter: &egui::Painter, center: egui::Pos2, size: f32, color: Color32) {
    let r = size * 0.34;
    painter.rect_filled(
        egui::Rect::from_center_size(center, Vec2::splat(r * 2.0)),
        CornerRadius::same(2),
        color,
    );
}

/// Draws a button with a crisp left-aligned vector icon and label text, sized cleanly
/// so the icon and text never overlap at any DPI or width.
#[allow(clippy::too_many_arguments)]
pub fn icon_button(
    ui: &mut egui::Ui,
    label: &str,
    text_color: Color32,
    fill: Color32,
    stroke: Stroke,
    min_size: Vec2,
    corner_radius: CornerRadius,
    font_size: f32,
    icon_size: f32,
    paint_icon: impl FnOnce(&egui::Painter, egui::Pos2, f32, Color32),
) -> egui::Response {
    let galley = ui.painter().layout_no_wrap(
        label.to_string(),
        egui::FontId::proportional(font_size),
        text_color,
    );
    let gap = 5.0;
    let pad_x = 10.0;
    let content_w = icon_size + gap + galley.size().x;
    let desired = Vec2::new((content_w + pad_x * 2.0).max(min_size.x), min_size.y);
    let (rect, resp) = ui.allocate_exact_size(desired, egui::Sense::click());

    if ui.is_rect_visible(rect) {
        let mut draw_fill = fill;
        if resp.hovered() && ui.is_enabled() {
            if fill == Color32::TRANSPARENT {
                draw_fill = bg_recessed();
            } else {
                draw_fill = fill.gamma_multiply(1.06);
            }
        }
        ui.painter().rect(rect, corner_radius, draw_fill, stroke, egui::StrokeKind::Inside);

        let start_x = rect.center().x - content_w * 0.5;
        let icon_center = egui::pos2(start_x + icon_size * 0.5, rect.center().y);
        paint_icon(ui.painter(), icon_center, icon_size, text_color);

        let text_pos = egui::pos2(
            start_x + icon_size + gap,
            rect.center().y - galley.size().y * 0.5,
        );
        ui.painter().galley(text_pos, galley, text_color);
    }

    resp
}
