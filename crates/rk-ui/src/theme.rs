//! Daylight Engineering Studio design tokens, `egui::Visuals` theme, and shared UI primitives.
//!
//! Designed for bright indoor lab and outdoor tablet legibility:
//! - 60% dominant neutral canvas (`BG_CANVAS` alabaster + daylight 3D cyclorama)
//! - 30% structural paper-white panels with crisp 1 px hairline borders & high-contrast ink
//! - 10% semantic accents (Cerulean primary, Signal Amber Drive, Safety Crimson E-Stop, Emerald nominal)

use craft_ui::theme::WidgetPalette;
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Vec2};

// ── 60% Neutral Canvas ────────────────────────────────────────────────────────
pub const BG_CANVAS: Color32 = Color32::from_rgb(244, 246, 249);
pub const BG_CODE: Color32 = Color32::from_rgb(241, 245, 249);

// ── 30% Structural Surfaces & Borders ─────────────────────────────────────────
pub const BG_PANEL: Color32 = Color32::from_rgb(255, 255, 255);
pub const BG_SUBTLE: Color32 = Color32::from_rgb(236, 240, 246);
pub const BG_RECESSED: Color32 = Color32::from_rgb(226, 232, 240);
pub const BG_HUD: Color32 = Color32::from_rgba_premultiplied(238, 238, 238, 238);

pub const BORDER_HAIRLINE: Color32 = Color32::from_rgb(209, 218, 229);
pub const BORDER_STRONG: Color32 = Color32::from_rgb(176, 190, 208);
pub const BORDER_HUD: Color32 = Color32::from_rgba_premultiplied(168, 179, 193, 230);

// ── High-Contrast Typography Ink ──────────────────────────────────────────────
pub const INK_PRIMARY: Color32 = Color32::from_rgb(15, 23, 42);
pub const INK_SECONDARY: Color32 = Color32::from_rgb(71, 85, 105);
pub const INK_MUTED: Color32 = Color32::from_rgb(100, 116, 139);

// ── 10% Semantic & Action Accents ─────────────────────────────────────────────
pub const ACCENT_PRIMARY: Color32 = Color32::from_rgb(2, 132, 199);
pub const ACCENT_PRIMARY_DARK: Color32 = Color32::from_rgb(3, 105, 161);
pub const ACCENT_PRIMARY_SOFT: Color32 = Color32::from_rgb(224, 242, 254);

pub const ACCENT_DRIVE: Color32 = Color32::from_rgb(217, 119, 6);
pub const ACCENT_DRIVE_SOFT: Color32 = Color32::from_rgb(254, 243, 199);
pub const ACCENT_DRIVE_INK: Color32 = Color32::from_rgb(146, 64, 14);

pub const ACCENT_DANGER: Color32 = Color32::from_rgb(220, 38, 38);
pub const ACCENT_DANGER_SOFT: Color32 = Color32::from_rgb(254, 226, 226);
pub const ACCENT_DANGER_INK: Color32 = Color32::from_rgb(153, 27, 27);

pub const ACCENT_NOMINAL: Color32 = Color32::from_rgb(21, 128, 61);
pub const ACCENT_NOMINAL_SOFT: Color32 = Color32::from_rgb(220, 252, 231);

pub const ACCENT_COMBO: Color32 = Color32::from_rgb(109, 40, 217);
pub const ACCENT_COMBO_SOFT: Color32 = Color32::from_rgb(237, 233, 254);

/// Applies the Daylight Engineering Studio light visuals to the `egui::Context`.
pub fn apply_daylight_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::light();
    visuals.panel_fill = BG_PANEL;
    visuals.window_fill = BG_PANEL;
    visuals.extreme_bg_color = BG_CODE;
    visuals.faint_bg_color = BG_CANVAS;
    visuals.override_text_color = Some(INK_PRIMARY);
    visuals.selection.bg_fill = ACCENT_PRIMARY;
    visuals.selection.stroke = Stroke::new(1.0, Color32::WHITE);
    visuals.window_stroke = Stroke::new(1.0, BORDER_STRONG);
    visuals.window_corner_radius = CornerRadius::same(10);
    visuals.popup_shadow = egui::epaint::Shadow {
        offset: [0, 4],
        blur: 14,
        spread: 0,
        color: Color32::from_black_alpha(26),
    };
    visuals.window_shadow = egui::epaint::Shadow {
        offset: [0, 8],
        blur: 24,
        spread: 0,
        color: Color32::from_black_alpha(32),
    };

    let palette = WidgetPalette {
        noninteractive: BG_PANEL,
        inactive: BG_SUBTLE,
        hovered: BG_RECESSED,
        active: ACCENT_PRIMARY,
        open: ACCENT_PRIMARY_SOFT,
    };
    palette.apply_to(
        &mut visuals.widgets,
        CornerRadius::same(8),
        Stroke::new(1.0, INK_PRIMARY),
    );
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0, BORDER_HAIRLINE);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, INK_PRIMARY);
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0, BORDER_HAIRLINE);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0, INK_PRIMARY);
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.2, ACCENT_PRIMARY);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.2, INK_PRIMARY);
    visuals.widgets.active.bg_stroke = Stroke::new(1.2, ACCENT_PRIMARY_DARK);
    visuals.widgets.active.fg_stroke = Stroke::new(1.5, Color32::WHITE);
    visuals.widgets.open.bg_stroke = Stroke::new(1.0, ACCENT_PRIMARY);
    visuals.widgets.open.fg_stroke = Stroke::new(1.0, INK_PRIMARY);

    ctx.set_visuals(visuals);
}

/// Standard frosted paper-white HUD container layered over the 3D daylight viewport.
pub fn hud_frame() -> Frame {
    Frame::new()
        .fill(BG_HUD)
        .corner_radius(CornerRadius::same(12))
        .inner_margin(Margin::same(12))
        .stroke(Stroke::new(1.0, BORDER_HUD))
}

/// Clean flat card frame for panels and modals with a 1 px architectural hairline border.
pub fn card_frame() -> Frame {
    Frame::new()
        .fill(BG_PANEL)
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::same(14))
        .stroke(Stroke::new(1.0, BORDER_HAIRLINE))
}

/// Subtle recessed section surface inside docked workbenches (avoids nested-card clutter).
pub fn section_frame() -> Frame {
    Frame::new()
        .fill(BG_CANVAS)
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(12))
        .stroke(Stroke::new(1.0, BORDER_HAIRLINE))
}

/// Clean Title Case section heading inside workbenches.
pub fn section_heading(ui: &mut egui::Ui, title: &str) {
    ui.label(
        RichText::new(title)
            .strong()
            .size(14.0)
            .color(INK_PRIMARY),
    );
}

/// Quiet secondary subtitle text.
pub fn muted_caption(ui: &mut egui::Ui, text: &str) {
    ui.label(RichText::new(text).size(12.0).color(INK_SECONDARY));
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
            .color(if active { Color32::WHITE } else { INK_SECONDARY }),
    )
    .fill(if active { active_fill } else { BG_SUBTLE })
    .stroke(Stroke::new(
        1.0,
        if active { active_fill } else { BORDER_HAIRLINE },
    ))
    .min_size(min_size)
    .corner_radius(CornerRadius::same(8))
}
