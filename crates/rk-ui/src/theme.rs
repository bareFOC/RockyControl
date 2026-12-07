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
