//! Touch-first tablet & responsive ergonomics shared across Android, Desktop, and Web.
//!
//! Enforces >= 44 dp touch hitboxes for primary controls and adapts the Control workspace
//! seamlessly between Landscape (right-edge Tool Rail + docked side inspector sheet) and
//! Portrait (bottom thumb Tool Bar + collapsible bottom inspector sheet).

use egui::{FontId, TextStyle, Vec2};

/// Active viewport orientation form factor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FormFactor {
    Landscape,
    Portrait,
}

impl FormFactor {
    pub fn is_portrait(self) -> bool {
        matches!(self, Self::Portrait)
    }

    pub fn badge(self) -> &'static str {
        match self {
            Self::Landscape => "Landscape",
            Self::Portrait => "Portrait",
        }
    }
}

/// Unified touch-first UI metrics resolved from viewport dimensions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UiMetrics {
    pub form_factor: FormFactor,
    pub top_bar_height: f32,
    pub status_bar_height: f32,
    pub min_button_height: f32,
    pub estop_size: Vec2,
    pub authority_btn_height: f32,
    pub slider_rail_height: f32,
    pub slider_width: f32,
    pub button_padding: Vec2,
    pub item_spacing: Vec2,
    pub scroll_bar_width: f32,
    pub compact_toolbar: bool,
    pub viewport_pick_scale: f32,
    /// Width of the right-edge Tool Rail in Landscape mode.
    pub tool_rail_width: f32,
    /// Height of the bottom thumb Tool Bar in Portrait mode.
    pub bottom_rail_height: f32,
    /// Width of the collapsible docked side sheet in Landscape mode.
    pub side_sheet_width: f32,
    /// Diameter of the circular touch Walk Pad joystick.
    pub walk_pad_diam: f32,
}

impl UiMetrics {
    pub fn resolve(viewport_size: Vec2) -> Self {
        let w = viewport_size.x.max(320.0);
        let h = viewport_size.y.max(320.0);
        let portrait = h > w * 1.02;
        let compact = w < 960.0 || portrait;

        if portrait {
            Self {
                form_factor: FormFactor::Portrait,
                top_bar_height: 56.0,
                status_bar_height: 26.0,
                min_button_height: 44.0,
                estop_size: Vec2::new(104.0, 44.0),
                authority_btn_height: 44.0,
                slider_rail_height: 16.0,
                slider_width: 180.0,
                button_padding: Vec2::new(14.0, 9.0),
                item_spacing: Vec2::new(10.0, 10.0),
                scroll_bar_width: 13.0,
                compact_toolbar: true,
                viewport_pick_scale: 1.55,
                tool_rail_width: 66.0,
                bottom_rail_height: 60.0,
                side_sheet_width: (w - 24.0).min(380.0),
                walk_pad_diam: 120.0,
            }
        } else {
            let side_sheet_width = (w * 0.31).clamp(320.0, 388.0);
            Self {
                form_factor: FormFactor::Landscape,
                top_bar_height: 54.0,
                status_bar_height: 24.0,
                min_button_height: 42.0,
                estop_size: Vec2::new(if compact { 112.0 } else { 142.0 }, 42.0),
                authority_btn_height: 40.0,
                slider_rail_height: 15.0,
                slider_width: 170.0,
                button_padding: Vec2::new(13.0, 8.0),
                item_spacing: Vec2::new(9.0, 8.0),
                scroll_bar_width: 12.0,
                compact_toolbar: compact,
                viewport_pick_scale: 1.35,
                tool_rail_width: 68.0,
                bottom_rail_height: 58.0,
                side_sheet_width,
                walk_pad_diam: if compact { 120.0 } else { 132.0 },
            }
        }
    }
}

/// Applies touch-first spacing, tall slider rails, and daylight typography across all platforms.
pub fn apply_responsive_style(ctx: &egui::Context, metrics: &UiMetrics) {
    ctx.all_styles_mut(|style| {
        style.spacing.item_spacing = metrics.item_spacing;
        style.spacing.button_padding = metrics.button_padding;
        style.spacing.interact_size = Vec2::new(44.0, metrics.min_button_height);
        style.spacing.slider_width = metrics.slider_width;
        style.spacing.slider_rail_height = metrics.slider_rail_height;
        style.spacing.combo_height = 280.0;
        style.spacing.scroll.bar_width = metrics.scroll_bar_width;
        style.spacing.scroll.floating = false;
        style.spacing.icon_width = 20.0;
        style.spacing.icon_width_inner = 12.0;
        style.spacing.icon_spacing = 8.0;
        style.interaction.selectable_labels = false;

        style
            .text_styles
            .insert(TextStyle::Heading, FontId::proportional(19.0));
        style
            .text_styles
            .insert(TextStyle::Body, FontId::proportional(14.0));
        style
            .text_styles
            .insert(TextStyle::Button, FontId::proportional(13.5));
        style
            .text_styles
            .insert(TextStyle::Monospace, FontId::monospace(12.5));
        style
            .text_styles
            .insert(TextStyle::Small, FontId::proportional(12.0));
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unified_metrics_adapt_between_landscape_and_portrait() {
        let land = UiMetrics::resolve(Vec2::new(1440.0, 900.0));
        assert_eq!(land.form_factor, FormFactor::Landscape);
        assert!(land.min_button_height >= 40.0);
        assert!(!land.compact_toolbar);

        let port = UiMetrics::resolve(Vec2::new(800.0, 1280.0));
        assert_eq!(port.form_factor, FormFactor::Portrait);
        assert!(port.form_factor.is_portrait());
        assert!(port.compact_toolbar);
        assert!(port.min_button_height >= 44.0);
    }
}
