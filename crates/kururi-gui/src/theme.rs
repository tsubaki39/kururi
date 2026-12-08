use egui::{Color32, CornerRadius, FontFamily, FontId, Stroke, TextStyle, Vec2, Visuals};

/// Semantic color palette for Kururi's Light and Dark themes.
#[derive(Debug, Clone, Copy)]
pub struct Palette {
    pub canvas_bg: Color32,
    pub surface_bar: Color32,
    pub card_bg: Color32,
    pub sub_card_bg: Color32,
    pub input_bg: Color32,
    pub subtle_bg: Color32,
    pub border: Color32,
    pub control_bg: Color32,
    pub control_hover: Color32,
    pub control_border: Color32,

    pub text_primary: Color32,
    pub text_secondary: Color32,
    pub text_muted: Color32,

    pub accent: Color32,
    pub accent_hover: Color32,
    pub accent_soft: Color32,
    pub accent_text: Color32,

    pub success: Color32,
    pub success_bg: Color32,
    pub warn: Color32,
    pub warn_bg: Color32,
    pub error: Color32,
    pub error_bg: Color32,
    pub info: Color32,
    pub info_bg: Color32,
}

impl Palette {
    pub const fn for_mode(dark: bool) -> Self {
        if dark {
            Self::dark()
        } else {
            Self::light()
        }
    }

    pub const fn light() -> Self {
        Self {
            canvas_bg: Color32::from_rgb(243, 245, 249),
            surface_bar: Color32::from_rgb(255, 255, 255),
            card_bg: Color32::from_rgb(255, 255, 255),
            sub_card_bg: Color32::from_rgb(248, 250, 252),
            input_bg: Color32::from_rgb(250, 251, 253),
            subtle_bg: Color32::from_rgb(241, 245, 249),
            border: Color32::from_rgb(220, 227, 238),
            control_bg: Color32::from_rgb(241, 245, 249),
            control_hover: Color32::from_rgb(226, 232, 240),
            control_border: Color32::from_rgb(168, 181, 198),

            text_primary: Color32::from_rgb(23, 31, 46),
            text_secondary: Color32::from_rgb(71, 85, 105),
            text_muted: Color32::from_rgb(122, 136, 156),

            accent: Color32::from_rgb(37, 99, 235),
            accent_hover: Color32::from_rgb(29, 78, 216),
            accent_soft: Color32::from_rgb(219, 234, 254),
            accent_text: Color32::from_rgb(30, 64, 175),

            success: Color32::from_rgb(21, 128, 61),
            success_bg: Color32::from_rgb(220, 252, 231),
            warn: Color32::from_rgb(180, 83, 9),
            warn_bg: Color32::from_rgb(254, 243, 199),
            error: Color32::from_rgb(220, 38, 38),
            error_bg: Color32::from_rgb(254, 226, 226),
            info: Color32::from_rgb(2, 132, 199),
            info_bg: Color32::from_rgb(224, 242, 254),
        }
    }

    pub const fn dark() -> Self {
        Self {
            canvas_bg: Color32::from_rgb(18, 21, 28),
            surface_bar: Color32::from_rgb(24, 29, 39),
            card_bg: Color32::from_rgb(26, 31, 43),
            sub_card_bg: Color32::from_rgb(21, 26, 36),
            input_bg: Color32::from_rgb(17, 21, 29),
            subtle_bg: Color32::from_rgb(31, 38, 52),
            border: Color32::from_rgb(45, 54, 72),
            control_bg: Color32::from_rgb(35, 43, 59),
            control_hover: Color32::from_rgb(47, 58, 79),
            control_border: Color32::from_rgb(76, 91, 118),

            text_primary: Color32::from_rgb(236, 241, 248),
            text_secondary: Color32::from_rgb(168, 180, 200),
            text_muted: Color32::from_rgb(118, 131, 154),

            accent: Color32::from_rgb(56, 152, 255),
            accent_hover: Color32::from_rgb(86, 170, 255),
            accent_soft: Color32::from_rgb(29, 54, 88),
            accent_text: Color32::from_rgb(147, 197, 253),

            success: Color32::from_rgb(74, 222, 128),
            success_bg: Color32::from_rgb(20, 58, 39),
            warn: Color32::from_rgb(251, 191, 36),
            warn_bg: Color32::from_rgb(66, 48, 16),
            error: Color32::from_rgb(248, 113, 113),
            error_bg: Color32::from_rgb(69, 26, 31),
            info: Color32::from_rgb(56, 189, 248),
            info_bg: Color32::from_rgb(20, 52, 74),
        }
    }
}

fn build_visuals(dark: bool) -> Visuals {
    let p = Palette::for_mode(dark);
    let mut visuals = if dark { Visuals::dark() } else { Visuals::light() };

    visuals.panel_fill = p.canvas_bg;
    visuals.window_fill = p.card_bg;
    visuals.extreme_bg_color = p.input_bg;
    visuals.faint_bg_color = p.subtle_bg;
    visuals.override_text_color = Some(p.text_primary);
    visuals.hyperlink_color = p.accent;
    visuals.warn_fg_color = p.warn;
    visuals.error_fg_color = p.error;

    visuals.selection.bg_fill = p.accent_soft;
    visuals.selection.stroke = Stroke::new(1.5, p.accent);

    let r6 = CornerRadius::same(6);

    visuals.widgets.noninteractive.bg_fill = p.card_bg;
    visuals.widgets.noninteractive.weak_bg_fill = p.subtle_bg;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0, p.border);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, p.text_primary);
    visuals.widgets.noninteractive.corner_radius = r6;

    visuals.widgets.inactive.bg_fill = p.control_bg;
    visuals.widgets.inactive.weak_bg_fill = p.control_bg;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0, p.control_border);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.3, p.text_primary);
    visuals.widgets.inactive.corner_radius = r6;

    visuals.widgets.hovered.bg_fill = p.control_hover;
    visuals.widgets.hovered.weak_bg_fill = p.control_hover;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.2, p.accent);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.5, p.text_primary);
    visuals.widgets.hovered.corner_radius = r6;

    visuals.widgets.active.bg_fill = p.accent_soft;
    visuals.widgets.active.weak_bg_fill = p.accent_soft;
    visuals.widgets.active.bg_stroke = Stroke::new(1.5, p.accent);
    visuals.widgets.active.fg_stroke = Stroke::new(1.5, p.accent_text);
    visuals.widgets.active.corner_radius = r6;

    visuals.widgets.open.bg_fill = p.control_hover;
    visuals.widgets.open.weak_bg_fill = p.control_hover;
    visuals.widgets.open.bg_stroke = Stroke::new(1.2, p.accent);
    visuals.widgets.open.fg_stroke = Stroke::new(1.3, p.text_primary);
    visuals.widgets.open.corner_radius = r6;

    visuals.text_cursor.stroke = Stroke::new(1.5, p.accent);
    visuals
}

/// Applies Kururi's refined Light & Dark visuals into both `egui 0.38` theme slots and activates `dark`.
pub fn apply_kururi_theme(ctx: &egui::Context, dark: bool) {
    ctx.set_visuals_of(egui::Theme::Light, build_visuals(false));
    ctx.set_visuals_of(egui::Theme::Dark, build_visuals(true));
    ctx.set_theme(if dark {
        egui::Theme::Dark
    } else {
        egui::Theme::Light
    });

    ctx.all_styles_mut(|style| {
        style.spacing.item_spacing = Vec2::new(10.0, 8.0);
        style.spacing.button_padding = Vec2::new(12.0, 5.0);
        style.spacing.interact_size = Vec2::new(40.0, 26.0);
        style.spacing.slider_width = 180.0;
        style.spacing.combo_height = 240.0;

        style.text_styles.insert(
            TextStyle::Heading,
            FontId::new(18.0, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Body,
            FontId::new(13.5, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Button,
            FontId::new(13.5, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Small,
            FontId::new(12.0, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Monospace,
            FontId::new(12.5, FontFamily::Monospace),
        );
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn palettes_have_distinct_light_and_dark_surfaces() {
        let light = Palette::light();
        let dark = Palette::dark();
        assert_ne!(light.canvas_bg, dark.canvas_bg);
        assert_ne!(light.card_bg, dark.card_bg);
        assert_ne!(light.text_primary, dark.text_primary);
        assert_ne!(light.control_border, light.card_bg);
    }
}
