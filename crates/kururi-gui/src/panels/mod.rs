pub mod arm;
pub mod batch_tools;
pub mod camera;
pub mod morph_alias;
pub mod preview;
pub mod sizing;

use std::path::{Path, PathBuf};

use egui::{Align, Color32, CornerRadius, Frame, Layout, Margin, RichText, Stroke, Vec2};

use crate::theme::Palette;

/// Elevated, full-width card container with consistent rounding, border, and inner padding.
pub fn card(ui: &mut egui::Ui, p: &Palette, add_contents: impl FnOnce(&mut egui::Ui)) {
    card_min_height(ui, p, 0.0, add_contents);
}

/// Elevated, full-width card with an optional minimum height so paired 2-column cards align evenly.
pub fn card_min_height(
    ui: &mut egui::Ui,
    p: &Palette,
    min_height: f32,
    add_contents: impl FnOnce(&mut egui::Ui),
) {
    Frame::new()
        .fill(p.card_bg)
        .stroke(Stroke::new(1.0, p.border))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::symmetric(16, 14))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            if min_height > 0.0 {
                ui.set_min_height(min_height);
            }
            add_contents(ui);
        });
}

/// Subtle nested card for sub-sections (e.g. per-character camera tweaks or CSV sub-tools).
pub fn sub_card(ui: &mut egui::Ui, p: &Palette, add_contents: impl FnOnce(&mut egui::Ui)) {
    Frame::new()
        .fill(p.sub_card_bg)
        .stroke(Stroke::new(1.0, p.border))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(12, 10))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            add_contents(ui);
        });
}

/// Standardized card header with bold 15px title, optional right-aligned actions, and subtle divider.
pub fn card_header(
    ui: &mut egui::Ui,
    p: &Palette,
    title: &str,
    right_actions: impl FnOnce(&mut egui::Ui),
) {
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(title)
                .size(15.0)
                .strong()
                .color(p.text_primary),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), right_actions);
    });
    ui.add_space(4.0);
    ui.separator();
    ui.add_space(4.0);
}

/// Soft empty-state guidance callout box used whenever a list or preview has no items yet.
pub fn empty_state_box(ui: &mut egui::Ui, p: &Palette, message: &str) {
    Frame::new()
        .fill(p.sub_card_bg)
        .stroke(Stroke::new(1.0, p.border))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(14, 12))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.label(RichText::new(message).size(13.0).color(p.text_secondary));
        });
}

/// Prominent accent primary CTA button with legible disabled state styling.
pub fn primary_button(ui: &mut egui::Ui, p: &Palette, enabled: bool, label: &str) -> egui::Response {
    let text_col = if enabled {
        Color32::WHITE
    } else {
        p.text_muted
    };
    let btn = egui::Button::new(RichText::new(label).strong().color(text_col))
        .fill(if enabled { p.accent } else { p.control_bg })
        .stroke(Stroke::new(
            1.0,
            if enabled {
                p.accent_hover
            } else {
                p.border
            },
        ))
        .corner_radius(CornerRadius::same(6))
        .min_size(Vec2::new(0.0, 28.0));
    ui.add_enabled(enabled, btn)
}

/// Prominent destructive/cancel button.
pub fn danger_button(ui: &mut egui::Ui, p: &Palette, label: &str) -> egui::Response {
    let btn = egui::Button::new(RichText::new(label).strong().color(Color32::WHITE))
        .fill(p.error)
        .stroke(Stroke::new(1.0, p.error))
        .corner_radius(CornerRadius::same(6))
        .min_size(Vec2::new(0.0, 28.0));
    ui.add(btn)
}

/// Compact rounded pill badge for metrics, statuses, and log severity tags.
pub fn pill_badge(ui: &mut egui::Ui, text: &str, fg: Color32, bg: Color32) {
    Frame::new()
        .fill(bg)
        .corner_radius(CornerRadius::same(12))
        .inner_margin(Margin::symmetric(9, 3))
        .show(ui, |ui| {
            ui.label(RichText::new(text).size(12.0).color(fg));
        });
}

/// Responsive two-column layout: renders side-by-side at or above `breakpoint`, or stacked vertically when narrower.
pub fn responsive_two_columns(
    ui: &mut egui::Ui,
    breakpoint: f32,
    left: impl FnOnce(&mut egui::Ui),
    right: impl FnOnce(&mut egui::Ui),
) {
    if ui.available_width() >= breakpoint {
        ui.columns(2, |cols| {
            cols[0].vertical(left);
            cols[1].vertical(right);
        });
    } else {
        left(ui);
        ui.add_space(10.0);
        right(ui);
    }
}

/// Left-aligned reusable file-picker row with live file-existence indicator, placeholder hint, clear button, and OS dialog.
///
/// Returns `Some(path)` whenever the user picks a file via the dialog.
#[allow(clippy::too_many_arguments)]
pub fn file_picker_row(
    ui: &mut egui::Ui,
    p: &Palette,
    label: &str,
    path_str: &mut String,
    hint: &str,
    browse_label: &str,
    filter_name: &str,
    extensions: &[&str],
    is_save: bool,
) -> Option<PathBuf> {
    let mut picked = None;
    let trimmed = path_str.trim();
    let has_text = !trimmed.is_empty();
    let status_dot_color = if !has_text {
        p.border
    } else if is_save || Path::new(trimmed).exists() {
        p.success
    } else {
        p.error
    };

    const LABEL_COL_W: f32 = 160.0;
    const BROWSE_BTN_W: f32 = 96.0;
    const CLEAR_BTN_W: f32 = 26.0;

    ui.horizontal(|ui| {
        let gap = ui.spacing().item_spacing.x;

        // Strict fixed-width left-aligned label + status indicator dot
        ui.allocate_ui_with_layout(
            Vec2::new(LABEL_COL_W, 28.0),
            Layout::left_to_right(Align::Center),
            |ui| {
                ui.set_min_width(LABEL_COL_W);
                ui.set_max_width(LABEL_COL_W);
                let (dot_rect, _) = ui.allocate_exact_size(Vec2::splat(8.0), egui::Sense::hover());
                ui.painter()
                    .circle_filled(dot_rect.center(), 3.5, status_dot_color);
                ui.label(RichText::new(label).color(p.text_primary));
            },
        );

        let reserve = BROWSE_BTN_W + gap + if has_text { CLEAR_BTN_W + gap } else { 0.0 };
        let edit_width = (ui.available_width() - reserve).max(120.0);
        ui.add_sized(
            [edit_width, 28.0],
            egui::TextEdit::singleline(path_str)
                .hint_text(hint)
                .clip_text(true),
        );

        if has_text
            && ui
                .add_sized([CLEAR_BTN_W, 28.0], egui::Button::new("×"))
                .clicked()
        {
            path_str.clear();
        }

        if ui
            .add_sized([BROWSE_BTN_W, 28.0], egui::Button::new(browse_label))
            .clicked()
        {
            let dialog = rfd::FileDialog::new().add_filter(filter_name, extensions);
            let res = if is_save {
                dialog.save_file()
            } else {
                dialog.pick_file()
            };
            if let Some(chosen) = res {
                *path_str = chosen.to_string_lossy().into_owned();
                picked = Some(chosen);
            }
        }
    });
    picked
}
