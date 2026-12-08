pub mod arm;
pub mod batch_tools;
pub mod camera;
pub mod morph_alias;
pub mod preview;
pub mod sizing;

use std::path::PathBuf;

/// Reusable file-picker row with text input and native OS dialog trigger.
///
/// Returns `Some(path)` whenever the user picks a file via the dialog.
pub fn file_picker_row(
    ui: &mut egui::Ui,
    label: &str,
    path_str: &mut String,
    browse_label: &str,
    filter_name: &str,
    extensions: &[&str],
    is_save: bool,
) -> Option<PathBuf> {
    let mut picked = None;
    ui.horizontal(|ui| {
        ui.add_sized([165.0, 22.0], egui::Label::new(label));
        let edit_width = (ui.available_width() - 88.0).max(120.0);
        ui.add_sized(
            [edit_width, 22.0],
            egui::TextEdit::singleline(path_str).clip_text(true),
        );
        if ui.button(browse_label).clicked() {
            let dialog = rfd::FileDialog::new().add_filter(filter_name, extensions);
            let res = if is_save {
                dialog.save_file()
            } else {
                dialog.pick_file()
            };
            if let Some(p) = res {
                *path_str = p.to_string_lossy().into_owned();
                picked = Some(p);
            }
        }
    });
    picked
}
