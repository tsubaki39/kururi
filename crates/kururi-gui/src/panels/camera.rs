use std::path::Path;

use crate::i18n_ui::UiText;
use crate::panels::file_picker_row;
use crate::state::AppState;

pub fn show(ui: &mut egui::Ui, state: &mut AppState, t: &UiText) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.checkbox(&mut state.camera_enabled, t.lbl_camera_enable);
            ui.add_enabled_ui(state.camera_enabled, |ui| {
                ui.checkbox(&mut state.camera_only, t.lbl_camera_only);

                if let Some(p) = file_picker_row(
                    ui,
                    t.lbl_camera_input,
                    &mut state.camera_input_path,
                    t.btn_browse,
                    "Camera VMD",
                    &["vmd"],
                    false,
                ) && state.camera_output_path.trim().is_empty()
                {
                    let stem = p.file_stem().and_then(|s| s.to_str()).unwrap_or("camera");
                    let out = Path::new(&p).with_file_name(format!("{stem}_sized.vmd"));
                    state.camera_output_path = out.to_string_lossy().into_owned();
                }

                let _ = file_picker_row(
                    ui,
                    t.lbl_camera_output,
                    &mut state.camera_output_path,
                    t.btn_browse,
                    "Camera VMD",
                    &["vmd"],
                    true,
                );

                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(t.lbl_camera_aspect);
                    if ui
                        .selectable_label((state.camera_aspect_ratio - 16.0 / 9.0).abs() < 0.01, "16:9")
                        .clicked()
                    {
                        state.camera_aspect_ratio = 16.0 / 9.0;
                    }
                    if ui
                        .selectable_label((state.camera_aspect_ratio - 9.0 / 16.0).abs() < 0.01, "9:16")
                        .clicked()
                    {
                        state.camera_aspect_ratio = 9.0 / 16.0;
                    }
                    if ui
                        .selectable_label((state.camera_aspect_ratio - 4.0 / 3.0).abs() < 0.01, "4:3")
                        .clicked()
                    {
                        state.camera_aspect_ratio = 4.0 / 3.0;
                    }
                    ui.add(
                        egui::DragValue::new(&mut state.camera_aspect_ratio)
                            .speed(0.01)
                            .range(0.3..=4.0),
                    );
                });

                ui.horizontal(|ui| {
                    ui.checkbox(&mut state.camera_limit_enabled, t.lbl_camera_limit_enable);
                    ui.add_enabled(
                        state.camera_limit_enabled,
                        egui::Slider::new(&mut state.camera_limit_value, 1.0..=4.9)
                            .step_by(0.1)
                            .text(t.lbl_camera_limit),
                    );
                });

                ui.checkbox(&mut state.camera_refine_vertical, t.lbl_camera_refine);
            });
        });

        ui.add_space(10.0);

        // Per-character camera overrides
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(t.lbl_camera_per_char);
            for (idx, ds) in state.datasets.iter_mut().enumerate() {
                ui.separator();
                ui.label(format!("{} #{}", t.lbl_character, idx + 1));
                let _ = file_picker_row(
                    ui,
                    t.lbl_camera_src_model,
                    &mut ds.camera_source_model_path,
                    t.btn_browse,
                    "PMX Model",
                    &["pmx"],
                    false,
                );
                if state.camera_only {
                    let _ = file_picker_row(
                        ui,
                        t.lbl_camera_target_motion,
                        &mut ds.target_motion_path,
                        t.btn_browse,
                        "Target VMD",
                        &["vmd", "vpd"],
                        false,
                    );
                }
                ui.horizontal(|ui| {
                    ui.label(t.lbl_camera_offset_y);
                    ui.add(egui::Slider::new(&mut ds.camera_offset_y, -5.0..=5.0).step_by(0.1));
                });
            }
        });
    });
}
