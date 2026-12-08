use std::path::Path;

use crate::panels::file_picker_row;
use crate::state::AppState;

pub fn show(ui: &mut egui::Ui, state: &mut AppState) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.checkbox(&mut state.camera_enabled, tr!("camera.enable"));
            ui.add_enabled_ui(state.camera_enabled, |ui| {
                ui.checkbox(&mut state.camera_only, tr!("camera.only"));

                if let Some(p) = file_picker_row(
                    ui,
                    tr!("camera.input"),
                    &mut state.camera_input_path,
                    tr!("btn.browse"),
                    tr!("flt.camera_vmd"),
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
                    tr!("camera.output"),
                    &mut state.camera_output_path,
                    tr!("btn.browse"),
                    tr!("flt.camera_vmd"),
                    &["vmd"],
                    true,
                );

                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr!("camera.aspect"));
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
                    ui.checkbox(&mut state.camera_limit_enabled, tr!("camera.limit_enable"));
                    ui.add_enabled(
                        state.camera_limit_enabled,
                        egui::Slider::new(&mut state.camera_limit_value, 1.0..=4.9)
                            .step_by(0.1)
                            .text(tr!("camera.limit")),
                    );
                });

                ui.checkbox(&mut state.camera_refine_vertical, tr!("camera.refine"));
            });
        });

        ui.add_space(10.0);

        // Per-character camera overrides
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(tr!("camera.per_char"));
            for (idx, ds) in state.datasets.iter_mut().enumerate() {
                ui.separator();
                ui.label(format!("{} #{}", tr!("sizing.character"), idx + 1));
                let _ = file_picker_row(
                    ui,
                    tr!("camera.src_model"),
                    &mut ds.camera_source_model_path,
                    tr!("btn.browse"),
                    tr!("flt.pmx_model"),
                    &["pmx"],
                    false,
                );
                if state.camera_only {
                    let _ = file_picker_row(
                        ui,
                        tr!("camera.target_motion"),
                        &mut ds.target_motion_path,
                        tr!("btn.browse"),
                        tr!("flt.target_vmd"),
                        &["vmd", "vpd"],
                        false,
                    );
                }
                ui.horizontal(|ui| {
                    ui.label(tr!("camera.offset_y"));
                    ui.add(egui::Slider::new(&mut ds.camera_offset_y, -5.0..=5.0).step_by(0.1));
                });
            }
        });
    });
}
