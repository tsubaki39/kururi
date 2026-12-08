use std::path::Path;

use egui::RichText;

use crate::panels::{card, card_header, file_picker_row, sub_card};
use crate::state::AppState;
use crate::theme::Palette;

pub fn show(ui: &mut egui::Ui, state: &mut AppState, p: &Palette) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        // Card 1: Global Camera Settings
        card(ui, p, |ui| {
            card_header(ui, p, tr!("camera.global_section"), |_| {});
            ui.checkbox(&mut state.camera_enabled, tr!("camera.enable"));
            ui.add_space(4.0);

            ui.add_enabled_ui(state.camera_enabled, |ui| {
                ui.checkbox(&mut state.camera_only, tr!("camera.only"));
                ui.add_space(4.0);

                if let Some(path) = file_picker_row(
                    ui,
                    p,
                    tr!("camera.input"),
                    &mut state.camera_input_path,
                    tr!("camera.hint_input"),
                    tr!("btn.browse"),
                    tr!("flt.camera_vmd"),
                    &["vmd"],
                    false,
                ) && state.camera_output_path.trim().is_empty()
                {
                    let stem = path
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .unwrap_or("camera");
                    let out = Path::new(&path).with_file_name(format!("{stem}_sized.vmd"));
                    state.camera_output_path = out.to_string_lossy().into_owned();
                }

                let _ = file_picker_row(
                    ui,
                    p,
                    tr!("camera.output"),
                    &mut state.camera_output_path,
                    tr!("sizing.hint_output"),
                    tr!("btn.browse"),
                    tr!("flt.camera_vmd"),
                    &["vmd"],
                    true,
                );

                ui.add_space(8.0);
                egui::Grid::new("camera_opts_grid")
                    .num_columns(2)
                    .spacing([14.0, 8.0])
                    .show(ui, |ui| {
                        ui.label(tr!("camera.aspect"));
                        ui.horizontal_wrapped(|ui| {
                            if ui
                                .selectable_label(
                                    (state.camera_aspect_ratio - 16.0 / 9.0).abs() < 0.01,
                                    "16:9",
                                )
                                .clicked()
                            {
                                state.camera_aspect_ratio = 16.0 / 9.0;
                            }
                            if ui
                                .selectable_label(
                                    (state.camera_aspect_ratio - 9.0 / 16.0).abs() < 0.01,
                                    "9:16",
                                )
                                .clicked()
                            {
                                state.camera_aspect_ratio = 9.0 / 16.0;
                            }
                            if ui
                                .selectable_label(
                                    (state.camera_aspect_ratio - 4.0 / 3.0).abs() < 0.01,
                                    "4:3",
                                )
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
                        ui.end_row();

                        ui.checkbox(&mut state.camera_limit_enabled, tr!("camera.limit_enable"));
                        ui.add_enabled(
                            state.camera_limit_enabled,
                            egui::Slider::new(&mut state.camera_limit_value, 1.0..=4.9)
                                .step_by(0.1)
                                .text(tr!("camera.limit")),
                        );
                        ui.end_row();
                    });

                ui.add_space(4.0);
                ui.checkbox(&mut state.camera_refine_vertical, tr!("camera.refine"));
            });
        });

        ui.add_space(12.0);

        // Card 2: Per-character camera overrides
        card(ui, p, |ui| {
            card_header(ui, p, tr!("camera.per_char"), |_| {});
            ui.add_enabled_ui(state.camera_enabled, |ui| {
                for (idx, ds) in state.datasets.iter_mut().enumerate() {
                    if idx > 0 {
                        ui.add_space(8.0);
                    }
                    sub_card(ui, p, |ui| {
                        ui.label(
                            RichText::new(format!("{} #{}", tr!("sizing.character"), idx + 1))
                                .strong()
                                .color(p.text_primary),
                        );
                        ui.add_space(4.0);
                        let _ = file_picker_row(
                            ui,
                            p,
                            tr!("camera.src_model"),
                            &mut ds.camera_source_model_path,
                            tr!("camera.hint_optional"),
                            tr!("btn.browse"),
                            tr!("flt.pmx_model"),
                            &["pmx"],
                            false,
                        );
                        if state.camera_only {
                            let _ = file_picker_row(
                                ui,
                                p,
                                tr!("camera.target_motion"),
                                &mut ds.target_motion_path,
                                tr!("camera.hint_optional"),
                                tr!("btn.browse"),
                                tr!("flt.target_vmd"),
                                &["vmd", "vpd"],
                                false,
                            );
                        }
                        ui.horizontal(|ui| {
                            ui.label(tr!("camera.offset_y"));
                            ui.add(
                                egui::Slider::new(&mut ds.camera_offset_y, -5.0..=5.0)
                                    .step_by(0.1),
                            );
                        });
                    });
                }
            });
        });
    });
}
