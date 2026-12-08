use std::path::PathBuf;
use std::sync::mpsc::Sender;

use egui::RichText;

use crate::panels::{
    card_header, card_min_height, empty_state_box, responsive_two_columns, sub_card,
};
use crate::state::AppState;
use crate::theme::Palette;
use crate::worker::{UiEvent, spawn_inspect_pmx};

pub fn show(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    state: &mut AppState,
    p: &Palette,
    tx: &Sender<UiEvent>,
) {
    let ds_idx = state.selected_dataset.min(state.datasets.len() - 1);

    egui::ScrollArea::vertical().show(ui, |ui| {
        responsive_two_columns(
            ui,
            820.0,
            |ui| {
                // Left Card: Per-character Rigid Body Collision Avoidance
                card_min_height(ui, p, 300.0, |ui| {
                    let header_title = format!(
                        "{} ({} #{})",
                        tr!("arm.avoidance_section"),
                        tr!("sizing.character"),
                        ds_idx + 1
                    );
                    card_header(ui, p, &header_title, |ui| {
                        for idx in (0..state.datasets.len()).rev() {
                            if ui
                                .selectable_label(
                                    state.selected_dataset == idx,
                                    format!("#{}", idx + 1),
                                )
                                .clicked()
                            {
                                state.selected_dataset = idx;
                            }
                        }
                    });

                    let ds = &mut state.datasets[ds_idx];
                    ui.checkbox(&mut ds.avoidance.enabled, tr!("arm.avoidance_enable"));
                    ui.add_space(4.0);
                    ui.add_enabled_ui(ds.avoidance.enabled, |ui| {
                        ui.checkbox(&mut ds.avoidance.auto_head, tr!("arm.avoidance_auto_head"));
                        ui.add_space(4.0);
                        egui::Grid::new("avoid_grid")
                            .num_columns(2)
                            .spacing([14.0, 8.0])
                            .show(ui, |ui| {
                                ui.label(tr!("arm.avoidance_margin"));
                                ui.add(
                                    egui::Slider::new(&mut ds.avoidance.margin_scale, 0.85..=1.50)
                                        .step_by(0.01),
                                );
                                ui.end_row();
                            });

                        ui.add_space(10.0);
                        ui.label(
                            RichText::new(tr!("arm.avoidance_rbs"))
                                .strong()
                                .color(p.text_secondary),
                        );
                        ui.add_space(4.0);

                        if let Some(meta) = &ds.target_meta {
                            if meta.static_rigidbodies.is_empty() {
                                empty_state_box(ui, p, tr!("arm.no_static_rbs"));
                            } else {
                                sub_card(ui, p, |ui| {
                                    egui::ScrollArea::vertical()
                                        .id_salt("rb_scroll")
                                        .max_height(200.0)
                                        .show(ui, |ui| {
                                            ui.horizontal_wrapped(|ui| {
                                                for rb_name in &meta.static_rigidbodies {
                                                    let mut selected = ds
                                                        .avoidance
                                                        .target_rigidbodies
                                                        .iter()
                                                        .any(|r| r == rb_name);
                                                    if ui.checkbox(&mut selected, rb_name).changed()
                                                    {
                                                        if selected {
                                                            ds.avoidance
                                                                .target_rigidbodies
                                                                .push(rb_name.clone());
                                                        } else {
                                                            ds.avoidance
                                                                .target_rigidbodies
                                                                .retain(|r| r != rb_name);
                                                        }
                                                    }
                                                }
                                            });
                                        });
                                });
                            }
                        } else {
                            empty_state_box(ui, p, tr!("arm.load_target_pmx_hint"));
                        }
                    });
                    if ds.target_meta.is_none() && !ds.target_model_path.trim().is_empty() {
                        ui.add_space(6.0);
                        if ui.button(tr!("arm.btn_check_now")).clicked() {
                            spawn_inspect_pmx(
                                ds_idx,
                                true,
                                PathBuf::from(ds.target_model_path.trim()),
                                tx.clone(),
                                ctx.clone(),
                            );
                        }
                    }
                });
            },
            |ui| {
                // Right Card: Shared Cross-Character Arm Alignment
                card_min_height(ui, p, 300.0, |ui| {
                    card_header(ui, p, tr!("arm.alignment_section"), |_| {});
                    ui.checkbox(&mut state.arm_alignment.enabled, tr!("arm.alignment_enable"));
                    ui.add_space(4.0);
                    ui.add_enabled_ui(state.arm_alignment.enabled, |ui| {
                        egui::Grid::new("align_checks")
                            .num_columns(2)
                            .spacing([20.0, 8.0])
                            .show(ui, |ui| {
                                ui.checkbox(
                                    &mut state.arm_alignment.wrist,
                                    tr!("arm.align_wrist"),
                                );
                                ui.checkbox(
                                    &mut state.arm_alignment.finger,
                                    tr!("arm.align_finger"),
                                );
                                ui.end_row();
                                ui.checkbox(
                                    &mut state.arm_alignment.floor,
                                    tr!("arm.align_floor"),
                                );
                                ui.checkbox(
                                    &mut state.arm_alignment.allow_shoulder_ik,
                                    tr!("arm.allow_shoulder_ik"),
                                );
                                ui.end_row();
                            });

                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(6.0);

                        egui::Grid::new("align_sliders")
                            .num_columns(2)
                            .spacing([14.0, 8.0])
                            .show(ui, |ui| {
                                ui.label(tr!("arm.wrist_dist"));
                                ui.add(
                                    egui::Slider::new(
                                        &mut state.arm_alignment.wrist_distance,
                                        0.3..=6.0,
                                    )
                                    .step_by(0.1),
                                );
                                ui.end_row();

                                ui.label(tr!("arm.finger_dist"));
                                ui.add(
                                    egui::Slider::new(
                                        &mut state.arm_alignment.finger_distance,
                                        0.3..=5.0,
                                    )
                                    .step_by(0.1),
                                );
                                ui.end_row();

                                ui.label(tr!("arm.floor_dist"));
                                ui.add(
                                    egui::Slider::new(
                                        &mut state.arm_alignment.floor_distance,
                                        0.3..=5.0,
                                    )
                                    .step_by(0.1),
                                );
                                ui.end_row();

                                ui.label(tr!("arm.blend_window"));
                                ui.add(
                                    egui::Slider::new(
                                        &mut state.arm_alignment.blend_window,
                                        0.05..=1.0,
                                    )
                                    .step_by(0.05),
                                );
                                ui.end_row();
                            });
                    });
                });
            },
        );
    });
}
