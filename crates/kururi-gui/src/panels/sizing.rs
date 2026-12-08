use std::path::PathBuf;
use std::sync::mpsc::Sender;

use kururi_core::StanceOptions;

use crate::i18n_ui::UiText;
use crate::panels::file_picker_row;
use crate::state::{AppState, DatasetUiState};
use crate::worker::{UiEvent, spawn_inspect_motion, spawn_inspect_pmx};

pub fn show(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    state: &mut AppState,
    t: &UiText,
    tx: &Sender<UiEvent>,
) {
    // Character selector strip
    ui.horizontal_wrapped(|ui| {
        for idx in 0..state.datasets.len() {
            let label = format!("{} #{}", t.lbl_character, idx + 1);
            if ui
                .selectable_label(state.selected_dataset == idx, label)
                .clicked()
            {
                state.selected_dataset = idx;
            }
        }
        if ui.button(t.btn_add_character).clicked() {
            state.datasets.push(DatasetUiState::default());
            state.selected_dataset = state.datasets.len() - 1;
        }
        if state.datasets.len() > 1 && ui.button(t.btn_remove).clicked() {
            state.datasets.remove(state.selected_dataset);
            state.selected_dataset = state.selected_dataset.min(state.datasets.len() - 1);
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.weak(t.lbl_drop_hint);
        });
    });

    ui.separator();

    let ds_idx = state.selected_dataset.min(state.datasets.len() - 1);
    egui::ScrollArea::vertical().show(ui, |ui| {
        // File paths card
        egui::Frame::group(ui.style()).show(ui, |ui| {
            let ds = &mut state.datasets[ds_idx];
            if let Some(p) = file_picker_row(
                ui,
                t.lbl_motion_file,
                &mut ds.motion_path,
                t.btn_browse,
                "MMD Motion",
                &["vmd", "vpd"],
                false,
            ) {
                ds.autofill_output();
                spawn_inspect_motion(ds_idx, p, tx.clone(), ctx.clone());
            }
            if let Some(p) = file_picker_row(
                ui,
                t.lbl_source_model,
                &mut ds.source_model_path,
                t.btn_browse,
                "PMX Model",
                &["pmx"],
                false,
            ) {
                spawn_inspect_pmx(ds_idx, false, p, tx.clone(), ctx.clone());
            }
            if let Some(p) = file_picker_row(
                ui,
                t.lbl_target_model,
                &mut ds.target_model_path,
                t.btn_browse,
                "PMX Model",
                &["pmx"],
                false,
            ) {
                spawn_inspect_pmx(ds_idx, true, p, tx.clone(), ctx.clone());
            }
            let _ = file_picker_row(
                ui,
                t.lbl_output_vmd,
                &mut ds.output_path,
                t.btn_browse,
                "VMD Motion",
                &["vmd"],
                true,
            );

            // Live inspected metadata summary badges
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                if let Some(mm) = &ds.motion_meta {
                    ui.colored_label(
                        egui::Color32::from_rgb(100, 180, 255),
                        format!(
                            "Motion: {} ({} bone keys, {} morph keys, last F{})",
                            mm.model_name, mm.bone_frames, mm.morph_frames, mm.last_frame
                        ),
                    );
                }
                if let Some(sm) = &ds.source_meta {
                    ui.colored_label(
                        egui::Color32::from_rgb(130, 210, 160),
                        format!(
                            "Src: {} (H={:.2}, Leg={:.2})",
                            sm.name, sm.proportions.total_height, sm.proportions.leg_length
                        ),
                    );
                }
                if let Some(tm) = &ds.target_meta {
                    let ratio_txt = ds
                        .source_meta
                        .as_ref()
                        .map(|sm| {
                            format!(
                                ", Ratio={:.3}x",
                                tm.proportions.leg_length / sm.proportions.leg_length.max(1e-4)
                            )
                        })
                        .unwrap_or_default();
                    ui.colored_label(
                        egui::Color32::from_rgb(240, 190, 110),
                        format!(
                            "Tgt: {} (H={:.2}, Leg={:.2}{ratio_txt}, ArmOK={})",
                            tm.name,
                            tm.proportions.total_height,
                            tm.proportions.leg_length,
                            tm.can_arm_sizing
                        ),
                    );
                }
            });
        });

        ui.add_space(8.0);

        // Stance options card
        egui::Frame::group(ui.style()).show(ui, |ui| {
            let ds = &mut state.datasets[ds_idx];
            ui.horizontal(|ui| {
                ui.strong(t.lbl_stance_section);
                if ui.small_button(t.lbl_stance_all).clicked() {
                    let keep_twist = ds.stance.twist_dispersion;
                    ds.stance = StanceOptions {
                        twist_dispersion: keep_twist,
                        ..StanceOptions::default()
                    };
                }
                if ui.small_button(t.lbl_stance_minimal).clicked() {
                    ds.stance = StanceOptions::minimal();
                }
            });
            ui.checkbox(&mut ds.stance.enabled, t.lbl_stance_enabled);
            ui.add_enabled_ui(ds.stance.enabled, |ui| {
                egui::Grid::new("stance_grid")
                    .num_columns(4)
                    .spacing([18.0, 4.0])
                    .show(ui, |ui| {
                        ui.checkbox(&mut ds.stance.center_xz, "Center XZ");
                        ui.checkbox(&mut ds.stance.upper_body, "Upper Body");
                        ui.checkbox(&mut ds.stance.lower_body, "Lower Body");
                        ui.checkbox(&mut ds.stance.leg_ik, "Leg IK");
                        ui.end_row();
                        ui.checkbox(&mut ds.stance.toe, "Toe");
                        ui.checkbox(&mut ds.stance.toe_ik, "Toe IK");
                        ui.checkbox(&mut ds.stance.shoulder, "Shoulder");
                        ui.checkbox(&mut ds.stance.center_y, "Center Y");
                        ui.end_row();
                    });
            });
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut ds.stance.arm_stance, "Arm Stance");
                ui.checkbox(&mut ds.stance.twist_dispersion, t.lbl_twist_dispersion);
                ui.checkbox(&mut ds.stance.skip_arm_structure_check, t.lbl_skip_arm_check);
            });
        });

        ui.add_space(8.0);

        // Global movement / legs / quality card
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(t.lbl_leg_section);
            ui.horizontal(|ui| {
                ui.label(t.lbl_move_ratio);
                ui.add(egui::Slider::new(&mut state.move_correction_ratio, 0.2..=2.5).step_by(0.01));
            });
            let ds = &mut state.datasets[ds_idx];
            ui.horizontal(|ui| {
                ui.label(format!("{} (#{})", t.lbl_leg_offset, ds_idx + 1));
                ui.add(egui::Slider::new(&mut ds.leg_offset, -3.0..=3.0).step_by(0.05));
            });

            ui.separator();
            ui.strong(t.lbl_quality_section);
            ui.horizontal_wrapped(|ui| {
                ui.label(t.lbl_threads);
                ui.add(egui::DragValue::new(&mut state.threads).range(0..=128));
                ui.label("IK Iter:");
                ui.add(egui::DragValue::new(&mut state.quality.ik_max_iterations).range(5..=60));
                ui.label("IK Damping:");
                ui.add(
                    egui::Slider::new(&mut state.quality.ik_damping, 0.2..=1.0).step_by(0.05),
                );
            });
        });
    });
}

/// Triggers asynchronous inspection for all populated paths across all datasets.
pub fn trigger_inspect_all(state: &AppState, tx: &Sender<UiEvent>, ctx: &egui::Context) {
    for (idx, ds) in state.datasets.iter().enumerate() {
        if !ds.motion_path.trim().is_empty() {
            spawn_inspect_motion(idx, PathBuf::from(ds.motion_path.trim()), tx.clone(), ctx.clone());
        }
        if !ds.source_model_path.trim().is_empty() {
            spawn_inspect_pmx(
                idx,
                false,
                PathBuf::from(ds.source_model_path.trim()),
                tx.clone(),
                ctx.clone(),
            );
        }
        if !ds.target_model_path.trim().is_empty() {
            spawn_inspect_pmx(
                idx,
                true,
                PathBuf::from(ds.target_model_path.trim()),
                tx.clone(),
                ctx.clone(),
            );
        }
    }
}
