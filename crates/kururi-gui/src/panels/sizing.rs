use std::path::PathBuf;
use std::sync::mpsc::Sender;

use kururi_core::StanceOptions;

use crate::panels::file_picker_row;
use crate::state::{AppState, DatasetUiState};
use crate::worker::{UiEvent, spawn_inspect_motion, spawn_inspect_pmx};

pub fn show(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    state: &mut AppState,
    tx: &Sender<UiEvent>,
) {
    // Character selector strip
    ui.horizontal_wrapped(|ui| {
        for idx in 0..state.datasets.len() {
            let label = format!("{} #{}", tr!("sizing.character"), idx + 1);
            if ui
                .selectable_label(state.selected_dataset == idx, label)
                .clicked()
            {
                state.selected_dataset = idx;
            }
        }
        if ui.button(tr!("btn.add_character")).clicked() {
            state.datasets.push(DatasetUiState::default());
            state.selected_dataset = state.datasets.len() - 1;
        }
        if state.datasets.len() > 1 && ui.button(tr!("btn.remove")).clicked() {
            state.datasets.remove(state.selected_dataset);
            state.selected_dataset = state.selected_dataset.min(state.datasets.len() - 1);
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.weak(tr!("drop_hint"));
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
                tr!("sizing.motion_file"),
                &mut ds.motion_path,
                tr!("btn.browse"),
                tr!("flt.mmd_motion"),
                &["vmd", "vpd"],
                false,
            ) {
                ds.autofill_output();
                spawn_inspect_motion(ds_idx, p, state.locale, tx.clone(), ctx.clone());
            }
            if let Some(p) = file_picker_row(
                ui,
                tr!("sizing.source_model"),
                &mut ds.source_model_path,
                tr!("btn.browse"),
                tr!("flt.pmx_model"),
                &["pmx"],
                false,
            ) {
                spawn_inspect_pmx(ds_idx, false, p, tx.clone(), ctx.clone());
            }
            if let Some(p) = file_picker_row(
                ui,
                tr!("sizing.target_model"),
                &mut ds.target_model_path,
                tr!("btn.browse"),
                tr!("flt.pmx_model"),
                &["pmx"],
                false,
            ) {
                spawn_inspect_pmx(ds_idx, true, p, tx.clone(), ctx.clone());
            }
            let _ = file_picker_row(
                ui,
                tr!("sizing.output_vmd"),
                &mut ds.output_path,
                tr!("btn.browse"),
                tr!("flt.vmd_motion"),
                &["vmd"],
                true,
            );

            // Live inspected metadata summary badges
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                if let Some(mm) = &ds.motion_meta {
                    ui.colored_label(
                        egui::Color32::from_rgb(100, 180, 255),
                        tr!(
                            "sizing.badge_motion",
                            name = mm.model_name,
                            bones = mm.bone_frames,
                            morphs = mm.morph_frames,
                            last = mm.last_frame
                        ),
                    );
                }
                if let Some(sm) = &ds.source_meta {
                    ui.colored_label(
                        egui::Color32::from_rgb(130, 210, 160),
                        tr!(
                            "sizing.badge_source",
                            name = sm.name,
                            h = format!("{:.2}", sm.proportions.total_height),
                            leg = format!("{:.2}", sm.proportions.leg_length)
                        ),
                    );
                }
                if let Some(tm) = &ds.target_meta {
                    let ratio_txt = ds
                        .source_meta
                        .as_ref()
                        .map(|sm| {
                            let r = tm.proportions.leg_length / sm.proportions.leg_length.max(1e-4);
                            rust_i18n::t!("sizing.badge_ratio", ratio = format!("{r:.3}"))
                                .into_owned()
                        })
                        .unwrap_or_default();
                    let arm_ok = if tm.can_arm_sizing {
                        tr!("yes")
                    } else {
                        tr!("no")
                    };
                    ui.colored_label(
                        egui::Color32::from_rgb(240, 190, 110),
                        tr!(
                            "sizing.badge_target",
                            name = tm.name,
                            h = format!("{:.2}", tm.proportions.total_height),
                            leg = format!("{:.2}", tm.proportions.leg_length),
                            ratio = ratio_txt,
                            arm_ok = arm_ok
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
                ui.strong(tr!("stance.section"));
                if ui.small_button(tr!("stance.all")).clicked() {
                    let keep_twist = ds.stance.twist_dispersion;
                    ds.stance = StanceOptions {
                        twist_dispersion: keep_twist,
                        ..StanceOptions::default()
                    };
                }
                if ui.small_button(tr!("stance.minimal")).clicked() {
                    ds.stance = StanceOptions::minimal();
                }
            });
            ui.checkbox(&mut ds.stance.enabled, tr!("stance.enabled"));
            ui.add_enabled_ui(ds.stance.enabled, |ui| {
                egui::Grid::new("stance_grid")
                    .num_columns(4)
                    .spacing([18.0, 4.0])
                    .show(ui, |ui| {
                        ui.checkbox(&mut ds.stance.center_xz, tr!("stance.center_xz"));
                        ui.checkbox(&mut ds.stance.upper_body, tr!("stance.upper_body"));
                        ui.checkbox(&mut ds.stance.lower_body, tr!("stance.lower_body"));
                        ui.checkbox(&mut ds.stance.leg_ik, tr!("stance.leg_ik"));
                        ui.end_row();
                        ui.checkbox(&mut ds.stance.toe, tr!("stance.toe"));
                        ui.checkbox(&mut ds.stance.toe_ik, tr!("stance.toe_ik"));
                        ui.checkbox(&mut ds.stance.shoulder, tr!("stance.shoulder"));
                        ui.checkbox(&mut ds.stance.center_y, tr!("stance.center_y"));
                        ui.end_row();
                    });
            });
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut ds.stance.arm_stance, tr!("stance.arm_stance"));
                ui.checkbox(
                    &mut ds.stance.twist_dispersion,
                    tr!("stance.twist_dispersion"),
                );
                ui.checkbox(
                    &mut ds.stance.skip_arm_structure_check,
                    tr!("stance.skip_arm_check"),
                );
            });
        });

        ui.add_space(8.0);

        // Global movement / legs / quality card
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(tr!("sizing.leg_section"));
            ui.horizontal(|ui| {
                ui.label(tr!("sizing.move_ratio"));
                ui.add(
                    egui::Slider::new(&mut state.move_correction_ratio, 0.2..=2.5).step_by(0.01),
                );
            });
            let ds = &mut state.datasets[ds_idx];
            ui.horizontal(|ui| {
                ui.label(format!("{} (#{})", tr!("sizing.leg_offset"), ds_idx + 1));
                ui.add(egui::Slider::new(&mut ds.leg_offset, -3.0..=3.0).step_by(0.05));
            });

            ui.separator();
            ui.strong(tr!("sizing.quality_section"));
            ui.horizontal_wrapped(|ui| {
                ui.label(tr!("sizing.threads"));
                ui.add(egui::DragValue::new(&mut state.threads).range(0..=128));
                ui.label(tr!("sizing.ik_iterations"));
                ui.add(egui::DragValue::new(&mut state.quality.ik_max_iterations).range(5..=60));
                ui.label(tr!("sizing.ik_damping"));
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
            spawn_inspect_motion(
                idx,
                PathBuf::from(ds.motion_path.trim()),
                state.locale,
                tx.clone(),
                ctx.clone(),
            );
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
