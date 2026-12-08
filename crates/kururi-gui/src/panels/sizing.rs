use std::path::PathBuf;
use std::sync::mpsc::Sender;

use egui::{Align, Layout, RichText};
use kururi_core::StanceOptions;

use crate::panels::{
    card, card_header, card_min_height, file_picker_row, pill_badge, responsive_two_columns,
};
use crate::state::{AppState, DatasetUiState};
use crate::theme::Palette;
use crate::worker::{UiEvent, spawn_inspect_motion, spawn_inspect_pmx};

pub fn show(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    state: &mut AppState,
    p: &Palette,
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
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(RichText::new(tr!("drop_hint")).size(12.0).color(p.text_muted));
        });
    });

    ui.add_space(8.0);

    let ds_idx = state.selected_dataset.min(state.datasets.len() - 1);
    egui::ScrollArea::vertical().show(ui, |ui| {
        // Card 1: Full-width Input & Output Files
        card(ui, p, |ui| {
            card_header(ui, p, tr!("sizing.files_section"), |_| {});
            let ds = &mut state.datasets[ds_idx];
            if let Some(path) = file_picker_row(
                ui,
                p,
                tr!("sizing.motion_file"),
                &mut ds.motion_path,
                tr!("sizing.hint_motion"),
                tr!("btn.browse"),
                tr!("flt.mmd_motion"),
                &["vmd", "vpd"],
                false,
            ) {
                ds.autofill_output();
                spawn_inspect_motion(ds_idx, path, state.locale, tx.clone(), ctx.clone());
            }
            if let Some(path) = file_picker_row(
                ui,
                p,
                tr!("sizing.source_model"),
                &mut ds.source_model_path,
                tr!("sizing.hint_pmx"),
                tr!("btn.browse"),
                tr!("flt.pmx_model"),
                &["pmx"],
                false,
            ) {
                spawn_inspect_pmx(ds_idx, false, path, tx.clone(), ctx.clone());
            }
            if let Some(path) = file_picker_row(
                ui,
                p,
                tr!("sizing.target_model"),
                &mut ds.target_model_path,
                tr!("sizing.hint_pmx"),
                tr!("btn.browse"),
                tr!("flt.pmx_model"),
                &["pmx"],
                false,
            ) {
                spawn_inspect_pmx(ds_idx, true, path, tx.clone(), ctx.clone());
            }
            let _ = file_picker_row(
                ui,
                p,
                tr!("sizing.output_vmd"),
                &mut ds.output_path,
                tr!("sizing.hint_output"),
                tr!("btn.browse"),
                tr!("flt.vmd_motion"),
                &["vmd"],
                true,
            );

            // Keep inspected metadata badges strictly in sync with current path text
            ds.sync_metadata_with_paths();

            // Live inspected metadata summary badges
            if ds.motion_meta.is_some() || ds.source_meta.is_some() || ds.target_meta.is_some() {
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    if let Some(mm) = &ds.motion_meta {
                        pill_badge(
                            ui,
                            tr!(
                                "sizing.badge_motion",
                                name = mm.model_name,
                                bones = mm.bone_frames,
                                morphs = mm.morph_frames,
                                last = mm.last_frame
                            ),
                            p.info,
                            p.info_bg,
                        );
                    }
                    if let Some(sm) = &ds.source_meta {
                        pill_badge(
                            ui,
                            tr!(
                                "sizing.badge_source",
                                name = sm.name,
                                h = format!("{:.2}", sm.proportions.total_height),
                                leg = format!("{:.2}", sm.proportions.leg_length)
                            ),
                            p.success,
                            p.success_bg,
                        );
                    }
                    if let Some(tm) = &ds.target_meta {
                        let ratio_txt = ds
                            .source_meta
                            .as_ref()
                            .map(|sm| {
                                let r =
                                    tm.proportions.leg_length / sm.proportions.leg_length.max(1e-4);
                                rust_i18n::t!("sizing.badge_ratio", ratio = format!("{r:.3}"))
                                    .into_owned()
                            })
                            .unwrap_or_default();
                        let arm_ok = if tm.can_arm_sizing {
                            tr!("yes")
                        } else {
                            tr!("no")
                        };
                        pill_badge(
                            ui,
                            tr!(
                                "sizing.badge_target",
                                name = tm.name,
                                h = format!("{:.2}", tm.proportions.total_height),
                                leg = format!("{:.2}", tm.proportions.leg_length),
                                ratio = ratio_txt,
                                arm_ok = arm_ok
                            ),
                            p.warn,
                            p.warn_bg,
                        );
                    }
                });
            }
        });

        ui.add_space(12.0);

        // Responsive 2-column bottom cards: Stance (left) + Movement/Quality (right)
        let ds = &mut state.datasets[ds_idx];
        let stance = &mut ds.stance;
        let leg_offset = &mut ds.leg_offset;
        let move_ratio = &mut state.move_correction_ratio;
        let threads = &mut state.threads;
        let quality = &mut state.quality;

        responsive_two_columns(
            ui,
            820.0,
            |ui| {
                card_min_height(ui, p, 274.0, |ui| {
                    card_header(ui, p, tr!("stance.section"), |ui| {
                        if ui.small_button(tr!("stance.minimal")).clicked() {
                            *stance = StanceOptions::minimal();
                        }
                        if ui.small_button(tr!("stance.all")).clicked() {
                            let keep_twist = stance.twist_dispersion;
                            *stance = StanceOptions {
                                twist_dispersion: keep_twist,
                                ..StanceOptions::default()
                            };
                        }
                    });
                    ui.checkbox(&mut stance.enabled, tr!("stance.enabled"));
                    ui.add_space(4.0);
                    ui.add_enabled_ui(stance.enabled, |ui| {
                        egui::Grid::new("stance_grid")
                            .num_columns(4)
                            .spacing([18.0, 8.0])
                            .show(ui, |ui| {
                                ui.checkbox(&mut stance.center_xz, tr!("stance.center_xz"));
                                ui.checkbox(&mut stance.upper_body, tr!("stance.upper_body"));
                                ui.checkbox(&mut stance.lower_body, tr!("stance.lower_body"));
                                ui.checkbox(&mut stance.leg_ik, tr!("stance.leg_ik"));
                                ui.end_row();
                                ui.checkbox(&mut stance.toe, tr!("stance.toe"));
                                ui.checkbox(&mut stance.toe_ik, tr!("stance.toe_ik"));
                                ui.checkbox(&mut stance.shoulder, tr!("stance.shoulder"));
                                ui.checkbox(&mut stance.center_y, tr!("stance.center_y"));
                                ui.end_row();
                            });
                    });
                    ui.add_space(6.0);
                    ui.separator();
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut stance.arm_stance, tr!("stance.arm_stance"));
                        ui.add_space(12.0);
                        ui.checkbox(
                            &mut stance.twist_dispersion,
                            tr!("stance.twist_dispersion"),
                        );
                    });
                    ui.checkbox(
                        &mut stance.skip_arm_structure_check,
                        tr!("stance.skip_arm_check"),
                    );
                });
            },
            |ui| {
                card_min_height(ui, p, 274.0, |ui| {
                    card_header(ui, p, tr!("sizing.leg_section"), |_| {});
                    egui::Grid::new("leg_move_grid")
                        .num_columns(2)
                        .spacing([14.0, 8.0])
                        .show(ui, |ui| {
                            ui.label(tr!("sizing.move_ratio"));
                            ui.add(egui::Slider::new(move_ratio, 0.2..=2.5).step_by(0.01));
                            ui.end_row();

                            ui.label(format!("{} (#{})", tr!("sizing.leg_offset"), ds_idx + 1));
                            ui.add(egui::Slider::new(leg_offset, -3.0..=3.0).step_by(0.05));
                            ui.end_row();
                        });

                    ui.add_space(10.0);
                    card_header(ui, p, tr!("sizing.quality_section"), |_| {});
                    egui::Grid::new("quality_grid")
                        .num_columns(2)
                        .spacing([14.0, 8.0])
                        .show(ui, |ui| {
                            ui.label(tr!("sizing.threads"));
                            ui.add(egui::DragValue::new(threads).range(0..=128));
                            ui.end_row();

                            ui.label(tr!("sizing.ik_iterations"));
                            ui.add(
                                egui::DragValue::new(&mut quality.ik_max_iterations).range(5..=60),
                            );
                            ui.end_row();

                            ui.label(tr!("sizing.ik_damping"));
                            ui.add(
                                egui::Slider::new(&mut quality.ik_damping, 0.2..=1.0).step_by(0.05),
                            );
                            ui.end_row();
                        });
                });
            },
        );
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
