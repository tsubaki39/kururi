use std::path::PathBuf;
use std::sync::mpsc::Sender;

use egui::{Align, Layout, RichText, Vec2};
use kururi_core::{BatchConfig, CancellationToken};

use crate::panels::{
    card, card_header, empty_state_box, file_picker_row, primary_button, sub_card,
};
use crate::state::{AppState, BatchJobStatus, BatchQueueItem, LogLevel};
use crate::theme::Palette;
use crate::worker::{UiEvent, spawn_batch_jobs, spawn_csv_to_vmd, spawn_vmd_to_csv};

pub fn show(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    state: &mut AppState,
    p: &Palette,
    tx: &Sender<UiEvent>,
    cancel_slot: &mut CancellationToken,
) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        // Card 1: Full-width Batch Queue Section
        card(ui, p, |ui| {
            card_header(ui, p, tr!("batch.section"), |ui| {
                if primary_button(
                    ui,
                    p,
                    !state.is_busy && !state.batch_queue.is_empty(),
                    tr!("batch.run"),
                )
                .clicked()
                {
                    let jobs = state.batch_queue.iter().map(|j| j.config.clone()).collect();
                    *cancel_slot = CancellationToken::new();
                    state.is_busy = true;
                    state.progress_frac = 0.0;
                    state.progress_message = tr!("msg.running_batch").into();
                    spawn_batch_jobs(
                        jobs,
                        state.locale,
                        cancel_slot.clone(),
                        tx.clone(),
                        ctx.clone(),
                    );
                }

                if ui.button(tr!("batch.save")).clicked()
                    && let Some(path) = rfd::FileDialog::new()
                        .add_filter(tr!("flt.preset_toml"), &["toml"])
                        .add_filter(tr!("flt.preset_json"), &["json"])
                        .save_file()
                {
                    let batch = state.to_batch_config();
                    let ext = path
                        .extension()
                        .and_then(|s| s.to_str())
                        .unwrap_or("toml")
                        .to_ascii_lowercase();
                    let serialized = if ext == "json" {
                        serde_json::to_string_pretty(&batch).map_err(|e| e.to_string())
                    } else {
                        toml::to_string_pretty(&batch).map_err(|e| e.to_string())
                    };
                    match serialized
                        .and_then(|s| std::fs::write(&path, s).map_err(|e| e.to_string()))
                    {
                        Ok(()) => state.push_log(
                            LogLevel::Success,
                            tr!("log.batch_saved", path = path.display()),
                        ),
                        Err(e) => {
                            state.show_logs = true;
                            state.push_log(LogLevel::Error, e);
                        }
                    }
                }

                if ui.button(tr!("batch.load")).clicked()
                    && let Some(path) = rfd::FileDialog::new()
                        .add_filter(tr!("flt.batch"), &["toml", "json"])
                        .pick_file()
                {
                    match BatchConfig::from_file(&path) {
                        Ok(batch) => {
                            state.batch_queue = batch
                                .jobs
                                .into_iter()
                                .enumerate()
                                .map(|(i, cfg)| {
                                    let label = cfg
                                        .datasets
                                        .first()
                                        .and_then(|d| d.motion.file_name())
                                        .map(|n| n.to_string_lossy().into_owned())
                                        .unwrap_or_else(|| {
                                            format!("{} #{}", tr!("batch.job"), i + 1)
                                        });
                                    BatchQueueItem {
                                        label,
                                        config: cfg,
                                        status: BatchJobStatus::Pending,
                                    }
                                })
                                .collect();
                            state.push_log(
                                LogLevel::Info,
                                tr!(
                                    "log.batch_loaded",
                                    count = state.batch_queue.len(),
                                    path = path.display()
                                ),
                            );
                        }
                        Err(e) => {
                            let loc = state.locale;
                            state.show_logs = true;
                            state.push_log(LogLevel::Error, e.localized(loc));
                        }
                    }
                }

                if ui.button(tr!("batch.add_current")).clicked() {
                    match state.to_job_config() {
                        Ok(cfg) => {
                            let label = cfg
                                .datasets
                                .first()
                                .and_then(|d| d.motion.file_name())
                                .map(|n| n.to_string_lossy().into_owned())
                                .unwrap_or_else(|| {
                                    format!(
                                        "{} #{}",
                                        tr!("batch.job"),
                                        state.batch_queue.len() + 1
                                    )
                                });
                            state.batch_queue.push(BatchQueueItem {
                                label,
                                config: cfg,
                                status: BatchJobStatus::Pending,
                            });
                        }
                        Err(e) => {
                            state.show_logs = true;
                            state.push_log(LogLevel::Error, e);
                        }
                    }
                }
            });

            if state.batch_queue.is_empty() {
                empty_state_box(ui, p, tr!("batch.empty_hint"));
            } else {
                let mut rm_idx = None;
                let loc = state.locale;
                for (i, item) in state.batch_queue.iter().enumerate() {
                    if i > 0 {
                        ui.add_space(4.0);
                    }
                    sub_card(ui, p, |ui| {
                        ui.horizontal(|ui| {
                            let status = item.status.display_localized(loc);
                            ui.label(tr!(
                                "batch.item_row",
                                no = i + 1,
                                label = item.label,
                                count = item.config.datasets.len(),
                                status = status
                            ));
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                if !state.is_busy
                                    && ui.add_sized([26.0, 24.0], egui::Button::new("×")).clicked()
                                {
                                    rm_idx = Some(i);
                                }
                            });
                        });
                    });
                }
                if let Some(i) = rm_idx {
                    state.batch_queue.remove(i);
                }
            }
        });

        ui.add_space(12.0);

        // Card 2: Full-width VMD <-> CSV Converter Tools with two clearly separated sub-cards
        card(ui, p, |ui| {
            card_header(ui, p, tr!("csv.section"), |_| {});

            // Sub-card A: VMD -> CSV
            sub_card(ui, p, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(tr!("csv.vmd_to_csv"))
                            .strong()
                            .color(p.text_primary),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if primary_button(ui, p, !state.is_busy, tr!("csv.vmd_to_csv")).clicked() {
                            if state.csv_vmd_input.trim().is_empty()
                                || state.csv_out_dir.trim().is_empty()
                            {
                                state.show_logs = true;
                                state.push_log(
                                    LogLevel::Error,
                                    tr!("err.csv_input_out_dir_required"),
                                );
                            } else {
                                state.is_busy = true;
                                spawn_vmd_to_csv(
                                    PathBuf::from(state.csv_vmd_input.trim()),
                                    PathBuf::from(state.csv_out_dir.trim()),
                                    state.csv_use_sjis,
                                    state.locale,
                                    tx.clone(),
                                    ctx.clone(),
                                );
                            }
                        }
                        ui.checkbox(&mut state.csv_use_sjis, tr!("csv.use_sjis"));
                    });
                });
                ui.add_space(6.0);

                if let Some(path) = file_picker_row(
                    ui,
                    p,
                    tr!("csv.input_vmd"),
                    &mut state.csv_vmd_input,
                    tr!("sizing.hint_motion"),
                    tr!("btn.browse"),
                    tr!("flt.vmd_motion"),
                    &["vmd", "vpd"],
                    false,
                ) && state.csv_out_dir.trim().is_empty()
                    && let Some(parent) = path.parent()
                {
                    state.csv_out_dir = parent.to_string_lossy().into_owned();
                }

                // Folder picker row aligned identically with file_picker_row
                const LABEL_COL_W: f32 = 160.0;
                const BROWSE_BTN_W: f32 = 96.0;
                const CLEAR_BTN_W: f32 = 26.0;
                let dir_trimmed = state.csv_out_dir.trim();
                let dir_has = !dir_trimmed.is_empty();
                let dir_dot = if !dir_has { p.border } else { p.success };
                ui.horizontal(|ui| {
                    let gap = ui.spacing().item_spacing.x;
                    ui.allocate_ui_with_layout(
                        Vec2::new(LABEL_COL_W, 28.0),
                        Layout::left_to_right(Align::Center),
                        |ui| {
                            ui.set_min_width(LABEL_COL_W);
                            ui.set_max_width(LABEL_COL_W);
                            let (dot_r, _) =
                                ui.allocate_exact_size(Vec2::splat(8.0), egui::Sense::hover());
                            ui.painter().circle_filled(dot_r.center(), 3.5, dir_dot);
                            ui.label(RichText::new(tr!("csv.output_dir")).color(p.text_primary));
                        },
                    );
                    let reserve = BROWSE_BTN_W + gap + if dir_has { CLEAR_BTN_W + gap } else { 0.0 };
                    let w = (ui.available_width() - reserve).max(120.0);
                    ui.add_sized(
                        [w, 28.0],
                        egui::TextEdit::singleline(&mut state.csv_out_dir)
                            .hint_text(tr!("csv.hint_out_dir"))
                            .clip_text(true),
                    );
                    if dir_has
                        && ui
                            .add_sized([CLEAR_BTN_W, 28.0], egui::Button::new("×"))
                            .clicked()
                    {
                        state.csv_out_dir.clear();
                    }
                    if ui
                        .add_sized([BROWSE_BTN_W, 28.0], egui::Button::new(tr!("btn.browse")))
                        .clicked()
                        && let Some(dir) = rfd::FileDialog::new().pick_folder()
                    {
                        state.csv_out_dir = dir.to_string_lossy().into_owned();
                    }
                });
            });

            ui.add_space(10.0);

            // Sub-card B: CSV -> VMD
            sub_card(ui, p, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(tr!("csv.csv_to_vmd"))
                            .strong()
                            .color(p.text_primary),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if primary_button(ui, p, !state.is_busy, tr!("csv.csv_to_vmd")).clicked() {
                            if state.csv_vmd_out.trim().is_empty() {
                                state.show_logs = true;
                                state.push_log(LogLevel::Error, tr!("err.csv_output_vmd_required"));
                            } else {
                                let opt = |s: &str| {
                                    let tr = s.trim();
                                    if tr.is_empty() {
                                        None
                                    } else {
                                        Some(PathBuf::from(tr))
                                    }
                                };
                                state.is_busy = true;
                                spawn_csv_to_vmd(
                                    opt(&state.csv_bone_in),
                                    opt(&state.csv_morph_in),
                                    opt(&state.csv_camera_in),
                                    PathBuf::from(state.csv_vmd_out.trim()),
                                    state.locale,
                                    tx.clone(),
                                    ctx.clone(),
                                );
                            }
                        }
                    });
                });
                ui.add_space(6.0);

                let _ = file_picker_row(
                    ui,
                    p,
                    tr!("csv.bone_opt"),
                    &mut state.csv_bone_in,
                    tr!("csv.hint_optional"),
                    tr!("btn.browse"),
                    tr!("flt.csv"),
                    &["csv"],
                    false,
                );
                let _ = file_picker_row(
                    ui,
                    p,
                    tr!("csv.morph_opt"),
                    &mut state.csv_morph_in,
                    tr!("csv.hint_optional"),
                    tr!("btn.browse"),
                    tr!("flt.csv"),
                    &["csv"],
                    false,
                );
                let _ = file_picker_row(
                    ui,
                    p,
                    tr!("csv.camera_opt"),
                    &mut state.csv_camera_in,
                    tr!("csv.hint_optional"),
                    tr!("btn.browse"),
                    tr!("flt.csv"),
                    &["csv"],
                    false,
                );
                let _ = file_picker_row(
                    ui,
                    p,
                    tr!("csv.output_vmd"),
                    &mut state.csv_vmd_out,
                    tr!("sizing.hint_output"),
                    tr!("btn.browse"),
                    tr!("flt.vmd_motion"),
                    &["vmd"],
                    true,
                );
            });
        });
    });
}
