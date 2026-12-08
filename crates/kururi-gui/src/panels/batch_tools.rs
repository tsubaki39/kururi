use std::path::PathBuf;
use std::sync::mpsc::Sender;

use kururi_core::{BatchConfig, CancellationToken};

use crate::i18n_ui::UiText;
use crate::panels::file_picker_row;
use crate::state::{AppState, BatchQueueItem, LogLevel};
use crate::worker::{UiEvent, spawn_batch_jobs, spawn_csv_to_vmd, spawn_vmd_to_csv};

pub fn show(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    state: &mut AppState,
    t: &UiText,
    tx: &Sender<UiEvent>,
    cancel_slot: &mut CancellationToken,
) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        // Batch Queue Section
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(t.lbl_batch_section);
            ui.horizontal_wrapped(|ui| {
                if ui.button(t.lbl_batch_add_current).clicked() {
                    match state.to_job_config() {
                        Ok(cfg) => {
                            let label = cfg
                                .datasets
                                .first()
                                .and_then(|d| d.motion.file_name())
                                .map(|n| n.to_string_lossy().into_owned())
                                .unwrap_or_else(|| format!("Job #{}", state.batch_queue.len() + 1));
                            state.batch_queue.push(BatchQueueItem {
                                label,
                                config: cfg,
                                status: "Pending".into(),
                            });
                        }
                        Err(e) => state.push_log(LogLevel::Error, e),
                    }
                }
                if ui.button(t.lbl_batch_load).clicked()
                    && let Some(p) = rfd::FileDialog::new()
                        .add_filter("Kururi Batch", &["toml", "json"])
                        .pick_file()
                {
                    match BatchConfig::from_file(&p) {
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
                                        .unwrap_or_else(|| format!("Job #{}", i + 1));
                                    BatchQueueItem {
                                        label,
                                        config: cfg,
                                        status: "Pending".into(),
                                    }
                                })
                                .collect();
                            state.push_log(
                                LogLevel::Info,
                                format!("Loaded {} batch jobs from {}", state.batch_queue.len(), p.display()),
                            );
                        }
                        Err(e) => state.push_log(LogLevel::Error, e.to_string()),
                    }
                }
                if ui.button(t.lbl_batch_save).clicked()
                    && let Some(p) = rfd::FileDialog::new()
                        .add_filter("TOML", &["toml"])
                        .add_filter("JSON", &["json"])
                        .save_file()
                {
                    let batch = state.to_batch_config();
                    let ext = p
                        .extension()
                        .and_then(|s| s.to_str())
                        .unwrap_or("toml")
                        .to_ascii_lowercase();
                    let serialized = if ext == "json" {
                        serde_json::to_string_pretty(&batch).map_err(|e| e.to_string())
                    } else {
                        toml::to_string_pretty(&batch).map_err(|e| e.to_string())
                    };
                    match serialized.and_then(|s| std::fs::write(&p, s).map_err(|e| e.to_string())) {
                        Ok(()) => state.push_log(
                            LogLevel::Success,
                            format!("Saved batch config -> {}", p.display()),
                        ),
                        Err(e) => state.push_log(LogLevel::Error, e),
                    }
                }
                if ui
                    .add_enabled(
                        !state.is_busy && !state.batch_queue.is_empty(),
                        egui::Button::new(t.lbl_batch_run),
                    )
                    .clicked()
                {
                    let jobs = state
                        .batch_queue
                        .iter()
                        .map(|j| j.config.clone())
                        .collect();
                    *cancel_slot = CancellationToken::new();
                    state.is_busy = true;
                    state.progress_frac = 0.0;
                    state.progress_message = "Running batch queue...".into();
                    spawn_batch_jobs(jobs, cancel_slot.clone(), tx.clone(), ctx.clone());
                }
            });

            ui.add_space(6.0);
            let mut rm_idx = None;
            for (i, item) in state.batch_queue.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!(
                        "#{} {} ({} dataset(s)) — [{}]",
                        i + 1,
                        item.label,
                        item.config.datasets.len(),
                        item.status
                    ));
                    if !state.is_busy && ui.small_button("X").clicked() {
                        rm_idx = Some(i);
                    }
                });
            }
            if let Some(i) = rm_idx {
                state.batch_queue.remove(i);
            }
        });

        ui.add_space(10.0);

        // VMD <-> CSV Converter Tools
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(t.lbl_csv_section);

            ui.label(t.lbl_vmd_to_csv);
            if let Some(p) = file_picker_row(
                ui,
                "Input VMD",
                &mut state.csv_vmd_input,
                t.btn_browse,
                "VMD Motion",
                &["vmd", "vpd"],
                false,
            ) && state.csv_out_dir.trim().is_empty()
                && let Some(parent) = p.parent()
            {
                state.csv_out_dir = parent.to_string_lossy().into_owned();
            }
            ui.horizontal(|ui| {
                ui.add_sized([165.0, 22.0], egui::Label::new("Output Dir"));
                let w = (ui.available_width() - 88.0).max(120.0);
                ui.add_sized([w, 22.0], egui::TextEdit::singleline(&mut state.csv_out_dir));
                if ui.button(t.btn_browse).clicked()
                    && let Some(dir) = rfd::FileDialog::new().pick_folder()
                {
                    state.csv_out_dir = dir.to_string_lossy().into_owned();
                }
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut state.csv_use_sjis, "Shift_JIS (CP932) encoding");
                if ui
                    .add_enabled(!state.is_busy, egui::Button::new(t.lbl_vmd_to_csv))
                    .clicked()
                {
                    if state.csv_vmd_input.trim().is_empty() || state.csv_out_dir.trim().is_empty()
                    {
                        state.push_log(LogLevel::Error, "Specify input VMD and output directory.");
                    } else {
                        state.is_busy = true;
                        spawn_vmd_to_csv(
                            PathBuf::from(state.csv_vmd_input.trim()),
                            PathBuf::from(state.csv_out_dir.trim()),
                            state.csv_use_sjis,
                            tx.clone(),
                            ctx.clone(),
                        );
                    }
                }
            });

            ui.separator();

            ui.label(t.lbl_csv_to_vmd);
            let _ = file_picker_row(
                ui,
                "Bone CSV (opt)",
                &mut state.csv_bone_in,
                t.btn_browse,
                "CSV",
                &["csv"],
                false,
            );
            let _ = file_picker_row(
                ui,
                "Morph CSV (opt)",
                &mut state.csv_morph_in,
                t.btn_browse,
                "CSV",
                &["csv"],
                false,
            );
            let _ = file_picker_row(
                ui,
                "Camera CSV (opt)",
                &mut state.csv_camera_in,
                t.btn_browse,
                "CSV",
                &["csv"],
                false,
            );
            let _ = file_picker_row(
                ui,
                "Output VMD",
                &mut state.csv_vmd_out,
                t.btn_browse,
                "VMD",
                &["vmd"],
                true,
            );
            if ui
                .add_enabled(!state.is_busy, egui::Button::new(t.lbl_csv_to_vmd))
                .clicked()
            {
                if state.csv_vmd_out.trim().is_empty() {
                    state.push_log(LogLevel::Error, "Specify output VMD file path.");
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
                        tx.clone(),
                        ctx.clone(),
                    );
                }
            }
        });
    });
}
