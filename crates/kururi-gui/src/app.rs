use std::sync::mpsc::{self, Receiver, Sender};

use kururi_core::{CancellationToken, Locale, SizingJobConfig};

use crate::fonts::configure_cjk_fonts;
use crate::i18n_ui::ui_text;
use crate::panels;
use crate::state::{ActiveTab, AppState, LogLevel};
use crate::worker::{
    UiEvent, spawn_inspect_motion, spawn_inspect_pmx, spawn_sizing_job,
};

pub struct KururiApp {
    state: AppState,
    tx: Sender<UiEvent>,
    rx: Receiver<UiEvent>,
    cancel_token: CancellationToken,
}

impl KururiApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let mut state = AppState::default();
        if let Some(font_path) = configure_cjk_fonts(&cc.egui_ctx) {
            state.push_log(
                LogLevel::Info,
                format!("Loaded CJK system font: {}", font_path.display()),
            );
        } else {
            state.push_log(
                LogLevel::Warn,
                "No system CJK font detected; falling back to default Latin font.",
            );
        }
        apply_theme(&cc.egui_ctx, state.dark_mode);

        let (tx, rx) = mpsc::channel();
        Self {
            state,
            tx,
            rx,
            cancel_token: CancellationToken::new(),
        }
    }

    fn drain_events(&mut self) {
        while let Ok(ev) = self.rx.try_recv() {
            match ev {
                UiEvent::StageProgress {
                    message,
                    completed,
                    total,
                } => {
                    self.state.progress_frac = if total > 0 {
                        completed as f32 / total as f32
                    } else {
                        0.0
                    };
                    self.state.progress_message = message.clone();
                    self.state.push_log(LogLevel::Info, message);
                }
                UiEvent::Warning(w) => {
                    self.state.push_log(LogLevel::Warn, w);
                }
                UiEvent::SizingFinished(res) => {
                    self.state.is_busy = false;
                    match res {
                        Ok(rep) => {
                            self.state.progress_frac = 1.0;
                            self.state.push_log(
                                LogLevel::Success,
                                format!(
                                    "Sizing completed in {:.3}s ({} dataset(s))",
                                    rep.elapsed.as_secs_f64(),
                                    rep.datasets.len()
                                ),
                            );
                            for ds in &rep.datasets {
                                self.state.push_log(
                                    LogLevel::Info,
                                    format!(
                                        "  [#{}] -> {} (xz={:.4}, y={:.4}, bones={}, avoid={})",
                                        ds.index + 1,
                                        ds.output_path.display(),
                                        ds.ratios.xz_ratio,
                                        ds.ratios.y_ratio,
                                        ds.bone_frames_out,
                                        ds.avoidance.frames_adjusted
                                    ),
                                );
                            }
                            if let Some(cam) = &rep.camera {
                                self.state.push_log(
                                    LogLevel::Info,
                                    format!(
                                        "  Camera: {} keyframes ({} static copied, {} refined)",
                                        cam.keyframes_processed,
                                        cam.copied_static_frames,
                                        cam.refined_framing_frames
                                    ),
                                );
                            }
                        }
                        Err(err) => {
                            self.state.push_log(LogLevel::Error, format!("Sizing failed: {err}"));
                        }
                    }
                }
                UiEvent::BatchJobProgress { index, status } => {
                    if let Some(item) = self.state.batch_queue.get_mut(index) {
                        item.status = status;
                    }
                }
                UiEvent::BatchFinished { succeeded, failed } => {
                    self.state.is_busy = false;
                    self.state.progress_frac = 1.0;
                    self.state.push_log(
                        if failed == 0 {
                            LogLevel::Success
                        } else {
                            LogLevel::Warn
                        },
                        format!("Batch finished: {succeeded} succeeded, {failed} failed."),
                    );
                }
                UiEvent::ModelInspected {
                    dataset_idx,
                    is_target,
                    result,
                } => match result {
                    Ok(meta) => {
                        let role = if is_target { "Target" } else { "Source" };
                        self.state.push_log(
                            LogLevel::Info,
                            format!(
                                "[#{}] Loaded {role} PMX: {} (H={:.2}, Leg={:.2}, RBs={}, Morphs={})",
                                dataset_idx + 1,
                                meta.name,
                                meta.proportions.total_height,
                                meta.proportions.leg_length,
                                meta.static_rigidbodies.len(),
                                meta.morph_names.len()
                            ),
                        );
                        if let Some(ds) = self.state.datasets.get_mut(dataset_idx) {
                            if is_target {
                                ds.target_meta = Some(meta);
                            } else {
                                ds.source_meta = Some(meta);
                            }
                        }
                    }
                    Err(e) => self.state.push_log(LogLevel::Error, format!("PMX inspect error: {e}")),
                },
                UiEvent::MotionInspected {
                    dataset_idx,
                    result,
                } => match result {
                    Ok(meta) => {
                        self.state.push_log(
                            LogLevel::Info,
                            format!(
                                "[#{}] Loaded motion: {} ({} bone keys, {} morph keys, last F{})",
                                dataset_idx + 1,
                                meta.model_name,
                                meta.bone_frames,
                                meta.morph_frames,
                                meta.last_frame
                            ),
                        );
                        if let Some(ds) = self.state.datasets.get_mut(dataset_idx) {
                            ds.motion_meta = Some(meta);
                        }
                    }
                    Err(e) => {
                        self.state
                            .push_log(LogLevel::Error, format!("Motion inspect error: {e}"));
                    }
                },
                UiEvent::PreviewLoaded(res) => {
                    self.state.is_busy = false;
                    match res {
                        Ok(bundle) => {
                            self.state.preview_frame =
                                self.state.preview_frame.min(bundle.max_frame);
                            self.state.push_log(
                                LogLevel::Success,
                                format!("3D preview ready (0..={} frames).", bundle.max_frame),
                            );
                            self.state.preview_bundle = Some(*bundle);
                        }
                        Err(e) => self
                            .state
                            .push_log(LogLevel::Error, format!("Preview build failed: {e}")),
                    }
                }
                UiEvent::ToolFinished(res) => {
                    self.state.is_busy = false;
                    match res {
                        Ok(msg) => self.state.push_log(LogLevel::Success, msg),
                        Err(err) => self.state.push_log(LogLevel::Error, err),
                    }
                }
            }
        }
    }

    fn handle_dropped_files(&mut self, ctx: &egui::Context) {
        let dropped = ctx.input(|i| i.raw.dropped_files.clone());
        if dropped.is_empty() {
            return;
        }
        let ds_idx = self.state.selected_dataset.min(self.state.datasets.len() - 1);
        for file in dropped {
            let path = file.path().to_path_buf();
            if path.as_os_str().is_empty() {
                continue;
            }
            let ext = path
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            let path_str = path.to_string_lossy().into_owned();
            match ext.as_str() {
                "vmd" | "vpd" => {
                    if self.state.active_tab == ActiveTab::Camera {
                        self.state.camera_enabled = true;
                        self.state.camera_input_path = path_str;
                        if self.state.camera_output_path.trim().is_empty() {
                            let stem = path
                                .file_stem()
                                .and_then(|s| s.to_str())
                                .unwrap_or("camera");
                            let out = path.with_file_name(format!("{stem}_sized.vmd"));
                            self.state.camera_output_path = out.to_string_lossy().into_owned();
                        }
                    } else {
                        let ds = &mut self.state.datasets[ds_idx];
                        ds.motion_path = path_str;
                        ds.autofill_output();
                        spawn_inspect_motion(ds_idx, path, self.tx.clone(), ctx.clone());
                    }
                }
                "pmx" => {
                    let ds = &mut self.state.datasets[ds_idx];
                    let is_target = !ds.source_model_path.trim().is_empty();
                    if is_target {
                        ds.target_model_path = path_str;
                    } else {
                        ds.source_model_path = path_str;
                    }
                    spawn_inspect_pmx(ds_idx, is_target, path, self.tx.clone(), ctx.clone());
                }
                "toml" | "json" => match SizingJobConfig::from_file(&path) {
                    Ok(cfg) => {
                        self.state.apply_job_config(cfg);
                        panels::sizing::trigger_inspect_all(&self.state, &self.tx, ctx);
                        self.state.push_log(
                            LogLevel::Success,
                            format!("Loaded preset: {}", path.display()),
                        );
                    }
                    Err(e) => self.state.push_log(LogLevel::Error, e.to_string()),
                },
                _ => {}
            }
        }
    }
}

fn apply_theme(ctx: &egui::Context, dark: bool) {
    if dark {
        ctx.set_visuals(egui::Visuals::dark());
    } else {
        ctx.set_visuals(egui::Visuals::light());
    }
}

impl eframe::App for KururiApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.drain_events();
        self.handle_dropped_files(&ctx);

        let t = ui_text(self.state.locale);

        // Top Navigation & Actions Bar
        egui::Panel::top("top_bar").show(ui, |ui| {
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.heading("Kururi").on_hover_text(t.app_title);
                ui.separator();

                let tabs = [
                    (ActiveTab::Sizing, t.tab_sizing),
                    (ActiveTab::Arm, t.tab_arm),
                    (ActiveTab::MorphAlias, t.tab_morph_alias),
                    (ActiveTab::Camera, t.tab_camera),
                    (ActiveTab::Preview, t.tab_preview),
                    (ActiveTab::BatchTools, t.tab_batch_tools),
                ];
                for (tab, label) in tabs {
                    if ui.selectable_label(self.state.active_tab == tab, label).clicked() {
                        self.state.active_tab = tab;
                    }
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    // Theme toggle
                    let theme_lbl = if self.state.dark_mode {
                        t.btn_theme_light
                    } else {
                        t.btn_theme_dark
                    };
                    if ui.button(theme_lbl).clicked() {
                        self.state.dark_mode = !self.state.dark_mode;
                        apply_theme(&ctx, self.state.dark_mode);
                    }

                    // Language switcher
                    egui::ComboBox::from_id_salt("lang_combo")
                        .selected_text(match self.state.locale {
                            Locale::ZhCn => "中文",
                            Locale::JaJp => "日本語",
                            Locale::EnUs => "English",
                        })
                        .width(78.0)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.state.locale, Locale::ZhCn, "中文");
                            ui.selectable_value(&mut self.state.locale, Locale::JaJp, "日本語");
                            ui.selectable_value(&mut self.state.locale, Locale::EnUs, "English");
                        });

                    // Save / Load Preset
                    if ui.button(t.btn_save_preset).clicked() {
                        match self.state.to_job_config() {
                            Ok(cfg) => {
                                if let Some(p) = rfd::FileDialog::new()
                                    .add_filter("TOML Preset", &["toml"])
                                    .add_filter("JSON Preset", &["json"])
                                    .save_file()
                                {
                                    let is_json = p
                                        .extension()
                                        .and_then(|s| s.to_str())
                                        .is_some_and(|e| e.eq_ignore_ascii_case("json"));
                                    let serialized = if is_json {
                                        serde_json::to_string_pretty(&cfg).map_err(|e| e.to_string())
                                    } else {
                                        toml::to_string_pretty(&cfg).map_err(|e| e.to_string())
                                    };
                                    match serialized
                                        .and_then(|s| std::fs::write(&p, s).map_err(|e| e.to_string()))
                                    {
                                        Ok(()) => self.state.push_log(
                                            LogLevel::Success,
                                            format!("Saved preset -> {}", p.display()),
                                        ),
                                        Err(e) => self.state.push_log(LogLevel::Error, e),
                                    }
                                }
                            }
                            Err(e) => self.state.push_log(LogLevel::Error, e),
                        }
                    }

                    if ui.button(t.btn_load_preset).clicked()
                        && let Some(p) = rfd::FileDialog::new()
                            .add_filter("Kururi Preset", &["toml", "json"])
                            .pick_file()
                    {
                        match SizingJobConfig::from_file(&p) {
                            Ok(cfg) => {
                                self.state.apply_job_config(cfg);
                                panels::sizing::trigger_inspect_all(&self.state, &self.tx, &ctx);
                                self.state.push_log(
                                    LogLevel::Success,
                                    format!("Loaded preset: {}", p.display()),
                                );
                            }
                            Err(e) => self.state.push_log(LogLevel::Error, e.to_string()),
                        }
                    }
                });
            });
            ui.add_space(4.0);
        });

        // Persistent Bottom Action Bar + Collapsible Log Drawer
        egui::Panel::bottom("bottom_bar")
            .resizable(true)
            .min_size(if self.state.show_logs { 150.0 } else { 44.0 })
            .show(ui, |ui| {
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(!self.state.is_busy, egui::Button::new(t.btn_run_sizing))
                        .clicked()
                    {
                        match self.state.to_job_config() {
                            Ok(cfg) => {
                                self.cancel_token = CancellationToken::new();
                                self.state.is_busy = true;
                                self.state.progress_frac = 0.0;
                                self.state.progress_message = "Starting...".into();
                                spawn_sizing_job(
                                    cfg,
                                    self.cancel_token.clone(),
                                    self.tx.clone(),
                                    ctx.clone(),
                                );
                            }
                            Err(e) => self.state.push_log(LogLevel::Error, e),
                        }
                    }

                    if self.state.is_busy && ui.button(t.btn_cancel).clicked() {
                        self.cancel_token.cancel();
                        self.state
                            .push_log(LogLevel::Warn, "Cancellation requested...");
                    }

                    if ui
                        .add_enabled(!self.state.is_busy, egui::Button::new(t.btn_inspect_all))
                        .clicked()
                    {
                        panels::sizing::trigger_inspect_all(&self.state, &self.tx, &ctx);
                    }

                    ui.add(
                        egui::ProgressBar::new(self.state.progress_frac)
                            .text(&self.state.progress_message)
                            .desired_width((ui.available_width() - 180.0).max(120.0)),
                    );

                    if ui.small_button(t.btn_toggle_log).clicked() {
                        self.state.show_logs = !self.state.show_logs;
                    }
                    if ui.small_button(t.btn_clear_log).clicked() {
                        self.state.logs.clear();
                    }
                });

                if self.state.show_logs {
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .id_salt("log_drawer")
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            for entry in &self.state.logs {
                                let col = match entry.level {
                                    LogLevel::Info => ui.visuals().text_color(),
                                    LogLevel::Warn => egui::Color32::from_rgb(240, 190, 80),
                                    LogLevel::Error => egui::Color32::from_rgb(245, 95, 95),
                                    LogLevel::Success => egui::Color32::from_rgb(80, 215, 145),
                                };
                                ui.colored_label(col, &entry.text);
                            }
                        });
                }
            });

        // Active Tab Main Content
        egui::CentralPanel::default().show(ui, |ui| match self.state.active_tab {
            ActiveTab::Sizing => panels::sizing::show(ui, &ctx, &mut self.state, &t, &self.tx),
            ActiveTab::Arm => panels::arm::show(ui, &mut self.state, &t),
            ActiveTab::MorphAlias => panels::morph_alias::show(ui, &mut self.state, &t),
            ActiveTab::Camera => panels::camera::show(ui, &mut self.state, &t),
            ActiveTab::Preview => panels::preview::show(ui, &ctx, &mut self.state, &t, &self.tx),
            ActiveTab::BatchTools => panels::batch_tools::show(
                ui,
                &ctx,
                &mut self.state,
                &t,
                &self.tx,
                &mut self.cancel_token,
            ),
        });
    }
}
