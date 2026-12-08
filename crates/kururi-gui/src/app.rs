use std::sync::mpsc::{self, Receiver, Sender};

use kururi_core::{CancellationToken, Locale, SizingJobConfig};

use crate::fonts::configure_cjk_fonts;
use crate::panels;
use crate::state::{ActiveTab, AppState, LogLevel};
use crate::worker::{UiEvent, spawn_inspect_motion, spawn_inspect_pmx, spawn_sizing_job};

pub struct KururiApp {
    state: AppState,
    synced_locale: Locale,
    tx: Sender<UiEvent>,
    rx: Receiver<UiEvent>,
    cancel_token: CancellationToken,
}

impl KururiApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let mut state = AppState::default();
        let locale = state.locale;
        rust_i18n::set_locale(locale.code());
        if let Some(font_path) = configure_cjk_fonts(&cc.egui_ctx) {
            state.push_log(
                LogLevel::Info,
                tr!("msg.loaded_cjk_font", path = font_path.display()),
            );
        } else {
            state.push_log(LogLevel::Warn, tr!("msg.no_cjk_font"));
        }
        apply_theme(&cc.egui_ctx, state.dark_mode);

        let (tx, rx) = mpsc::channel();
        Self {
            state,
            synced_locale: locale,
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
                UiEvent::Warning(w) => self.state.push_log(LogLevel::Warn, w),
                UiEvent::SizingFinished(res) => {
                    self.state.is_busy = false;
                    match res {
                        Ok(rep) => {
                            self.state.progress_frac = 1.0;
                            self.state.push_log(
                                LogLevel::Success,
                                tr!(
                                    "log.sizing_done",
                                    secs = format!("{:.3}", rep.elapsed.as_secs_f64()),
                                    count = rep.datasets.len()
                                ),
                            );
                            for ds in &rep.datasets {
                                self.state.push_log(
                                    LogLevel::Info,
                                    tr!(
                                        "log.dataset_done",
                                        no = ds.index + 1,
                                        out = ds.output_path.display(),
                                        xz = format!("{:.4}", ds.ratios.xz_ratio),
                                        y = format!("{:.4}", ds.ratios.y_ratio),
                                        bones = ds.bone_frames_out,
                                        avoid = ds.avoidance.frames_adjusted
                                    ),
                                );
                            }
                            if let Some(cam) = &rep.camera {
                                self.state.push_log(
                                    LogLevel::Info,
                                    tr!(
                                        "log.camera_done",
                                        keys = cam.keyframes_processed,
                                        copied = cam.copied_static_frames,
                                        refined = cam.refined_framing_frames
                                    ),
                                );
                            }
                        }
                        Err(err) => self
                            .state
                            .push_log(LogLevel::Error, tr!("log.sizing_failed", err = err)),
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
                        tr!("log.batch_done", ok = succeeded, fail = failed),
                    );
                }
                UiEvent::ModelInspected {
                    dataset_idx,
                    is_target,
                    result,
                } => match result {
                    Ok(meta) => {
                        let role = if is_target {
                            tr!("log.role_target")
                        } else {
                            tr!("log.role_source")
                        };
                        self.state.push_log(
                            LogLevel::Info,
                            tr!(
                                "log.model_inspected",
                                no = dataset_idx + 1,
                                role = role,
                                name = meta.name,
                                h = format!("{:.2}", meta.proportions.total_height),
                                leg = format!("{:.2}", meta.proportions.leg_length),
                                rbs = meta.static_rigidbodies.len(),
                                morphs = meta.morph_names.len()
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
                    Err(e) => self
                        .state
                        .push_log(LogLevel::Error, tr!("log.pmx_inspect_err", err = e)),
                },
                UiEvent::MotionInspected {
                    dataset_idx,
                    result,
                } => match result {
                    Ok(meta) => {
                        self.state.push_log(
                            LogLevel::Info,
                            tr!(
                                "log.motion_inspected",
                                no = dataset_idx + 1,
                                name = meta.model_name,
                                bones = meta.bone_frames,
                                morphs = meta.morph_frames,
                                last = meta.last_frame
                            ),
                        );
                        if let Some(ds) = self.state.datasets.get_mut(dataset_idx) {
                            ds.motion_meta = Some(meta);
                        }
                    }
                    Err(e) => self
                        .state
                        .push_log(LogLevel::Error, tr!("log.motion_inspect_err", err = e)),
                },
                UiEvent::PreviewLoaded(res) => {
                    self.state.is_busy = false;
                    match res {
                        Ok(bundle) => {
                            self.state.preview_frame =
                                self.state.preview_frame.min(bundle.max_frame);
                            self.state.push_log(
                                LogLevel::Success,
                                tr!("log.preview_ready", max_frame = bundle.max_frame),
                            );
                            self.state.preview_bundle = Some(*bundle);
                        }
                        Err(e) => self
                            .state
                            .push_log(LogLevel::Error, tr!("log.preview_failed", err = e)),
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
                        spawn_inspect_motion(
                            ds_idx,
                            path,
                            self.state.locale,
                            self.tx.clone(),
                            ctx.clone(),
                        );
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
                        rust_i18n::set_locale(self.state.locale.code());
                        panels::sizing::trigger_inspect_all(&self.state, &self.tx, ctx);
                        self.state.push_log(
                            LogLevel::Success,
                            tr!("log.preset_loaded", path = path.display()),
                        );
                    }
                    Err(e) => {
                        let loc = self.state.locale;
                        self.state.push_log(LogLevel::Error, e.localized(loc));
                    }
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

        if self.synced_locale != self.state.locale {
            rust_i18n::set_locale(self.state.locale.code());
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(tr!("app_title").to_owned()));
            self.synced_locale = self.state.locale;
        }

        // Top Navigation & Actions Bar
        egui::Panel::top("top_bar").show(ui, |ui| {
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.heading("Kururi").on_hover_text(tr!("app_title"));
                ui.separator();

                let tabs = [
                    (ActiveTab::Sizing, tr!("tab.sizing")),
                    (ActiveTab::Arm, tr!("tab.arm")),
                    (ActiveTab::MorphAlias, tr!("tab.morph_alias")),
                    (ActiveTab::Camera, tr!("tab.camera")),
                    (ActiveTab::Preview, tr!("tab.preview")),
                    (ActiveTab::BatchTools, tr!("tab.batch_tools")),
                ];
                for (tab, label) in tabs {
                    if ui.selectable_label(self.state.active_tab == tab, label).clicked() {
                        self.state.active_tab = tab;
                    }
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let theme_lbl = if self.state.dark_mode {
                        tr!("btn.theme_light")
                    } else {
                        tr!("btn.theme_dark")
                    };
                    if ui.button(theme_lbl).clicked() {
                        self.state.dark_mode = !self.state.dark_mode;
                        apply_theme(&ctx, self.state.dark_mode);
                    }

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

                    if ui.button(tr!("btn.save_preset")).clicked() {
                        match self.state.to_job_config() {
                            Ok(cfg) => {
                                if let Some(p) = rfd::FileDialog::new()
                                    .add_filter(tr!("flt.preset_toml"), &["toml"])
                                    .add_filter(tr!("flt.preset_json"), &["json"])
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
                                            tr!("log.preset_saved", path = p.display()),
                                        ),
                                        Err(e) => self.state.push_log(LogLevel::Error, e),
                                    }
                                }
                            }
                            Err(e) => self.state.push_log(LogLevel::Error, e),
                        }
                    }

                    if ui.button(tr!("btn.load_preset")).clicked()
                        && let Some(p) = rfd::FileDialog::new()
                            .add_filter(tr!("flt.preset"), &["toml", "json"])
                            .pick_file()
                    {
                        match SizingJobConfig::from_file(&p) {
                            Ok(cfg) => {
                                self.state.apply_job_config(cfg);
                                rust_i18n::set_locale(self.state.locale.code());
                                panels::sizing::trigger_inspect_all(&self.state, &self.tx, &ctx);
                                self.state.push_log(
                                    LogLevel::Success,
                                    tr!("log.preset_loaded", path = p.display()),
                                );
                            }
                            Err(e) => {
                                let loc = self.state.locale;
                                self.state.push_log(LogLevel::Error, e.localized(loc));
                            }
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
                        .add_enabled(!self.state.is_busy, egui::Button::new(tr!("btn.run_sizing")))
                        .clicked()
                    {
                        match self.state.to_job_config() {
                            Ok(cfg) => {
                                self.cancel_token = CancellationToken::new();
                                self.state.is_busy = true;
                                self.state.progress_frac = 0.0;
                                self.state.progress_message = tr!("msg.starting").into();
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

                    if self.state.is_busy && ui.button(tr!("btn.cancel")).clicked() {
                        self.cancel_token.cancel();
                        self.state.push_log(LogLevel::Warn, tr!("msg.cancel_requested"));
                    }

                    if ui
                        .add_enabled(!self.state.is_busy, egui::Button::new(tr!("btn.inspect_all")))
                        .clicked()
                    {
                        panels::sizing::trigger_inspect_all(&self.state, &self.tx, &ctx);
                    }

                    ui.add(
                        egui::ProgressBar::new(self.state.progress_frac)
                            .text(&self.state.progress_message)
                            .desired_width((ui.available_width() - 180.0).max(120.0)),
                    );

                    if ui.small_button(tr!("btn.toggle_log")).clicked() {
                        self.state.show_logs = !self.state.show_logs;
                    }
                    if ui.small_button(tr!("btn.clear_log")).clicked() {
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
            ActiveTab::Sizing => panels::sizing::show(ui, &ctx, &mut self.state, &self.tx),
            ActiveTab::Arm => panels::arm::show(ui, &mut self.state),
            ActiveTab::MorphAlias => panels::morph_alias::show(ui, &mut self.state),
            ActiveTab::Camera => panels::camera::show(ui, &mut self.state),
            ActiveTab::Preview => panels::preview::show(ui, &ctx, &mut self.state, &self.tx),
            ActiveTab::BatchTools => {
                panels::batch_tools::show(ui, &ctx, &mut self.state, &self.tx, &mut self.cancel_token)
            }
        });
    }
}
