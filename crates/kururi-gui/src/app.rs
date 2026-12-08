use std::sync::mpsc::{self, Receiver, Sender};

use egui::{Align, Color32, CornerRadius, Frame, Layout, Margin, RichText, Stroke, Vec2};
use kururi_core::{CancellationToken, Locale, SizingJobConfig};

use crate::fonts::configure_cjk_fonts;
use crate::load_logo_rgba;
use crate::panels::{self, danger_button, pill_badge, primary_button};
use crate::state::{ActiveTab, AppState, LogLevel};
use crate::theme::{Palette, apply_kururi_theme};
use crate::worker::{UiEvent, spawn_inspect_motion, spawn_inspect_pmx, spawn_sizing_job};

pub struct KururiApp {
    state: AppState,
    synced_locale: Locale,
    logo_texture: Option<egui::TextureHandle>,
    tx: Sender<UiEvent>,
    rx: Receiver<UiEvent>,
    cancel_token: CancellationToken,
}

impl KururiApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let mut state = AppState::default();
        let locale = state.locale;
        rust_i18n::set_locale(locale.code());

        // Follow OS theme by default (falling back to Light if unavailable)
        state.dark_mode = matches!(cc.egui_ctx.system_theme(), Some(egui::Theme::Dark));
        apply_kururi_theme(&cc.egui_ctx, state.dark_mode);

        let logo_texture = load_logo_rgba().map(|(rgba, w, h)| {
            let color_img = egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
            cc.egui_ctx.load_texture(
                "kururi_brand_logo",
                color_img,
                egui::TextureOptions::LINEAR,
            )
        });

        if let Some(font_path) = configure_cjk_fonts(&cc.egui_ctx) {
            state.push_log(
                LogLevel::Info,
                tr!("msg.loaded_cjk_font", path = font_path.display()),
            );
        } else {
            state.push_log(LogLevel::Warn, tr!("msg.no_cjk_font"));
        }

        let (tx, rx) = mpsc::channel();
        Self {
            state,
            synced_locale: locale,
            logo_texture,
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
                        Err(err) => {
                            self.state.show_logs = true;
                            self.state
                                .push_log(LogLevel::Error, tr!("log.sizing_failed", err = err));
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
                    if failed > 0 {
                        self.state.show_logs = true;
                    }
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
                            let expected = if is_target {
                                ds.target_model_path.trim()
                            } else {
                                ds.source_model_path.trim()
                            };
                            if expected == meta.source_path {
                                if is_target {
                                    ds.target_meta = Some(meta);
                                } else {
                                    ds.source_meta = Some(meta);
                                }
                            }
                        }
                    }
                    Err(e) => {
                        self.state.show_logs = true;
                        self.state
                            .push_log(LogLevel::Error, tr!("log.pmx_inspect_err", err = e));
                    }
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
                        if let Some(ds) = self.state.datasets.get_mut(dataset_idx)
                            && ds.motion_path.trim() == meta.source_path
                        {
                            ds.motion_meta = Some(meta);
                        }
                    }
                    Err(e) => {
                        self.state.show_logs = true;
                        self.state
                            .push_log(LogLevel::Error, tr!("log.motion_inspect_err", err = e));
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
                                tr!("log.preview_ready", max_frame = bundle.max_frame),
                            );
                            self.state.preview_bundle = Some(*bundle);
                        }
                        Err(e) => {
                            self.state.show_logs = true;
                            self.state
                                .push_log(LogLevel::Error, tr!("log.preview_failed", err = e));
                        }
                    }
                }
                UiEvent::ToolFinished(res) => {
                    self.state.is_busy = false;
                    match res {
                        Ok(msg) => self.state.push_log(LogLevel::Success, msg),
                        Err(err) => {
                            self.state.show_logs = true;
                            self.state.push_log(LogLevel::Error, err);
                        }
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
                        self.state.show_logs = true;
                        self.state.push_log(LogLevel::Error, e.localized(loc));
                    }
                },
                _ => {}
            }
        }
    }

    fn draw_drag_overlay(&self, ctx: &egui::Context, p: &Palette) {
        let is_hovering = ctx.input(|i| !i.raw.hovered_files.is_empty());
        if !is_hovering {
            return;
        }
        let rect = ctx.content_rect();
        let painter = ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::unique("drop_overlay_layer"),
        ));
        painter.rect_filled(
            rect,
            0.0,
            Color32::from_rgba_unmultiplied(15, 23, 42, 145),
        );
        let box_rect = egui::Rect::from_center_size(rect.center(), Vec2::new(460.0, 120.0));
        painter.rect_filled(box_rect, 14.0, p.card_bg);
        painter.rect_stroke(
            box_rect,
            14.0,
            Stroke::new(2.0, p.accent),
            egui::StrokeKind::Inside,
        );
        painter.text(
            box_rect.center(),
            egui::Align2::CENTER_CENTER,
            tr!("drop_overlay"),
            egui::FontId::proportional(16.0),
            p.text_primary,
        );
    }
}

impl eframe::App for KururiApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.drain_events();
        self.handle_dropped_files(&ctx);
        for ds in &mut self.state.datasets {
            ds.sync_metadata_with_paths();
        }

        if self.synced_locale != self.state.locale {
            rust_i18n::set_locale(self.state.locale.code());
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(tr!("app_title").to_owned()));
            self.synced_locale = self.state.locale;
        }

        let p = Palette::for_mode(self.state.dark_mode);

        // Top Navigation & Actions Bar
        let top_frame = Frame::new()
            .fill(p.surface_bar)
            .stroke(Stroke::new(1.0, p.border))
            .inner_margin(Margin::symmetric(16, 10));

        egui::Panel::top("top_bar")
            .frame(top_frame)
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    // Brand logo + title
                    if let Some(tex) = &self.logo_texture {
                        ui.add(egui::Image::new((tex.id(), Vec2::splat(26.0))))
                            .on_hover_text(tr!("app_title"));
                    } else {
                        Frame::new()
                            .fill(p.accent)
                            .corner_radius(CornerRadius::same(7))
                            .inner_margin(Margin::symmetric(8, 3))
                            .show(ui, |ui| {
                                ui.label(
                                    RichText::new("K").strong().size(14.0).color(Color32::WHITE),
                                );
                            });
                    }
                    ui.label(
                        RichText::new("Kururi")
                            .strong()
                            .size(17.0)
                            .color(p.text_primary),
                    )
                    .on_hover_text(tr!("app_title"));

                    ui.add_space(6.0);
                    ui.separator();
                    ui.add_space(4.0);

                    let tabs = [
                        (ActiveTab::Sizing, tr!("tab.sizing")),
                        (ActiveTab::Arm, tr!("tab.arm")),
                        (ActiveTab::MorphAlias, tr!("tab.morph_alias")),
                        (ActiveTab::Camera, tr!("tab.camera")),
                        (ActiveTab::Preview, tr!("tab.preview")),
                        (ActiveTab::BatchTools, tr!("tab.batch_tools")),
                    ];
                    for (tab, label) in tabs {
                        let active = self.state.active_tab == tab;
                        let btn = egui::Button::new(
                            RichText::new(label)
                                .size(13.5)
                                .color(if active { Color32::WHITE } else { p.text_primary }),
                        )
                        .fill(if active { p.accent } else { Color32::TRANSPARENT })
                        .stroke(if active {
                            Stroke::new(1.0, p.accent_hover)
                        } else {
                            Stroke::NONE
                        })
                        .corner_radius(CornerRadius::same(7))
                        .min_size(Vec2::new(0.0, 28.0));
                        if ui.add(btn).clicked() {
                            self.state.active_tab = tab;
                        }
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let theme_lbl = if self.state.dark_mode {
                            tr!("btn.theme_light")
                        } else {
                            tr!("btn.theme_dark")
                        };
                        if ui.button(theme_lbl).clicked() {
                            self.state.dark_mode = !self.state.dark_mode;
                            apply_kururi_theme(&ctx, self.state.dark_mode);
                        }

                        egui::ComboBox::from_id_salt("lang_combo")
                            .selected_text(match self.state.locale {
                                Locale::ZhCn => "中文",
                                Locale::JaJp => "日本語",
                                Locale::EnUs => "English",
                            })
                            .width(82.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.state.locale, Locale::ZhCn, "中文");
                                ui.selectable_value(&mut self.state.locale, Locale::JaJp, "日本語");
                                ui.selectable_value(&mut self.state.locale, Locale::EnUs, "English");
                            });

                        if ui.button(tr!("btn.save_preset")).clicked() {
                            match self.state.to_job_config() {
                                Ok(cfg) => {
                                    if let Some(path) = rfd::FileDialog::new()
                                        .add_filter(tr!("flt.preset_toml"), &["toml"])
                                        .add_filter(tr!("flt.preset_json"), &["json"])
                                        .save_file()
                                    {
                                        let is_json = path
                                            .extension()
                                            .and_then(|s| s.to_str())
                                            .is_some_and(|e| e.eq_ignore_ascii_case("json"));
                                        let serialized = if is_json {
                                            serde_json::to_string_pretty(&cfg)
                                                .map_err(|e| e.to_string())
                                        } else {
                                            toml::to_string_pretty(&cfg).map_err(|e| e.to_string())
                                        };
                                        match serialized.and_then(|s| {
                                            std::fs::write(&path, s).map_err(|e| e.to_string())
                                        }) {
                                            Ok(()) => self.state.push_log(
                                                LogLevel::Success,
                                                tr!("log.preset_saved", path = path.display()),
                                            ),
                                            Err(e) => {
                                                self.state.show_logs = true;
                                                self.state.push_log(LogLevel::Error, e);
                                            }
                                        }
                                    }
                                }
                                Err(e) => {
                                    self.state.show_logs = true;
                                    self.state.push_log(LogLevel::Error, e);
                                }
                            }
                        }

                        if ui.button(tr!("btn.load_preset")).clicked()
                            && let Some(path) = rfd::FileDialog::new()
                                .add_filter(tr!("flt.preset"), &["toml", "json"])
                                .pick_file()
                        {
                            match SizingJobConfig::from_file(&path) {
                                Ok(cfg) => {
                                    self.state.apply_job_config(cfg);
                                    rust_i18n::set_locale(self.state.locale.code());
                                    panels::sizing::trigger_inspect_all(
                                        &self.state,
                                        &self.tx,
                                        &ctx,
                                    );
                                    self.state.push_log(
                                        LogLevel::Success,
                                        tr!("log.preset_loaded", path = path.display()),
                                    );
                                }
                                Err(e) => {
                                    let loc = self.state.locale;
                                    self.state.show_logs = true;
                                    self.state.push_log(LogLevel::Error, e.localized(loc));
                                }
                            }
                        }
                    });
                });
            });

        // Persistent Bottom Action Bar + Collapsible Log Drawer
        let bottom_frame = Frame::new()
            .fill(p.surface_bar)
            .stroke(Stroke::new(1.0, p.border))
            .inner_margin(Margin::symmetric(16, 10));

        egui::Panel::bottom("bottom_bar")
            .frame(bottom_frame)
            .resizable(self.state.show_logs)
            .min_size(if self.state.show_logs { 170.0 } else { 48.0 })
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    if primary_button(ui, &p, !self.state.is_busy, tr!("btn.run_sizing")).clicked()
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
                            Err(e) => {
                                self.state.show_logs = true;
                                self.state.push_log(LogLevel::Error, e);
                            }
                        }
                    }

                    if self.state.is_busy && danger_button(ui, &p, tr!("btn.cancel")).clicked() {
                        self.cancel_token.cancel();
                        self.state.push_log(LogLevel::Warn, tr!("msg.cancel_requested"));
                    }

                    if ui
                        .add_enabled(
                            !self.state.is_busy,
                            egui::Button::new(tr!("btn.inspect_all"))
                                .min_size(Vec2::new(0.0, 28.0)),
                        )
                        .clicked()
                    {
                        panels::sizing::trigger_inspect_all(&self.state, &self.tx, &ctx);
                    }

                    ui.add_space(6.0);

                    // Clean status area: show animated progress bar ONLY while busy; otherwise show crisp status pill
                    if self.state.is_busy {
                        let bar_w = (ui.available_width() - 200.0).max(160.0);
                        ui.add(
                            egui::ProgressBar::new(self.state.progress_frac.clamp(0.02, 1.0))
                                .fill(p.accent)
                                .text(&self.state.progress_message)
                                .show_percentage()
                                .desired_width(bar_w),
                        );
                    } else if !self.state.last_status_message.is_empty() {
                        let (fg, bg) = match self.state.last_status_level {
                            LogLevel::Success => (p.success, p.success_bg),
                            LogLevel::Warn => (p.warn, p.warn_bg),
                            LogLevel::Error => (p.error, p.error_bg),
                            LogLevel::Info => (p.info, p.info_bg),
                        };
                        pill_badge(ui, &self.state.last_status_message, fg, bg);
                    } else {
                        pill_badge(ui, tr!("status_ready"), p.success, p.success_bg);
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui.button(tr!("btn.clear_log")).clicked() {
                            self.state.logs.clear();
                            self.state.last_status_message.clear();
                        }
                        let issues = self.state.issue_log_count();
                        let log_lbl = if issues > 0 {
                            format!("{} ({issues})", tr!("btn.toggle_log"))
                        } else {
                            tr!("btn.toggle_log").to_owned()
                        };
                        if ui
                            .selectable_label(self.state.show_logs, log_lbl)
                            .clicked()
                        {
                            self.state.show_logs = !self.state.show_logs;
                        }
                    });
                });

                if self.state.show_logs {
                    ui.add_space(6.0);
                    Frame::new()
                        .fill(p.sub_card_bg)
                        .stroke(Stroke::new(1.0, p.border))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.set_min_width(ui.available_width());
                            egui::ScrollArea::vertical()
                                .id_salt("log_drawer")
                                .stick_to_bottom(true)
                                .show(ui, |ui| {
                                    for entry in &self.state.logs {
                                        let (tag, fg, bg) = match entry.level {
                                            LogLevel::Info => ("INFO", p.info, p.info_bg),
                                            LogLevel::Warn => ("WARN", p.warn, p.warn_bg),
                                            LogLevel::Error => ("ERR", p.error, p.error_bg),
                                            LogLevel::Success => ("OK", p.success, p.success_bg),
                                        };
                                        ui.horizontal(|ui| {
                                            pill_badge(ui, tag, fg, bg);
                                            let msg = if entry.repeat > 1 {
                                                format!("{}  (×{})", entry.text, entry.repeat)
                                            } else {
                                                entry.text.clone()
                                            };
                                            let txt_col = if entry.level == LogLevel::Info {
                                                p.text_primary
                                            } else {
                                                fg
                                            };
                                            ui.label(RichText::new(msg).size(12.5).color(txt_col));
                                        });
                                    }
                                });
                        });
                }
            });

        // Active Tab Main Content
        let content_frame = Frame::new()
            .fill(p.canvas_bg)
            .inner_margin(Margin::symmetric(18, 14));

        egui::CentralPanel::default()
            .frame(content_frame)
            .show(ui, |ui| match self.state.active_tab {
                ActiveTab::Sizing => panels::sizing::show(ui, &ctx, &mut self.state, &p, &self.tx),
                ActiveTab::Arm => panels::arm::show(ui, &ctx, &mut self.state, &p, &self.tx),
                ActiveTab::MorphAlias => panels::morph_alias::show(ui, &mut self.state, &p),
                ActiveTab::Camera => panels::camera::show(ui, &mut self.state, &p),
                ActiveTab::Preview => panels::preview::show(ui, &ctx, &mut self.state, &p, &self.tx),
                ActiveTab::BatchTools => panels::batch_tools::show(
                    ui,
                    &ctx,
                    &mut self.state,
                    &p,
                    &self.tx,
                    &mut self.cancel_token,
                ),
            });

        self.draw_drag_overlay(&ctx, &p);
    }
}
