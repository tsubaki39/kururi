use std::collections::HashMap;
use std::path::{Path, PathBuf};

use kururi_core::{
    ArmAlignmentOptions, ArmAvoidanceOptions, BatchConfig, CameraOptions, DatasetConfig,
    LegOptions, Locale, ModelProportions, MorphRule, QualityOptions, SizingJobConfig, SizingRig,
    StanceOptions,
};
use kururi_mmd::VmdMotion;

/// Active top-level workspace tab.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveTab {
    #[default]
    Sizing,
    Arm,
    MorphAlias,
    Camera,
    Preview,
    BatchTools,
}

/// Preview rendering comparison mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PreviewMode {
    #[default]
    SideBySide,
    Overlay,
    TargetOnly,
}

/// Lightweight metadata extracted asynchronously from a PMX model.
#[derive(Debug, Clone)]
pub struct LoadedModelMeta {
    pub source_path: String,
    pub name: String,
    pub proportions: ModelProportions,
    pub can_arm_sizing: bool,
    pub static_rigidbodies: Vec<String>,
    pub morph_names: Vec<String>,
    pub missing_standard_bones: Vec<String>,
}

/// Lightweight metadata extracted asynchronously from a VMD/VPD motion.
#[derive(Debug, Clone)]
pub struct LoadedMotionMeta {
    pub source_path: String,
    pub model_name: String,
    pub bone_frames: usize,
    pub morph_frames: usize,
    pub last_frame: u32,
    pub morph_names: Vec<String>,
}

/// In-memory 3D preview bundle (source + sized target rig & motion).
#[derive(Debug, Clone)]
pub struct PreviewBundle {
    pub org_rig: SizingRig,
    pub rep_rig: SizingRig,
    pub org_motion: VmdMotion,
    pub rep_motion: VmdMotion,
    pub max_frame: u32,
}

/// Interactive orbit camera state for the 3D preview viewport.
#[derive(Debug, Clone)]
pub struct PreviewCamera {
    pub yaw: f64,
    pub pitch: f64,
    pub distance: f64,
    pub target: [f64; 3],
}

impl Default for PreviewCamera {
    fn default() -> Self {
        Self {
            yaw: 0.25,
            pitch: 0.12,
            distance: 36.0,
            target: [0.0, 9.5, 0.0],
        }
    }
}

/// Editable UI state for a single character dataset.
#[derive(Debug, Clone)]
pub struct DatasetUiState {
    pub motion_path: String,
    pub target_motion_path: String,
    pub source_model_path: String,
    pub target_model_path: String,
    pub output_path: String,
    pub camera_source_model_path: String,
    pub camera_offset_y: f64,
    pub leg_offset: f64,
    pub stance: StanceOptions,
    pub avoidance: ArmAvoidanceOptions,
    pub morphs: Vec<MorphRule>,
    pub source_aliases: Vec<(String, String)>,
    pub target_aliases: Vec<(String, String)>,
    pub source_meta: Option<LoadedModelMeta>,
    pub target_meta: Option<LoadedModelMeta>,
    pub motion_meta: Option<LoadedMotionMeta>,
}

impl Default for DatasetUiState {
    fn default() -> Self {
        Self {
            motion_path: String::new(),
            target_motion_path: String::new(),
            source_model_path: String::new(),
            target_model_path: String::new(),
            output_path: String::new(),
            camera_source_model_path: String::new(),
            camera_offset_y: 0.0,
            leg_offset: 0.0,
            stance: StanceOptions::default(),
            avoidance: ArmAvoidanceOptions::default(),
            morphs: Vec::new(),
            source_aliases: Vec::new(),
            target_aliases: Vec::new(),
            source_meta: None,
            target_meta: None,
            motion_meta: None,
        }
    }
}

impl DatasetUiState {
    /// Clears cached model/motion metadata whenever the corresponding path text was cleared or edited.
    pub fn sync_metadata_with_paths(&mut self) {
        if self
            .motion_meta
            .as_ref()
            .is_some_and(|m| m.source_path != self.motion_path.trim())
        {
            self.motion_meta = None;
        }
        if self
            .source_meta
            .as_ref()
            .is_some_and(|m| m.source_path != self.source_model_path.trim())
        {
            self.source_meta = None;
        }
        if self
            .target_meta
            .as_ref()
            .is_some_and(|m| m.source_path != self.target_model_path.trim())
        {
            self.target_meta = None;
        }
    }

    /// Suggests `<stem>_sized.vmd` automatically when `output_path` is empty.
    pub fn autofill_output(&mut self) {
        if self.output_path.trim().is_empty() && !self.motion_path.trim().is_empty() {
            let p = Path::new(&self.motion_path);
            let stem = p.file_stem().and_then(|s| s.to_str()).unwrap_or("motion");
            let out = p.with_file_name(format!("{stem}_sized.vmd"));
            self.output_path = out.to_string_lossy().into_owned();
        }
    }
}

/// Severity tag for GUI log entries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogLevel {
    Info,
    Warn,
    Error,
    Success,
}

#[derive(Debug, Clone)]
pub struct LogEntry {
    pub level: LogLevel,
    pub text: String,
    pub repeat: usize,
}

/// Localized status of a queued batch sizing job.
#[derive(Debug, Clone)]
pub enum BatchJobStatus {
    Pending,
    Running,
    Done(f64),
    Cancelled,
    Error(String),
}

impl BatchJobStatus {
    pub fn display_localized(&self, locale: Locale) -> String {
        let loc = locale.code();
        match self {
            Self::Pending => rust_i18n::t!("batch.status_pending", locale = loc).into_owned(),
            Self::Running => rust_i18n::t!("batch.status_running", locale = loc).into_owned(),
            Self::Done(secs) => {
                let s = format!("{secs:.2}");
                rust_i18n::t!("batch.status_done", locale = loc, secs = s).into_owned()
            }
            Self::Cancelled => rust_i18n::t!("batch.status_cancelled", locale = loc).into_owned(),
            Self::Error(err) => {
                rust_i18n::t!("batch.status_error", locale = loc, err = err).into_owned()
            }
        }
    }
}

/// Batch queue item displayed in the Batch & Tools tab.
#[derive(Debug, Clone)]
pub struct BatchQueueItem {
    pub label: String,
    pub config: SizingJobConfig,
    pub status: BatchJobStatus,
}

/// Complete GUI application state (pure data, testable without an OS window).
#[derive(Debug, Clone)]
pub struct AppState {
    pub locale: Locale,
    pub dark_mode: bool,
    pub active_tab: ActiveTab,
    pub selected_dataset: usize,

    pub datasets: Vec<DatasetUiState>,
    pub threads: usize,
    pub move_correction_ratio: f64,
    pub arm_alignment: ArmAlignmentOptions,
    pub quality: QualityOptions,

    // Camera UI state
    pub camera_enabled: bool,
    pub camera_only: bool,
    pub camera_input_path: String,
    pub camera_output_path: String,
    pub camera_limit_enabled: bool,
    pub camera_limit_value: f64,
    pub camera_aspect_ratio: f64,
    pub camera_refine_vertical: bool,

    // Preview state
    pub preview_bundle: Option<PreviewBundle>,
    pub preview_mode: PreviewMode,
    pub preview_show_rigidbodies: bool,
    pub preview_frame: u32,
    pub preview_playing: bool,
    pub preview_camera: PreviewCamera,

    // Batch & CSV tool state
    pub batch_queue: Vec<BatchQueueItem>,
    pub csv_vmd_input: String,
    pub csv_out_dir: String,
    pub csv_use_sjis: bool,
    pub csv_bone_in: String,
    pub csv_morph_in: String,
    pub csv_camera_in: String,
    pub csv_vmd_out: String,

    // Runtime execution & log state
    pub is_busy: bool,
    pub progress_frac: f32,
    pub progress_message: String,
    pub last_status_message: String,
    pub last_status_level: LogLevel,
    pub show_logs: bool,
    pub logs: Vec<LogEntry>,
}

impl Default for AppState {
    fn default() -> Self {
        Self {
            locale: Locale::detect(),
            dark_mode: true,
            active_tab: ActiveTab::Sizing,
            selected_dataset: 0,
            datasets: vec![DatasetUiState::default()],
            threads: 0,
            move_correction_ratio: 1.0,
            arm_alignment: ArmAlignmentOptions::default(),
            quality: QualityOptions::default(),
            camera_enabled: false,
            camera_only: false,
            camera_input_path: String::new(),
            camera_output_path: String::new(),
            camera_limit_enabled: false,
            camera_limit_value: 2.0,
            camera_aspect_ratio: 16.0 / 9.0,
            camera_refine_vertical: true,
            preview_bundle: None,
            preview_mode: PreviewMode::SideBySide,
            preview_show_rigidbodies: true,
            preview_frame: 0,
            preview_playing: false,
            preview_camera: PreviewCamera::default(),
            batch_queue: Vec::new(),
            csv_vmd_input: String::new(),
            csv_out_dir: String::new(),
            csv_use_sjis: false,
            csv_bone_in: String::new(),
            csv_morph_in: String::new(),
            csv_camera_in: String::new(),
            csv_vmd_out: String::new(),
            is_busy: false,
            progress_frac: 0.0,
            progress_message: String::new(),
            last_status_message: String::new(),
            last_status_level: LogLevel::Info,
            show_logs: false,
            logs: Vec::new(),
        }
    }
}

impl AppState {
    pub fn push_log(&mut self, level: LogLevel, text: impl Into<String>) {
        let text = text.into();
        if matches!(level, LogLevel::Error | LogLevel::Warn | LogLevel::Success) {
            self.last_status_message = text.clone();
            self.last_status_level = level;
        }
        if let Some(last) = self.logs.last_mut()
            && last.level == level
            && last.text == text
        {
            last.repeat += 1;
            return;
        }
        self.logs.push(LogEntry {
            level,
            text,
            repeat: 1,
        });
        if self.logs.len() > 500 {
            self.logs.drain(0..100);
        }
    }

    pub fn issue_log_count(&self) -> usize {
        self.logs
            .iter()
            .filter(|e| matches!(e.level, LogLevel::Warn | LogLevel::Error))
            .map(|e| e.repeat)
            .sum()
    }

    /// Converts current GUI state into a validated `SizingJobConfig` compatible with `kururi-cli`.
    pub fn to_job_config(&self) -> Result<SizingJobConfig, String> {
        let loc = self.locale.code();
        if self.datasets.is_empty() {
            return Err(rust_i18n::t!("err.dataset_required", locale = loc).into_owned());
        }

        let mut ds_configs = Vec::with_capacity(self.datasets.len());
        let mut leg_offsets = Vec::with_capacity(self.datasets.len());

        for (idx, d) in self.datasets.iter().enumerate() {
            let no = idx + 1;
            if d.motion_path.trim().is_empty() {
                return Err(
                    rust_i18n::t!("err.char_motion_empty", locale = loc, no = no).into_owned(),
                );
            }
            if d.source_model_path.trim().is_empty() {
                return Err(
                    rust_i18n::t!("err.char_source_empty", locale = loc, no = no).into_owned(),
                );
            }
            if d.target_model_path.trim().is_empty() {
                return Err(
                    rust_i18n::t!("err.char_target_empty", locale = loc, no = no).into_owned(),
                );
            }
            if !(self.camera_enabled && self.camera_only) && d.output_path.trim().is_empty() {
                return Err(
                    rust_i18n::t!("err.char_output_empty", locale = loc, no = no).into_owned(),
                );
            }

            let to_map = |pairs: &[(String, String)]| -> HashMap<String, String> {
                pairs
                    .iter()
                    .filter(|(k, v)| !k.trim().is_empty() && !v.trim().is_empty())
                    .map(|(k, v)| (k.trim().to_owned(), v.trim().to_owned()))
                    .collect()
            };

            ds_configs.push(DatasetConfig {
                motion: PathBuf::from(d.motion_path.trim()),
                target_motion: if d.target_motion_path.trim().is_empty() {
                    None
                } else {
                    Some(PathBuf::from(d.target_motion_path.trim()))
                },
                source_model: PathBuf::from(d.source_model_path.trim()),
                target_model: PathBuf::from(d.target_model_path.trim()),
                output: PathBuf::from(d.output_path.trim()),
                stance: d.stance.clone(),
                avoidance: d.avoidance.clone(),
                morphs: d
                    .morphs
                    .iter()
                    .filter(|m| !m.source.trim().is_empty() && !m.target.trim().is_empty())
                    .cloned()
                    .collect(),
                source_bone_aliases: to_map(&d.source_aliases),
                target_bone_aliases: to_map(&d.target_aliases),
                camera_source_model: if d.camera_source_model_path.trim().is_empty() {
                    None
                } else {
                    Some(PathBuf::from(d.camera_source_model_path.trim()))
                },
                camera_offset_y: d.camera_offset_y,
            });
            leg_offsets.push(d.leg_offset);
        }

        let camera = if self.camera_enabled {
            if self.camera_input_path.trim().is_empty() {
                return Err(rust_i18n::t!("err.camera_input_empty", locale = loc).into_owned());
            }
            if self.camera_output_path.trim().is_empty() {
                return Err(rust_i18n::t!("err.camera_output_empty", locale = loc).into_owned());
            }
            Some(CameraOptions {
                motion: PathBuf::from(self.camera_input_path.trim()),
                output: PathBuf::from(self.camera_output_path.trim()),
                camera_only: self.camera_only,
                distance_limit: if self.camera_limit_enabled {
                    Some(self.camera_limit_value)
                } else {
                    None
                },
                aspect_ratio: self.camera_aspect_ratio,
                refine_vertical_framing: self.camera_refine_vertical,
            })
        } else {
            None
        };

        Ok(SizingJobConfig {
            threads: if self.threads == 0 {
                None
            } else {
                Some(self.threads)
            },
            leg: LegOptions {
                move_correction_ratio: self.move_correction_ratio,
                leg_offsets,
            },
            arm_alignment: self.arm_alignment.clone(),
            camera,
            quality: self.quality.clone(),
            datasets: ds_configs,
        })
    }

    /// Loads a `SizingJobConfig` (from TOML/JSON) into the live UI state without overriding UI locale.
    pub fn apply_job_config(&mut self, cfg: SizingJobConfig) {
        self.threads = cfg.threads.unwrap_or(0);
        self.move_correction_ratio = cfg.leg.move_correction_ratio;
        self.arm_alignment = cfg.arm_alignment;
        self.quality = cfg.quality;

        if let Some(cam) = cfg.camera {
            self.camera_enabled = true;
            self.camera_only = cam.camera_only;
            self.camera_input_path = cam.motion.to_string_lossy().into_owned();
            self.camera_output_path = cam.output.to_string_lossy().into_owned();
            self.camera_limit_enabled = cam.distance_limit.is_some();
            if let Some(lim) = cam.distance_limit {
                self.camera_limit_value = lim;
            }
            self.camera_aspect_ratio = cam.aspect_ratio;
            self.camera_refine_vertical = cam.refine_vertical_framing;
        } else {
            self.camera_enabled = false;
            self.camera_only = false;
        }

        self.datasets = cfg
            .datasets
            .into_iter()
            .enumerate()
            .map(|(i, d)| {
                let mut src_aliases: Vec<(String, String)> =
                    d.source_bone_aliases.into_iter().collect();
                src_aliases.sort_by(|a, b| a.0.cmp(&b.0));
                let mut tgt_aliases: Vec<(String, String)> =
                    d.target_bone_aliases.into_iter().collect();
                tgt_aliases.sort_by(|a, b| a.0.cmp(&b.0));

                DatasetUiState {
                    motion_path: d.motion.to_string_lossy().into_owned(),
                    target_motion_path: d
                        .target_motion
                        .map(|p| p.to_string_lossy().into_owned())
                        .unwrap_or_default(),
                    source_model_path: d.source_model.to_string_lossy().into_owned(),
                    target_model_path: d.target_model.to_string_lossy().into_owned(),
                    output_path: d.output.to_string_lossy().into_owned(),
                    camera_source_model_path: d
                        .camera_source_model
                        .map(|p| p.to_string_lossy().into_owned())
                        .unwrap_or_default(),
                    camera_offset_y: d.camera_offset_y,
                    leg_offset: cfg.leg.leg_offsets.get(i).copied().unwrap_or(0.0),
                    stance: d.stance,
                    avoidance: d.avoidance,
                    morphs: d.morphs,
                    source_aliases: src_aliases,
                    target_aliases: tgt_aliases,
                    source_meta: None,
                    target_meta: None,
                    motion_meta: None,
                }
            })
            .collect();

        if self.datasets.is_empty() {
            self.datasets.push(DatasetUiState::default());
        }
        self.selected_dataset = 0;
    }

    pub fn to_batch_config(&self) -> BatchConfig {
        BatchConfig {
            threads: if self.threads == 0 {
                None
            } else {
                Some(self.threads)
            },
            jobs: self.batch_queue.iter().map(|i| i.config.clone()).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn app_state_toml_roundtrip() {
        let mut state = AppState {
            locale: Locale::JaJp,
            threads: 4,
            move_correction_ratio: 1.15,
            camera_enabled: true,
            camera_input_path: "cam.vmd".into(),
            camera_output_path: "cam_out.vmd".into(),
            camera_limit_enabled: true,
            camera_limit_value: 2.2,
            ..Default::default()
        };
        state.arm_alignment.enabled = true;
        state.arm_alignment.floor = true;
        let ds = &mut state.datasets[0];
        ds.motion_path = "dance.vmd".into();
        ds.source_model_path = "org.pmx".into();
        ds.target_model_path = "rep.pmx".into();
        ds.output_path = "dance_sized.vmd".into();
        ds.stance.twist_dispersion = true;
        ds.avoidance.enabled = true;
        ds.avoidance.target_rigidbodies = vec!["胸".into()];
        ds.morphs.push(MorphRule {
            source: "あ".into(),
            target: "あ2".into(),
            scale: 0.75,
        });
        ds.target_aliases.push(("MyArmL".into(), "左腕".into()));

        let cfg = state.to_job_config().expect("valid job config");
        let toml_str = toml::to_string_pretty(&cfg).expect("serialize toml");
        assert!(!toml_str.contains("locale"));
        let parsed: SizingJobConfig = toml::from_str(&toml_str).expect("deserialize toml");

        let mut restored = AppState {
            locale: Locale::EnUs,
            ..Default::default()
        };
        restored.apply_job_config(parsed);

        // Applying an external preset should preserve the user's current GUI language
        assert_eq!(restored.locale, Locale::EnUs);
        assert_eq!(restored.threads, 4);
        assert!((restored.move_correction_ratio - 1.15).abs() < 1e-6);
        assert!(restored.camera_enabled);
        assert!(restored.camera_limit_enabled);
        assert!((restored.camera_limit_value - 2.2).abs() < 1e-6);
        assert!(restored.arm_alignment.enabled && restored.arm_alignment.floor);
        assert_eq!(restored.datasets[0].morphs.len(), 1);
        assert_eq!(restored.datasets[0].target_aliases.len(), 1);
    }

    #[test]
    fn batch_status_localizes_distinctly() {
        for status in [
            BatchJobStatus::Pending,
            BatchJobStatus::Running,
            BatchJobStatus::Done(1.23),
            BatchJobStatus::Cancelled,
            BatchJobStatus::Error("x".into()),
        ] {
            let zh = status.display_localized(Locale::ZhCn);
            let ja = status.display_localized(Locale::JaJp);
            let en = status.display_localized(Locale::EnUs);
            assert_ne!(zh, en);
            assert_ne!(ja, en);
            assert_ne!(zh, ja);
        }
    }

    #[test]
    fn consecutive_identical_logs_collapse_with_repeat_count() {
        let mut state = AppState::default();
        state.push_log(LogLevel::Error, "missing file");
        state.push_log(LogLevel::Error, "missing file");
        state.push_log(LogLevel::Error, "missing file");
        assert_eq!(state.logs.len(), 1);
        assert_eq!(state.logs[0].repeat, 3);
        assert_eq!(state.issue_log_count(), 3);
    }

    #[test]
    fn clearing_paths_clears_stale_metadata_badges() {
        let mut ds = DatasetUiState {
            motion_path: "dance.vmd".into(),
            motion_meta: Some(LoadedMotionMeta {
                source_path: "dance.vmd".into(),
                model_name: "Miku".into(),
                bone_frames: 10,
                morph_frames: 2,
                last_frame: 100,
                morph_names: vec![],
            }),
            ..Default::default()
        };
        ds.sync_metadata_with_paths();
        assert!(ds.motion_meta.is_some());

        ds.motion_path.clear();
        ds.sync_metadata_with_paths();
        assert!(ds.motion_meta.is_none());
    }
}
