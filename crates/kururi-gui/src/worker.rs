use std::path::PathBuf;
use std::sync::mpsc::Sender;
use std::thread;

use kururi_core::service::arm_alignment::{AlignmentDataset, execute_arm_alignment};
use kururi_core::service::arm_avoidance::execute_arm_avoidance;
use kururi_core::service::leg_ratio::{compute_raw_leg_ratios, finalize_group_leg_ratios};
use kururi_core::service::move_service::execute_move_sizing;
use kururi_core::service::stance::execute_stance_sizing;
use kururi_core::{
    BoneAliasResolver, CancellationToken, Locale, ProgressReporter, SizingJobConfig,
    SizingPipeline, SizingReport, SizingRig, load_motion_file,
};
use kururi_mmd::csv_io::{
    CsvEncoding, read_bones_csv, read_cameras_csv, read_morphs_csv, write_bones_csv,
    write_cameras_csv, write_morphs_csv,
};
use kururi_mmd::{PmxModel, VmdMotion};

use crate::state::{BatchJobStatus, LoadedModelMeta, LoadedMotionMeta, PreviewBundle};

/// Events sent from background worker threads back to the egui main thread.
pub enum UiEvent {
    StageProgress {
        message: String,
        completed: usize,
        total: usize,
    },
    Warning(String),
    SizingFinished(Result<SizingReport, String>),
    BatchJobProgress {
        index: usize,
        status: BatchJobStatus,
    },
    BatchFinished {
        succeeded: usize,
        failed: usize,
    },
    ModelInspected {
        dataset_idx: usize,
        is_target: bool,
        result: Result<LoadedModelMeta, String>,
    },
    MotionInspected {
        dataset_idx: usize,
        result: Result<LoadedMotionMeta, String>,
    },
    PreviewLoaded(Result<Box<PreviewBundle>, String>),
    ToolFinished(Result<String, String>),
}

struct GuiProgress {
    tx: Sender<UiEvent>,
    ctx: egui::Context,
}

impl ProgressReporter for GuiProgress {
    fn on_stage(&self, message: &str, completed: usize, total: usize) {
        let _ = self.tx.send(UiEvent::StageProgress {
            message: message.to_owned(),
            completed,
            total,
        });
        self.ctx.request_repaint();
    }

    fn on_warning(&self, message: &str) {
        let _ = self.tx.send(UiEvent::Warning(message.to_owned()));
        self.ctx.request_repaint();
    }
}

/// Spawns a background sizing job executing `SizingPipeline`.
pub fn spawn_sizing_job(
    cfg: SizingJobConfig,
    locale: Locale,
    cancel: CancellationToken,
    tx: Sender<UiEvent>,
    ctx: egui::Context,
) {
    thread::spawn(move || {
        let progress = GuiProgress {
            tx: tx.clone(),
            ctx: ctx.clone(),
        };
        let pipeline = SizingPipeline::new(&cfg, &progress, cancel).with_locale(locale);
        let res = pipeline.run().map_err(|e| e.localized(locale));
        let _ = tx.send(UiEvent::SizingFinished(res));
        ctx.request_repaint();
    });
}

/// Spawns a background batch runner executing each queued job sequentially.
pub fn spawn_batch_jobs(
    jobs: Vec<SizingJobConfig>,
    locale: Locale,
    cancel: CancellationToken,
    tx: Sender<UiEvent>,
    ctx: egui::Context,
) {
    thread::spawn(move || {
        let mut succeeded = 0usize;
        let mut failed = 0usize;
        for (idx, cfg) in jobs.into_iter().enumerate() {
            if cancel.is_cancelled() {
                let _ = tx.send(UiEvent::BatchJobProgress {
                    index: idx,
                    status: BatchJobStatus::Cancelled,
                });
                failed += 1;
                continue;
            }
            let _ = tx.send(UiEvent::BatchJobProgress {
                index: idx,
                status: BatchJobStatus::Running,
            });
            ctx.request_repaint();

            let progress = GuiProgress {
                tx: tx.clone(),
                ctx: ctx.clone(),
            };
            let pipeline =
                SizingPipeline::new(&cfg, &progress, cancel.clone()).with_locale(locale);
            match pipeline.run() {
                Ok(rep) => {
                    succeeded += 1;
                    let _ = tx.send(UiEvent::BatchJobProgress {
                        index: idx,
                        status: BatchJobStatus::Done(rep.elapsed.as_secs_f64()),
                    });
                }
                Err(e) => {
                    failed += 1;
                    let _ = tx.send(UiEvent::BatchJobProgress {
                        index: idx,
                        status: BatchJobStatus::Error(e.localized(locale)),
                    });
                }
            }
            ctx.request_repaint();
        }
        let _ = tx.send(UiEvent::BatchFinished { succeeded, failed });
        ctx.request_repaint();
    });
}

/// Asynchronously inspects a PMX file to populate rigid body, morph, and bone metadata.
pub fn spawn_inspect_pmx(
    dataset_idx: usize,
    is_target: bool,
    path: PathBuf,
    tx: Sender<UiEvent>,
    ctx: egui::Context,
) {
    thread::spawn(move || {
        let source_path = path.to_string_lossy().into_owned();
        let res = PmxModel::from_file(&path)
            .map(|pmx| {
                let aliases = BoneAliasResolver::with_custom(&Default::default());
                let rig = SizingRig::from_pmx(&pmx, &aliases);
                const STANDARD: &[&str] = &[
                    "センター",
                    "上半身",
                    "下半身",
                    "左肩",
                    "右肩",
                    "左腕",
                    "右腕",
                    "左ひじ",
                    "右ひじ",
                    "左手首",
                    "右手首",
                    "左足",
                    "右足",
                    "左ひざ",
                    "右ひざ",
                    "左足首",
                    "右足首",
                    "左足ＩＫ",
                    "右足ＩＫ",
                ];
                let missing_standard_bones = STANDARD
                    .iter()
                    .filter(|&&b| rig.id(b).is_none())
                    .map(|&s| s.to_owned())
                    .collect();

                let fallback_name = path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("")
                    .to_owned();
                let name = if pmx.header.name.trim().is_empty() {
                    fallback_name
                } else {
                    pmx.header.name.clone()
                };

                LoadedModelMeta {
                    source_path,
                    name,
                    proportions: rig.proportions,
                    can_arm_sizing: rig.can_arm_sizing,
                    static_rigidbodies: rig.rigidbodies.iter().map(|r| r.name.clone()).collect(),
                    morph_names: pmx.morphs.iter().map(|m| m.name.clone()).collect(),
                    missing_standard_bones,
                }
            })
            .map_err(|e| e.to_string());

        let _ = tx.send(UiEvent::ModelInspected {
            dataset_idx,
            is_target,
            result: res,
        });
        ctx.request_repaint();
    });
}

/// Asynchronously inspects a VMD/VPD motion file to populate frame count and active morphs.
pub fn spawn_inspect_motion(
    dataset_idx: usize,
    path: PathBuf,
    locale: Locale,
    tx: Sender<UiEvent>,
    ctx: egui::Context,
) {
    thread::spawn(move || {
        let source_path = path.to_string_lossy().into_owned();
        let fallback_name = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_owned();
        let res = load_motion_file(&path)
            .map(|m| {
                let model_name = if m.model_name.trim().is_empty() {
                    fallback_name
                } else {
                    m.model_name.clone()
                };
                LoadedMotionMeta {
                    source_path,
                    model_name,
                    bone_frames: m.bone_frame_count(),
                    morph_frames: m.morph_frame_count(),
                    last_frame: m.last_frame(),
                    morph_names: m.morphs.keys().cloned().collect(),
                }
            })
            .map_err(|e| e.localized(locale));

        let _ = tx.send(UiEvent::MotionInspected {
            dataset_idx,
            result: res,
        });
        ctx.request_repaint();
    });
}

/// Builds an in-memory 3D preview bundle (source rig/motion + sized target rig/motion) on a worker thread.
pub fn spawn_preview_build(
    cfg: SizingJobConfig,
    dataset_idx: usize,
    locale: Locale,
    tx: Sender<UiEvent>,
    ctx: egui::Context,
) {
    thread::spawn(move || {
        let loc = locale.code();
        let res = (|| -> Result<PreviewBundle, String> {
            let ds = cfg.datasets.get(dataset_idx).ok_or_else(|| {
                rust_i18n::t!("err.selected_dataset_missing", locale = loc).into_owned()
            })?;
            let org_pmx = PmxModel::from_file(&ds.source_model).map_err(|e| e.to_string())?;
            let rep_pmx = PmxModel::from_file(&ds.target_model).map_err(|e| e.to_string())?;
            let org_aliases = BoneAliasResolver::with_custom(&ds.source_bone_aliases);
            let rep_aliases = BoneAliasResolver::with_custom(&ds.target_bone_aliases);

            let org_rig = SizingRig::from_pmx(&org_pmx, &org_aliases);
            let mut rep_rig = SizingRig::from_pmx(&rep_pmx, &rep_aliases);

            let org_motion = load_motion_file(&ds.motion).map_err(|e| e.localized(locale))?;
            let mut rep_motion = org_motion.clone();

            let mut ratios = [compute_raw_leg_ratios(&org_rig, &rep_rig)];
            finalize_group_leg_ratios(&mut ratios, cfg.leg.move_correction_ratio);
            let leg_off = cfg.leg.leg_offsets.get(dataset_idx).copied().unwrap_or(0.0);

            execute_move_sizing(&org_rig, &mut rep_rig, &mut rep_motion, ratios[0], leg_off);
            execute_stance_sizing(
                &org_rig,
                &rep_rig,
                &org_motion,
                &mut rep_motion,
                ratios[0],
                &ds.stance,
                &cfg.quality,
            );
            if ds.avoidance.enabled {
                execute_arm_avoidance(&rep_rig, &mut rep_motion, &ds.avoidance, &cfg.quality);
            }
            if cfg.arm_alignment.enabled {
                execute_arm_alignment(
                    &mut [AlignmentDataset {
                        org_rig: &org_rig,
                        rep_rig: &rep_rig,
                        org_motion: &org_motion,
                        rep_motion: &mut rep_motion,
                        ratios: ratios[0],
                        skip_arm_check: ds.stance.skip_arm_structure_check,
                    }],
                    &cfg.arm_alignment,
                    &cfg.quality,
                );
            }

            let max_frame = org_motion.last_frame().max(rep_motion.last_frame());
            Ok(PreviewBundle {
                org_rig,
                rep_rig,
                org_motion,
                rep_motion,
                max_frame,
            })
        })();

        let _ = tx.send(UiEvent::PreviewLoaded(res.map(Box::new)));
        ctx.request_repaint();
    });
}

fn format_csv_summary(
    loc: &str,
    bones: Option<usize>,
    morphs: Option<usize>,
    cameras: Option<usize>,
) -> String {
    let mut parts = Vec::new();
    if let Some(n) = bones {
        parts.push(rust_i18n::t!("csv.part_bones", locale = loc, n = n).into_owned());
    }
    if let Some(n) = morphs {
        parts.push(rust_i18n::t!("csv.part_morphs", locale = loc, n = n).into_owned());
    }
    if let Some(n) = cameras {
        parts.push(rust_i18n::t!("csv.part_cameras", locale = loc, n = n).into_owned());
    }
    parts.join(&rust_i18n::t!("sep", locale = loc))
}

/// Runs VMD -> CSV export on a background thread.
pub fn spawn_vmd_to_csv(
    input: PathBuf,
    out_dir: PathBuf,
    use_sjis: bool,
    locale: Locale,
    tx: Sender<UiEvent>,
    ctx: egui::Context,
) {
    thread::spawn(move || {
        let loc = locale.code();
        let res = (|| -> Result<String, String> {
            let motion = load_motion_file(&input).map_err(|e| e.localized(locale))?;
            std::fs::create_dir_all(&out_dir).map_err(|e| e.to_string())?;
            let stem = input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("motion");
            let enc = if use_sjis {
                CsvEncoding::ShiftJis
            } else {
                CsvEncoding::Utf8
            };
            let bones = if motion.bone_frame_count() > 0 {
                let p = out_dir.join(format!("{stem}_bones.csv"));
                Some(write_bones_csv(&motion, &p, enc).map_err(|e| e.to_string())?)
            } else {
                None
            };
            let morphs = if motion.morph_frame_count() > 0 {
                let p = out_dir.join(format!("{stem}_morphs.csv"));
                Some(write_morphs_csv(&motion, &p, enc).map_err(|e| e.to_string())?)
            } else {
                None
            };
            let cameras = if !motion.cameras.is_empty() {
                let p = out_dir.join(format!("{stem}_cameras.csv"));
                Some(write_cameras_csv(&motion, &p, enc).map_err(|e| e.to_string())?)
            } else {
                None
            };
            let summary = format_csv_summary(loc, bones, morphs, cameras);
            Ok(rust_i18n::t!(
                "csv.exported",
                locale = loc,
                summary = summary,
                path = out_dir.display()
            )
            .into_owned())
        })();
        let _ = tx.send(UiEvent::ToolFinished(res));
        ctx.request_repaint();
    });
}

/// Runs CSV -> VMD compilation on a background thread.
pub fn spawn_csv_to_vmd(
    bone_csv: Option<PathBuf>,
    morph_csv: Option<PathBuf>,
    camera_csv: Option<PathBuf>,
    output_vmd: PathBuf,
    locale: Locale,
    tx: Sender<UiEvent>,
    ctx: egui::Context,
) {
    thread::spawn(move || {
        let loc = locale.code();
        let res = (|| -> Result<String, String> {
            let mut motion = VmdMotion {
                model_name: "Kururi Model".into(),
                ..Default::default()
            };
            let bones = if let Some(p) = bone_csv {
                Some(read_bones_csv(&p, &mut motion).map_err(|e| e.to_string())?)
            } else {
                None
            };
            let morphs = if let Some(p) = morph_csv {
                Some(read_morphs_csv(&p, &mut motion).map_err(|e| e.to_string())?)
            } else {
                None
            };
            let cameras = if let Some(p) = camera_csv {
                Some(read_cameras_csv(&p, &mut motion).map_err(|e| e.to_string())?)
            } else {
                None
            };
            if bones.is_none() && morphs.is_none() && cameras.is_none() {
                return Err(
                    rust_i18n::t!("err.csv_at_least_one_input", locale = loc).into_owned(),
                );
            }
            motion.to_file(&output_vmd).map_err(|e| e.to_string())?;
            let summary = format_csv_summary(loc, bones, morphs, cameras);
            Ok(rust_i18n::t!(
                "csv.compiled",
                locale = loc,
                summary = summary,
                path = output_vmd.display()
            )
            .into_owned())
        })();
        let _ = tx.send(UiEvent::ToolFinished(res));
        ctx.request_repaint();
    });
}
