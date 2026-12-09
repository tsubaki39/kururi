pub mod arm_alignment;
pub mod arm_avoidance;
pub mod camera_service;
pub mod leg_ratio;
pub mod morph_service;
pub mod move_service;
pub mod stance;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use kururi_mmd::{PmxModel, VmdMotion, vpd};
use tracing::info;

use crate::bone_alias::BoneAliasResolver;
use crate::config::{CancellationToken, ProgressReporter, SizingJobConfig};
use crate::error::{CoreError, Result};
use crate::i18n::Locale;
use crate::rig::{ModelProportions, SizingRig};
use crate::service::arm_alignment::{AlignmentDataset, AlignmentStats, execute_arm_alignment};
use crate::service::arm_avoidance::{AvoidanceStats, execute_arm_avoidance};
use crate::service::camera_service::{CameraDataset, execute_camera_sizing};
pub use crate::service::camera_service::CameraReport;
use crate::service::leg_ratio::{LegRatios, compute_raw_leg_ratios, finalize_group_leg_ratios};
use crate::service::morph_service::apply_morph_rules;
use crate::service::move_service::{MoveOffsets, execute_move_sizing};
use crate::service::stance::execute_stance_sizing;

/// Per-dataset report emitted after sizing finishes.
#[derive(Debug, Clone)]
pub struct DatasetReport {
    pub index: usize,
    pub output_path: PathBuf,
    pub ratios: LegRatios,
    pub move_offsets: MoveOffsets,
    pub avoidance: AvoidanceStats,
    pub bone_frames_out: usize,
    pub morph_frames_out: usize,
    pub morph_rules_applied: usize,
    pub executed_stance_passes: Vec<&'static str>,
    pub warnings: Vec<String>,
}

/// Complete report for a `SizingPipeline::run` invocation.
#[derive(Debug, Clone)]
pub struct SizingReport {
    pub elapsed: Duration,
    pub datasets: Vec<DatasetReport>,
    pub alignment: AlignmentStats,
    pub camera: Option<CameraReport>,
}

/// Inspect summary for a PMX model.
#[derive(Debug, Clone)]
pub struct PmxInspectReport {
    pub name: String,
    pub english_name: String,
    pub version: f32,
    pub vertex_count: usize,
    pub bone_count: usize,
    pub morph_count: usize,
    pub rigidbody_count: usize,
    pub can_arm_sizing: bool,
    pub proportions: ModelProportions,
    pub missing_standard_bones: Vec<&'static str>,
}

/// Inspect summary for a VMD or VPD motion.
#[derive(Debug, Clone)]
pub struct MotionInspectReport {
    pub model_name: String,
    pub bone_tracks: usize,
    pub bone_frames: usize,
    pub morph_tracks: usize,
    pub morph_frames: usize,
    pub camera_frames: usize,
    pub last_frame: u32,
}

/// Loads either `.vmd` or `.vpd` seamlessly based on file extension.
pub fn load_motion_file(path: impl AsRef<Path>) -> Result<VmdMotion> {
    let path = path.as_ref();
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "vpd" => Ok(vpd::read_vpd_file(path)?),
        _ => Ok(VmdMotion::from_file(path)?),
    }
}

/// Inspects a PMX file and reports proportions and standard bone coverage.
pub fn inspect_pmx(path: impl AsRef<Path>) -> Result<PmxInspectReport> {
    let pmx = PmxModel::from_file(path)?;
    let aliases = BoneAliasResolver::with_custom(&Default::default());
    let rig = SizingRig::from_pmx(&pmx, &aliases);

    const STANDARD_BONES: &[&str] = &[
        "全ての親",
        "センター",
        "グルーブ",
        "上半身",
        "上半身2",
        "下半身",
        "首",
        "頭",
        "左肩",
        "右肩",
        "左腕",
        "右腕",
        "左腕捩",
        "右腕捩",
        "左ひじ",
        "右ひじ",
        "左手捩",
        "右手捩",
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
        "左つま先ＩＫ",
        "右つま先ＩＫ",
    ];
    let missing_standard_bones = STANDARD_BONES
        .iter()
        .copied()
        .filter(|&name| rig.id(name).is_none())
        .collect();

    Ok(PmxInspectReport {
        name: pmx.header.name,
        english_name: pmx.header.english_name,
        version: pmx.header.version,
        vertex_count: pmx.vertices.len(),
        bone_count: pmx.bones.len(),
        morph_count: pmx.morphs.len(),
        rigidbody_count: pmx.rigidbodies.len(),
        can_arm_sizing: rig.can_arm_sizing,
        proportions: rig.proportions,
        missing_standard_bones,
    })
}

/// Inspects a VMD or VPD motion file.
pub fn inspect_motion(path: impl AsRef<Path>) -> Result<MotionInspectReport> {
    let motion = load_motion_file(path)?;
    Ok(MotionInspectReport {
        model_name: motion.model_name.clone(),
        bone_tracks: motion.bones.len(),
        bone_frames: motion.bone_frame_count(),
        morph_tracks: motion.morphs.len(),
        morph_frames: motion.morph_frame_count(),
        camera_frames: motion.cameras.len(),
        last_frame: motion.last_frame(),
    })
}

/// Main sizing pipeline orchestrator.
pub struct SizingPipeline<'a> {
    config: &'a SizingJobConfig,
    progress: &'a dyn ProgressReporter,
    cancel: CancellationToken,
    locale: Locale,
}

impl<'a> SizingPipeline<'a> {
    pub fn new(
        config: &'a SizingJobConfig,
        progress: &'a dyn ProgressReporter,
        cancel: CancellationToken,
    ) -> Self {
        Self {
            config,
            progress,
            cancel,
            locale: Locale::default(),
        }
    }

    pub fn with_locale(mut self, locale: Locale) -> Self {
        self.locale = locale;
        self
    }

    fn check_cancel(&self) -> Result<()> {
        if self.cancel.is_cancelled() {
            Err(CoreError::Cancelled)
        } else {
            Ok(())
        }
    }

    /// Executes the configured sizing job on disk (loading PMX/VMD files and writing outputs).
    pub fn run(&self) -> Result<SizingReport> {
        if let Some(threads) = self.config.threads
            && threads > 0
        {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .map_err(|e| CoreError::Config(e.to_string()))?;
            return pool.install(|| self.run_inner());
        }
        self.run_inner()
    }

    fn run_inner(&self) -> Result<SizingReport> {
        let start = Instant::now();
        let loc = self.locale.code();
        let total_stages = 9usize;
        let camera_only = self
            .config
            .camera
            .as_ref()
            .is_some_and(|c| c.camera_only);

        if self.config.datasets.is_empty() {
            return Err(CoreError::Config(
                rust_i18n::t!("err.dataset_required", locale = loc).into_owned(),
            ));
        }

        // Stage 1: Load models & motions
        self.progress
            .on_stage(&rust_i18n::t!("stage.load", locale = loc), 0, total_stages);
        self.check_cancel()?;

        struct LoadedDataset {
            org_rig: SizingRig,
            cam_org_rig: Option<SizingRig>,
            rep_rig: SizingRig,
            org_motion: VmdMotion,
            rep_motion: VmdMotion,
        }

        let mut loaded = Vec::with_capacity(self.config.datasets.len());
        for ds in &self.config.datasets {
            let org_pmx = PmxModel::from_file(&ds.source_model)?;
            let rep_pmx = PmxModel::from_file(&ds.target_model)?;
            let org_aliases = BoneAliasResolver::with_custom(&ds.source_bone_aliases);
            let rep_aliases = BoneAliasResolver::with_custom(&ds.target_bone_aliases);
            let org_rig = SizingRig::from_pmx(&org_pmx, &org_aliases);
            let rep_rig = SizingRig::from_pmx(&rep_pmx, &rep_aliases);

            let cam_org_rig = if let Some(cam_src_path) = &ds.camera_source_model {
                let cam_pmx = PmxModel::from_file(cam_src_path)?;
                Some(SizingRig::from_pmx(&cam_pmx, &org_aliases))
            } else {
                None
            };

            let org_motion = load_motion_file(&ds.motion)?;
            let mut rep_motion = if camera_only {
                if let Some(t_path) = &ds.target_motion {
                    load_motion_file(t_path)?
                } else if ds.output.exists() {
                    load_motion_file(&ds.output)?
                } else {
                    org_motion.clone()
                }
            } else {
                let mut m = org_motion.clone();
                m.model_name = rep_pmx.header.name.clone();
                remap_motion_bone_names(&mut m, &org_aliases, &rep_rig);
                m
            };
            if !camera_only {
                rep_motion.model_name = rep_pmx.header.name.clone();
            }

            loaded.push(LoadedDataset {
                org_rig,
                cam_org_rig,
                rep_rig,
                org_motion,
                rep_motion,
            });
        }

        let mut ratios: Vec<LegRatios> = loaded
            .iter()
            .map(|d| compute_raw_leg_ratios(&d.org_rig, &d.rep_rig))
            .collect();
        let mut move_offsets = vec![MoveOffsets::default(); loaded.len()];
        let mut stance_results = vec![crate::service::stance::StanceResult::default(); loaded.len()];
        let mut avoidance_stats = vec![AvoidanceStats::default(); loaded.len()];
        let mut alignment_stats = AlignmentStats::default();
        let mut morph_counts = vec![0usize; loaded.len()];

        if !camera_only {
            // Stage 2: Compute single/multi-character leg ratios
            self.progress.on_stage(
                &rust_i18n::t!("stage.leg_ratio", locale = loc),
                1,
                total_stages,
            );
            self.check_cancel()?;
            finalize_group_leg_ratios(&mut ratios, self.config.leg.move_correction_ratio);

            // Stage 3: Move sizing
            self.progress
                .on_stage(&rust_i18n::t!("stage.move", locale = loc), 2, total_stages);
            self.check_cancel()?;
            for (idx, item) in loaded.iter_mut().enumerate() {
                let leg_off = self
                    .config
                    .leg
                    .leg_offsets
                    .get(idx)
                    .copied()
                    .unwrap_or(0.0);
                move_offsets[idx] = execute_move_sizing(
                    &item.org_rig,
                    &mut item.rep_rig,
                    &mut item.rep_motion,
                    ratios[idx],
                    leg_off,
                );
            }

            // Stage 4: Stance sizing (incl. twist dispersion)
            self.progress.on_stage(
                &rust_i18n::t!("stage.stance", locale = loc),
                3,
                total_stages,
            );
            self.check_cancel()?;
            for (idx, item) in loaded.iter_mut().enumerate() {
                let ds_cfg = &self.config.datasets[idx];
                if ds_cfg.stance.twist_dispersion {
                    self.progress.on_stage(
                        &rust_i18n::t!("stage.twist", locale = loc),
                        3,
                        total_stages,
                    );
                }
                stance_results[idx] = execute_stance_sizing(
                    &item.org_rig,
                    &item.rep_rig,
                    &item.org_motion,
                    &mut item.rep_motion,
                    ratios[idx],
                    &ds_cfg.stance,
                    &self.config.quality,
                );
            }

            // Stage 5: Rigid-body arm avoidance
            self.progress.on_stage(
                &rust_i18n::t!("stage.arm_avoidance", locale = loc),
                4,
                total_stages,
            );
            self.check_cancel()?;
            for (idx, item) in loaded.iter_mut().enumerate() {
                let ds_cfg = &self.config.datasets[idx];
                if ds_cfg.avoidance.enabled {
                    avoidance_stats[idx] = execute_arm_avoidance(
                        &item.rep_rig,
                        &mut item.rep_motion,
                        &ds_cfg.avoidance,
                        &self.config.quality,
                    );
                }
            }

            // Stage 6: Cross-character wrist / finger / floor alignment
            self.progress.on_stage(
                &rust_i18n::t!("stage.arm_alignment", locale = loc),
                5,
                total_stages,
            );
            self.check_cancel()?;
            if self.config.arm_alignment.enabled {
                let mut align_views: Vec<AlignmentDataset<'_>> = loaded
                    .iter_mut()
                    .enumerate()
                    .map(|(idx, item)| AlignmentDataset {
                        org_rig: &item.org_rig,
                        rep_rig: &item.rep_rig,
                        org_motion: &item.org_motion,
                        rep_motion: &mut item.rep_motion,
                        ratios: ratios[idx],
                        skip_arm_check: self.config.datasets[idx].stance.skip_arm_structure_check,
                    })
                    .collect();
                alignment_stats = execute_arm_alignment(
                    &mut align_views,
                    &self.config.arm_alignment,
                    &self.config.quality,
                );
            }
        }

        // Stage 7: Camera retargeting (single or multi-model)
        self.progress.on_stage(
            &rust_i18n::t!("stage.camera", locale = loc),
            6,
            total_stages,
        );
        self.check_cancel()?;

        let mut camera_report = None;
        let mut sized_camera_motion: Option<(PathBuf, VmdMotion)> = None;
        if let Some(cam_cfg) = &self.config.camera
            && !cam_cfg.motion.as_os_str().is_empty()
        {
            let mut cam_motion = VmdMotion::from_file(&cam_cfg.motion)?;
            let cam_views: Vec<CameraDataset<'_>> = loaded
                .iter()
                .enumerate()
                .map(|(idx, item)| CameraDataset {
                    org_rig: item.cam_org_rig.as_ref().unwrap_or(&item.org_rig),
                    rep_rig: &item.rep_rig,
                    org_motion: &item.org_motion,
                    rep_motion: &item.rep_motion,
                    camera_offset_y: self.config.datasets[idx].camera_offset_y,
                })
                .collect();
            let rep = execute_camera_sizing(&cam_views, &mut cam_motion, cam_cfg);
            if rep.keyframes_processed == 0 {
                self.progress
                    .on_warning(&rust_i18n::t!("warn.camera_skipped", locale = loc));
            }
            camera_report = Some(rep);
            sized_camera_motion = Some((cam_cfg.output.clone(), cam_motion));
        }

        // Stage 8: Morph remapping
        self.progress.on_stage(
            &rust_i18n::t!("stage.morph", locale = loc),
            7,
            total_stages,
        );
        self.check_cancel()?;
        if !camera_only {
            for (idx, item) in loaded.iter_mut().enumerate() {
                morph_counts[idx] =
                    apply_morph_rules(&mut item.rep_motion, &self.config.datasets[idx].morphs);
            }
        }

        // Stage 9: Write outputs
        self.progress.on_stage(
            &rust_i18n::t!("stage.write", locale = loc),
            8,
            total_stages,
        );
        self.check_cancel()?;

        let mut reports = Vec::with_capacity(loaded.len());
        for (idx, item) in loaded.into_iter().enumerate() {
            let ds_cfg = &self.config.datasets[idx];
            if !camera_only {
                if let Some(parent) = ds_cfg.output.parent()
                    && !parent.as_os_str().is_empty()
                {
                    std::fs::create_dir_all(parent)?;
                }
                item.rep_motion.to_file(&ds_cfg.output)?;
            }

            let mut warnings = Vec::new();
            if stance_results[idx].arm_sizing_skipped {
                let w = rust_i18n::t!("warn.arm_sizing_skipped", locale = loc).into_owned();
                self.progress.on_warning(&w);
                warnings.push(w);
            }

            info!(
                dataset = idx + 1,
                output = %ds_cfg.output.display(),
                bone_frames = item.rep_motion.bone_frame_count(),
                morph_frames = item.rep_motion.morph_frame_count(),
                "dataset sizing complete"
            );

            reports.push(DatasetReport {
                index: idx,
                output_path: ds_cfg.output.clone(),
                ratios: ratios[idx],
                move_offsets: move_offsets[idx],
                avoidance: avoidance_stats[idx],
                bone_frames_out: item.rep_motion.bone_frame_count(),
                morph_frames_out: item.rep_motion.morph_frame_count(),
                morph_rules_applied: morph_counts[idx],
                executed_stance_passes: stance_results[idx].executed_passes.clone(),
                warnings,
            });
        }

        if let Some((cam_out, cam_motion)) = sized_camera_motion {
            if let Some(parent) = cam_out.parent()
                && !parent.as_os_str().is_empty()
            {
                std::fs::create_dir_all(parent)?;
            }
            cam_motion.to_file(&cam_out)?;
        }

        self.progress.on_stage(
            &rust_i18n::t!("stage.done", locale = loc),
            total_stages,
            total_stages,
        );

        Ok(SizingReport {
            elapsed: start.elapsed(),
            datasets: reports,
            alignment: alignment_stats,
            camera: camera_report,
        })
    }
}

/// Runs the core sizing passes completely in memory (ideal for library callers, GUI, and tests).
pub fn size_motion_in_memory(
    org_pmx: &PmxModel,
    rep_pmx: &PmxModel,
    org_motion: &VmdMotion,
    stance: &crate::config::StanceOptions,
    leg: &crate::config::LegOptions,
    quality: &crate::config::QualityOptions,
    morphs: &[crate::config::MorphRule],
) -> (VmdMotion, LegRatios, MoveOffsets) {
    let aliases = BoneAliasResolver::with_custom(&Default::default());
    let org_rig = SizingRig::from_pmx(org_pmx, &aliases);
    let mut rep_rig = SizingRig::from_pmx(rep_pmx, &aliases);

    let mut rep_motion = org_motion.clone();
    rep_motion.model_name = rep_pmx.header.name.clone();
    remap_motion_bone_names(&mut rep_motion, &aliases, &rep_rig);

    let mut ratios = [compute_raw_leg_ratios(&org_rig, &rep_rig)];
    finalize_group_leg_ratios(&mut ratios, leg.move_correction_ratio);

    let leg_off = leg.leg_offsets.first().copied().unwrap_or(0.0);
    let offsets = execute_move_sizing(&org_rig, &mut rep_rig, &mut rep_motion, ratios[0], leg_off);
    let _ = execute_stance_sizing(
        &org_rig,
        &rep_rig,
        org_motion,
        &mut rep_motion,
        ratios[0],
        stance,
        quality,
    );
    apply_morph_rules(&mut rep_motion, morphs);

    (rep_motion, ratios[0], offsets)
}

/// Re-keys VMD bone tracks when source motion names differ from target PMX bone names
/// (for example, retargeting a Japanese VMD onto an English-rigged PMX model).
fn remap_motion_bone_names(
    motion: &mut VmdMotion,
    source_aliases: &BoneAliasResolver,
    target_rig: &SizingRig,
) {
    let mut remapped = BTreeMap::new();
    for (orig_name, mut track) in std::mem::take(&mut motion.bones) {
        let mapped = {
            let canonical = source_aliases.canonicalize(&orig_name);
            target_rig
                .id(canonical)
                .map(|id| target_rig.bone(id).model_name.clone())
        };
        let new_name = match mapped {
            Some(name) => {
                if name != orig_name {
                    track.raw_name = None;
                }
                name
            }
            None => orig_name,
        };
        remapped.insert(new_name, track);
    }
    motion.bones = remapped;
}
