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
use crate::i18n::{Msg, text};
use crate::rig::{ModelProportions, SizingRig};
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
        }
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
        let locale = self.config.locale;
        let total_stages = 6usize;

        if self.config.datasets.is_empty() {
            return Err(CoreError::Config("at least one dataset is required".into()));
        }

        // Stage 1: Load models & motions
        self.progress
            .on_stage(text(locale, Msg::StageLoad), 0, total_stages);
        self.check_cancel()?;

        struct LoadedDataset {
            org_rig: SizingRig,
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

            let org_motion = load_motion_file(&ds.motion)?;
            let mut rep_motion = org_motion.clone();
            rep_motion.model_name = rep_pmx.header.name.clone();
            // Remap source track names to target model's bone names if aliased (e.g. JP <-> EN)
            remap_motion_bone_names(&mut rep_motion, &org_aliases, &rep_rig);

            loaded.push(LoadedDataset {
                org_rig,
                rep_rig,
                org_motion,
                rep_motion,
            });
        }

        // Stage 2: Compute single/multi-character leg ratios
        self.progress
            .on_stage(text(locale, Msg::StageLegRatio), 1, total_stages);
        self.check_cancel()?;

        let mut ratios: Vec<LegRatios> = loaded
            .iter()
            .map(|d| compute_raw_leg_ratios(&d.org_rig, &d.rep_rig))
            .collect();
        finalize_group_leg_ratios(&mut ratios, self.config.leg.move_correction_ratio);

        // Stage 3: Move sizing
        self.progress
            .on_stage(text(locale, Msg::StageMove), 2, total_stages);
        self.check_cancel()?;

        let mut move_offsets = Vec::with_capacity(loaded.len());
        for (idx, item) in loaded.iter_mut().enumerate() {
            let leg_off = self
                .config
                .leg
                .leg_offsets
                .get(idx)
                .copied()
                .unwrap_or(0.0);
            let off = execute_move_sizing(
                &item.org_rig,
                &mut item.rep_rig,
                &mut item.rep_motion,
                ratios[idx],
                leg_off,
            );
            move_offsets.push(off);
        }

        // Stage 4: Stance sizing (incl. twist dispersion)
        self.progress
            .on_stage(text(locale, Msg::StageStance), 3, total_stages);
        self.check_cancel()?;

        let mut stance_results = Vec::with_capacity(loaded.len());
        for (idx, item) in loaded.iter_mut().enumerate() {
            let ds_cfg = &self.config.datasets[idx];
            if ds_cfg.stance.twist_dispersion {
                self.progress
                    .on_stage(text(locale, Msg::StageTwist), 3, total_stages);
            }
            let st = execute_stance_sizing(
                &item.org_rig,
                &item.rep_rig,
                &item.org_motion,
                &mut item.rep_motion,
                ratios[idx],
                &ds_cfg.stance,
                &self.config.quality,
            );
            stance_results.push(st);
        }

        // Stage 5: Morph remapping
        self.progress
            .on_stage(text(locale, Msg::StageMorph), 4, total_stages);
        self.check_cancel()?;

        let mut morph_counts = Vec::with_capacity(loaded.len());
        for (idx, item) in loaded.iter_mut().enumerate() {
            let applied = apply_morph_rules(&mut item.rep_motion, &self.config.datasets[idx].morphs);
            morph_counts.push(applied);
        }

        // Stage 6: Write outputs
        self.progress
            .on_stage(text(locale, Msg::StageWrite), 5, total_stages);
        self.check_cancel()?;

        let mut reports = Vec::with_capacity(loaded.len());
        for (idx, item) in loaded.into_iter().enumerate() {
            let ds_cfg = &self.config.datasets[idx];
            if let Some(parent) = ds_cfg.output.parent()
                && !parent.as_os_str().is_empty()
            {
                std::fs::create_dir_all(parent)?;
            }
            item.rep_motion.to_file(&ds_cfg.output)?;

            let mut warnings = Vec::new();
            if stance_results[idx].arm_sizing_skipped {
                let w = text(locale, Msg::ArmSizingSkipped).to_string();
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
                bone_frames_out: item.rep_motion.bone_frame_count(),
                morph_frames_out: item.rep_motion.morph_frame_count(),
                morph_rules_applied: morph_counts[idx],
                executed_stance_passes: stance_results[idx].executed_passes.clone(),
                warnings,
            });
        }

        self.progress
            .on_stage(text(locale, Msg::SizingDone), total_stages, total_stages);

        Ok(SizingReport {
            elapsed: start.elapsed(),
            datasets: reports,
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
