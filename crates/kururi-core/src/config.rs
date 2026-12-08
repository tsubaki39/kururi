use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use serde::{Deserialize, Serialize};

use crate::error::{CoreError, Result};
use crate::i18n::Locale;

/// Thread-safe cooperative cancellation token for long-running sizing jobs.
#[derive(Debug, Clone, Default)]
pub struct CancellationToken(Arc<AtomicBool>);

impl CancellationToken {
    pub fn new() -> Self {
        Self(Arc::new(AtomicBool::new(false)))
    }

    pub fn cancel(&self) {
        self.0.store(true, Ordering::SeqCst);
    }

    pub fn is_cancelled(&self) -> bool {
        self.0.load(Ordering::SeqCst)
    }
}

/// Progress callback interface decoupled from CLI / GUI frontends.
pub trait ProgressReporter: Send + Sync {
    fn on_stage(&self, message: &str, completed: usize, total: usize);
    fn on_warning(&self, message: &str);
}

/// No-op progress reporter for headless/library usage.
#[derive(Debug, Default, Clone, Copy)]
pub struct NullProgress;

impl ProgressReporter for NullProgress {
    fn on_stage(&self, _message: &str, _completed: usize, _total: usize) {}
    fn on_warning(&self, _message: &str) {}
}

/// Fine-grained toggles for stance correction passes.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct StanceOptions {
    pub enabled: bool,
    pub center_xz: bool,
    pub upper_body: bool,
    pub lower_body: bool,
    pub leg_ik: bool,
    pub toe: bool,
    pub toe_ik: bool,
    pub shoulder: bool,
    pub arm_stance: bool,
    pub twist_dispersion: bool,
    pub center_y: bool,
    pub skip_arm_structure_check: bool,
}

impl Default for StanceOptions {
    fn default() -> Self {
        Self {
            enabled: true,
            center_xz: true,
            upper_body: true,
            lower_body: true,
            leg_ik: true,
            toe: true,
            toe_ik: true,
            shoulder: true,
            arm_stance: true,
            twist_dispersion: false,
            center_y: true,
            skip_arm_structure_check: false,
        }
    }
}

impl StanceOptions {
    pub fn minimal() -> Self {
        Self {
            enabled: false,
            center_xz: false,
            upper_body: false,
            lower_body: false,
            leg_ik: false,
            toe: false,
            toe_ik: false,
            shoulder: false,
            arm_stance: true,
            twist_dispersion: false,
            center_y: false,
            skip_arm_structure_check: false,
        }
    }
}

/// Morph rename/scaling/merging rule (`source -> target * scale`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MorphRule {
    pub source: String,
    pub target: String,
    #[serde(default = "default_one")]
    pub scale: f32,
}

fn default_one() -> f32 {
    1.0
}

/// Movement scaling & leg stance offset configuration.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct LegOptions {
    /// Global horizontal movement multiplier (1.0 = exact leg-length ratio).
    pub move_correction_ratio: f64,
    /// Per-dataset outward leg IK X offset adjustments.
    pub leg_offsets: Vec<f64>,
}

impl Default for LegOptions {
    fn default() -> Self {
        Self {
            move_correction_ratio: 1.0,
            leg_offsets: Vec::new(),
        }
    }
}

/// Numerical quality & filtering parameters.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct QualityOptions {
    /// Minimum cutoff frequency (Hz) for quaternion 1-Euro smoothing during twist dispersion.
    pub smoothing_min_cutoff: f64,
    /// Speed coefficient (beta) for 1-Euro smoothing.
    pub smoothing_beta: f64,
    /// Keyframe reduction error tolerance in degrees for twist/stance curves.
    pub keyframe_angle_tolerance_deg: f64,
    /// Maximum iterations for CCD-IK solves.
    pub ik_max_iterations: usize,
    /// Rotation damping factor per CCD-IK step (0.1..=1.0).
    pub ik_damping: f64,
}

impl Default for QualityOptions {
    fn default() -> Self {
        Self {
            smoothing_min_cutoff: 1.5,
            smoothing_beta: 0.01,
            keyframe_angle_tolerance_deg: 0.35,
            ik_max_iterations: 20,
            ik_damping: 0.85,
        }
    }
}

/// Configuration for rigid-body arm collision avoidance.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ArmAvoidanceOptions {
    pub enabled: bool,
    /// Auto-synthesize head bounding sphere from `頭` mesh vertices.
    pub auto_head: bool,
    /// Additional static PMX rigid body names (exact or substring match).
    pub target_rigidbodies: Vec<String>,
    /// Safety margin multiplier around rigid bodies (default 1.05).
    pub margin_scale: f64,
}

impl Default for ArmAvoidanceOptions {
    fn default() -> Self {
        Self {
            enabled: false,
            auto_head: true,
            target_rigidbodies: Vec::new(),
            margin_scale: 1.05,
        }
    }
}

/// Configuration for wrist, finger, floor, and multi-character arm contact alignment.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ArmAlignmentOptions {
    pub enabled: bool,
    pub wrist: bool,
    pub finger: bool,
    pub floor: bool,
    /// Proximity threshold (in normalized palm units) for wrist-to-wrist & multi-character contact.
    pub wrist_distance: f64,
    /// Proximity threshold (in normalized palm units) for finger-to-finger contact.
    pub finger_distance: f64,
    /// Proximity threshold (in normalized palm units) for hand-to-floor contact.
    pub floor_distance: f64,
    /// Smoothstep blend zone width relative to threshold (`0.0..=1.0`, default `0.25`).
    pub blend_window: f64,
    /// Allow shoulder (`左肩`/`右肩`) participation when arm reach alone is tight.
    pub allow_shoulder_ik: bool,
}

impl Default for ArmAlignmentOptions {
    fn default() -> Self {
        Self {
            enabled: false,
            wrist: true,
            finger: false,
            floor: false,
            wrist_distance: 1.7,
            finger_distance: 1.4,
            floor_distance: 1.8,
            blend_window: 0.25,
            allow_shoulder_ik: true,
        }
    }
}

/// Configuration for single- and multi-character camera retargeting.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct CameraOptions {
    /// Input camera `.vmd` path.
    pub motion: PathBuf,
    /// Output sized camera `.vmd` path.
    pub output: PathBuf,
    /// Skip character sizing and treat each dataset's `motion` as already-sized target motion
    /// (with `source_motion` or original `motion` for source framing).
    pub camera_only: bool,
    /// Optional clamp on camera distance scale (`[1/limit, limit]`; `None` or `>= 5.0` = unlimited).
    pub distance_limit: Option<f64>,
    /// Viewport aspect ratio (`width / height`, default `16.0 / 9.0`).
    pub aspect_ratio: f64,
    /// Iteratively refine distance/FOV if target model still clips vertically.
    pub refine_vertical_framing: bool,
}

impl Default for CameraOptions {
    fn default() -> Self {
        Self {
            motion: PathBuf::new(),
            output: PathBuf::new(),
            camera_only: false,
            distance_limit: None,
            aspect_ratio: 16.0 / 9.0,
            refine_vertical_framing: true,
        }
    }
}

/// Single character dataset within a sizing job (multi-character jobs contain multiple entries).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DatasetConfig {
    pub motion: PathBuf,
    /// Optional already-sized target motion (used only when `camera.camera_only = true`).
    #[serde(default)]
    pub target_motion: Option<PathBuf>,
    pub source_model: PathBuf,
    pub target_model: PathBuf,
    pub output: PathBuf,
    #[serde(default)]
    pub stance: StanceOptions,
    #[serde(default)]
    pub avoidance: ArmAvoidanceOptions,
    #[serde(default)]
    pub morphs: Vec<MorphRule>,
    #[serde(default)]
    pub source_bone_aliases: HashMap<String, String>,
    #[serde(default)]
    pub target_bone_aliases: HashMap<String, String>,
    /// Optional separate source model the camera VMD was authored for (defaults to `source_model`).
    #[serde(default)]
    pub camera_source_model: Option<PathBuf>,
    /// Vertical Y offset adjustment for this character during camera framing.
    #[serde(default)]
    pub camera_offset_y: f64,
}

/// Complete declarative configuration for one sizing job (single or multi-character).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SizingJobConfig {
    #[serde(default)]
    pub locale: Locale,
    #[serde(default)]
    pub threads: Option<usize>,
    #[serde(default)]
    pub leg: LegOptions,
    #[serde(default)]
    pub arm_alignment: ArmAlignmentOptions,
    #[serde(default)]
    pub camera: Option<CameraOptions>,
    #[serde(default)]
    pub quality: QualityOptions,
    pub datasets: Vec<DatasetConfig>,
}

impl SizingJobConfig {
    /// Loads a sizing job from a `.toml` or `.json` file.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let raw = std::fs::read_to_string(path)?;
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        match ext.as_str() {
            "json" => serde_json::from_str(&raw).map_err(|e| CoreError::Config(e.to_string())),
            _ => toml::from_str(&raw).map_err(|e| CoreError::Config(e.to_string())),
        }
    }

    /// Generates an annotated sample TOML configuration template.
    pub fn sample_toml() -> &'static str {
        r#"# Kururi Motion Sizing Configuration
locale = "zh-cn" # "zh-cn" | "ja-jp" | "en-us"
# threads = 8    # Omit to use all available CPU cores

[leg]
move_correction_ratio = 1.0
leg_offsets = [0.0]

[arm_alignment]
enabled = false
wrist = true
finger = false
floor = false
wrist_distance = 1.7
finger_distance = 1.4
floor_distance = 1.8
blend_window = 0.25
allow_shoulder_ik = true

# Optional camera retargeting:
# [camera]
# motion = "input/camera.vmd"
# output = "output/camera_sized.vmd"
# camera_only = false
# # distance_limit = 2.0
# aspect_ratio = 1.7777778
# refine_vertical_framing = true

[quality]
smoothing_min_cutoff = 1.5
smoothing_beta = 0.01
keyframe_angle_tolerance_deg = 0.35
ik_max_iterations = 20
ik_damping = 0.85

[[datasets]]
motion = "input/dance.vmd"
source_model = "models/source.pmx"
target_model = "models/target.pmx"
output = "output/dance_sized.vmd"
camera_offset_y = 0.0

[datasets.stance]
enabled = true
center_xz = true
upper_body = true
lower_body = true
leg_ik = true
toe = true
toe_ik = true
shoulder = true
arm_stance = true
twist_dispersion = true
center_y = true
skip_arm_structure_check = false

[datasets.avoidance]
enabled = false
auto_head = true
target_rigidbodies = []
margin_scale = 1.05

# Optional morph remapping / scaling:
# [[datasets.morphs]]
# source = "あ"
# target = "あ2"
# scale = 0.8

# Optional custom bone aliases (alias = "canonical MMD bone"):
# [datasets.target_bone_aliases]
# "CustomLeftArm" = "左腕"
"#
    }
}

/// Batch configuration running multiple independent sizing jobs.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BatchConfig {
    #[serde(default)]
    pub locale: Locale,
    #[serde(default)]
    pub threads: Option<usize>,
    pub jobs: Vec<SizingJobConfig>,
}

impl BatchConfig {
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let raw = std::fs::read_to_string(path)?;
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        match ext.as_str() {
            "json" => serde_json::from_str(&raw).map_err(|e| CoreError::Config(e.to_string())),
            _ => toml::from_str(&raw).map_err(|e| CoreError::Config(e.to_string())),
        }
    }

    pub fn sample_toml() -> &'static str {
        r#"# Kururi Batch Sizing Configuration
locale = "zh-cn"

[[jobs]]
[[jobs.datasets]]
motion = "input/song1.vmd"
source_model = "models/source.pmx"
target_model = "models/target_a.pmx"
output = "output/song1_target_a.vmd"

[jobs.datasets.stance]
enabled = true
twist_dispersion = true

[[jobs]]
[[jobs.datasets]]
motion = "input/song2.vmd"
source_model = "models/source.pmx"
target_model = "models/target_b.pmx"
output = "output/song2_target_b.vmd"
"#
    }
}
