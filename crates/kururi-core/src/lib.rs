//! Core kinematics, retargeting, and motion sizing engine for Kururi.

rust_i18n::i18n!("../../locales/core", fallback = "en-US");

pub mod bezier;
pub mod bone_alias;
pub mod collision;
pub mod config;
pub mod error;
pub mod filter;
pub mod i18n;
pub mod kinematics;
pub mod math;
pub mod rig;
pub mod service;

pub use bone_alias::BoneAliasResolver;
pub use collision::{AvoidanceAxis, CollisionQuery, RigidBodyWorldTransform};
pub use config::{
    ArmAlignmentOptions, ArmAvoidanceOptions, BatchConfig, CameraOptions, CancellationToken,
    DatasetConfig, LegOptions, MorphRule, NullProgress, ProgressReporter, QualityOptions,
    SizingJobConfig, StanceOptions,
};
pub use error::{CoreError, Result};
pub use i18n::Locale;
pub use rig::{BoneChain, BoneId, ModelProportions, RigRigidBody, SizingRig};
pub use service::{
    CameraReport, DatasetReport, MotionInspectReport, PmxInspectReport, SizingPipeline,
    SizingReport, inspect_motion, inspect_pmx, load_motion_file, size_motion_in_memory,
};
