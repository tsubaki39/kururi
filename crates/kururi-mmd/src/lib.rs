//! MMD binary and text format IO for Kururi.
//!
//! Supports immutable parsing of PMX 2.0/2.1 models, bidirectional reading/writing
//! of VMD 0002 motion/camera files, VPD pose reading, and UTF-8/Shift_JIS CSV export/import.

pub mod csv_io;
pub mod encoding;
pub mod error;
pub mod pmx;
pub mod vmd;
pub mod vpd;

pub use error::{MmdError, Result};
pub use pmx::{
    Bone, BoneFlags, BoneGrant, BoneTail, DisplayElement, DisplaySlot, IkData, IkLink, Joint,
    Material, Morph, MorphData, MorphPanel, PmxHeader, PmxModel, PmxTextEncoding, RigidBody,
    RigidBodyMode, RigidBodyShape, SoftBody, Vertex, VertexDeform,
};
pub use vmd::{
    BoneInterpolation, BoneKeyframe, BoneTrack, CameraInterpolation, CameraKeyframe, CubicBezier,
    IkToggle, LightKeyframe, MorphKeyframe, MorphTrack, ShadowKeyframe, ShowIkKeyframe, VmdMotion,
};
