use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufWriter, Cursor, Read, Seek, Write};
use std::path::Path;

use byteorder::{LittleEndian, ReadBytesExt, WriteBytesExt};
use glam::{Quat, Vec3};
use serde::{Deserialize, Serialize};

use crate::encoding::{decode_fixed_sjis, encode_fixed_sjis};
use crate::error::{MmdError, Result};

const VMD_HEADER_SIG: &[u8; 30] = b"Vocaloid Motion Data 0002\0\0\0\0\0";
const CAMERA_MODEL_BYTES: &[u8; 20] = b"\x83J\x83\x81\x83\x89\x81E\x8f\xc6\x96\xbe\x00on Data";

/// Single-channel MMD cubic Bezier interpolation control points in `[0, 127]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CubicBezier {
    pub x1: u8,
    pub y1: u8,
    pub x2: u8,
    pub y2: u8,
}

impl CubicBezier {
    /// Standard MMD linear interpolation `(20, 20) -> (107, 107)`.
    pub const LINEAR: Self = Self {
        x1: 20,
        y1: 20,
        x2: 107,
        y2: 107,
    };

    #[inline]
    pub fn new(x1: u8, y1: u8, x2: u8, y2: u8) -> Self {
        Self {
            x1: x1.min(127),
            y1: y1.min(127),
            x2: x2.min(127),
            y2: y2.min(127),
        }
    }
}

impl Default for CubicBezier {
    fn default() -> Self {
        Self::LINEAR
    }
}

/// Four-channel bone interpolation (X, Y, Z translation + R rotation).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct BoneInterpolation {
    pub x: CubicBezier,
    pub y: CubicBezier,
    pub z: CubicBezier,
    pub r: CubicBezier,
}

impl BoneInterpolation {
    /// Decodes the standard 64-byte MMD bone interpolation block.
    pub fn from_raw_64(raw: &[u8; 64]) -> Self {
        // Authoritative MMD slots (row 0 = X, row 1 = Y, row 2 = Z, row 3 = R):
        Self {
            x: CubicBezier::new(raw[0], raw[4], raw[8], raw[12]),
            y: CubicBezier::new(raw[16], raw[20], raw[24], raw[28]),
            z: CubicBezier::new(raw[32], raw[36], raw[40], raw[44]),
            r: CubicBezier::new(raw[48], raw[52], raw[56], raw[60]),
        }
    }

    /// Encodes into the standard 64-byte MMD redundant interpolation matrix.
    pub fn to_raw_64(self) -> [u8; 64] {
        let mut m = [0u8; 64];
        // Row 0: [X_x1, Y_x1, Z_x1, R_x1, X_y1, Y_y1, Z_y1, R_y1, X_x2, Y_x2, Z_x2, R_x2, X_y2, Y_y2, Z_y2, R_y2]
        m[0] = self.x.x1;
        m[1] = self.y.x1;
        m[2] = self.z.x1;
        m[3] = self.r.x1;
        m[4] = self.x.y1;
        m[5] = self.y.y1;
        m[6] = self.z.y1;
        m[7] = self.r.y1;
        m[8] = self.x.x2;
        m[9] = self.y.x2;
        m[10] = self.z.x2;
        m[11] = self.r.x2;
        m[12] = self.x.y2;
        m[13] = self.y.y2;
        m[14] = self.z.y2;
        m[15] = self.r.y2;

        // Row 1 (shifted left by 1)
        m.copy_within(1..16, 16);
        m[31] = 1;
        // Row 2 (shifted left by 2)
        m.copy_within(2..16, 32);
        m[46] = 1;
        m[47] = 0;
        // Row 3 (shifted left by 3)
        m.copy_within(3..16, 48);
        m[61] = 1;
        m[62] = 0;
        m[63] = 0;

        m
    }
}

/// Six-channel camera interpolation (X, Y, Z, Rotation, Distance, FOV).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct CameraInterpolation {
    pub x: CubicBezier,
    pub y: CubicBezier,
    pub z: CubicBezier,
    pub r: CubicBezier,
    pub distance: CubicBezier,
    pub fov: CubicBezier,
}

impl CameraInterpolation {
    /// Decodes the 24-byte MMD camera interpolation block (`[x1, x2, y1, y2]` × 6).
    pub fn from_raw_24(raw: &[u8; 24]) -> Self {
        let read_ch = |off: usize| CubicBezier::new(raw[off], raw[off + 2], raw[off + 1], raw[off + 3]);
        Self {
            x: read_ch(0),
            y: read_ch(4),
            z: read_ch(8),
            r: read_ch(12),
            distance: read_ch(16),
            fov: read_ch(20),
        }
    }

    /// Encodes into the 24-byte MMD camera interpolation block.
    pub fn to_raw_24(self) -> [u8; 24] {
        let mut out = [0u8; 24];
        let channels = [self.x, self.y, self.z, self.r, self.distance, self.fov];
        for (i, ch) in channels.into_iter().enumerate() {
            let off = i * 4;
            out[off] = ch.x1;
            out[off + 1] = ch.x2;
            out[off + 2] = ch.y1;
            out[off + 3] = ch.y2;
        }
        out
    }
}

/// Single bone keyframe.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoneKeyframe {
    pub frame: u32,
    pub position: Vec3,
    pub rotation: Quat,
    pub interpolation: BoneInterpolation,
}

impl BoneKeyframe {
    pub fn identity(frame: u32) -> Self {
        Self {
            frame,
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            interpolation: BoneInterpolation::default(),
        }
    }
}

/// Sorted bone keyframe track supporting $O(\log K)$ lookup and bracket search.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BoneTrack {
    /// Preserves raw Shift_JIS bytes when loaded from VMD for lossless round-trip.
    pub raw_name: Option<[u8; 15]>,
    keyframes: Vec<BoneKeyframe>,
}

impl BoneTrack {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.keyframes.is_empty()
    }

    pub fn len(&self) -> usize {
        self.keyframes.len()
    }

    pub fn keyframes(&self) -> &[BoneKeyframe] {
        &self.keyframes
    }

    pub fn keyframes_mut(&mut self) -> &mut [BoneKeyframe] {
        &mut self.keyframes
    }

    pub fn frame_numbers(&self) -> Vec<u32> {
        self.keyframes.iter().map(|k| k.frame).collect()
    }

    pub fn last_frame(&self) -> Option<u32> {
        self.keyframes.last().map(|k| k.frame)
    }

    pub fn get(&self, frame: u32) -> Option<&BoneKeyframe> {
        self.keyframes
            .binary_search_by_key(&frame, |k| k.frame)
            .ok()
            .map(|idx| &self.keyframes[idx])
    }

    pub fn get_mut(&mut self, frame: u32) -> Option<&mut BoneKeyframe> {
        self.keyframes
            .binary_search_by_key(&frame, |k| k.frame)
            .ok()
            .map(|idx| &mut self.keyframes[idx])
    }

    /// Inserts or replaces a keyframe while maintaining strict frame-number ordering.
    pub fn insert(&mut self, kf: BoneKeyframe) {
        match self.keyframes.binary_search_by_key(&kf.frame, |k| k.frame) {
            Ok(idx) => self.keyframes[idx] = kf,
            Err(idx) => self.keyframes.insert(idx, kf),
        }
    }

    /// Removes the keyframe at `frame` if present.
    pub fn remove(&mut self, frame: u32) -> Option<BoneKeyframe> {
        self.keyframes
            .binary_search_by_key(&frame, |k| k.frame)
            .ok()
            .map(|idx| self.keyframes.remove(idx))
    }

    /// Replaces the entire track with sorted keyframes (deduplicating by frame number).
    pub fn set_keyframes(&mut self, mut keyframes: Vec<BoneKeyframe>) {
        keyframes.sort_by_key(|k| k.frame);
        keyframes.dedup_by_key(|k| k.frame);
        self.keyframes = keyframes;
    }

    /// Finds the exact keyframe or the surrounding `(prev, next)` bracket in $O(\log K)$.
    pub fn find_brackets(&self, frame: u32) -> (Option<&BoneKeyframe>, Option<&BoneKeyframe>) {
        if self.keyframes.is_empty() {
            return (None, None);
        }
        match self.keyframes.binary_search_by_key(&frame, |k| k.frame) {
            Ok(idx) => (Some(&self.keyframes[idx]), Some(&self.keyframes[idx])),
            Err(idx) => {
                let prev = idx.checked_sub(1).map(|i| &self.keyframes[i]);
                let next = self.keyframes.get(idx);
                (prev, next)
            }
        }
    }
}

/// Single morph keyframe.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MorphKeyframe {
    pub frame: u32,
    pub weight: f32,
}

/// Sorted morph keyframe track supporting $O(\log K)$ lookup.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MorphTrack {
    pub raw_name: Option<[u8; 15]>,
    keyframes: Vec<MorphKeyframe>,
}

impl MorphTrack {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.keyframes.is_empty()
    }

    pub fn len(&self) -> usize {
        self.keyframes.len()
    }

    pub fn keyframes(&self) -> &[MorphKeyframe] {
        &self.keyframes
    }

    pub fn get(&self, frame: u32) -> Option<&MorphKeyframe> {
        self.keyframes
            .binary_search_by_key(&frame, |k| k.frame)
            .ok()
            .map(|idx| &self.keyframes[idx])
    }

    pub fn insert(&mut self, kf: MorphKeyframe) {
        match self.keyframes.binary_search_by_key(&kf.frame, |k| k.frame) {
            Ok(idx) => self.keyframes[idx] = kf,
            Err(idx) => self.keyframes.insert(idx, kf),
        }
    }

    pub fn set_keyframes(&mut self, mut keyframes: Vec<MorphKeyframe>) {
        keyframes.sort_by_key(|k| k.frame);
        keyframes.dedup_by_key(|k| k.frame);
        self.keyframes = keyframes;
    }

    /// Evaluates linear morph weight at `frame`.
    pub fn evaluate(&self, frame: u32) -> f32 {
        if self.keyframes.is_empty() {
            return 0.0;
        }
        match self.keyframes.binary_search_by_key(&frame, |k| k.frame) {
            Ok(idx) => self.keyframes[idx].weight,
            Err(0) => self.keyframes[0].weight,
            Err(idx) if idx >= self.keyframes.len() => self.keyframes[self.keyframes.len() - 1].weight,
            Err(idx) => {
                let a = self.keyframes[idx - 1];
                let b = self.keyframes[idx];
                let t = (frame - a.frame) as f32 / (b.frame - a.frame) as f32;
                a.weight + (b.weight - a.weight) * t
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraKeyframe {
    pub frame: u32,
    pub distance: f32,
    pub position: Vec3,
    /// Camera rotation in radians (VMD binary convention).
    pub rotation: Vec3,
    pub interpolation: CameraInterpolation,
    pub fov: u32,
    pub orthographic: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LightKeyframe {
    pub frame: u32,
    pub color: Vec3,
    pub direction: Vec3,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShadowKeyframe {
    pub frame: u32,
    pub mode: u8,
    pub distance: f32,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IkToggle {
    pub name: String,
    pub raw_name: Option<[u8; 20]>,
    pub enabled: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShowIkKeyframe {
    pub frame: u32,
    pub visible: bool,
    pub ik_toggles: Vec<IkToggle>,
}

/// Complete VMD 0002 motion container.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct VmdMotion {
    pub model_name: String,
    pub bones: BTreeMap<String, BoneTrack>,
    pub morphs: BTreeMap<String, MorphTrack>,
    pub cameras: Vec<CameraKeyframe>,
    pub lights: Vec<LightKeyframe>,
    pub shadows: Vec<ShadowKeyframe>,
    pub show_iks: Vec<ShowIkKeyframe>,
}

impl VmdMotion {
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self> {
        let bytes = std::fs::read(path)?;
        Self::from_bytes(&bytes)
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut cursor = Cursor::new(bytes);
        Self::from_reader(&mut cursor)
    }

    pub fn to_file(&self, path: impl AsRef<Path>) -> Result<()> {
        let file = File::create(path)?;
        let mut writer = BufWriter::new(file);
        self.write_to(&mut writer)?;
        writer.flush()?;
        Ok(())
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>> {
        let mut buf = Vec::new();
        self.write_to(&mut buf)?;
        Ok(buf)
    }

    pub fn bone_frame_count(&self) -> usize {
        self.bones.values().map(BoneTrack::len).sum()
    }

    pub fn morph_frame_count(&self) -> usize {
        self.morphs.values().map(MorphTrack::len).sum()
    }

    pub fn last_frame(&self) -> u32 {
        let bone_max = self
            .bones
            .values()
            .filter_map(BoneTrack::last_frame)
            .max()
            .unwrap_or(0);
        let morph_max = self
            .morphs
            .values()
            .filter_map(|t| t.keyframes().last().map(|k| k.frame))
            .max()
            .unwrap_or(0);
        let cam_max = self.cameras.iter().map(|c| c.frame).max().unwrap_or(0);
        bone_max.max(morph_max).max(cam_max)
    }

    pub fn from_reader<R: Read + Seek>(reader: &mut R) -> Result<Self> {
        let mut sig = [0u8; 30];
        reader
            .read_exact(&mut sig)
            .map_err(|_| MmdError::UnexpectedEof {
                context: "vmd signature",
                offset: 0,
            })?;
        if !sig.starts_with(b"Vocaloid Motion Data") {
            return Err(MmdError::InvalidSignature {
                expected: "Vocaloid Motion Data 0002",
                found: sig.to_vec(),
            });
        }

        let mut model_bytes = [0u8; 20];
        reader
            .read_exact(&mut model_bytes)
            .map_err(|_| MmdError::UnexpectedEof {
                context: "vmd model_name",
                offset: 30,
            })?;
        let model_name = decode_fixed_sjis(&model_bytes);

        let mut motion = Self {
            model_name,
            ..Self::default()
        };

        // Bone frames
        let bone_count = reader.read_u32::<LittleEndian>().unwrap_or(0) as usize;
        let mut raw_bones: BTreeMap<String, ([u8; 15], Vec<BoneKeyframe>)> = BTreeMap::new();
        for _ in 0..bone_count {
            let off = reader.stream_position().unwrap_or(0);
            let mut raw_name = [0u8; 15];
            reader
                .read_exact(&mut raw_name)
                .map_err(|_| MmdError::UnexpectedEof {
                    context: "bone.name",
                    offset: off,
                })?;
            let name = decode_fixed_sjis(&raw_name);
            let frame = reader.read_u32::<LittleEndian>()?;
            let px = reader.read_f32::<LittleEndian>()?;
            let py = reader.read_f32::<LittleEndian>()?;
            let pz = reader.read_f32::<LittleEndian>()?;
            let qx = reader.read_f32::<LittleEndian>()?;
            let qy = reader.read_f32::<LittleEndian>()?;
            let qz = reader.read_f32::<LittleEndian>()?;
            let qw = reader.read_f32::<LittleEndian>()?;
            let mut interp_raw = [0u8; 64];
            reader.read_exact(&mut interp_raw)?;

            let rotation = Quat::from_xyzw(qx, qy, qz, qw);
            let rotation = if rotation.length_squared() > 1e-12 {
                rotation.normalize()
            } else {
                Quat::IDENTITY
            };

            let entry = raw_bones.entry(name).or_insert_with(|| (raw_name, Vec::new()));
            entry.1.push(BoneKeyframe {
                frame,
                position: Vec3::new(px, py, pz),
                rotation,
                interpolation: BoneInterpolation::from_raw_64(&interp_raw),
            });
        }
        for (name, (raw_name, kfs)) in raw_bones {
            let mut track = BoneTrack {
                raw_name: Some(raw_name),
                keyframes: Vec::new(),
            };
            track.set_keyframes(kfs);
            motion.bones.insert(name, track);
        }

        // Morph frames
        if let Ok(morph_count) = reader.read_u32::<LittleEndian>() {
            let mut raw_morphs: BTreeMap<String, ([u8; 15], Vec<MorphKeyframe>)> = BTreeMap::new();
            for _ in 0..morph_count {
                let mut raw_name = [0u8; 15];
                reader.read_exact(&mut raw_name)?;
                let name = decode_fixed_sjis(&raw_name);
                let frame = reader.read_u32::<LittleEndian>()?;
                let weight = reader.read_f32::<LittleEndian>()?;
                let entry = raw_morphs
                    .entry(name)
                    .or_insert_with(|| (raw_name, Vec::new()));
                entry.1.push(MorphKeyframe { frame, weight });
            }
            for (name, (raw_name, kfs)) in raw_morphs {
                let mut track = MorphTrack {
                    raw_name: Some(raw_name),
                    keyframes: Vec::new(),
                };
                track.set_keyframes(kfs);
                motion.morphs.insert(name, track);
            }
        }

        // Camera frames (optional EOF tolerant)
        if let Ok(cam_count) = reader.read_u32::<LittleEndian>() {
            motion.cameras.reserve(cam_count as usize);
            for _ in 0..cam_count {
                let frame = reader.read_u32::<LittleEndian>()?;
                let distance = reader.read_f32::<LittleEndian>()?;
                let position = Vec3::new(
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                );
                let rotation = Vec3::new(
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                );
                let mut interp_raw = [0u8; 24];
                reader.read_exact(&mut interp_raw)?;
                let fov = reader.read_u32::<LittleEndian>()?;
                let orthographic = reader.read_u8()? != 0;
                motion.cameras.push(CameraKeyframe {
                    frame,
                    distance,
                    position,
                    rotation,
                    interpolation: CameraInterpolation::from_raw_24(&interp_raw),
                    fov,
                    orthographic,
                });
            }
            motion.cameras.sort_by_key(|c| c.frame);
        }

        // Light frames
        if let Ok(light_count) = reader.read_u32::<LittleEndian>() {
            motion.lights.reserve(light_count as usize);
            for _ in 0..light_count {
                let frame = reader.read_u32::<LittleEndian>()?;
                let color = Vec3::new(
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                );
                let direction = Vec3::new(
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                    reader.read_f32::<LittleEndian>()?,
                );
                motion.lights.push(LightKeyframe {
                    frame,
                    color,
                    direction,
                });
            }
        }

        // Shadow frames
        if let Ok(shadow_count) = reader.read_u32::<LittleEndian>() {
            motion.shadows.reserve(shadow_count as usize);
            for _ in 0..shadow_count {
                let frame = reader.read_u32::<LittleEndian>()?;
                let mode = reader.read_u8()?;
                let distance = reader.read_f32::<LittleEndian>()?;
                motion.shadows.push(ShadowKeyframe {
                    frame,
                    mode,
                    distance,
                });
            }
        }

        // Show / IK frames (absent in pre-7.39 MMD VMD files)
        if let Ok(ik_frame_count) = reader.read_u32::<LittleEndian>() {
            motion.show_iks.reserve(ik_frame_count as usize);
            for _ in 0..ik_frame_count {
                let frame = reader.read_u32::<LittleEndian>()?;
                let visible = reader.read_u8()? != 0;
                let count = reader.read_u32::<LittleEndian>()? as usize;
                let mut ik_toggles = Vec::with_capacity(count);
                for _ in 0..count {
                    let mut raw_name = [0u8; 20];
                    reader.read_exact(&mut raw_name)?;
                    let name = decode_fixed_sjis(&raw_name);
                    let enabled = reader.read_u8()? != 0;
                    ik_toggles.push(IkToggle {
                        name,
                        raw_name: Some(raw_name),
                        enabled,
                    });
                }
                motion.show_iks.push(ShowIkKeyframe {
                    frame,
                    visible,
                    ik_toggles,
                });
            }
        }

        Ok(motion)
    }

    pub fn write_to<W: Write>(&self, writer: &mut W) -> Result<()> {
        writer.write_all(VMD_HEADER_SIG)?;

        let bone_total = self.bone_frame_count();
        let morph_total = self.morph_frame_count();
        if bone_total > 0 || morph_total > 0 {
            let model_bytes = encode_fixed_sjis::<20>(&self.model_name);
            writer.write_all(&model_bytes)?;
        } else {
            writer.write_all(CAMERA_MODEL_BYTES)?;
        }

        // Bone frames
        writer.write_u32::<LittleEndian>(bone_total as u32)?;
        for (name, track) in &self.bones {
            let raw_name = track
                .raw_name
                .unwrap_or_else(|| encode_fixed_sjis::<15>(name));
            for kf in track.keyframes() {
                writer.write_all(&raw_name)?;
                writer.write_u32::<LittleEndian>(kf.frame)?;
                writer.write_f32::<LittleEndian>(kf.position.x)?;
                writer.write_f32::<LittleEndian>(kf.position.y)?;
                writer.write_f32::<LittleEndian>(kf.position.z)?;
                let q = if kf.rotation.length_squared() > 1e-12 {
                    kf.rotation.normalize()
                } else {
                    Quat::IDENTITY
                };
                writer.write_f32::<LittleEndian>(q.x)?;
                writer.write_f32::<LittleEndian>(q.y)?;
                writer.write_f32::<LittleEndian>(q.z)?;
                writer.write_f32::<LittleEndian>(q.w)?;
                writer.write_all(&kf.interpolation.to_raw_64())?;
            }
        }

        // Morph frames
        writer.write_u32::<LittleEndian>(morph_total as u32)?;
        for (name, track) in &self.morphs {
            let raw_name = track
                .raw_name
                .unwrap_or_else(|| encode_fixed_sjis::<15>(name));
            for kf in track.keyframes() {
                writer.write_all(&raw_name)?;
                writer.write_u32::<LittleEndian>(kf.frame)?;
                writer.write_f32::<LittleEndian>(kf.weight)?;
            }
        }

        // Camera frames
        writer.write_u32::<LittleEndian>(self.cameras.len() as u32)?;
        for cam in &self.cameras {
            writer.write_u32::<LittleEndian>(cam.frame)?;
            writer.write_f32::<LittleEndian>(cam.distance)?;
            writer.write_f32::<LittleEndian>(cam.position.x)?;
            writer.write_f32::<LittleEndian>(cam.position.y)?;
            writer.write_f32::<LittleEndian>(cam.position.z)?;
            writer.write_f32::<LittleEndian>(cam.rotation.x)?;
            writer.write_f32::<LittleEndian>(cam.rotation.y)?;
            writer.write_f32::<LittleEndian>(cam.rotation.z)?;
            writer.write_all(&cam.interpolation.to_raw_24())?;
            writer.write_u32::<LittleEndian>(cam.fov)?;
            writer.write_u8(u8::from(cam.orthographic))?;
        }

        // Light frames
        writer.write_u32::<LittleEndian>(self.lights.len() as u32)?;
        for light in &self.lights {
            writer.write_u32::<LittleEndian>(light.frame)?;
            writer.write_f32::<LittleEndian>(light.color.x)?;
            writer.write_f32::<LittleEndian>(light.color.y)?;
            writer.write_f32::<LittleEndian>(light.color.z)?;
            writer.write_f32::<LittleEndian>(light.direction.x)?;
            writer.write_f32::<LittleEndian>(light.direction.y)?;
            writer.write_f32::<LittleEndian>(light.direction.z)?;
        }

        // Shadow frames
        writer.write_u32::<LittleEndian>(self.shadows.len() as u32)?;
        for shadow in &self.shadows {
            writer.write_u32::<LittleEndian>(shadow.frame)?;
            writer.write_u8(shadow.mode)?;
            writer.write_f32::<LittleEndian>(shadow.distance)?;
        }

        // Show / IK frames (only for character motions)
        if self.cameras.is_empty() {
            writer.write_u32::<LittleEndian>(self.show_iks.len() as u32)?;
            for sk in &self.show_iks {
                writer.write_u32::<LittleEndian>(sk.frame)?;
                writer.write_u8(u8::from(sk.visible))?;
                writer.write_u32::<LittleEndian>(sk.ik_toggles.len() as u32)?;
                for ik in &sk.ik_toggles {
                    let raw = ik
                        .raw_name
                        .unwrap_or_else(|| encode_fixed_sjis::<20>(&ik.name));
                    writer.write_all(&raw)?;
                    writer.write_u8(u8::from(ik.enabled))?;
                }
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vmd_full_roundtrip() {
        let mut motion = VmdMotion {
            model_name: "初音ミク".to_string(),
            ..Default::default()
        };

        let mut track = BoneTrack::new();
        track.insert(BoneKeyframe {
            frame: 10,
            position: Vec3::new(1.5, 2.0, -3.25),
            rotation: Quat::from_rotation_y(0.5).normalize(),
            interpolation: BoneInterpolation {
                x: CubicBezier::new(10, 20, 100, 110),
                y: CubicBezier::new(15, 25, 95, 105),
                z: CubicBezier::new(5, 30, 90, 120),
                r: CubicBezier::new(20, 40, 80, 100),
            },
        });
        track.insert(BoneKeyframe::identity(0));
        motion.bones.insert("センター".to_string(), track);

        let mut morph = MorphTrack::new();
        morph.insert(MorphKeyframe {
            frame: 5,
            weight: 0.75,
        });
        motion.morphs.insert("まばたき".to_string(), morph);

        motion.lights.push(LightKeyframe {
            frame: 0,
            color: Vec3::new(0.6, 0.6, 0.6),
            direction: Vec3::new(-0.5, -1.0, 0.5),
        });
        motion.shadows.push(ShadowKeyframe {
            frame: 0,
            mode: 1,
            distance: 0.02,
        });
        motion.show_iks.push(ShowIkKeyframe {
            frame: 0,
            visible: true,
            ik_toggles: vec![IkToggle {
                name: "左足ＩＫ".to_string(),
                raw_name: None,
                enabled: true,
            }],
        });

        let bytes = motion.to_bytes().unwrap();
        let decoded = VmdMotion::from_bytes(&bytes).unwrap();

        assert_eq!(decoded.model_name, "初音ミク");
        assert_eq!(decoded.bone_frame_count(), 2);
        let center = decoded.bones.get("センター").unwrap();
        assert_eq!(center.keyframes()[0].frame, 0);
        assert_eq!(center.keyframes()[1].frame, 10);
        assert_eq!(center.keyframes()[1].position, Vec3::new(1.5, 2.0, -3.25));
        assert_eq!(
            center.keyframes()[1].interpolation,
            motion.bones["センター"].keyframes()[1].interpolation
        );
        assert_eq!(decoded.morphs["まばたき"].evaluate(5), 0.75);
        assert_eq!(decoded.show_iks.len(), 1);
        assert_eq!(decoded.show_iks[0].ik_toggles[0].name, "左足ＩＫ");
    }
}
