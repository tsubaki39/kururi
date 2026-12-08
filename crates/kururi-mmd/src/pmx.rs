use std::fs::File;
use std::io::{BufReader, Cursor, Read, Seek};
use std::path::Path;

use byteorder::{LittleEndian, ReadBytesExt};
use glam::{Vec2, Vec3, Vec4};
use serde::{Deserialize, Serialize};

use crate::encoding::decode_pmx_text;
use crate::error::{MmdError, Result};

/// Text encoding stored inside a PMX file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PmxTextEncoding {
    Utf16Le = 0,
    Utf8 = 1,
}

/// PMX header & index byte widths.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PmxHeader {
    pub version: f32,
    pub encoding: PmxTextEncoding,
    pub extended_uv_count: u8,
    pub vertex_index_size: u8,
    pub texture_index_size: u8,
    pub material_index_size: u8,
    pub bone_index_size: u8,
    pub morph_index_size: u8,
    pub rigidbody_index_size: u8,
    pub name: String,
    pub english_name: String,
    pub comment: String,
    pub english_comment: String,
}

/// Vertex skinning weight scheme.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum VertexDeform {
    Bdef1 {
        bone0: i32,
    },
    Bdef2 {
        bone0: i32,
        bone1: i32,
        weight0: f32,
    },
    Bdef4 {
        bones: [i32; 4],
        weights: [f32; 4],
    },
    Sdef {
        bone0: i32,
        bone1: i32,
        weight0: f32,
        c: Vec3,
        r0: Vec3,
        r1: Vec3,
    },
    Qdef {
        bones: [i32; 4],
        weights: [f32; 4],
    },
}

impl VertexDeform {
    /// Returns all bone indices with weight >= `min_weight`.
    pub fn bone_indices(&self, min_weight: f32) -> Vec<(i32, f32)> {
        match *self {
            VertexDeform::Bdef1 { bone0 } => {
                if 1.0 >= min_weight {
                    vec![(bone0, 1.0)]
                } else {
                    vec![]
                }
            }
            VertexDeform::Bdef2 {
                bone0,
                bone1,
                weight0,
            }
            | VertexDeform::Sdef {
                bone0,
                bone1,
                weight0,
                ..
            } => {
                let mut out = Vec::with_capacity(2);
                if weight0 >= min_weight {
                    out.push((bone0, weight0));
                }
                let w1 = 1.0 - weight0;
                if w1 >= min_weight {
                    out.push((bone1, w1));
                }
                out
            }
            VertexDeform::Bdef4 { bones, weights } | VertexDeform::Qdef { bones, weights } => bones
                .into_iter()
                .zip(weights)
                .filter(|&(_, w)| w >= min_weight)
                .collect(),
        }
    }

    /// Returns the bone index carrying the maximum skinning weight.
    pub fn max_weight_bone(&self) -> (i32, f32) {
        match *self {
            VertexDeform::Bdef1 { bone0 } => (bone0, 1.0),
            VertexDeform::Bdef2 {
                bone0,
                bone1,
                weight0,
            }
            | VertexDeform::Sdef {
                bone0,
                bone1,
                weight0,
                ..
            } => {
                let w1 = 1.0 - weight0;
                if weight0 >= w1 {
                    (bone0, weight0)
                } else {
                    (bone1, w1)
                }
            }
            VertexDeform::Bdef4 { bones, weights } | VertexDeform::Qdef { bones, weights } => {
                let mut best = (bones[0], weights[0]);
                for i in 1..4 {
                    if weights[i] > best.1 {
                        best = (bones[i], weights[i]);
                    }
                }
                best
            }
        }
    }
}

/// PMX mesh vertex.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Vertex {
    pub position: Vec3,
    pub normal: Vec3,
    pub uv: Vec2,
    pub extended_uvs: Vec<Vec4>,
    pub deform: VertexDeform,
    pub edge_factor: f32,
}

/// PMX material entry.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Material {
    pub name: String,
    pub english_name: String,
    pub diffuse: Vec4,
    pub specular: Vec3,
    pub specular_factor: f32,
    pub ambient: Vec3,
    pub draw_flags: u8,
    pub edge_color: Vec4,
    pub edge_size: f32,
    pub texture_index: i32,
    pub sphere_texture_index: i32,
    pub sphere_mode: u8,
    pub toon_sharing_flag: u8,
    pub toon_texture_index: i32,
    pub comment: String,
    pub index_count: i32,
}

/// Bitflag wrapper for PMX bone flags (`u16`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct BoneFlags(pub u16);

impl BoneFlags {
    pub const CONNECTION_BONE: u16 = 0x0001;
    pub const ROTATABLE: u16 = 0x0002;
    pub const TRANSLATABLE: u16 = 0x0004;
    pub const VISIBLE: u16 = 0x0008;
    pub const MANIPULATABLE: u16 = 0x0010;
    pub const IK: u16 = 0x0020;
    pub const LOCAL_GRANT: u16 = 0x0080;
    pub const GRANT_ROTATION: u16 = 0x0100;
    pub const GRANT_TRANSLATION: u16 = 0x0200;
    pub const FIXED_AXIS: u16 = 0x0400;
    pub const LOCAL_AXES: u16 = 0x0800;
    pub const AFTER_PHYSICS: u16 = 0x1000;
    pub const EXTERNAL_PARENT: u16 = 0x2000;

    #[inline]
    pub fn contains(self, mask: u16) -> bool {
        (self.0 & mask) != 0
    }
    #[inline]
    pub fn is_connection_bone(self) -> bool {
        self.contains(Self::CONNECTION_BONE)
    }
    #[inline]
    pub fn is_rotatable(self) -> bool {
        self.contains(Self::ROTATABLE)
    }
    #[inline]
    pub fn is_translatable(self) -> bool {
        self.contains(Self::TRANSLATABLE)
    }
    #[inline]
    pub fn is_ik(self) -> bool {
        self.contains(Self::IK)
    }
    #[inline]
    pub fn has_grant_rotation(self) -> bool {
        self.contains(Self::GRANT_ROTATION)
    }
    #[inline]
    pub fn has_grant_translation(self) -> bool {
        self.contains(Self::GRANT_TRANSLATION)
    }
    #[inline]
    pub fn has_fixed_axis(self) -> bool {
        self.contains(Self::FIXED_AXIS)
    }
    #[inline]
    pub fn has_local_axes(self) -> bool {
        self.contains(Self::LOCAL_AXES)
    }
    #[inline]
    pub fn has_external_parent(self) -> bool {
        self.contains(Self::EXTERNAL_PARENT)
    }
}

/// Bone display tail target.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum BoneTail {
    PositionOffset(Vec3),
    BoneIndex(i32),
}

/// External rotation/translation grant (付与親).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BoneGrant {
    pub parent_index: i32,
    pub factor: f32,
}

/// IK chain link definition.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct IkLink {
    pub bone_index: i32,
    pub angle_limit: Option<(Vec3, Vec3)>,
}

/// IK solver parameters attached to a bone.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IkData {
    pub target_index: i32,
    pub loop_count: i32,
    pub limit_radian: f32,
    pub links: Vec<IkLink>,
}

/// PMX bone entry.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Bone {
    pub name: String,
    pub english_name: String,
    pub position: Vec3,
    pub parent_index: i32,
    pub layer: i32,
    pub flags: BoneFlags,
    pub tail: BoneTail,
    pub grant: Option<BoneGrant>,
    pub fixed_axis: Option<Vec3>,
    pub local_axes: Option<(Vec3, Vec3)>,
    pub external_parent_key: Option<i32>,
    pub ik: Option<IkData>,
}

/// Morph panel classification.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MorphPanel {
    System = 0,
    Eyebrow = 1,
    Eye = 2,
    Mouth = 3,
    Other = 4,
}

impl From<u8> for MorphPanel {
    fn from(v: u8) -> Self {
        match v {
            1 => Self::Eyebrow,
            2 => Self::Eye,
            3 => Self::Mouth,
            4 => Self::Other,
            _ => Self::System,
        }
    }
}

/// Typed morph payload supporting all PMX 2.0 and 2.1 morph types (0..=10).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum MorphData {
    Group(Vec<(i32, f32)>),
    Vertex(Vec<(i32, Vec3)>),
    Bone(Vec<(i32, Vec3, [f32; 4])>),
    Uv {
        channel: u8,
        offsets: Vec<(i32, Vec4)>,
    },
    Material(Vec<MaterialMorphOffset>),
    Flip(Vec<(i32, f32)>),
    Impulse(Vec<ImpulseMorphOffset>),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MaterialMorphOffset {
    pub material_index: i32,
    pub calc_mode: u8,
    pub diffuse: Vec4,
    pub specular: Vec3,
    pub specular_factor: f32,
    pub ambient: Vec3,
    pub edge_color: Vec4,
    pub edge_size: f32,
    pub texture_factor: Vec4,
    pub sphere_texture_factor: Vec4,
    pub toon_texture_factor: Vec4,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ImpulseMorphOffset {
    pub rigidbody_index: i32,
    pub is_local: bool,
    pub velocity: Vec3,
    pub torque: Vec3,
}

/// PMX morph definition.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Morph {
    pub name: String,
    pub english_name: String,
    pub panel: MorphPanel,
    pub data: MorphData,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum DisplayElement {
    Bone(i32),
    Morph(i32),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DisplaySlot {
    pub name: String,
    pub english_name: String,
    pub is_special: bool,
    pub elements: Vec<DisplayElement>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RigidBodyShape {
    Sphere = 0,
    Box = 1,
    Capsule = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RigidBodyMode {
    Static = 0,
    Dynamic = 1,
    DynamicBoneAlign = 2,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigidBody {
    pub name: String,
    pub english_name: String,
    pub bone_index: i32,
    pub collision_group: u8,
    pub collision_mask: u16,
    pub shape: RigidBodyShape,
    pub size: Vec3,
    pub position: Vec3,
    pub rotation: Vec3,
    pub mass: f32,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub restitution: f32,
    pub friction: f32,
    pub mode: RigidBodyMode,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Joint {
    pub name: String,
    pub english_name: String,
    pub joint_type: u8,
    pub rigidbody_a: i32,
    pub rigidbody_b: i32,
    pub position: Vec3,
    pub rotation: Vec3,
    pub translation_min: Vec3,
    pub translation_max: Vec3,
    pub rotation_min: Vec3,
    pub rotation_max: Vec3,
    pub spring_translation: Vec3,
    pub spring_rotation: Vec3,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SoftBody {
    pub name: String,
    pub english_name: String,
    pub shape: u8,
    pub material_index: i32,
}

/// Complete, immutable PMX 2.0 / 2.1 model representation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PmxModel {
    pub header: PmxHeader,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub textures: Vec<String>,
    pub materials: Vec<Material>,
    pub bones: Vec<Bone>,
    pub morphs: Vec<Morph>,
    pub display_slots: Vec<DisplaySlot>,
    pub rigidbodies: Vec<RigidBody>,
    pub joints: Vec<Joint>,
    pub softbodies: Vec<SoftBody>,
}

impl PmxHeader {
    /// Reads only the PMX header and model metadata without parsing geometry.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self> {
        let file = File::open(path)?;
        let mut reader = BufReader::new(file);
        let mut pr = PmxParser::new(&mut reader);
        pr.read_header()
    }
}

impl PmxModel {
    /// Loads a full PMX 2.0/2.1 model from disk.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self> {
        let bytes = std::fs::read(path)?;
        Self::from_bytes(&bytes)
    }

    /// Parses a full PMX 2.0/2.1 model from a byte slice.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut cursor = Cursor::new(bytes);
        Self::from_reader(&mut cursor)
    }

    /// Parses a full PMX 2.0/2.1 model from any seekable reader.
    pub fn from_reader<R: Read + Seek>(reader: &mut R) -> Result<Self> {
        let mut pr = PmxParser::new(reader);
        let header = pr.read_header()?;
        let vertices = pr.read_vertices(&header)?;
        let indices = pr.read_indices(&header)?;
        let textures = pr.read_textures(&header)?;
        let materials = pr.read_materials(&header)?;
        let bones = pr.read_bones(&header)?;
        let morphs = pr.read_morphs(&header)?;
        let display_slots = pr.read_display_slots(&header)?;
        let rigidbodies = pr.read_rigidbodies(&header)?;
        let joints = pr.read_joints(&header)?;
        let softbodies = if header.version >= 2.1 {
            pr.read_softbodies_optional(&header)?
        } else {
            Vec::new()
        };

        Ok(Self {
            header,
            vertices,
            indices,
            textures,
            materials,
            bones,
            morphs,
            display_slots,
            rigidbodies,
            joints,
            softbodies,
        })
    }

    /// Finds the first bone matching the given Japanese or English name.
    pub fn find_bone_index(&self, name: &str) -> Option<usize> {
        self.bones
            .iter()
            .position(|b| b.name == name || (!b.english_name.is_empty() && b.english_name == name))
    }
}

struct PmxParser<'a, R: Read + Seek> {
    reader: &'a mut R,
}

impl<'a, R: Read + Seek> PmxParser<'a, R> {
    fn new(reader: &'a mut R) -> Self {
        Self { reader }
    }

    fn pos(&mut self) -> u64 {
        self.reader.stream_position().unwrap_or(0)
    }

    fn read_u8(&mut self, ctx: &'static str) -> Result<u8> {
        let offset = self.pos();
        self.reader.read_u8().map_err(|_| MmdError::UnexpectedEof {
            context: ctx,
            offset,
        })
    }

    fn read_u16(&mut self, ctx: &'static str) -> Result<u16> {
        let offset = self.pos();
        self.reader
            .read_u16::<LittleEndian>()
            .map_err(|_| MmdError::UnexpectedEof {
                context: ctx,
                offset,
            })
    }

    fn read_i32(&mut self, ctx: &'static str) -> Result<i32> {
        let offset = self.pos();
        self.reader
            .read_i32::<LittleEndian>()
            .map_err(|_| MmdError::UnexpectedEof {
                context: ctx,
                offset,
            })
    }

    fn read_f32(&mut self, ctx: &'static str) -> Result<f32> {
        let offset = self.pos();
        self.reader
            .read_f32::<LittleEndian>()
            .map_err(|_| MmdError::UnexpectedEof {
                context: ctx,
                offset,
            })
    }

    fn read_vec2(&mut self, ctx: &'static str) -> Result<Vec2> {
        Ok(Vec2::new(self.read_f32(ctx)?, self.read_f32(ctx)?))
    }

    fn read_vec3(&mut self, ctx: &'static str) -> Result<Vec3> {
        Ok(Vec3::new(
            self.read_f32(ctx)?,
            self.read_f32(ctx)?,
            self.read_f32(ctx)?,
        ))
    }

    fn read_vec4(&mut self, ctx: &'static str) -> Result<Vec4> {
        Ok(Vec4::new(
            self.read_f32(ctx)?,
            self.read_f32(ctx)?,
            self.read_f32(ctx)?,
            self.read_f32(ctx)?,
        ))
    }

    fn read_text(&mut self, encoding: PmxTextEncoding) -> Result<String> {
        let offset = self.pos();
        let len = self.read_i32("text_len")?;
        if len < 0 {
            return Err(MmdError::InvalidField {
                field: "text_len",
                value: i64::from(len),
                offset,
            });
        }
        let mut buf = vec![0u8; len as usize];
        self.reader
            .read_exact(&mut buf)
            .map_err(|_| MmdError::UnexpectedEof {
                context: "text",
                offset,
            })?;
        decode_pmx_text(&buf, encoding, offset)
    }

    fn read_signed_index(&mut self, size: u8, ctx: &'static str) -> Result<i32> {
        let offset = self.pos();
        match size {
            1 => self
                .reader
                .read_i8()
                .map(i32::from)
                .map_err(|_| MmdError::UnexpectedEof {
                    context: ctx,
                    offset,
                }),
            2 => self
                .reader
                .read_i16::<LittleEndian>()
                .map(i32::from)
                .map_err(|_| MmdError::UnexpectedEof {
                    context: ctx,
                    offset,
                }),
            4 => self.read_i32(ctx),
            _ => Err(MmdError::InvalidField {
                field: ctx,
                value: i64::from(size),
                offset,
            }),
        }
    }

    fn read_vertex_index(&mut self, size: u8) -> Result<i32> {
        let offset = self.pos();
        match size {
            1 => self
                .reader
                .read_u8()
                .map(i32::from)
                .map_err(|_| MmdError::UnexpectedEof {
                    context: "vertex_index",
                    offset,
                }),
            2 => self
                .reader
                .read_u16::<LittleEndian>()
                .map(i32::from)
                .map_err(|_| MmdError::UnexpectedEof {
                    context: "vertex_index",
                    offset,
                }),
            4 => self.read_i32("vertex_index"),
            _ => Err(MmdError::InvalidField {
                field: "vertex_index_size",
                value: i64::from(size),
                offset,
            }),
        }
    }

    fn read_header(&mut self) -> Result<PmxHeader> {
        let mut sig = [0u8; 4];
        self.reader
            .read_exact(&mut sig)
            .map_err(|_| MmdError::UnexpectedEof {
                context: "pmx signature",
                offset: 0,
            })?;
        if &sig != b"PMX " && &sig[..3] != b"PMX" {
            return Err(MmdError::InvalidSignature {
                expected: "PMX ",
                found: sig.to_vec(),
            });
        }
        let version = self.read_f32("pmx version")?;
        if (version - 2.0).abs() > 0.01 && (version - 2.1).abs() > 0.01 {
            return Err(MmdError::UnsupportedVersion {
                format: "PMX",
                version,
            });
        }
        let globals_len = self.read_u8("globals_len")?;
        if globals_len < 8 {
            return Err(MmdError::InvalidField {
                field: "globals_len",
                value: i64::from(globals_len),
                offset: self.pos(),
            });
        }
        let mut globals = vec![0u8; globals_len as usize];
        self.reader
            .read_exact(&mut globals)
            .map_err(|_| MmdError::UnexpectedEof {
                context: "pmx globals",
                offset: self.pos(),
            })?;

        let encoding = match globals[0] {
            0 => PmxTextEncoding::Utf16Le,
            1 => PmxTextEncoding::Utf8,
            other => {
                return Err(MmdError::InvalidField {
                    field: "text_encoding",
                    value: i64::from(other),
                    offset: self.pos(),
                });
            }
        };

        let name = self.read_text(encoding)?;
        let english_name = self.read_text(encoding)?;
        let comment = self.read_text(encoding)?;
        let english_comment = self.read_text(encoding)?;

        Ok(PmxHeader {
            version,
            encoding,
            extended_uv_count: globals[1],
            vertex_index_size: globals[2],
            texture_index_size: globals[3],
            material_index_size: globals[4],
            bone_index_size: globals[5],
            morph_index_size: globals[6],
            rigidbody_index_size: globals[7],
            name,
            english_name,
            comment,
            english_comment,
        })
    }

    fn read_vertices(&mut self, h: &PmxHeader) -> Result<Vec<Vertex>> {
        let count = self.read_i32("vertex_count")?.max(0) as usize;
        let mut vertices = Vec::with_capacity(count);
        for _ in 0..count {
            let position = self.read_vec3("vertex.position")?;
            let normal = self.read_vec3("vertex.normal")?;
            let uv = self.read_vec2("vertex.uv")?;
            let mut extended_uvs = Vec::with_capacity(h.extended_uv_count as usize);
            for _ in 0..h.extended_uv_count {
                extended_uvs.push(self.read_vec4("vertex.ext_uv")?);
            }
            let deform_offset = self.pos();
            let deform_type = self.read_u8("vertex.deform_type")?;
            let deform = match deform_type {
                0 => VertexDeform::Bdef1 {
                    bone0: self.read_signed_index(h.bone_index_size, "bdef1.bone0")?,
                },
                1 => VertexDeform::Bdef2 {
                    bone0: self.read_signed_index(h.bone_index_size, "bdef2.bone0")?,
                    bone1: self.read_signed_index(h.bone_index_size, "bdef2.bone1")?,
                    weight0: self.read_f32("bdef2.weight0")?,
                },
                2 => VertexDeform::Bdef4 {
                    bones: [
                        self.read_signed_index(h.bone_index_size, "bdef4.b0")?,
                        self.read_signed_index(h.bone_index_size, "bdef4.b1")?,
                        self.read_signed_index(h.bone_index_size, "bdef4.b2")?,
                        self.read_signed_index(h.bone_index_size, "bdef4.b3")?,
                    ],
                    weights: [
                        self.read_f32("bdef4.w0")?,
                        self.read_f32("bdef4.w1")?,
                        self.read_f32("bdef4.w2")?,
                        self.read_f32("bdef4.w3")?,
                    ],
                },
                3 => VertexDeform::Sdef {
                    bone0: self.read_signed_index(h.bone_index_size, "sdef.bone0")?,
                    bone1: self.read_signed_index(h.bone_index_size, "sdef.bone1")?,
                    weight0: self.read_f32("sdef.weight0")?,
                    c: self.read_vec3("sdef.c")?,
                    r0: self.read_vec3("sdef.r0")?,
                    r1: self.read_vec3("sdef.r1")?,
                },
                4 => VertexDeform::Qdef {
                    bones: [
                        self.read_signed_index(h.bone_index_size, "qdef.b0")?,
                        self.read_signed_index(h.bone_index_size, "qdef.b1")?,
                        self.read_signed_index(h.bone_index_size, "qdef.b2")?,
                        self.read_signed_index(h.bone_index_size, "qdef.b3")?,
                    ],
                    weights: [
                        self.read_f32("qdef.w0")?,
                        self.read_f32("qdef.w1")?,
                        self.read_f32("qdef.w2")?,
                        self.read_f32("qdef.w3")?,
                    ],
                },
                other => {
                    return Err(MmdError::InvalidField {
                        field: "vertex.deform_type",
                        value: i64::from(other),
                        offset: deform_offset,
                    });
                }
            };
            let edge_factor = self.read_f32("vertex.edge_factor")?;
            vertices.push(Vertex {
                position,
                normal,
                uv,
                extended_uvs,
                deform,
                edge_factor,
            });
        }
        Ok(vertices)
    }

    fn read_indices(&mut self, h: &PmxHeader) -> Result<Vec<u32>> {
        let count = self.read_i32("index_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            out.push(self.read_vertex_index(h.vertex_index_size)? as u32);
        }
        Ok(out)
    }

    fn read_textures(&mut self, h: &PmxHeader) -> Result<Vec<String>> {
        let count = self.read_i32("texture_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            out.push(self.read_text(h.encoding)?);
        }
        Ok(out)
    }

    fn read_materials(&mut self, h: &PmxHeader) -> Result<Vec<Material>> {
        let count = self.read_i32("material_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let name = self.read_text(h.encoding)?;
            let english_name = self.read_text(h.encoding)?;
            let diffuse = self.read_vec4("material.diffuse")?;
            let specular = self.read_vec3("material.specular")?;
            let specular_factor = self.read_f32("material.specular_factor")?;
            let ambient = self.read_vec3("material.ambient")?;
            let draw_flags = self.read_u8("material.draw_flags")?;
            let edge_color = self.read_vec4("material.edge_color")?;
            let edge_size = self.read_f32("material.edge_size")?;
            let texture_index = self.read_signed_index(h.texture_index_size, "material.tex")?;
            let sphere_texture_index =
                self.read_signed_index(h.texture_index_size, "material.sphere_tex")?;
            let sphere_mode = self.read_u8("material.sphere_mode")?;
            let toon_sharing_flag = self.read_u8("material.toon_sharing_flag")?;
            let toon_texture_index = match toon_sharing_flag {
                0 => self.read_signed_index(h.texture_index_size, "material.toon_tex")?,
                1 => i32::from(self.read_u8("material.shared_toon")?),
                other => {
                    return Err(MmdError::InvalidField {
                        field: "toon_sharing_flag",
                        value: i64::from(other),
                        offset: self.pos(),
                    });
                }
            };
            let comment = self.read_text(h.encoding)?;
            let index_count = self.read_i32("material.index_count")?;
            out.push(Material {
                name,
                english_name,
                diffuse,
                specular,
                specular_factor,
                ambient,
                draw_flags,
                edge_color,
                edge_size,
                texture_index,
                sphere_texture_index,
                sphere_mode,
                toon_sharing_flag,
                toon_texture_index,
                comment,
                index_count,
            });
        }
        Ok(out)
    }

    fn read_bones(&mut self, h: &PmxHeader) -> Result<Vec<Bone>> {
        let count = self.read_i32("bone_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let name = self.read_text(h.encoding)?;
            let english_name = self.read_text(h.encoding)?;
            let position = self.read_vec3("bone.position")?;
            let parent_index = self.read_signed_index(h.bone_index_size, "bone.parent")?;
            let layer = self.read_i32("bone.layer")?;
            let flags = BoneFlags(self.read_u16("bone.flags")?);

            let tail = if flags.is_connection_bone() {
                BoneTail::BoneIndex(self.read_signed_index(h.bone_index_size, "bone.tail_idx")?)
            } else {
                BoneTail::PositionOffset(self.read_vec3("bone.tail_pos")?)
            };

            let grant = if flags.has_grant_rotation() || flags.has_grant_translation() {
                Some(BoneGrant {
                    parent_index: self.read_signed_index(h.bone_index_size, "bone.grant_idx")?,
                    factor: self.read_f32("bone.grant_factor")?,
                })
            } else {
                None
            };

            let fixed_axis = if flags.has_fixed_axis() {
                Some(self.read_vec3("bone.fixed_axis")?)
            } else {
                None
            };

            let local_axes = if flags.has_local_axes() {
                Some((
                    self.read_vec3("bone.local_x")?,
                    self.read_vec3("bone.local_z")?,
                ))
            } else {
                None
            };

            let external_parent_key = if flags.has_external_parent() {
                Some(self.read_i32("bone.external_parent")?)
            } else {
                None
            };

            let ik = if flags.is_ik() {
                let target_index = self.read_signed_index(h.bone_index_size, "ik.target")?;
                let loop_count = self.read_i32("ik.loop")?;
                let limit_radian = self.read_f32("ik.limit_radian")?;
                let link_count = self.read_i32("ik.link_count")?.max(0) as usize;
                let mut links = Vec::with_capacity(link_count);
                for _ in 0..link_count {
                    let bone_index = self.read_signed_index(h.bone_index_size, "ik_link.bone")?;
                    let has_limit = self.read_u8("ik_link.has_limit")?;
                    let angle_limit = match has_limit {
                        0 => None,
                        1 => Some((
                            self.read_vec3("ik_link.min")?,
                            self.read_vec3("ik_link.max")?,
                        )),
                        other => {
                            return Err(MmdError::InvalidField {
                                field: "ik_link.has_limit",
                                value: i64::from(other),
                                offset: self.pos(),
                            });
                        }
                    };
                    links.push(IkLink {
                        bone_index,
                        angle_limit,
                    });
                }
                Some(IkData {
                    target_index,
                    loop_count,
                    limit_radian,
                    links,
                })
            } else {
                None
            };

            out.push(Bone {
                name,
                english_name,
                position,
                parent_index,
                layer,
                flags,
                tail,
                grant,
                fixed_axis,
                local_axes,
                external_parent_key,
                ik,
            });
        }
        Ok(out)
    }

    fn read_morphs(&mut self, h: &PmxHeader) -> Result<Vec<Morph>> {
        let count = self.read_i32("morph_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let name = self.read_text(h.encoding)?;
            let english_name = self.read_text(h.encoding)?;
            let panel = MorphPanel::from(self.read_u8("morph.panel")?);
            let type_offset = self.pos();
            let morph_type = self.read_u8("morph.type")?;
            let offset_count = self.read_i32("morph.offset_count")?.max(0) as usize;

            let data = match morph_type {
                0 => {
                    let mut items = Vec::with_capacity(offset_count);
                    for _ in 0..offset_count {
                        let idx = self.read_signed_index(h.morph_index_size, "morph.group.idx")?;
                        let ratio = self.read_f32("morph.group.ratio")?;
                        items.push((idx, ratio));
                    }
                    MorphData::Group(items)
                }
                1 => {
                    let mut items = Vec::with_capacity(offset_count);
                    for _ in 0..offset_count {
                        let idx = self.read_vertex_index(h.vertex_index_size)?;
                        let pos = self.read_vec3("morph.vertex.pos")?;
                        items.push((idx, pos));
                    }
                    MorphData::Vertex(items)
                }
                2 => {
                    let mut items = Vec::with_capacity(offset_count);
                    for _ in 0..offset_count {
                        let idx = self.read_signed_index(h.bone_index_size, "morph.bone.idx")?;
                        let pos = self.read_vec3("morph.bone.pos")?;
                        let rot = [
                            self.read_f32("morph.bone.qx")?,
                            self.read_f32("morph.bone.qy")?,
                            self.read_f32("morph.bone.qz")?,
                            self.read_f32("morph.bone.qw")?,
                        ];
                        items.push((idx, pos, rot));
                    }
                    MorphData::Bone(items)
                }
                3..=7 => {
                    let mut items = Vec::with_capacity(offset_count);
                    for _ in 0..offset_count {
                        let idx = self.read_vertex_index(h.vertex_index_size)?;
                        let uv = self.read_vec4("morph.uv")?;
                        items.push((idx, uv));
                    }
                    MorphData::Uv {
                        channel: morph_type - 3,
                        offsets: items,
                    }
                }
                8 => {
                    let mut items = Vec::with_capacity(offset_count);
                    for _ in 0..offset_count {
                        items.push(MaterialMorphOffset {
                            material_index: self
                                .read_signed_index(h.material_index_size, "morph.mat.idx")?,
                            calc_mode: self.read_u8("morph.mat.mode")?,
                            diffuse: self.read_vec4("morph.mat.diffuse")?,
                            specular: self.read_vec3("morph.mat.specular")?,
                            specular_factor: self.read_f32("morph.mat.spec_factor")?,
                            ambient: self.read_vec3("morph.mat.ambient")?,
                            edge_color: self.read_vec4("morph.mat.edge_color")?,
                            edge_size: self.read_f32("morph.mat.edge_size")?,
                            texture_factor: self.read_vec4("morph.mat.tex")?,
                            sphere_texture_factor: self.read_vec4("morph.mat.sphere")?,
                            toon_texture_factor: self.read_vec4("morph.mat.toon")?,
                        });
                    }
                    MorphData::Material(items)
                }
                9 => {
                    let mut items = Vec::with_capacity(offset_count);
                    for _ in 0..offset_count {
                        let idx = self.read_signed_index(h.morph_index_size, "morph.flip.idx")?;
                        let ratio = self.read_f32("morph.flip.ratio")?;
                        items.push((idx, ratio));
                    }
                    MorphData::Flip(items)
                }
                10 => {
                    let mut items = Vec::with_capacity(offset_count);
                    for _ in 0..offset_count {
                        let rigidbody_index =
                            self.read_signed_index(h.rigidbody_index_size, "morph.impulse.rb")?;
                        let is_local = self.read_u8("morph.impulse.local")? != 0;
                        let velocity = self.read_vec3("morph.impulse.vel")?;
                        let torque = self.read_vec3("morph.impulse.torque")?;
                        items.push(ImpulseMorphOffset {
                            rigidbody_index,
                            is_local,
                            velocity,
                            torque,
                        });
                    }
                    MorphData::Impulse(items)
                }
                other => {
                    return Err(MmdError::InvalidField {
                        field: "morph.type",
                        value: i64::from(other),
                        offset: type_offset,
                    });
                }
            };

            out.push(Morph {
                name,
                english_name,
                panel,
                data,
            });
        }
        Ok(out)
    }

    fn read_display_slots(&mut self, h: &PmxHeader) -> Result<Vec<DisplaySlot>> {
        let count = self.read_i32("display_slot_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let name = self.read_text(h.encoding)?;
            let english_name = self.read_text(h.encoding)?;
            let is_special = self.read_u8("slot.special")? != 0;
            let elem_count = self.read_i32("slot.elem_count")?.max(0) as usize;
            let mut elements = Vec::with_capacity(elem_count);
            for _ in 0..elem_count {
                let kind = self.read_u8("slot.elem_kind")?;
                let elem = match kind {
                    0 => DisplayElement::Bone(
                        self.read_signed_index(h.bone_index_size, "slot.bone")?,
                    ),
                    1 => DisplayElement::Morph(
                        self.read_signed_index(h.morph_index_size, "slot.morph")?,
                    ),
                    other => {
                        return Err(MmdError::InvalidField {
                            field: "slot.elem_kind",
                            value: i64::from(other),
                            offset: self.pos(),
                        });
                    }
                };
                elements.push(elem);
            }
            out.push(DisplaySlot {
                name,
                english_name,
                is_special,
                elements,
            });
        }
        Ok(out)
    }

    fn read_rigidbodies(&mut self, h: &PmxHeader) -> Result<Vec<RigidBody>> {
        let count = self.read_i32("rigidbody_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let name = self.read_text(h.encoding)?;
            let english_name = self.read_text(h.encoding)?;
            let bone_index = self.read_signed_index(h.bone_index_size, "rb.bone")?;
            let collision_group = self.read_u8("rb.group")?;
            let collision_mask = self.read_u16("rb.mask")?;
            let shape = match self.read_u8("rb.shape")? {
                0 => RigidBodyShape::Sphere,
                1 => RigidBodyShape::Box,
                2 => RigidBodyShape::Capsule,
                other => {
                    return Err(MmdError::InvalidField {
                        field: "rb.shape",
                        value: i64::from(other),
                        offset: self.pos(),
                    });
                }
            };
            let size = self.read_vec3("rb.size")?;
            let position = self.read_vec3("rb.pos")?;
            let rotation = self.read_vec3("rb.rot")?;
            let mass = self.read_f32("rb.mass")?;
            let linear_damping = self.read_f32("rb.lin_damp")?;
            let angular_damping = self.read_f32("rb.ang_damp")?;
            let restitution = self.read_f32("rb.restitution")?;
            let friction = self.read_f32("rb.friction")?;
            let mode = match self.read_u8("rb.mode")? {
                0 => RigidBodyMode::Static,
                1 => RigidBodyMode::Dynamic,
                2 => RigidBodyMode::DynamicBoneAlign,
                other => {
                    return Err(MmdError::InvalidField {
                        field: "rb.mode",
                        value: i64::from(other),
                        offset: self.pos(),
                    });
                }
            };
            out.push(RigidBody {
                name,
                english_name,
                bone_index,
                collision_group,
                collision_mask,
                shape,
                size,
                position,
                rotation,
                mass,
                linear_damping,
                angular_damping,
                restitution,
                friction,
                mode,
            });
        }
        Ok(out)
    }

    fn read_joints(&mut self, h: &PmxHeader) -> Result<Vec<Joint>> {
        let count = self.read_i32("joint_count")?.max(0) as usize;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let name = self.read_text(h.encoding)?;
            let english_name = self.read_text(h.encoding)?;
            let joint_type = self.read_u8("joint.type")?;
            let rigidbody_a = self.read_signed_index(h.rigidbody_index_size, "joint.rb_a")?;
            let rigidbody_b = self.read_signed_index(h.rigidbody_index_size, "joint.rb_b")?;
            let position = self.read_vec3("joint.pos")?;
            let rotation = self.read_vec3("joint.rot")?;
            let translation_min = self.read_vec3("joint.t_min")?;
            let translation_max = self.read_vec3("joint.t_max")?;
            let rotation_min = self.read_vec3("joint.r_min")?;
            let rotation_max = self.read_vec3("joint.r_max")?;
            let spring_translation = self.read_vec3("joint.st")?;
            let spring_rotation = self.read_vec3("joint.sr")?;
            out.push(Joint {
                name,
                english_name,
                joint_type,
                rigidbody_a,
                rigidbody_b,
                position,
                rotation,
                translation_min,
                translation_max,
                rotation_min,
                rotation_max,
                spring_translation,
                spring_rotation,
            });
        }
        Ok(out)
    }

    fn read_softbodies_optional(&mut self, h: &PmxHeader) -> Result<Vec<SoftBody>> {
        let count = match self.reader.read_i32::<LittleEndian>() {
            Ok(c) if c > 0 => c as usize,
            _ => return Ok(Vec::new()),
        };
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let name = self.read_text(h.encoding)?;
            let english_name = self.read_text(h.encoding)?;
            let shape = self.read_u8("sb.shape")?;
            let material_index = self.read_signed_index(h.material_index_size, "sb.mat")?;
            // Skip remaining PMX 2.1 softbody fields cleanly according to PMX 2.1 spec.
            let _group = self.read_u8("sb.group")?;
            let _mask = self.read_u16("sb.mask")?;
            let _flags = self.read_u8("sb.flags")?;
            let _b_link_dist = self.read_i32("sb.b_link_dist")?;
            let _cluster_count = self.read_i32("sb.clusters")?;
            let _total_mass = self.read_f32("sb.mass")?;
            let _margin = self.read_f32("sb.margin")?;
            let _aero = self.read_i32("sb.aero")?;
            for _ in 0..12 {
                let _ = self.read_f32("sb.cfg")?;
            }
            for _ in 0..6 {
                let _ = self.read_f32("sb.cluster_cfg")?;
            }
            for _ in 0..4 {
                let _ = self.read_i32("sb.iter")?;
            }
            for _ in 0..3 {
                let _ = self.read_f32("sb.mat_cfg")?;
            }
            let anchor_count = self.read_i32("sb.anchors")?.max(0) as usize;
            for _ in 0..anchor_count {
                let _ = self.read_signed_index(h.rigidbody_index_size, "sb.anchor.rb")?;
                let _ = self.read_vertex_index(h.vertex_index_size)?;
                let _ = self.read_u8("sb.anchor.near")?;
            }
            let pin_count = self.read_i32("sb.pins")?.max(0) as usize;
            for _ in 0..pin_count {
                let _ = self.read_vertex_index(h.vertex_index_size)?;
            }
            out.push(SoftBody {
                name,
                english_name,
                shape,
                material_index,
            });
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use byteorder::WriteBytesExt;

    fn write_utf8_text(buf: &mut Vec<u8>, s: &str) {
        buf.write_i32::<LittleEndian>(s.len() as i32).unwrap();
        buf.extend_from_slice(s.as_bytes());
    }

    #[test]
    fn parse_synthetic_pmx_21_with_flip_impulse_and_softbody() {
        let mut buf = Vec::new();
        buf.extend_from_slice(b"PMX ");
        buf.write_f32::<LittleEndian>(2.1).unwrap();
        buf.write_u8(8).unwrap();
        // UTF-8, 0 ext UV, 2B vertex/tex/mat/bone/morph/rb indices
        buf.extend_from_slice(&[1, 0, 2, 2, 2, 2, 2, 2]);
        write_utf8_text(&mut buf, "テストモデル");
        write_utf8_text(&mut buf, "TestModel");
        write_utf8_text(&mut buf, "comment");
        write_utf8_text(&mut buf, "en_comment");

        // 1 vertex (BDEF1)
        buf.write_i32::<LittleEndian>(1).unwrap();
        for f in [0.0f32, 16.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0] {
            buf.write_f32::<LittleEndian>(f).unwrap();
        }
        buf.write_u8(0).unwrap(); // BDEF1
        buf.write_i16::<LittleEndian>(0).unwrap();
        buf.write_f32::<LittleEndian>(1.0).unwrap();

        // 0 indices, 0 textures, 0 materials
        buf.write_i32::<LittleEndian>(0).unwrap();
        buf.write_i32::<LittleEndian>(0).unwrap();
        buf.write_i32::<LittleEndian>(0).unwrap();

        // 1 bone
        buf.write_i32::<LittleEndian>(1).unwrap();
        write_utf8_text(&mut buf, "頭");
        write_utf8_text(&mut buf, "head");
        for f in [0.0f32, 14.0, 0.0] {
            buf.write_f32::<LittleEndian>(f).unwrap();
        }
        buf.write_i16::<LittleEndian>(-1).unwrap();
        buf.write_i32::<LittleEndian>(0).unwrap();
        buf.write_u16::<LittleEndian>(BoneFlags::ROTATABLE | BoneFlags::VISIBLE)
            .unwrap();
        for f in [0.0f32, 1.0, 0.0] {
            buf.write_f32::<LittleEndian>(f).unwrap();
        }

        // 2 morphs: Flip (9) and Impulse (10)
        buf.write_i32::<LittleEndian>(2).unwrap();
        write_utf8_text(&mut buf, "flip_m");
        write_utf8_text(&mut buf, "flip_en");
        buf.write_u8(4).unwrap();
        buf.write_u8(9).unwrap();
        buf.write_i32::<LittleEndian>(1).unwrap();
        buf.write_i16::<LittleEndian>(0).unwrap();
        buf.write_f32::<LittleEndian>(0.5).unwrap();

        write_utf8_text(&mut buf, "imp_m");
        write_utf8_text(&mut buf, "imp_en");
        buf.write_u8(4).unwrap();
        buf.write_u8(10).unwrap();
        buf.write_i32::<LittleEndian>(1).unwrap();
        buf.write_i16::<LittleEndian>(0).unwrap();
        buf.write_u8(1).unwrap();
        for f in [1.0f32, 2.0, 3.0, 0.1, 0.2, 0.3] {
            buf.write_f32::<LittleEndian>(f).unwrap();
        }

        // 0 display slots, 0 rigidbodies, 0 joints, 0 softbodies
        buf.write_i32::<LittleEndian>(0).unwrap();
        buf.write_i32::<LittleEndian>(0).unwrap();
        buf.write_i32::<LittleEndian>(0).unwrap();
        buf.write_i32::<LittleEndian>(0).unwrap();

        let model = PmxModel::from_bytes(&buf).expect("should parse PMX 2.1");
        assert_eq!(model.header.name, "テストモデル");
        assert_eq!(model.bones.len(), 1);
        assert_eq!(model.morphs.len(), 2);
        assert!(matches!(model.morphs[0].data, MorphData::Flip(_)));
        assert!(matches!(model.morphs[1].data, MorphData::Impulse(_)));
    }
}
