use std::collections::{HashMap, HashSet};

use glam::{DQuat, DVec3};
use kururi_mmd::{BoneTail, PmxModel, RigidBodyMode, RigidBodyShape, VmdMotion};
use smallvec::SmallVec;

use crate::bone_alias::BoneAliasResolver;
use crate::math::{EPSILON, quat_from_euler_qt};

/// Compact dense index into `SizingRig::bones`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BoneId(pub usize);

/// Compact chain of bone IDs ordered from root (`[0]`) to effector/leaf (`[len - 1]`).
#[derive(Debug, Clone, Default)]
pub struct BoneChain {
    pub ids: SmallVec<[BoneId; 32]>,
}

impl BoneChain {
    pub fn len(&self) -> usize {
        self.ids.len()
    }

    pub fn is_empty(&self) -> bool {
        self.ids.is_empty()
    }

    pub fn last(&self) -> Option<BoneId> {
        self.ids.last().copied()
    }

    pub fn index_of(&self, id: BoneId) -> Option<usize> {
        self.ids.iter().position(|&b| b == id)
    }
}

/// Resolved IK link referencing dense `BoneId`s.
#[derive(Debug, Clone, Copy)]
pub struct RigIkLink {
    pub bone_id: BoneId,
    pub limit_min_deg: Option<DVec3>,
    pub limit_max_deg: Option<DVec3>,
}

/// Resolved IK descriptor.
#[derive(Debug, Clone)]
pub struct RigIk {
    pub target_id: BoneId,
    pub loop_count: usize,
    pub limit_deg: f64,
    pub links: Vec<RigIkLink>,
}

/// Single bone in a cache-friendly `SizingRig`.
#[derive(Debug, Clone)]
pub struct RigBone {
    pub id: BoneId,
    /// Canonical MMD Japanese bone name (after alias resolution).
    pub canonical_name: String,
    /// Original bone name in the PMX model (used when writing output VMD tracks).
    pub model_name: String,
    pub rest_position: DVec3,
    pub parent: Option<BoneId>,
    pub tail_bone: Option<BoneId>,
    pub tail_offset: DVec3,
    pub grant_rotation_parent: Option<BoneId>,
    pub grant_factor: f64,
    pub fixed_axis: Option<DVec3>,
    pub local_x_axis: Option<DVec3>,
    pub local_z_axis: Option<DVec3>,
    pub ik: Option<RigIk>,
    pub is_virtual: bool,
    /// Runtime per-bone local offset computed by `MoveService` (e.g., center Y/Z, leg IK X).
    pub local_offset: DVec3,
}

/// Proportions extracted from a model's skeleton and mesh anchors.
#[derive(Debug, Clone, Copy)]
pub struct ModelProportions {
    pub total_height: f64,
    pub face_length: f64,
    pub heads_tall: f64,
    pub leg_length: f64,
    pub leg_y_span: f64,
}

/// Static rigid body resolved to a dense `BoneId` for collision avoidance.
#[derive(Debug, Clone)]
pub struct RigRigidBody {
    pub name: String,
    pub bone_id: BoneId,
    pub shape: RigidBodyShape,
    pub size: DVec3,
    pub position: DVec3,
    pub rotation: DQuat,
    pub is_chibi: bool,
}

/// Immutable-PMX-backed sizing skeleton with resolved aliases, mesh-grounded anchors,
/// virtual helper bones, and $O(1)$ name-to-`BoneId` lookup.
#[derive(Debug, Clone)]
pub struct SizingRig {
    pub model_name: String,
    pub bones: Vec<RigBone>,
    pub name_to_id: HashMap<String, BoneId>,
    pub can_arm_sizing: bool,
    pub proportions: ModelProportions,
    pub head_top_pos: DVec3,
    pub left_toe_vertex_pos: DVec3,
    pub right_toe_vertex_pos: DVec3,
    pub left_sole_pos: DVec3,
    pub right_sole_pos: DVec3,
    pub left_palm_radius: f64,
    pub right_palm_radius: f64,
    pub rigidbodies: Vec<RigRigidBody>,
    pub head_avoidance_sphere: Option<RigRigidBody>,
}

impl SizingRig {
    /// Builds a `SizingRig` from an immutable `PmxModel` without mutating it.
    pub fn from_pmx(pmx: &PmxModel, aliases: &BoneAliasResolver) -> Self {
        let raw_count = pmx.bones.len();
        let mut bones: Vec<RigBone> = Vec::with_capacity(raw_count + 32);
        let mut name_to_id: HashMap<String, BoneId> = HashMap::with_capacity(raw_count + 32);

        // 1. Copy PMX bones into dense Vec<RigBone>
        for (idx, b) in pmx.bones.iter().enumerate() {
            let id = BoneId(idx);
            let canonical_jp = aliases.canonicalize(&b.name);
            let canonical = if canonical_jp == b.name && !b.english_name.is_empty() {
                let en = aliases.canonicalize(&b.english_name);
                if en != b.english_name {
                    en.to_owned()
                } else {
                    b.name.clone()
                }
            } else {
                canonical_jp.to_owned()
            };

            let parent = if b.parent_index >= 0 && (b.parent_index as usize) < raw_count {
                Some(BoneId(b.parent_index as usize))
            } else {
                None
            };
            let (tail_bone, tail_offset) = match b.tail {
                BoneTail::BoneIndex(ti) if ti >= 0 && (ti as usize) < raw_count => {
                    (Some(BoneId(ti as usize)), DVec3::ZERO)
                }
                BoneTail::BoneIndex(_) => (None, DVec3::ZERO),
                BoneTail::PositionOffset(off) => (None, off.as_dvec3()),
            };
            let (grant_rotation_parent, grant_factor) = match b.grant {
                Some(g)
                    if b.flags.has_grant_rotation()
                        && g.parent_index >= 0
                        && (g.parent_index as usize) < raw_count =>
                {
                    (Some(BoneId(g.parent_index as usize)), f64::from(g.factor))
                }
                _ => (None, 0.0),
            };
            let ik = b.ik.as_ref().and_then(|ik| {
                if ik.target_index < 0 || (ik.target_index as usize) >= raw_count {
                    return None;
                }
                let links = ik
                    .links
                    .iter()
                    .filter_map(|l| {
                        if l.bone_index < 0 || (l.bone_index as usize) >= raw_count {
                            return None;
                        }
                        let (limit_min_deg, limit_max_deg) = match l.angle_limit {
                            Some((mn, mx)) => {
                                let k = 180.0 / std::f64::consts::PI;
                                (Some(mn.as_dvec3() * k), Some(mx.as_dvec3() * k))
                            }
                            None => (None, None),
                        };
                        Some(RigIkLink {
                            bone_id: BoneId(l.bone_index as usize),
                            limit_min_deg,
                            limit_max_deg,
                        })
                    })
                    .collect();
                Some(RigIk {
                    target_id: BoneId(ik.target_index as usize),
                    loop_count: ik.loop_count.max(1) as usize,
                    limit_deg: f64::from(ik.limit_radian).to_degrees().max(1.0),
                    links,
                })
            });

            bones.push(RigBone {
                id,
                canonical_name: canonical.clone(),
                model_name: b.name.clone(),
                rest_position: b.position.as_dvec3(),
                parent,
                tail_bone,
                tail_offset,
                grant_rotation_parent,
                grant_factor,
                fixed_axis: b.fixed_axis.map(|v| v.as_dvec3()),
                local_x_axis: b.local_axes.map(|(x, _)| x.as_dvec3()),
                local_z_axis: b.local_axes.map(|(_, z)| z.as_dvec3()),
                ik,
                is_virtual: false,
                local_offset: DVec3::ZERO,
            });

            // First occurrence wins for duplicate bone names (matching MMD behavior)
            name_to_id.entry(canonical).or_insert(id);
            if !b.name.is_empty() {
                name_to_id.entry(b.name.clone()).or_insert(id);
            }
        }

        // 2. Index vertices by primary influencing bone for fast anatomical anchor detection
        let mut bone_verts: HashMap<usize, Vec<DVec3>> = HashMap::new();
        for v in &pmx.vertices {
            let pos = v.position.as_dvec3();
            for (b_idx, weight) in v.deform.bone_indices(0.25) {
                if b_idx >= 0 && weight >= 0.25 {
                    bone_verts.entry(b_idx as usize).or_default().push(pos);
                }
            }
        }

        let mut rig = Self {
            model_name: pmx.header.name.clone(),
            bones,
            name_to_id,
            can_arm_sizing: false,
            proportions: ModelProportions {
                total_height: 18.0,
                face_length: 2.5,
                heads_tall: 7.2,
                leg_length: 8.0,
                leg_y_span: 8.0,
            },
            head_top_pos: DVec3::new(0.0, 18.0, 0.0),
            left_toe_vertex_pos: DVec3::new(0.8, 0.0, -1.5),
            right_toe_vertex_pos: DVec3::new(-0.8, 0.0, -1.5),
            left_sole_pos: DVec3::new(0.8, 0.0, 0.0),
            right_sole_pos: DVec3::new(-0.8, 0.0, 0.0),
            left_palm_radius: 0.35,
            right_palm_radius: 0.35,
            rigidbodies: Vec::new(),
            head_avoidance_sphere: None,
        };

        // 3. Extract anatomical mesh anchors & insert virtual sizing bones
        rig.build_virtual_bones(&bone_verts);
        rig.can_arm_sizing = rig.check_arm_sizing_support();
        rig.proportions = rig.compute_proportions();
        rig.extract_rigidbodies_and_palms(pmx, &bone_verts);

        rig
    }

    fn add_virtual_bone(&mut self, name: &str, pos: DVec3, parent: Option<BoneId>) -> BoneId {
        let id = BoneId(self.bones.len());
        self.bones.push(RigBone {
            id,
            canonical_name: name.to_string(),
            model_name: name.to_string(),
            rest_position: pos,
            parent,
            tail_bone: None,
            tail_offset: DVec3::ZERO,
            grant_rotation_parent: None,
            grant_factor: 0.0,
            fixed_axis: None,
            local_x_axis: None,
            local_z_axis: None,
            ik: None,
            is_virtual: true,
            local_offset: DVec3::ZERO,
        });
        self.name_to_id.insert(name.to_string(), id);
        id
    }

    fn build_virtual_bones(&mut self, bone_verts: &HashMap<usize, Vec<DVec3>>) {
        // Head top anchor (頭頂実体)
        if let Some(head_id) = self.id("頭") {
            let head_pos = self.bones[head_id.0].rest_position;
            let top = bone_verts
                .get(&head_id.0)
                .and_then(|vs| {
                    vs.iter()
                        .copied()
                        .max_by(|a, b| a.y.total_cmp(&b.y))
                })
                .unwrap_or(head_pos + DVec3::new(0.0, 2.2, 0.0));
            self.head_top_pos = DVec3::new(0.0, top.y, head_pos.z);
            self.add_virtual_bone("頭頂実体", self.head_top_pos, Some(head_id));
        }

        // Sole & Toe anchors (足底実体 / つま先実体 / かかと)
        for (side, is_left) in [("左", true), ("右", false)] {
            let ankle_name = format!("{side}足首");
            let toe_name = format!("{side}つま先");
            let toe_ex_name = format!("{side}足先EX");
            let leg_ik_name = format!("{side}足ＩＫ");
            let toe_ik_name = format!("{side}つま先ＩＫ");

            let sole_pos = if let Some(ex_id) = self.id(&toe_ex_name) {
                let p = self.bones[ex_id.0].rest_position;
                DVec3::new(p.x, 0.0, p.z)
            } else if let Some(ankle_id) = self.id(&ankle_name) {
                let ap = self.bones[ankle_id.0].rest_position;
                bone_verts
                    .get(&ankle_id.0)
                    .and_then(|vs| vs.iter().copied().min_by(|a, b| a.y.total_cmp(&b.y)))
                    .map(|v| DVec3::new(ap.x, v.y.max(0.0), v.z))
                    .unwrap_or(DVec3::new(ap.x, 0.0, ap.z))
            } else {
                DVec3::new(if is_left { 0.8 } else { -0.8 }, 0.0, 0.0)
            };

            let sole_parent = self.id(&toe_ex_name).or_else(|| self.id(&leg_ik_name));
            let sole_id = self.add_virtual_bone(&format!("{side}足底実体"), sole_pos, sole_parent);

            let toe_pos = self
                .id(&toe_name)
                .and_then(|tid| {
                    bone_verts
                        .get(&tid.0)
                        .and_then(|vs| vs.iter().copied().min_by(|a, b| a.z.total_cmp(&b.z)))
                })
                .or_else(|| {
                    self.id(&ankle_name).and_then(|aid| {
                        bone_verts
                            .get(&aid.0)
                            .and_then(|vs| vs.iter().copied().min_by(|a, b| a.z.total_cmp(&b.z)))
                    })
                })
                .or_else(|| self.id(&toe_ik_name).map(|id| self.bones[id.0].rest_position))
                .unwrap_or(sole_pos + DVec3::new(0.0, 0.0, -1.2));

            if is_left {
                self.left_sole_pos = sole_pos;
                self.left_toe_vertex_pos = toe_pos;
            } else {
                self.right_sole_pos = sole_pos;
                self.right_toe_vertex_pos = toe_pos;
            }

            let toe_entity_pos = DVec3::new(toe_pos.x, 0.0, toe_pos.z);
            self.add_virtual_bone(&format!("{side}つま先実体"), toe_entity_pos, Some(sole_id));

            if let Some(ankle_id) = self.id(&ankle_name) {
                let ap = self.bones[ankle_id.0].rest_position;
                self.add_virtual_bone(
                    &format!("{side}かかと"),
                    DVec3::new(ap.x, 0.0, ap.z),
                    Some(ankle_id),
                );
            }
        }

        // Shoulder / neck base virtual anchors (首根元 / 首根元2 / 肩下延長)
        if let (Some(ls), Some(rs)) = (self.id("左肩"), self.id("右肩")) {
            let mid = (self.bones[ls.0].rest_position + self.bones[rs.0].rest_position) * 0.5;
            let parent = self.id("上半身2").or_else(|| self.id("上半身"));
            self.add_virtual_bone("首根元", DVec3::new(0.0, mid.y, mid.z), parent);
        }
        if let (Some(la), Some(ra)) = (self.id("左腕"), self.id("右腕")) {
            let mid = (self.bones[la.0].rest_position + self.bones[ra.0].rest_position) * 0.5;
            let parent = self
                .id("首根元")
                .or_else(|| self.id("上半身2"))
                .or_else(|| self.id("上半身"));
            self.add_virtual_bone("首根元2", DVec3::new(0.0, mid.y, mid.z), parent);
        }
        for side in ["左", "右"] {
            if let Some(sh_id) = self.id(&format!("{side}肩")) {
                let p = self.bones[sh_id.0].rest_position;
                self.add_virtual_bone(
                    &format!("{side}肩下延長"),
                    DVec3::new(p.x, p.y - 1.0, p.z),
                    Some(sh_id),
                );
            }
        }

        // Mid-arm / mid-forearm anchors
        for side in ["左", "右"] {
            if let (Some(arm_id), Some(elbow_id)) =
                (self.id(&format!("{side}腕")), self.id(&format!("{side}ひじ")))
            {
                let mid = (self.bones[arm_id.0].rest_position
                    + self.bones[elbow_id.0].rest_position)
                    * 0.5;
                let parent = self.id(&format!("{side}腕捩")).or(Some(arm_id));
                self.add_virtual_bone(&format!("{side}腕ひじ中間"), mid, parent);
            }
            if let (Some(elbow_id), Some(wrist_id)) = (
                self.id(&format!("{side}ひじ")),
                self.id(&format!("{side}手首")),
            ) {
                let mid = (self.bones[elbow_id.0].rest_position
                    + self.bones[wrist_id.0].rest_position)
                    * 0.5;
                let parent = self.id(&format!("{side}手捩")).or(Some(elbow_id));
                self.add_virtual_bone(&format!("{side}ひじ手首中間"), mid, parent);
            }
        }

        // Leg midpoint anchor (足中間)
        if let (Some(ll), Some(rl)) = (self.id("左足"), self.id("右足")) {
            let mid = (self.bones[ll.0].rest_position + self.bones[rl.0].rest_position) * 0.5;
            let parent = self.id("下半身");
            self.add_virtual_bone("足中間", DVec3::new(0.0, mid.y, mid.z), parent);
        }

        // Finger tip virtual anchors ({左/右}{親指/人指/中指/薬指/小指}先実体)
        const FINGERS: &[(&str, &str)] = &[
            ("親指", "２"),
            ("人指", "３"),
            ("中指", "３"),
            ("薬指", "３"),
            ("小指", "３"),
        ];
        for side in ["左", "右"] {
            let side_dir = if side == "左" { DVec3::X } else { -DVec3::X };
            for &(fname, end_num) in FINGERS {
                let end_bone_name = format!("{side}{fname}{end_num}");
                let Some(end_id) = self.id(&end_bone_name) else {
                    continue;
                };
                let end_pos = self.bones[end_id.0].rest_position;
                let tip_pos = bone_verts
                    .get(&end_id.0)
                    .and_then(|vs| {
                        vs.iter()
                            .copied()
                            .max_by(|a, b| a.distance_squared(end_pos).total_cmp(&b.distance_squared(end_pos)))
                    })
                    .unwrap_or_else(|| {
                        let dir = self.local_x_axis(end_id);
                        let d = if dir.length_squared() > EPSILON {
                            dir
                        } else {
                            side_dir
                        };
                        end_pos + d * 0.25
                    });
                self.add_virtual_bone(&format!("{side}{fname}先実体"), tip_pos, Some(end_id));
            }
        }
    }

    fn extract_rigidbodies_and_palms(
        &mut self,
        pmx: &PmxModel,
        bone_verts: &HashMap<usize, Vec<DVec3>>,
    ) {
        let is_chibi = self.proportions.heads_tall <= 3.0;
        let raw_bone_count = pmx.bones.len();

        // Static PMX rigid bodies for arm collision avoidance
        for rb in &pmx.rigidbodies {
            if rb.mode != RigidBodyMode::Static {
                continue;
            }
            if rb.bone_index < 0 || (rb.bone_index as usize) >= raw_bone_count {
                continue;
            }
            let rot = quat_from_euler_qt(
                f64::from(rb.rotation.x).to_degrees(),
                f64::from(rb.rotation.y).to_degrees(),
                f64::from(rb.rotation.z).to_degrees(),
            );
            self.rigidbodies.push(RigRigidBody {
                name: rb.name.clone(),
                bone_id: BoneId(rb.bone_index as usize),
                shape: rb.shape,
                size: rb.size.as_dvec3(),
                position: rb.position.as_dvec3(),
                rotation: rot,
                is_chibi,
            });
        }

        // Auto head avoidance sphere derived from head mesh vertices (or existing head static RB)
        if let Some(head_id) = self.id("頭") {
            let head_pos = self.bones[head_id.0].rest_position;
            if let Some(verts) = bone_verts.get(&head_id.0)
                && !verts.is_empty()
            {
                let mut min_v = DVec3::splat(f64::INFINITY);
                let mut max_v = DVec3::splat(f64::NEG_INFINITY);
                for &v in verts {
                    min_v = min_v.min(v);
                    max_v = max_v.max(v);
                }
                let center = (min_v + max_v) * 0.5;
                let half_ext = (max_v - min_v) * 0.5;
                let radius = half_ext.x.max(half_ext.y).max(half_ext.z).max(0.5);
                self.head_avoidance_sphere = Some(RigRigidBody {
                    name: "頭接触回避".into(),
                    bone_id: head_id,
                    shape: RigidBodyShape::Sphere,
                    size: DVec3::new(radius, 0.0, 0.0),
                    position: DVec3::new(0.0, center.y.max(head_pos.y), center.z),
                    rotation: DQuat::IDENTITY,
                    is_chibi,
                });
            } else if let Some(existing) = self
                .rigidbodies
                .iter()
                .find(|r| r.bone_id == head_id)
                .cloned()
            {
                self.head_avoidance_sphere = Some(existing);
            } else {
                let r = (self.proportions.face_length * 0.52).max(0.5);
                self.head_avoidance_sphere = Some(RigRigidBody {
                    name: "頭接触回避".into(),
                    bone_id: head_id,
                    shape: RigidBodyShape::Sphere,
                    size: DVec3::new(r, 0.0, 0.0),
                    position: head_pos + DVec3::new(0.0, r * 0.9, 0.0),
                    rotation: DQuat::IDENTITY,
                    is_chibi,
                });
            }
        }

        // Estimate wrist / palm thickness radius for floor & palm contact offsets
        let default_palm = (self.proportions.total_height * 0.022).clamp(0.15, 0.8);
        for (side, is_left) in [("左", true), ("右", false)] {
            let radius = self
                .id(&format!("{side}手首"))
                .and_then(|wid| {
                    let wp = self.bones[wid.0].rest_position;
                    bone_verts.get(&wid.0).and_then(|vs| {
                        if vs.is_empty() {
                            return None;
                        }
                        let mut sum = 0.0;
                        for &v in vs {
                            sum += (v - wp).length();
                        }
                        Some((sum / vs.len() as f64 * 0.65).clamp(0.12, 1.0))
                    })
                })
                .unwrap_or(default_palm);
            if is_left {
                self.left_palm_radius = radius;
            } else {
                self.right_palm_radius = radius;
            }
        }
    }

    fn check_arm_sizing_support(&self) -> bool {
        const REQUIRED: &[&str] = &[
            "左肩", "右肩", "左腕", "右腕", "左ひじ", "右ひじ", "左手首", "右手首",
        ];
        REQUIRED.iter().all(|&name| self.id(name).is_some())
    }

    fn compute_proportions(&self) -> ModelProportions {
        let total_height = self.head_top_pos.y.max(1.0);
        let face_length = self
            .id("頭")
            .map(|id| (self.head_top_pos.y - self.bones[id.0].rest_position.y).abs())
            .filter(|&v| v > 1e-4)
            .or_else(|| {
                self.id("首")
                    .map(|id| (self.head_top_pos.y - self.bones[id.0].rest_position.y).abs())
                    .filter(|&v| v > 1e-4)
            })
            .unwrap_or(total_height / 7.0);
        let heads_tall = total_height / face_length.max(1e-4);

        let (leg_length, leg_y_span) =
            if let (Some(leg), Some(knee), Some(ankle)) =
                (self.id("左足"), self.id("左ひざ"), self.id("左足首"))
            {
                let p_leg = self.bones[leg.0].rest_position;
                let p_knee = self.bones[knee.0].rest_position;
                let p_ankle = self.bones[ankle.0].rest_position;
                let len = (p_ankle - p_knee).length() + (p_knee - p_leg).length();
                let y_span = (p_leg.y - p_ankle.y).abs();
                (len.max(1e-4), y_span.max(1e-4))
            } else {
                (total_height * 0.45, total_height * 0.45)
            };

        ModelProportions {
            total_height,
            face_length,
            heads_tall,
            leg_length,
            leg_y_span,
        }
    }

    /// Looks up a bone ID by canonical or model name in $O(1)$.
    #[inline]
    pub fn id(&self, name: &str) -> Option<BoneId> {
        self.name_to_id.get(name).copied()
    }

    #[inline]
    pub fn bone(&self, id: BoneId) -> &RigBone {
        &self.bones[id.0]
    }

    #[inline]
    pub fn bone_mut(&mut self, id: BoneId) -> &mut RigBone {
        &mut self.bones[id.0]
    }

    #[inline]
    pub fn rest_pos(&self, name: &str) -> Option<DVec3> {
        self.id(name).map(|id| self.bones[id.0].rest_position)
    }

    /// Resolves the VMD track name for a given rig bone (checking canonical name first, then model name).
    pub fn resolve_track_name<'a>(&'a self, id: BoneId, motion: &VmdMotion) -> &'a str {
        let b = &self.bones[id.0];
        if motion.bones.contains_key(&b.canonical_name) {
            &b.canonical_name
        } else {
            &b.model_name
        }
    }

    /// Builds a root-to-target `BoneChain` with cycle protection.
    pub fn chain_to_root(&self, target_name: &str) -> Option<BoneChain> {
        let target_id = self.id(target_name)?;
        let mut rev: SmallVec<[BoneId; 32]> = SmallVec::new();
        let mut visited: HashSet<BoneId> = HashSet::new();
        let mut cur = Some(target_id);
        while let Some(id) = cur {
            if !visited.insert(id) {
                break;
            }
            rev.push(id);
            cur = self.bones[id.0].parent;
        }
        rev.reverse();
        Some(BoneChain { ids: rev })
    }

    /// Returns the bone's normalized local X axis (explicit PMX local X or bone-to-tail direction).
    pub fn local_x_axis(&self, id: BoneId) -> DVec3 {
        let b = &self.bones[id.0];
        if let Some(lx) = b.local_x_axis
            && lx.length_squared() > EPSILON * EPSILON
        {
            return lx.normalize();
        }
        if let Some(fa) = b.fixed_axis
            && fa.length_squared() > EPSILON * EPSILON
        {
            return fa.normalize();
        }
        if let Some(tail_id) = b.tail_bone {
            let diff = self.bones[tail_id.0].rest_position - b.rest_position;
            if diff.length_squared() > EPSILON * EPSILON {
                return diff.normalize();
            }
        }
        if b.tail_offset.length_squared() > EPSILON * EPSILON {
            return b.tail_offset.normalize();
        }
        // Fallback: look for standard anatomical child along the arm/leg
        let child_hint = match b.canonical_name.as_str() {
            "左腕" | "左腕捩" => Some("左ひじ"),
            "右腕" | "右腕捩" => Some("右ひじ"),
            "左ひじ" | "左手捩" => Some("左手首"),
            "右ひじ" | "右手捩" => Some("右手首"),
            "左肩" => Some("左腕"),
            "右肩" => Some("右腕"),
            _ => None,
        };
        if let Some(cname) = child_hint
            && let Some(cid) = self.id(cname)
        {
            let diff = self.bones[cid.0].rest_position - b.rest_position;
            if diff.length_squared() > EPSILON * EPSILON {
                return diff.normalize();
            }
        }
        if b.canonical_name.contains('右') {
            -DVec3::X
        } else {
            DVec3::X
        }
    }

    /// Computes normalized rest stance direction from `from_bone` to `to_bone`.
    pub fn stance_dir(&self, from_bone: &str, to_bone: &str, fallback: DVec3) -> DVec3 {
        if let (Some(a), Some(b)) = (self.rest_pos(from_bone), self.rest_pos(to_bone)) {
            let diff = b - a;
            if diff.length_squared() > EPSILON * EPSILON {
                return diff.normalize();
            }
        }
        fallback.normalize_or_zero()
    }
}
