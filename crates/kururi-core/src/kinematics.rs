use glam::{DMat4, DQuat, DVec3};
use kururi_mmd::{BoneKeyframe, VmdMotion};
use smallvec::SmallVec;

use crate::bezier::eval_bone_track;
use crate::math::{
    EPSILON, project_fixed_axis, quat_rotation_to, sanitize_quat, separate_local_quat,
};
use crate::rig::{BoneChain, BoneId, SizingRig};

/// World-space positions and transform matrices along a `BoneChain`.
#[derive(Debug, Clone)]
pub struct ChainPose {
    pub positions: SmallVec<[DVec3; 32]>,
    pub matrices: SmallVec<[DMat4; 32]>,
}

impl ChainPose {
    pub fn last_pos(&self) -> DVec3 {
        self.positions.last().copied().unwrap_or(DVec3::ZERO)
    }

    pub fn last_mat(&self) -> DMat4 {
        self.matrices.last().copied().unwrap_or(DMat4::IDENTITY)
    }
}

/// Forward-normalized pose data (facing rotation stripped out).
#[derive(Debug, Clone)]
pub struct FrontChainPose {
    pub world: ChainPose,
    pub front_positions: SmallVec<[DVec3; 32]>,
    pub direction_quat: DQuat,
}

/// Reads the raw interpolated `(position, rotation)` of `bone_id` from `motion` at `frame`.
pub fn sample_bone_motion(
    rig: &SizingRig,
    bone_id: BoneId,
    motion: &VmdMotion,
    frame: u32,
) -> (DVec3, DQuat) {
    let b = rig.bone(bone_id);
    if b.is_virtual {
        return (DVec3::ZERO, DQuat::IDENTITY);
    }
    if let Some(track) = motion
        .bones
        .get(&b.canonical_name)
        .or_else(|| motion.bones.get(&b.model_name))
    {
        eval_bone_track(track, frame)
    } else {
        (DVec3::ZERO, DQuat::IDENTITY)
    }
}

/// Evaluates effective bone rotation including fixed-axis projection and external-rotation grants.
pub fn eval_effective_rotation(
    rig: &SizingRig,
    bone_id: BoneId,
    motion: &VmdMotion,
    frame: u32,
) -> DQuat {
    let bone = rig.bone(bone_id);
    let (_, raw_rot) = sample_bone_motion(rig, bone_id, motion, frame);
    let mut rot = sanitize_quat(raw_rot);
    if let Some(fa) = bone.fixed_axis {
        rot = project_fixed_axis(&bone.canonical_name, fa, rot);
    }

    let mut cur_parent = bone.grant_rotation_parent;
    let mut cur_factor = bone.grant_factor;
    for _ in 0..32 {
        let Some(p_id) = cur_parent else {
            break;
        };
        let (_, p_rot) = sample_bone_motion(rig, p_id, motion, frame);
        let p_rot = sanitize_quat(p_rot);
        if cur_factor.abs() < EPSILON {
            rot = DQuat::IDENTITY;
        } else {
            let scaled = DQuat::IDENTITY.slerp(p_rot, cur_factor.abs().clamp(0.0, 1.0));
            if cur_factor < 0.0 {
                rot = sanitize_quat(rot * scaled.inverse());
            } else {
                rot = sanitize_quat(rot * scaled);
            }
        }
        let pb = rig.bone(p_id);
        cur_parent = pb.grant_rotation_parent;
        cur_factor = pb.grant_factor;
    }

    rot
}

/// Evaluates single-pass $O(N)$ forward kinematics along `chain` with zero heap allocation.
///
/// If `active_len` is `Some(k)`, bones at indices `>= k` use identity motion (rest pose only).
pub fn eval_chain_fk(
    rig: &SizingRig,
    chain: &BoneChain,
    motion: &VmdMotion,
    frame: u32,
    active_len: Option<usize>,
) -> ChainPose {
    let n = chain.len();
    let active = active_len.unwrap_or(n);
    let mut positions = SmallVec::with_capacity(n);
    let mut matrices = SmallVec::with_capacity(n);

    let mut parent_mat = DMat4::IDENTITY;
    for (idx, &bone_id) in chain.ids.iter().enumerate() {
        let bone = rig.bone(bone_id);
        let (pos_offset, rot) = if idx < active {
            let (p, _) = sample_bone_motion(rig, bone_id, motion, frame);
            let r = eval_effective_rotation(rig, bone_id, motion, frame);
            (p, r)
        } else {
            (DVec3::ZERO, DQuat::IDENTITY)
        };

        let rel_pos = if idx == 0 {
            bone.rest_position + pos_offset
        } else {
            let prev_rest = rig.bone(chain.ids[idx - 1]).rest_position;
            bone.rest_position + pos_offset - prev_rest
        };

        let world_pos = parent_mat.transform_point3(rel_pos);
        let local_mat = DMat4::from_translation(rel_pos) * DMat4::from_quat(rot);
        let world_mat = parent_mat * local_mat;

        positions.push(world_pos);
        matrices.push(world_mat);
        parent_mat = world_mat;
    }

    ChainPose {
        positions,
        matrices,
    }
}

/// Accumulates world orientation along `chain` up to `active_len`.
pub fn eval_direction_quat(
    rig: &SizingRig,
    chain: &BoneChain,
    motion: &VmdMotion,
    frame: u32,
    active_len: Option<usize>,
) -> DQuat {
    let limit = active_len.unwrap_or(chain.len()).min(chain.len());
    let mut total = DQuat::IDENTITY;
    for &bone_id in &chain.ids[..limit] {
        total = sanitize_quat(total * eval_effective_rotation(rig, bone_id, motion, frame));
    }
    total
}

/// Evaluates world positions and removes the facing orientation `direction_quat`.
pub fn eval_front_pose(
    rig: &SizingRig,
    chain: &BoneChain,
    motion: &VmdMotion,
    frame: u32,
    active_len: Option<usize>,
) -> FrontChainPose {
    let world = eval_chain_fk(rig, chain, motion, frame, active_len);
    let direction_quat = eval_direction_quat(rig, chain, motion, frame, active_len);
    let inv_dir = direction_quat.inverse();
    let front_positions = world.positions.iter().map(|&p| inv_dir * p).collect();
    FrontChainPose {
        world,
        front_positions,
        direction_quat,
    }
}

/// Joint constraint descriptor for `solve_ccd_ik`.
#[derive(Debug, Clone, Copy)]
pub struct CcdJointSpec {
    pub bone_id: BoneId,
    pub max_step_deg: f64,
    pub angle_limit_deg: Option<(DVec3, DVec3)>,
}

/// Damped CCD-IK solver operating on a list of joint `BoneId`s along `chain`.
///
/// Updates keyframes directly inside `motion` at `frame`, respecting fixed-axis constraints,
/// per-joint local angle bounds, and rotation damping.
#[allow(clippy::too_many_arguments)]
pub fn solve_ccd_ik(
    rig: &SizingRig,
    chain: &BoneChain,
    ik_joints: &[CcdJointSpec],
    motion: &mut VmdMotion,
    frame: u32,
    target_pos: DVec3,
    max_iterations: usize,
    damping: f64,
) {
    if chain.is_empty() || ik_joints.is_empty() {
        return;
    }
    let damping = damping.clamp(0.1, 1.0);

    // Pre-ensure keyframes exist at `frame` for each joint
    for joint in ik_joints {
        let joint_id = joint.bone_id;
        let (pos, rot) = sample_bone_motion(rig, joint_id, motion, frame);
        let track_name = rig.resolve_track_name(joint_id, motion).to_owned();
        let track = motion.bones.entry(track_name).or_default();
        if track.get(frame).is_none() {
            track.insert(BoneKeyframe {
                frame,
                position: pos.as_vec3(),
                rotation: rot.as_quat(),
                interpolation: Default::default(),
            });
        }
    }

    for _ in 0..max_iterations {
        let pose_check = eval_chain_fk(rig, chain, motion, frame, None);
        if (pose_check.last_pos() - target_pos).length_squared() < 1e-4 {
            return;
        }

        for joint in ik_joints {
            let joint_id = joint.bone_id;
            let max_step_deg = joint.max_step_deg;
            let angle_limit = joint.angle_limit_deg;
            let Some(chain_idx) = chain.index_of(joint_id) else {
                continue;
            };
            let pose = eval_chain_fk(rig, chain, motion, frame, None);
            let eff_world = pose.last_pos();
            let joint_inv = pose.matrices[chain_idx].inverse();

            let local_eff = joint_inv.transform_point3(eff_world);
            let local_tgt = joint_inv.transform_point3(target_pos);
            let dir_eff = local_eff.normalize_or_zero();
            let dir_tgt = local_tgt.normalize_or_zero();
            if dir_eff.length_squared() < EPSILON || dir_tgt.length_squared() < EPSILON {
                continue;
            }

            let dot = dir_eff.dot(dir_tgt).clamp(-1.0, 1.0);
            let angle_rad = dot.acos();
            if angle_rad < 1e-4 {
                continue;
            }

            let axis = dir_eff.cross(dir_tgt).normalize_or_zero();
            if axis.length_squared() < EPSILON {
                continue;
            }
            let step_rad = (angle_rad * damping).min(max_step_deg.to_radians());
            let mut delta = DQuat::from_axis_angle(axis, step_rad);

            let bone = rig.bone(joint_id);
            if let Some(fa) = bone.fixed_axis {
                delta = project_fixed_axis(&bone.canonical_name, fa, delta);
            }

            let (_, cur_rot) = sample_bone_motion(rig, joint_id, motion, frame);
            let mut next_rot = sanitize_quat(cur_rot * delta);
            if let Some(fa) = bone.fixed_axis {
                next_rot = project_fixed_axis(&bone.canonical_name, fa, next_rot);
            }

            if let Some((min_deg, max_deg)) = angle_limit {
                let gx = rig.local_x_axis(joint_id);
                let decomp = separate_local_quat(next_rot, gx);
                let clamp_q = |q: DQuat, lo: f64, hi: f64| -> DQuat {
                    let (ax, ang) = q.to_axis_angle();
                    let deg = ang.to_degrees().clamp(lo, hi);
                    if ax.length_squared() > EPSILON {
                        DQuat::from_axis_angle(ax, deg.to_radians())
                    } else {
                        DQuat::IDENTITY
                    }
                };
                let cx = clamp_q(decomp.x, min_deg.x, max_deg.x);
                let cy = clamp_q(decomp.y, min_deg.y, max_deg.y);
                let cz = clamp_q(decomp.z, min_deg.z, max_deg.z);
                next_rot = sanitize_quat(cy * cx * cz);
            }

            let track_name = rig.resolve_track_name(joint_id, motion).to_owned();
            if let Some(kf) = motion
                .bones
                .get_mut(&track_name)
                .and_then(|t| t.get_mut(frame))
            {
                kf.rotation = next_rot.as_quat();
            }
        }
    }
}

/// Analytical 2-bone IK solver computing world-space delta rotations `(upper_delta, mid_delta)`
/// to move `end_pos` onto `target_pos` while bending consistently with `pole_hint`.
pub fn solve_two_bone_ik(
    root_pos: DVec3,
    mid_pos: DVec3,
    end_pos: DVec3,
    target_pos: DVec3,
    pole_hint: DVec3,
) -> (DQuat, DQuat) {
    let a = (mid_pos - root_pos).length();
    let b = (end_pos - mid_pos).length();
    if a < EPSILON || b < EPSILON {
        return (DQuat::IDENTITY, DQuat::IDENTITY);
    }

    let to_target = target_pos - root_pos;
    let c = to_target
        .length()
        .clamp((a - b).abs() + 1e-4, a + b - 1e-4);

    let dir_target = to_target.normalize_or_zero();
    if dir_target.length_squared() < EPSILON {
        return (DQuat::IDENTITY, DQuat::IDENTITY);
    }

    // Law of cosines for interior angles
    let cos_root = ((a * a + c * c - b * b) / (2.0 * a * c)).clamp(-1.0, 1.0);
    let root_angle = cos_root.acos();

    // Build bend plane from target direction and pole vector
    let mut bend_normal = dir_target.cross(pole_hint);
    if bend_normal.length_squared() < EPSILON * EPSILON {
        bend_normal = dir_target.cross(DVec3::Z);
        if bend_normal.length_squared() < EPSILON * EPSILON {
            bend_normal = dir_target.cross(DVec3::X);
        }
    }
    bend_normal = bend_normal.normalize();

    // Desired upper-segment direction & new mid position
    let desired_upper_dir = (DQuat::from_axis_angle(bend_normal, root_angle) * dir_target).normalize();
    let new_mid_pos = root_pos + desired_upper_dir * a;
    let desired_lower_dir = (target_pos - new_mid_pos).normalize_or_zero();

    let cur_upper_dir = (mid_pos - root_pos).normalize();
    let upper_delta = quat_rotation_to(cur_upper_dir, desired_upper_dir);

    let rotated_lower_dir = (upper_delta * (end_pos - mid_pos)).normalize();
    let lower_delta = quat_rotation_to(rotated_lower_dir, desired_lower_dir);

    (upper_delta, lower_delta)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analytical_two_bone_ik_hits_reachable_target() {
        let root = DVec3::new(0.0, 10.0, 0.0);
        let mid = DVec3::new(0.0, 6.0, 0.0);
        let end = DVec3::new(0.0, 2.0, 0.0);
        let target = DVec3::new(0.0, 5.0, -3.0);

        let (dq_upper, dq_lower) = solve_two_bone_ik(root, mid, end, target, DVec3::NEG_Z);
        let new_mid = root + dq_upper * (mid - root);
        let new_end = new_mid + (dq_lower * dq_upper) * (end - mid);
        assert!(
            (new_end - target).length() < 1e-4,
            "IK miss: {new_end:?} vs {target:?}"
        );
    }
}
