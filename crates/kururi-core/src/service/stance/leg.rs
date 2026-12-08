use glam::{DQuat, DVec3};
use kururi_mmd::VmdMotion;
use rayon::prelude::*;

use crate::kinematics::eval_front_pose;
use crate::math::{EPSILON, quat_rotation_to, sanitize_quat, sanitize_vec3};
use crate::rig::SizingRig;

/// Adjusts `左足ＩＫ` / `右足ＩＫ` stance so foot height stays grounded (no floor clipping
/// when the source foot was on the floor) and leg reach does not hyper-extend.
pub fn adjust_leg_ik_stance(
    org_rig: &SizingRig,
    rep_rig: &SizingRig,
    org_motion: &VmdMotion,
    rep_motion: &mut VmdMotion,
) {
    let rep_leg_max = rep_rig.proportions.leg_length;
    let org_leg_max = org_rig.proportions.leg_length.max(1e-4);

    for side in ["左", "右"] {
        let ik_name = format!("{side}足ＩＫ");
        let leg_name = format!("{side}足");

        let (Some(org_ik_chain), Some(rep_ik_chain), Some(org_leg_chain), Some(rep_leg_chain)) = (
            org_rig.chain_to_root(&ik_name),
            rep_rig.chain_to_root(&ik_name),
            org_rig.chain_to_root(&leg_name),
            rep_rig.chain_to_root(&leg_name),
        ) else {
            continue;
        };

        let Some(rep_ik_id) = rep_rig.id(&ik_name) else {
            continue;
        };
        let track_name = rep_rig.resolve_track_name(rep_ik_id, rep_motion).to_owned();
        if !rep_motion
            .bones
            .get(&track_name)
            .is_some_and(|t| !t.is_empty())
        {
            continue;
        }

        let rep_snapshot = rep_motion.clone();
        let org_sole_y = if side == "左" {
            org_rig.left_sole_pos.y
        } else {
            org_rig.right_sole_pos.y
        };
        let rep_sole_y = if side == "左" {
            rep_rig.left_sole_pos.y
        } else {
            rep_rig.right_sole_pos.y
        };

        if let Some(track) = rep_motion.bones.get_mut(&track_name) {
            track.keyframes_mut().par_iter_mut().for_each(|kf| {
                let fno = kf.frame;
                let org_ik_pose = eval_front_pose(org_rig, &org_ik_chain, org_motion, fno, None);
                let rep_ik_pose = eval_front_pose(rep_rig, &rep_ik_chain, &rep_snapshot, fno, None);
                let org_leg_pose = eval_front_pose(org_rig, &org_leg_chain, org_motion, fno, None);
                let rep_leg_pose =
                    eval_front_pose(rep_rig, &rep_leg_chain, &rep_snapshot, fno, None);

                let org_ik_world = org_ik_pose.world.last_pos();
                let rep_ik_world = rep_ik_pose.world.last_pos();
                let org_hip_world = org_leg_pose.world.last_pos();
                let rep_hip_world = rep_leg_pose.world.last_pos();

                let mut delta_world = DVec3::ZERO;

                // 1. Floor grounding: if source foot is near floor, prevent target foot sinking below 0
                let org_foot_clear = (org_ik_world.y - org_sole_y).max(0.0);
                let rep_foot_clear = rep_ik_world.y - rep_sole_y;
                if org_foot_clear < 0.05 && rep_foot_clear < 0.0 {
                    delta_world.y += -rep_foot_clear;
                }

                // 2. Reach clamp: keep target hip-to-ankle distance proportional if over-stretched
                let org_reach_ratio = ((org_ik_world - org_hip_world).length() / org_leg_max).min(1.0);
                let rep_vec = (rep_ik_world + delta_world) - rep_hip_world;
                let rep_dist = rep_vec.length();
                let max_allowed = rep_leg_max * (org_reach_ratio.max(0.98));
                if rep_dist > max_allowed && rep_dist > EPSILON {
                    let clamped = rep_hip_world + rep_vec.normalize() * max_allowed;
                    delta_world += clamped - (rep_ik_world + delta_world);
                }

                if delta_world.length_squared() > 1e-8 {
                    let inv_dir = rep_ik_pose.direction_quat.inverse();
                    let local_delta = inv_dir * delta_world;
                    let new_pos = sanitize_vec3(kf.position.as_dvec3() + local_delta);
                    kf.position = new_pos.as_vec3();
                }
            });
        }
    }
}

/// Adjusts `左つま先` / `右つま先` rest angle differences.
pub fn adjust_toe_stance(org_rig: &SizingRig, rep_rig: &SizingRig, motion: &mut VmdMotion) {
    for side in ["左", "右"] {
        let ankle_name = format!("{side}足首");
        let toe_entity_name = format!("{side}つま先実体");
        let toe_name = format!("{side}つま先");

        let org_dir = org_rig.stance_dir(&ankle_name, &toe_entity_name, DVec3::NEG_Z);
        let rep_dir = rep_rig.stance_dir(&ankle_name, &toe_entity_name, DVec3::NEG_Z);
        let diff = quat_rotation_to(rep_dir, org_dir);
        if diff.angle_between(DQuat::IDENTITY) <= 1e-4 {
            continue;
        }

        if let Some(id) = rep_rig.id(&toe_name) {
            let track_name = rep_rig.resolve_track_name(id, motion).to_owned();
            if let Some(track) = motion.bones.get_mut(&track_name) {
                track.keyframes_mut().par_iter_mut().for_each(|kf| {
                    let q = kf.rotation.as_dquat().normalize();
                    kf.rotation = sanitize_quat(q * diff).as_quat();
                });
            }
        }
    }
}

/// Adjusts `左つま先ＩＫ` / `右つま先ＩＫ` vertical floor alignment.
pub fn adjust_toe_ik_stance(org_rig: &SizingRig, rep_rig: &SizingRig, motion: &mut VmdMotion) {
    for side in ["左", "右"] {
        let toe_ik_name = format!("{side}つま先ＩＫ");
        let Some(org_pos) = org_rig.rest_pos(&toe_ik_name) else {
            continue;
        };
        let Some(rep_pos) = rep_rig.rest_pos(&toe_ik_name) else {
            continue;
        };
        let Some(id) = rep_rig.id(&toe_ik_name) else {
            continue;
        };

        let track_name = rep_rig.resolve_track_name(id, motion).to_owned();
        let y_delta = (org_pos.y - rep_pos.y).clamp(-0.5, 0.5);
        if y_delta.abs() < 1e-4 {
            continue;
        }

        if let Some(track) = motion.bones.get_mut(&track_name) {
            track.keyframes_mut().par_iter_mut().for_each(|kf| {
                // Keep toe IK from penetrating floor when original toe IK is near ground
                let mut pos = kf.position.as_dvec3();
                if rep_pos.y + pos.y < 0.0 {
                    pos.y = -rep_pos.y;
                }
                kf.position = sanitize_vec3(pos).as_vec3();
            });
        }
    }
}
