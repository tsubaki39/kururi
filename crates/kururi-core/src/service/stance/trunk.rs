use glam::{DQuat, DVec3};
use kururi_mmd::VmdMotion;
use rayon::prelude::*;

use crate::math::{EPSILON, quat_rotation_to, sanitize_quat};
use crate::rig::SizingRig;

/// Aligns upper body (`上半身` / `上半身2`) rest-pose trunk inclination between source and target.
pub fn adjust_upper_body(org_rig: &SizingRig, rep_rig: &SizingRig, motion: &mut VmdMotion) {
    let top_bone = if org_rig.id("上半身2").is_some() && rep_rig.id("上半身2").is_some() {
        "上半身2"
    } else if org_rig.id("首").is_some() && rep_rig.id("首").is_some() {
        "首"
    } else {
        return;
    };

    let org_dir = org_rig.stance_dir("上半身", top_bone, DVec3::Y);
    let rep_dir = rep_rig.stance_dir("上半身", top_bone, DVec3::Y);
    let diff = quat_rotation_to(rep_dir, org_dir);
    if diff.angle_between(DQuat::IDENTITY) > 1e-4
        && let Some(id) = rep_rig.id("上半身")
    {
        let track_name = rep_rig.resolve_track_name(id, motion).to_owned();
        if let Some(track) = motion.bones.get_mut(&track_name) {
            track.keyframes_mut().par_iter_mut().for_each(|kf| {
                let q = kf.rotation.as_dquat().normalize();
                kf.rotation = sanitize_quat(q * diff).as_quat();
            });
        }
    }

    if top_bone == "上半身2"
        && org_rig.id("首").is_some()
        && rep_rig.id("首").is_some()
    {
        let org_u2 = org_rig.stance_dir("上半身2", "首", DVec3::Y);
        let rep_u2 = rep_rig.stance_dir("上半身2", "首", DVec3::Y);
        let diff2 = quat_rotation_to(rep_u2, org_u2);
        if diff2.angle_between(DQuat::IDENTITY) > 1e-4
            && let Some(id2) = rep_rig.id("上半身2")
        {
            let track_name = rep_rig.resolve_track_name(id2, motion).to_owned();
            if let Some(track) = motion.bones.get_mut(&track_name) {
                let inv_parent = diff.inverse();
                track.keyframes_mut().par_iter_mut().for_each(|kf| {
                    let q = kf.rotation.as_dquat().normalize();
                    kf.rotation = sanitize_quat(inv_parent * q * diff2).as_quat();
                });
            }
        }
    }
}

/// Aligns lower body (`下半身`) pelvic inclination toward the leg midpoint anchor (`足中間`).
pub fn adjust_lower_body(org_rig: &SizingRig, rep_rig: &SizingRig, motion: &mut VmdMotion) {
    let (Some(org_l), Some(org_m), Some(rep_l), Some(rep_m)) = (
        org_rig.rest_pos("下半身"),
        org_rig.rest_pos("足中間"),
        rep_rig.rest_pos("下半身"),
        rep_rig.rest_pos("足中間"),
    ) else {
        return;
    };

    let v_org = org_m - org_l;
    let v_rep = rep_m - rep_l;
    if v_org.length_squared() < EPSILON || v_rep.length_squared() < EPSILON {
        return;
    }

    let diff = quat_rotation_to(v_rep.normalize(), v_org.normalize());
    if diff.angle_between(DQuat::IDENTITY) <= 1e-4 {
        return;
    }

    if let Some(id) = rep_rig.id("下半身") {
        let track_name = rep_rig.resolve_track_name(id, motion).to_owned();
        if let Some(track) = motion.bones.get_mut(&track_name) {
            track.keyframes_mut().par_iter_mut().for_each(|kf| {
                let q = kf.rotation.as_dquat().normalize();
                kf.rotation = sanitize_quat(q * diff).as_quat();
            });
        }
    }
}
