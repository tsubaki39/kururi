use glam::DVec3;
use kururi_mmd::VmdMotion;
use rayon::prelude::*;

use crate::kinematics::eval_front_pose;
use crate::math::sanitize_vec3;
use crate::rig::SizingRig;
use crate::service::leg_ratio::LegRatios;

/// Adjusts `センター` horizontal (X/Z) position relative to the midpoint of left/right leg IKs
/// so weight transfer over the planted feet matches the source model.
pub fn adjust_center_xz(
    org_rig: &SizingRig,
    rep_rig: &SizingRig,
    org_motion: &VmdMotion,
    rep_motion: &mut VmdMotion,
    ratios: LegRatios,
) {
    let (
        Some(org_center_ch),
        Some(rep_center_ch),
        Some(org_l_ik),
        Some(org_r_ik),
        Some(rep_l_ik),
        Some(rep_r_ik),
    ) = (
        org_rig.chain_to_root("センター"),
        rep_rig.chain_to_root("センター"),
        org_rig.chain_to_root("左足ＩＫ"),
        org_rig.chain_to_root("右足ＩＫ"),
        rep_rig.chain_to_root("左足ＩＫ"),
        rep_rig.chain_to_root("右足ＩＫ"),
    )
    else {
        return;
    };

    let Some(center_id) = rep_rig.id("センター") else {
        return;
    };
    let track_name = rep_rig.resolve_track_name(center_id, rep_motion).to_owned();
    if !rep_motion
        .bones
        .get(&track_name)
        .is_some_and(|t| !t.is_empty())
    {
        return;
    }

    let rep_snapshot = rep_motion.clone();
    if let Some(track) = rep_motion.bones.get_mut(&track_name) {
        track.keyframes_mut().par_iter_mut().for_each(|kf| {
            let fno = kf.frame;
            let org_c = eval_front_pose(org_rig, &org_center_ch, org_motion, fno, None);
            let rep_c = eval_front_pose(rep_rig, &rep_center_ch, &rep_snapshot, fno, None);

            let org_foot_mid = (eval_front_pose(org_rig, &org_l_ik, org_motion, fno, None)
                .world
                .last_pos()
                + eval_front_pose(org_rig, &org_r_ik, org_motion, fno, None)
                    .world
                    .last_pos())
                * 0.5;
            let rep_foot_mid = (eval_front_pose(rep_rig, &rep_l_ik, &rep_snapshot, fno, None)
                .world
                .last_pos()
                + eval_front_pose(rep_rig, &rep_r_ik, &rep_snapshot, fno, None)
                    .world
                    .last_pos())
                * 0.5;

            let org_rel = (org_c.world.last_pos() - org_foot_mid) * ratios.xz_ratio;
            let rep_rel = rep_c.world.last_pos() - rep_foot_mid;

            // Gently correct horizontal drift relative to foot support base
            let diff_xz = DVec3::new((org_rel.x - rep_rel.x) * 0.5, 0.0, (org_rel.z - rep_rel.z) * 0.5);
            let max_shift = rep_rig.proportions.leg_length * 0.15;
            let clamped = DVec3::new(
                diff_xz.x.clamp(-max_shift, max_shift),
                0.0,
                diff_xz.z.clamp(-max_shift, max_shift),
            );
            let new_pos = sanitize_vec3(kf.position.as_dvec3() + clamped);
            kf.position = new_pos.as_vec3();
        });
    }
}

/// Adjusts `センター` vertical (Y) position after trunk/leg/arm stance alignment so crouch/jump
/// height preserves proportional clearance above the foot IKs.
pub fn adjust_center_y(
    org_rig: &SizingRig,
    rep_rig: &SizingRig,
    org_motion: &VmdMotion,
    rep_motion: &mut VmdMotion,
    ratios: LegRatios,
) {
    let (Some(org_center_ch), Some(rep_center_ch), Some(org_l_ik), Some(rep_l_ik)) = (
        org_rig.chain_to_root("センター"),
        rep_rig.chain_to_root("センター"),
        org_rig.chain_to_root("左足ＩＫ"),
        rep_rig.chain_to_root("左足ＩＫ"),
    ) else {
        return;
    };

    let Some(center_id) = rep_rig.id("センター") else {
        return;
    };
    let track_name = rep_rig.resolve_track_name(center_id, rep_motion).to_owned();
    if !rep_motion
        .bones
        .get(&track_name)
        .is_some_and(|t| !t.is_empty())
    {
        return;
    }

    let rep_snapshot = rep_motion.clone();
    let rep_rest_y = rep_rig.bone(center_id).rest_position.y;
    let org_rest_y = org_rig
        .rest_pos("センター")
        .map(|p| p.y)
        .unwrap_or(rep_rest_y);

    if let Some(track) = rep_motion.bones.get_mut(&track_name) {
        track.keyframes_mut().par_iter_mut().for_each(|kf| {
            let fno = kf.frame;
            let org_c = eval_front_pose(org_rig, &org_center_ch, org_motion, fno, None)
                .world
                .last_pos();
            let rep_c = eval_front_pose(rep_rig, &rep_center_ch, &rep_snapshot, fno, None)
                .world
                .last_pos();
            let org_foot_y = eval_front_pose(org_rig, &org_l_ik, org_motion, fno, None)
                .world
                .last_pos()
                .y;
            let rep_foot_y = eval_front_pose(rep_rig, &rep_l_ik, &rep_snapshot, fno, None)
                .world
                .last_pos()
                .y;

            let expected_clearance = (org_c.y - org_foot_y) * ratios.y_ratio;
            let actual_clearance = rep_c.y - rep_foot_y;
            let delta_y = (expected_clearance - actual_clearance) * 0.5;
            let max_shift = (rep_rest_y.max(org_rest_y) * 0.2).max(0.5);
            let clamped = delta_y.clamp(-max_shift, max_shift);

            let mut pos = kf.position.as_dvec3();
            pos.y += clamped;
            kf.position = sanitize_vec3(pos).as_vec3();
        });
    }
}
