use glam::{DQuat, DVec3};
use kururi_mmd::VmdMotion;
use rayon::prelude::*;

use crate::math::{EPSILON, quat_rotation_to, sanitize_quat};
use crate::rig::SizingRig;

/// Aligns target model arm/elbow/wrist rest-pose (A-pose / T-pose) differences to match
/// the source model's arm orientation across all keyframes.
pub fn adjust_arm_stance(org_rig: &SizingRig, rep_rig: &SizingRig, motion: &mut VmdMotion) {
    for side in ["左", "右"] {
        let arm_name = format!("{side}腕");
        let elbow_name = format!("{side}ひじ");
        let wrist_name = format!("{side}手首");
        let fallback_dir = if side == "左" {
            DVec3::new(1.0, -0.5, 0.0).normalize()
        } else {
            DVec3::new(-1.0, -0.5, 0.0).normalize()
        };

        // Upper arm rest stance difference
        let org_arm_dir = org_rig.stance_dir(&arm_name, &elbow_name, fallback_dir);
        let rep_arm_dir = rep_rig.stance_dir(&arm_name, &elbow_name, fallback_dir);
        let arm_diff = quat_rotation_to(rep_arm_dir, org_arm_dir);

        // Forearm rest stance difference
        let org_elbow_dir = org_rig.stance_dir(&elbow_name, &wrist_name, fallback_dir);
        let rep_elbow_dir = rep_rig.stance_dir(&elbow_name, &wrist_name, fallback_dir);
        let elbow_diff = quat_rotation_to(rep_elbow_dir, org_elbow_dir);

        // Apply arm rest alignment
        if arm_diff.angle_between(DQuat::IDENTITY) > 1e-4
            && let Some(arm_id) = rep_rig.id(&arm_name)
        {
            let track_name = rep_rig.resolve_track_name(arm_id, motion).to_owned();
            if let Some(track) = motion.bones.get_mut(&track_name) {
                track.keyframes_mut().par_iter_mut().for_each(|kf| {
                    let q = kf.rotation.as_dquat().normalize();
                    let aligned = sanitize_quat(q * arm_diff);
                    kf.rotation = aligned.as_quat();
                });
            }
        }

        // Compensate parent alignment on elbow and apply forearm alignment
        let elbow_compensation = sanitize_quat(arm_diff.inverse() * elbow_diff);
        if elbow_compensation.angle_between(DQuat::IDENTITY) > 1e-4
            && let Some(elbow_id) = rep_rig.id(&elbow_name)
        {
            let track_name = rep_rig.resolve_track_name(elbow_id, motion).to_owned();
            if let Some(track) = motion.bones.get_mut(&track_name) {
                track.keyframes_mut().par_iter_mut().for_each(|kf| {
                    let q = kf.rotation.as_dquat().normalize();
                    let aligned = sanitize_quat(arm_diff.inverse() * q * elbow_diff);
                    kf.rotation = aligned.as_quat();
                });
            }
        }

        // Compensate forearm alignment on wrist so hand orientation stays faithful
        if elbow_diff.angle_between(DQuat::IDENTITY) > 1e-4
            && let Some(wrist_id) = rep_rig.id(&wrist_name)
        {
            let track_name = rep_rig.resolve_track_name(wrist_id, motion).to_owned();
            if let Some(track) = motion.bones.get_mut(&track_name) {
                let inv_e = elbow_diff.inverse();
                track.keyframes_mut().par_iter_mut().for_each(|kf| {
                    let q = kf.rotation.as_dquat().normalize();
                    let aligned = sanitize_quat(inv_e * q * elbow_diff);
                    if aligned.length_squared() > EPSILON {
                        kf.rotation = aligned.as_quat();
                    }
                });
            }
        }
    }
}
