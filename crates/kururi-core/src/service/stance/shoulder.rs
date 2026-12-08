use glam::DQuat;
use kururi_mmd::VmdMotion;
use rayon::prelude::*;

use crate::math::{EPSILON, quat_rotation_to, sanitize_quat};
use crate::rig::SizingRig;

/// Corrects shoulder slope & socket alignment (`左肩`/`右肩`, and `肩P` if present)
/// so arms originate at proportionally equivalent shoulder angles.
pub fn adjust_shoulder_stance(org_rig: &SizingRig, rep_rig: &SizingRig, motion: &mut VmdMotion) {
    for side in ["左", "右"] {
        let sh_name = format!("{side}肩");
        let sh_p_name = format!("{side}肩P");
        let arm_name = format!("{side}腕");

        let (Some(org_sh), Some(org_arm), Some(rep_sh), Some(rep_arm)) = (
            org_rig.rest_pos(&sh_name),
            org_rig.rest_pos(&arm_name),
            rep_rig.rest_pos(&sh_name),
            rep_rig.rest_pos(&arm_name),
        ) else {
            continue;
        };

        let v_org = org_arm - org_sh;
        let v_rep = rep_arm - rep_sh;
        if v_org.length_squared() < EPSILON || v_rep.length_squared() < EPSILON {
            continue;
        }

        // Damped partial shoulder slope transfer (avoids unnatural shrugging on extreme chibi rigs)
        let full_diff = quat_rotation_to(v_rep.normalize(), v_org.normalize());
        let slope_diff = DQuat::IDENTITY.slerp(full_diff, 0.5);
        if slope_diff.angle_between(DQuat::IDENTITY) <= 1e-4 {
            continue;
        }

        let target_bone = if rep_rig.id(&sh_p_name).is_some_and(|id| {
            let tn = rep_rig.resolve_track_name(id, motion);
            motion.bones.get(tn).is_some_and(|t| !t.is_empty())
        }) {
            &sh_p_name
        } else {
            &sh_name
        };

        if let Some(id) = rep_rig.id(target_bone) {
            let track_name = rep_rig.resolve_track_name(id, motion).to_owned();
            if let Some(track) = motion.bones.get_mut(&track_name) {
                track.keyframes_mut().par_iter_mut().for_each(|kf| {
                    let q = kf.rotation.as_dquat().normalize();
                    kf.rotation = sanitize_quat(q * slope_diff).as_quat();
                });
            }
        }
    }
}
