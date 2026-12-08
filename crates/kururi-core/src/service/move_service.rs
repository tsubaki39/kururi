use glam::DVec3;
use kururi_mmd::VmdMotion;
use rayon::prelude::*;

use crate::kinematics::eval_chain_fk;
use crate::math::{EPSILON, sanitize_vec3};
use crate::rig::SizingRig;
use crate::service::leg_ratio::LegRatios;

const MOVE_BONES: &[&str] = &[
    "全ての親",
    "センター",
    "グルーブ",
    "右足IK親",
    "左足IK親",
    "右足ＩＫ",
    "左足ＩＫ",
    "右つま先ＩＫ",
    "左つま先ＩＫ",
];

/// Summary of computed movement offsets for diagnostics.
#[derive(Debug, Clone, Copy, Default)]
pub struct MoveOffsets {
    pub center_y: f64,
    pub center_z: f64,
    pub left_leg_ik_x: f64,
    pub right_leg_ik_x: f64,
}

/// Computes center Y/Z and leg IK X offsets and scales all movement bone tracks in parallel.
pub fn execute_move_sizing(
    org_rig: &SizingRig,
    rep_rig: &mut SizingRig,
    motion: &mut VmdMotion,
    ratios: LegRatios,
    user_leg_offset: f64,
) -> MoveOffsets {
    let mut offsets = MoveOffsets::default();

    // 1. Center Y offset (properly using source ankle for source ratio and target ankle for target)
    if let Some(cy) = compute_center_y_offset(org_rig, rep_rig, user_leg_offset) {
        offsets.center_y = cy;
        if let Some(cid) = rep_rig.id("センター") {
            rep_rig.bone_mut(cid).local_offset.y = cy;
        }
    }

    // 2. Center Z offset (foot center-of-gravity difference)
    if let Some(cz) = compute_center_z_offset(org_rig, rep_rig) {
        offsets.center_z = cz;
        if let Some(cid) = rep_rig.id("センター") {
            rep_rig.bone_mut(cid).local_offset.z = cz;
        }
    }

    // 3. Leg IK X offsets
    if let Some((lx, rx)) = compute_leg_ik_offsets(org_rig, rep_rig, ratios, user_leg_offset) {
        offsets.left_leg_ik_x = lx;
        offsets.right_leg_ik_x = rx;
        assign_leg_offset(rep_rig, motion, "左", lx);
        assign_leg_offset(rep_rig, motion, "右", rx);
    }

    // 4. First pass: scale raw positions on all active movement bones
    let active_tracks: Vec<(String, String)> = MOVE_BONES
        .iter()
        .filter_map(|&canonical| {
            let id = rep_rig.id(canonical)?;
            let track_name = rep_rig.resolve_track_name(id, motion).to_owned();
            if motion
                .bones
                .get(&track_name)
                .is_some_and(|t| !t.is_empty())
            {
                Some((canonical.to_owned(), track_name))
            } else {
                None
            }
        })
        .collect();

    for (_, track_name) in &active_tracks {
        if let Some(track) = motion.bones.get_mut(track_name) {
            track.keyframes_mut().par_iter_mut().for_each(|kf| {
                let p = kf.position.as_dvec3();
                let scaled = sanitize_vec3(DVec3::new(
                    p.x * ratios.xz_ratio,
                    p.y * ratios.y_ratio,
                    p.z * ratios.xz_ratio,
                ));
                kf.position = scaled.as_vec3();
            });
        }
    }

    // 5. Second pass: apply per-bone local offsets in each bone's world-transformed local frame
    let snapshot = motion.clone();
    for (canonical, track_name) in &active_tracks {
        let Some(bone_id) = rep_rig.id(canonical) else {
            continue;
        };
        let local_offset = rep_rig.bone(bone_id).local_offset;
        if local_offset.length_squared() < EPSILON * EPSILON {
            continue;
        }
        let Some(chain) = rep_rig.chain_to_root(canonical) else {
            continue;
        };
        let Some(track) = motion.bones.get_mut(track_name) else {
            continue;
        };

        track.keyframes_mut().par_iter_mut().for_each(|kf| {
            let pose = eval_chain_fk(rep_rig, &chain, &snapshot, kf.frame, None);
            let mat = pose.last_mat();
            let world_offset = mat.transform_vector3(local_offset);
            let updated = sanitize_vec3(kf.position.as_dvec3() + world_offset);
            kf.position = updated.as_vec3();
        });
    }

    offsets
}

fn assign_leg_offset(rep_rig: &mut SizingRig, motion: &VmdMotion, side: &str, x_offset: f64) {
    let ikp_name = format!("{side}足IK親");
    let ik_name = format!("{side}足ＩＫ");
    let use_ikp = rep_rig.id(&ikp_name).is_some_and(|id| {
        let tname = rep_rig.resolve_track_name(id, motion);
        motion.bones.get(tname).is_some_and(|t| !t.is_empty())
    });
    let target_name = if use_ikp { &ikp_name } else { &ik_name };
    if let Some(id) = rep_rig.id(target_name) {
        rep_rig.bone_mut(id).local_offset.x = x_offset;
    }
}

fn compute_center_y_offset(
    org_rig: &SizingRig,
    rep_rig: &SizingRig,
    user_leg_offset: f64,
) -> Option<f64> {
    let org_leg = org_rig.rest_pos("左足")?;
    let org_knee = org_rig.rest_pos("左ひざ")?;
    let org_ankle = org_rig.rest_pos("左足首")?;

    let rep_leg = rep_rig.rest_pos("左足")?;
    let rep_knee = rep_rig.rest_pos("左ひざ")?;
    let rep_ankle = rep_rig.rest_pos("左足首")? - DVec3::new(user_leg_offset, 0.0, 0.0);

    let org_total = (org_knee - org_leg).length() + (org_ankle - org_knee).length();
    let rep_total = (rep_knee - rep_leg).length() + (rep_ankle - rep_knee).length();
    if org_total < EPSILON || rep_total < EPSILON {
        return None;
    }

    let org_y = (org_leg.y - org_ankle.y).abs();
    let rep_y = (rep_leg.y - rep_ankle.y).abs();
    let org_ratio = org_y / org_total;
    let target_rep_y = org_ratio * rep_total;

    if target_rep_y < rep_y {
        Some(target_rep_y - rep_y)
    } else {
        None
    }
}

fn compute_center_z_offset(org_rig: &SizingRig, rep_rig: &SizingRig) -> Option<f64> {
    let org_ankle_z = org_rig.rest_pos("左足首")?.z;
    let org_leg_z = org_rig.rest_pos("左足")?.z;
    let org_toe_z = org_rig.left_toe_vertex_pos.z;

    let rep_ankle_z = rep_rig.rest_pos("左足首")?.z;
    let rep_leg_z = rep_rig.rest_pos("左足")?.z;
    let rep_toe_z = rep_rig.left_toe_vertex_pos.z;

    let org_span = org_ankle_z - org_toe_z;
    let rep_span = rep_ankle_z - rep_toe_z;
    if org_span.abs() < 1e-4 || rep_span.abs() < 1e-4 {
        return None;
    }

    let org_cog = (org_ankle_z - org_leg_z) / org_span;
    let rep_cog = (rep_ankle_z - rep_leg_z) / rep_span;
    let offset_z = (rep_cog - org_cog) * (rep_span / org_span);
    if offset_z.is_finite() {
        Some(offset_z)
    } else {
        None
    }
}

fn compute_leg_ik_offsets(
    org_rig: &SizingRig,
    rep_rig: &SizingRig,
    ratios: LegRatios,
    user_leg_offset: f64,
) -> Option<(f64, f64)> {
    let inv_ratio = 1.0 / ratios.original_xz_ratio.max(1e-6);
    let mut results = [0.0_f64; 2];

    for (i, side) in ["左", "右"].into_iter().enumerate() {
        let org_ik = org_rig.rest_pos(&format!("{side}足ＩＫ"))?;
        let rep_ik = rep_rig.rest_pos(&format!("{side}足ＩＫ"))?;
        let org_leg = org_rig.rest_pos(&format!("{side}足"))?;
        let rep_leg = rep_rig.rest_pos(&format!("{side}足"))?;

        let mut offset_x = ((org_ik.x - org_leg.x) * inv_ratio) - (rep_ik.x - rep_leg.x);
        if !offset_x.is_finite() {
            offset_x = 0.0;
        }
        if (offset_x * ratios.original_xz_ratio).abs() > rep_ik.x.abs() {
            let re_x = (rep_ik.x - (offset_x * ratios.original_xz_ratio)) * ratios.original_xz_ratio;
            let sign = if offset_x.signum() == rep_ik.x.signum() {
                1.0
            } else {
                -1.0
            };
            offset_x = re_x * sign;
        }
        offset_x += user_leg_offset * rep_ik.x.signum();
        results[i] = offset_x;
    }

    Some((results[0], results[1]))
}
