use std::collections::BTreeSet;

use glam::{DQuat, DVec3};
use kururi_mmd::{BoneInterpolation, BoneKeyframe, BoneTrack, CubicBezier, VmdMotion};
use rayon::prelude::*;

use crate::bezier::{eval_bone_track, reduce_scalar_keyframes};
use crate::config::QualityOptions;
use crate::filter::QuatOneEuroFilter;
use crate::math::{
    EPSILON, project_fixed_axis, quat_to_degree_signed, sanitize_quat, separate_local_quat,
};
use crate::rig::{BoneId, SizingRig};

/// Disperses axial twist rotations from `腕` into `腕捩` and from `手首` into `手捩`
/// for natural mesh skinning without candy-wrapper collapse, followed by $SO(3)$ 1-Euro
/// smoothing and Bezier keyframe thinning.
pub fn spread_twist(rep_rig: &SizingRig, motion: &mut VmdMotion, quality: &QualityOptions) {
    for side in ["左", "右"] {
        spread_twist_side(rep_rig, motion, side, quality);
    }
}

fn spread_twist_side(
    rep_rig: &SizingRig,
    motion: &mut VmdMotion,
    side: &str,
    quality: &QualityOptions,
) {
    let arm_name = format!("{side}腕");
    let arm_twist_name = format!("{side}腕捩");
    let elbow_name = format!("{side}ひじ");
    let wrist_twist_name = format!("{side}手捩");
    let wrist_name = format!("{side}手首");

    let (Some(arm_id), Some(elbow_id), Some(wrist_id)) = (
        rep_rig.id(&arm_name),
        rep_rig.id(&elbow_name),
        rep_rig.id(&wrist_name),
    ) else {
        return;
    };

    let arm_twist_id = rep_rig.id(&arm_twist_name);
    let wrist_twist_id = rep_rig.id(&wrist_twist_name);
    if arm_twist_id.is_none() && wrist_twist_id.is_none() {
        return;
    }

    // Collect union of all relevant frame numbers
    let mut frame_set = BTreeSet::new();
    for id in [Some(arm_id), arm_twist_id, Some(elbow_id), wrist_twist_id, Some(wrist_id)]
        .into_iter()
        .flatten()
    {
        let tn = rep_rig.resolve_track_name(id, motion);
        if let Some(t) = motion.bones.get(tn) {
            for kf in t.keyframes() {
                frame_set.insert(kf.frame);
            }
        }
    }
    if frame_set.is_empty() {
        return;
    }
    let frames: Vec<u32> = frame_set.into_iter().collect();

    let arm_axis = rep_rig.local_x_axis(arm_id);
    let arm_twist_axis = arm_twist_id
        .map(|id| rep_rig.bone(id).fixed_axis.unwrap_or_else(|| rep_rig.local_x_axis(id)))
        .unwrap_or(arm_axis);
    let wrist_axis = rep_rig.local_x_axis(wrist_id);
    let wrist_twist_axis = wrist_twist_id
        .map(|id| rep_rig.bone(id).fixed_axis.unwrap_or_else(|| rep_rig.local_x_axis(id)))
        .unwrap_or(wrist_axis);

    let snapshot = motion.clone();
    let sample = |id: BoneId, fno: u32| -> (DVec3, DQuat) {
        let tn = rep_rig.resolve_track_name(id, &snapshot);
        snapshot
            .bones
            .get(tn)
            .map(|t| eval_bone_track(t, fno))
            .unwrap_or((DVec3::ZERO, DQuat::IDENTITY))
    };

    // Parallel per-frame swing-twist dispersion
    #[derive(Clone, Copy)]
    struct FrameDispersed {
        frame: u32,
        arm_pos: DVec3,
        arm_rot: DQuat,
        arm_twist_rot: DQuat,
        elbow_pos: DVec3,
        elbow_rot: DQuat,
        wrist_twist_rot: DQuat,
        wrist_pos: DVec3,
        wrist_rot: DQuat,
    }

    let raw_results: Vec<FrameDispersed> = frames
        .par_iter()
        .map(|&fno| {
            let (arm_pos, mut arm_q) = sample(arm_id, fno);
            let (_, mut arm_twist_q) = arm_twist_id
                .map(|id| sample(id, fno))
                .unwrap_or((DVec3::ZERO, DQuat::IDENTITY));
            let (elbow_pos, mut elbow_q) = sample(elbow_id, fno);
            let (_, mut wrist_twist_q) = wrist_twist_id
                .map(|id| sample(id, fno))
                .unwrap_or((DVec3::ZERO, DQuat::IDENTITY));
            let (wrist_pos, mut wrist_q) = sample(wrist_id, fno);

            // 1. Disperse upper-arm X twist from `腕` -> `腕捩`
            if let Some(at_id) = arm_twist_id {
                let combined_arm = sanitize_quat(arm_q * arm_twist_q);
                let decomp = separate_local_quat(combined_arm, arm_axis);
                let twist_deg = quat_to_degree_signed(decomp.x, arm_axis);
                // Keep twist-free YZ swing on `腕`, transfer axial twist to `腕捩`
                arm_q = sanitize_quat(decomp.yz);
                let desired_twist = DQuat::from_axis_angle(
                    arm_twist_axis.normalize_or_zero(),
                    twist_deg.to_radians(),
                );
                arm_twist_q = project_fixed_axis(
                    &rep_rig.bone(at_id).canonical_name,
                    arm_twist_axis,
                    desired_twist,
                );
                // Preserve exact world orientation of `ひじ`
                let residual = sanitize_quat((arm_q * arm_twist_q).inverse() * combined_arm);
                elbow_q = sanitize_quat(residual * elbow_q);
            }

            // 2. Disperse forearm/wrist X twist from `手首` -> `手捩`
            if let Some(wt_id) = wrist_twist_id {
                let combined_wrist = sanitize_quat(wrist_twist_q * wrist_q);
                let decomp = separate_local_quat(combined_wrist, wrist_axis);
                let twist_deg = quat_to_degree_signed(decomp.x, wrist_axis);
                let desired_twist = DQuat::from_axis_angle(
                    wrist_twist_axis.normalize_or_zero(),
                    twist_deg.to_radians(),
                );
                wrist_twist_q = project_fixed_axis(
                    &rep_rig.bone(wt_id).canonical_name,
                    wrist_twist_axis,
                    desired_twist,
                );
                wrist_q = sanitize_quat(wrist_twist_q.inverse() * combined_wrist);
            }

            FrameDispersed {
                frame: fno,
                arm_pos,
                arm_rot: arm_q,
                arm_twist_rot: arm_twist_q,
                elbow_pos,
                elbow_rot: elbow_q,
                wrist_twist_rot: wrist_twist_q,
                wrist_pos,
                wrist_rot: wrist_q,
            }
        })
        .collect();

    // Smooth twist tracks in SO(3) and write back compactly
    let smooth_quats = |raw: &[(u32, DQuat)]| -> Vec<(u32, DQuat)> {
        let mut filter = QuatOneEuroFilter::new(
            30.0,
            quality.smoothing_min_cutoff,
            quality.smoothing_beta,
            1.0,
        );
        raw.iter()
            .map(|&(fno, q)| (fno, filter.filter(q, f64::from(fno) / 30.0)))
            .collect()
    };

    let write_rot_track = |motion: &mut VmdMotion,
                           bone_id: BoneId,
                           samples: &[(u32, DVec3, DQuat)],
                           axis_hint: DVec3,
                           thin: bool| {
        let track_name = rep_rig.bone(bone_id).model_name.clone();
        let mut track = BoneTrack::new();

        if !thin || samples.len() <= 2 {
            let kfs: Vec<BoneKeyframe> = samples
                .iter()
                .map(|&(frame, pos, rot)| BoneKeyframe {
                    frame,
                    position: pos.as_vec3(),
                    rotation: rot.as_quat(),
                    interpolation: BoneInterpolation::default(),
                })
                .collect();
            track.set_keyframes(kfs);
            motion.bones.insert(track_name, track);
            return;
        }

        // Thin 1-DOF twist curves with fitted cubic Bezier interpolation
        let f_vec: Vec<u32> = samples.iter().map(|s| s.0).collect();
        let angles: Vec<f64> = samples
            .iter()
            .map(|s| quat_to_degree_signed(s.2, axis_hint))
            .collect();
        let reduced = reduce_scalar_keyframes(
            &f_vec,
            &angles,
            quality.keyframe_angle_tolerance_deg.max(EPSILON),
        );
        let kfs: Vec<BoneKeyframe> = reduced
            .into_iter()
            .map(|(idx, curve)| {
                let (frame, pos, rot) = samples[idx];
                BoneKeyframe {
                    frame,
                    position: pos.as_vec3(),
                    rotation: rot.as_quat(),
                    interpolation: BoneInterpolation {
                        x: CubicBezier::LINEAR,
                        y: CubicBezier::LINEAR,
                        z: CubicBezier::LINEAR,
                        r: curve,
                    },
                }
            })
            .collect();
        track.set_keyframes(kfs);
        motion.bones.insert(track_name, track);
    };

    // Write back `腕`, `腕捩`, `ひじ`, `手捩`, `手首`
    let arm_samples: Vec<(u32, DVec3, DQuat)> = raw_results
        .iter()
        .map(|r| (r.frame, r.arm_pos, r.arm_rot))
        .collect();
    write_rot_track(motion, arm_id, &arm_samples, arm_axis, false);

    if let Some(at_id) = arm_twist_id {
        let raw_at: Vec<(u32, DQuat)> = raw_results
            .iter()
            .map(|r| (r.frame, r.arm_twist_rot))
            .collect();
        let smoothed_at = smooth_quats(&raw_at);
        let at_samples: Vec<(u32, DVec3, DQuat)> = smoothed_at
            .into_iter()
            .map(|(f, q)| (f, DVec3::ZERO, q))
            .collect();
        write_rot_track(motion, at_id, &at_samples, arm_twist_axis, true);
    }

    let elbow_samples: Vec<(u32, DVec3, DQuat)> = raw_results
        .iter()
        .map(|r| (r.frame, r.elbow_pos, r.elbow_rot))
        .collect();
    write_rot_track(motion, elbow_id, &elbow_samples, rep_rig.local_x_axis(elbow_id), false);

    if let Some(wt_id) = wrist_twist_id {
        let raw_wt: Vec<(u32, DQuat)> = raw_results
            .iter()
            .map(|r| (r.frame, r.wrist_twist_rot))
            .collect();
        let smoothed_wt = smooth_quats(&raw_wt);
        let wt_samples: Vec<(u32, DVec3, DQuat)> = smoothed_wt
            .into_iter()
            .map(|(f, q)| (f, DVec3::ZERO, q))
            .collect();
        write_rot_track(motion, wt_id, &wt_samples, wrist_twist_axis, true);
    }

    let wrist_samples: Vec<(u32, DVec3, DQuat)> = raw_results
        .iter()
        .map(|r| (r.frame, r.wrist_pos, r.wrist_rot))
        .collect();
    write_rot_track(motion, wrist_id, &wrist_samples, wrist_axis, false);
}
