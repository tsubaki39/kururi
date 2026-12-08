use std::collections::BTreeSet;

use glam::DQuat;
use kururi_mmd::{BoneKeyframe, VmdMotion};
use rayon::prelude::*;

use crate::collision::{AvoidanceAxis, RigidBodyWorldTransform, query_rigidbody_collision};
use crate::config::{ArmAvoidanceOptions, QualityOptions};
use crate::filter::QuatOneEuroFilter;
use crate::kinematics::{CcdJointSpec, eval_chain_fk, sample_bone_motion, solve_ccd_ik};
use crate::math::quat_to_degree;
use crate::rig::{BoneChain, BoneId, RigRigidBody, SizingRig};

/// Summary statistics from running `execute_arm_avoidance`.
#[derive(Debug, Clone, Copy, Default)]
pub struct AvoidanceStats {
    pub obstacles_checked: usize,
    pub frames_adjusted: usize,
}

struct ObstacleSpec {
    rb: RigRigidBody,
    chain: BoneChain,
}

struct ArmProbe {
    chain: BoneChain,
    max_reach: f64,
    uses_elbow: bool,
}

/// Runs rigid-body arm collision avoidance on both arms of `rep_rig`.
///
/// Groups contiguous colliding frames into blocks to maintain a consistent push-out direction,
/// solves damped CCD-IK for penetrating arm probes, and applies $SO(3)$ smoothing over adjusted spans.
pub fn execute_arm_avoidance(
    rep_rig: &SizingRig,
    motion: &mut VmdMotion,
    options: &ArmAvoidanceOptions,
    quality: &QualityOptions,
) -> AvoidanceStats {
    if !options.enabled || !rep_rig.can_arm_sizing || motion.bone_frame_count() == 0 {
        return AvoidanceStats::default();
    }

    let obstacles = collect_obstacles(rep_rig, options);
    if obstacles.is_empty() {
        return AvoidanceStats::default();
    }

    let mut total_adjusted = 0usize;
    for (side, is_left) in [("左", true), ("右", false)] {
        total_adjusted += solve_arm_side(rep_rig, motion, &obstacles, side, is_left, options, quality);
    }

    AvoidanceStats {
        obstacles_checked: obstacles.len(),
        frames_adjusted: total_adjusted,
    }
}

fn collect_obstacles(rep_rig: &SizingRig, options: &ArmAvoidanceOptions) -> Vec<ObstacleSpec> {
    let mut out = Vec::new();

    if options.auto_head
        && let Some(head_rb) = &rep_rig.head_avoidance_sphere
        && let Some(chain) = rep_rig.chain_to_root(&rep_rig.bone(head_rb.bone_id).canonical_name)
    {
        out.push(ObstacleSpec {
            rb: head_rb.clone(),
            chain,
        });
    }

    for target in &options.target_rigidbodies {
        let needle = target.trim();
        if needle.is_empty() {
            continue;
        }
        for rb in &rep_rig.rigidbodies {
            if (rb.name == needle || rb.name.contains(needle))
                && !out.iter().any(|o| o.rb.name == rb.name)
                && let Some(chain) = rep_rig.chain_to_root(&rep_rig.bone(rb.bone_id).canonical_name)
            {
                out.push(ObstacleSpec {
                    rb: rb.clone(),
                    chain,
                });
            }
        }
    }

    out
}

#[allow(clippy::too_many_arguments)]
fn solve_arm_side(
    rep_rig: &SizingRig,
    motion: &mut VmdMotion,
    obstacles: &[ObstacleSpec],
    side: &str,
    is_left: bool,
    options: &ArmAvoidanceOptions,
    quality: &QualityOptions,
) -> usize {
    let arm_name = format!("{side}腕");
    let elbow_name = format!("{side}ひじ");
    let wrist_name = format!("{side}手首");
    let arm_twist_name = format!("{side}腕捩");
    let wrist_twist_name = format!("{side}手捩");

    let (Some(arm_id), Some(elbow_id)) = (rep_rig.id(&arm_name), rep_rig.id(&elbow_name)) else {
        return 0;
    };

    let arm_rest = rep_rig.bone(arm_id).rest_position;
    let probe_specs = [
        (format!("{side}腕ひじ中間"), false),
        (elbow_name.clone(), false),
        (format!("{side}ひじ手首中間"), true),
        (wrist_name.clone(), true),
    ];

    let mut probes = Vec::new();
    for (pname, uses_elbow) in probe_specs {
        if let Some(chain) = rep_rig.chain_to_root(&pname)
            && let Some(pid) = chain.last()
        {
            let max_reach = (rep_rig.bone(pid).rest_position - arm_rest)
                .length()
                .max(0.1);
            probes.push(ArmProbe {
                chain,
                max_reach,
                uses_elbow,
            });
        }
    }
    if probes.is_empty() {
        return 0;
    }

    let Some(arm_root_chain) = rep_rig.chain_to_root(&arm_name) else {
        return 0;
    };

    // Gather all relevant frame numbers
    let mut frame_set = BTreeSet::new();
    for bname in [
        "センター",
        "グルーブ",
        "上半身",
        "上半身2",
        "首",
        "頭",
        &arm_name,
        &arm_twist_name,
        &elbow_name,
        &wrist_twist_name,
        &wrist_name,
    ] {
        if let Some(id) = rep_rig.id(bname) {
            let tn = rep_rig.resolve_track_name(id, motion);
            if let Some(track) = motion.bones.get(tn) {
                for kf in track.keyframes() {
                    frame_set.insert(kf.frame);
                }
            }
        }
    }
    if frame_set.is_empty() {
        return 0;
    }
    let frames: Vec<u32> = frame_set.into_iter().collect();

    // Pass 1: Parallel collision detection & axis cost estimation
    #[derive(Clone, Copy)]
    struct FrameScan {
        any_colliding: bool,
        any_near: bool,
        cost_x: f64,
        cost_front_z: f64,
        cost_back_z: f64,
    }

    let scans: Vec<FrameScan> = frames
        .par_iter()
        .map(|&fno| {
            let arm_root_world = eval_chain_fk(rep_rig, &arm_root_chain, motion, fno, None).last_pos();
            let mut scan = FrameScan {
                any_colliding: false,
                any_near: false,
                cost_x: 0.0,
                cost_front_z: 0.0,
                cost_back_z: 0.0,
            };

            let ob_xforms: Vec<RigidBodyWorldTransform> = obstacles
                .iter()
                .map(|ob| {
                    let pose = eval_chain_fk(rep_rig, &ob.chain, motion, fno, None);
                    RigidBodyWorldTransform::evaluate(
                        &ob.rb,
                        rep_rig.bone(ob.rb.bone_id).rest_position,
                        pose.last_mat(),
                    )
                })
                .collect();

            for probe in &probes {
                let p_world = eval_chain_fk(rep_rig, &probe.chain, motion, fno, None).last_pos();
                for (ob, xform) in obstacles.iter().zip(&ob_xforms) {
                    let q = query_rigidbody_collision(
                        &ob.rb,
                        xform,
                        p_world,
                        arm_root_world,
                        probe.max_reach,
                        options.margin_scale,
                        is_left,
                    );
                    if q.is_colliding || q.is_near {
                        scan.any_colliding |= q.is_colliding;
                        scan.any_near |= q.is_near;
                        scan.cost_x += q.candidate_for(AvoidanceAxis::OutwardX).0;
                        scan.cost_front_z += q.candidate_for(AvoidanceAxis::FrontNegZ).0;
                        scan.cost_back_z += q.candidate_for(AvoidanceAxis::BackPosZ).0;
                    }
                }
            }
            scan
        })
        .collect();

    // Group contiguous near/colliding frames into temporal blocks with one locked push-out axis
    let mut frame_axis: Vec<Option<AvoidanceAxis>> = vec![None; frames.len()];
    let mut i = 0;
    while i < scans.len() {
        if !(scans[i].any_colliding || scans[i].any_near) {
            i += 1;
            continue;
        }
        let start = i;
        let mut sum_x = 0.0;
        let mut sum_fz = 0.0;
        let mut sum_bz = 0.0;
        let mut has_real_collision = false;
        while i < scans.len() && (scans[i].any_colliding || scans[i].any_near) {
            has_real_collision |= scans[i].any_colliding;
            sum_x += scans[i].cost_x;
            sum_fz += scans[i].cost_front_z;
            sum_bz += scans[i].cost_back_z;
            i += 1;
        }
        if has_real_collision {
            let best_axis = if sum_x <= sum_fz && sum_x <= sum_bz {
                AvoidanceAxis::OutwardX
            } else if sum_fz <= sum_bz {
                AvoidanceAxis::FrontNegZ
            } else {
                AvoidanceAxis::BackPosZ
            };
            for slot in &mut frame_axis[start..i] {
                *slot = Some(best_axis);
            }
        }
    }

    // Pass 2: Solve IK for each colliding frame using the block's locked push-out axis
    let mut adjusted_frames = Vec::new();
    for (idx, &fno) in frames.iter().enumerate() {
        let Some(axis) = frame_axis[idx] else {
            continue;
        };
        if !scans[idx].any_colliding {
            continue;
        }

        let mut frame_modified = false;
        let ob_xforms: Vec<RigidBodyWorldTransform> = obstacles
            .iter()
            .map(|ob| {
                let pose = eval_chain_fk(rep_rig, &ob.chain, motion, fno, None);
                RigidBodyWorldTransform::evaluate(
                    &ob.rb,
                    rep_rig.bone(ob.rb.bone_id).rest_position,
                    pose.last_mat(),
                )
            })
            .collect();

        for probe in &probes {
            for (ob, xform) in obstacles.iter().zip(&ob_xforms) {
                let arm_root_world =
                    eval_chain_fk(rep_rig, &arm_root_chain, motion, fno, None).last_pos();
                let p_world = eval_chain_fk(rep_rig, &probe.chain, motion, fno, None).last_pos();
                let q = query_rigidbody_collision(
                    &ob.rb,
                    xform,
                    p_world,
                    arm_root_world,
                    probe.max_reach,
                    options.margin_scale,
                    is_left,
                );
                if !q.is_colliding {
                    continue;
                }

                let (_, target_pos) = q.candidate_for(axis);
                let orig_dist = p_world.distance(target_pos);
                let (_, saved_arm_q) = sample_bone_motion(rep_rig, arm_id, motion, fno);
                let (_, saved_elbow_q) = sample_bone_motion(rep_rig, elbow_id, motion, fno);

                let elbow_bent = quat_to_degree(saved_elbow_q) >= 20.0;
                let mut joints = Vec::with_capacity(2);
                if probe.uses_elbow && elbow_bent {
                    joints.push(CcdJointSpec {
                        bone_id: elbow_id,
                        max_step_deg: 20.0,
                        angle_limit_deg: None,
                    });
                }
                joints.push(CcdJointSpec {
                    bone_id: arm_id,
                    max_step_deg: 25.0,
                    angle_limit_deg: None,
                });

                solve_ccd_ik(
                    rep_rig,
                    &probe.chain,
                    &joints,
                    motion,
                    fno,
                    target_pos,
                    quality.ik_max_iterations,
                    quality.ik_damping,
                );

                let new_world = eval_chain_fk(rep_rig, &probe.chain, motion, fno, None).last_pos();
                let new_q = query_rigidbody_collision(
                    &ob.rb,
                    xform,
                    new_world,
                    arm_root_world,
                    probe.max_reach,
                    options.margin_scale,
                    is_left,
                );
                let new_dist = new_world.distance(target_pos);

                if !new_q.is_colliding || new_dist + 1e-3 < orig_dist {
                    frame_modified = true;
                } else {
                    // Roll back if IK could not improve collision
                    restore_rot(rep_rig, motion, arm_id, fno, saved_arm_q);
                    restore_rot(rep_rig, motion, elbow_id, fno, saved_elbow_q);
                }
            }
        }

        if frame_modified {
            adjusted_frames.push(fno);
        }
    }

    // Pass 3: Gentle SO(3) smoothing over adjusted arm frames to prevent micro-jitter
    if adjusted_frames.len() >= 3 {
        smooth_bone_subset(rep_rig, motion, arm_id, &adjusted_frames, quality);
        smooth_bone_subset(rep_rig, motion, elbow_id, &adjusted_frames, quality);
    }

    adjusted_frames.len()
}

fn restore_rot(rig: &SizingRig, motion: &mut VmdMotion, bone_id: BoneId, fno: u32, q: DQuat) {
    let tn = rig.resolve_track_name(bone_id, motion).to_owned();
    if let Some(kf) = motion.bones.get_mut(&tn).and_then(|t| t.get_mut(fno)) {
        kf.rotation = q.as_quat();
    }
}

fn smooth_bone_subset(
    rig: &SizingRig,
    motion: &mut VmdMotion,
    bone_id: BoneId,
    fnos: &[u32],
    quality: &QualityOptions,
) {
    let tn = rig.resolve_track_name(bone_id, motion).to_owned();
    let Some(track) = motion.bones.get_mut(&tn) else {
        return;
    };
    let mut filter = QuatOneEuroFilter::new(
        30.0,
        quality.smoothing_min_cutoff * 1.5,
        quality.smoothing_beta,
        1.0,
    );
    for &fno in fnos {
        if let Some(kf) = track.get_mut(fno) {
            let smoothed = filter.filter(kf.rotation.as_dquat().normalize(), f64::from(fno) / 30.0);
            kf.rotation = smoothed.as_quat();
        } else {
            let _ = BoneKeyframe::identity(fno);
        }
    }
}
