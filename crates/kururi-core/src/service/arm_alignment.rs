use std::collections::BTreeSet;

use glam::DVec3;
use kururi_mmd::VmdMotion;
use rayon::prelude::*;

use crate::config::{ArmAlignmentOptions, QualityOptions};
use crate::kinematics::{CcdJointSpec, eval_chain_fk, solve_ccd_ik};
use crate::math::EPSILON;
use crate::rig::{BoneChain, BoneId, SizingRig};
use crate::service::leg_ratio::LegRatios;

/// Mutable view of one character dataset participating in cross-character arm alignment.
pub struct AlignmentDataset<'a> {
    pub org_rig: &'a SizingRig,
    pub rep_rig: &'a SizingRig,
    pub org_motion: &'a VmdMotion,
    pub rep_motion: &'a mut VmdMotion,
    pub ratios: LegRatios,
    pub skip_arm_check: bool,
}

/// Summary statistics emitted by `execute_arm_alignment`.
#[derive(Debug, Clone, Copy, Default)]
pub struct AlignmentStats {
    pub frames_adjusted: usize,
    pub wrist_contacts: usize,
    pub finger_contacts: usize,
    pub floor_contacts: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Side {
    Left,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EndpointKind {
    Wrist,
    Finger(usize),
}

struct Endpoint {
    dataset_idx: usize,
    side: Side,
    kind: EndpointKind,
    org_chain: BoneChain,
    rep_chain: BoneChain,
    rep_arm_root_chain: BoneChain,
    org_palm_radius: f64,
    rep_palm_radius: f64,
    scale_ratio: f64,
    max_reach: f64,
    shoulder_id: Option<BoneId>,
    arm_id: BoneId,
    elbow_id: BoneId,
    wrist_id: BoneId,
}

#[inline]
fn smoothstep_weight(norm_dist: f64, threshold: f64, blend_window: f64) -> f64 {
    if threshold <= EPSILON || norm_dist > threshold {
        return 0.0;
    }
    let bw = blend_window.clamp(0.01, 1.0);
    let band = (threshold * bw).max(1e-4);
    let t = ((threshold - norm_dist) / band).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Runs wrist, finger, floor, and multi-character arm contact alignment across `datasets`.
pub fn execute_arm_alignment(
    datasets: &mut [AlignmentDataset<'_>],
    options: &ArmAlignmentOptions,
    quality: &QualityOptions,
) -> AlignmentStats {
    if !options.enabled || (!options.wrist && !options.finger && !options.floor) {
        return AlignmentStats::default();
    }

    let mut endpoints = Vec::new();
    const FINGER_NAMES: [&str; 5] = ["親指", "人指", "中指", "薬指", "小指"];

    for (ds_idx, ds) in datasets.iter().enumerate() {
        let can_arm =
            (ds.org_rig.can_arm_sizing && ds.rep_rig.can_arm_sizing) || ds.skip_arm_check;
        if !can_arm || ds.rep_motion.bone_frame_count() == 0 {
            continue;
        }

        for (side_str, side) in [("左", Side::Left), ("右", Side::Right)] {
            let arm_name = format!("{side_str}腕");
            let elbow_name = format!("{side_str}ひじ");
            let wrist_name = format!("{side_str}手首");
            let shoulder_name = format!("{side_str}肩");

            let (Some(arm_id), Some(elbow_id), Some(wrist_id)) = (
                ds.rep_rig.id(&arm_name),
                ds.rep_rig.id(&elbow_name),
                ds.rep_rig.id(&wrist_name),
            ) else {
                continue;
            };
            let shoulder_id = ds.rep_rig.id(&shoulder_name);
            let Some(rep_arm_root_chain) = ds.rep_rig.chain_to_root(&arm_name) else {
                continue;
            };

            let org_palm = if side == Side::Left {
                ds.org_rig.left_palm_radius
            } else {
                ds.org_rig.right_palm_radius
            };
            let rep_palm = if side == Side::Left {
                ds.rep_rig.left_palm_radius
            } else {
                ds.rep_rig.right_palm_radius
            };

            let org_arm_len = ds
                .org_rig
                .rest_pos(&arm_name)
                .zip(ds.org_rig.rest_pos(&wrist_name))
                .map(|(a, w)| (w - a).length())
                .unwrap_or(5.0)
                .max(0.5);
            let rep_arm_len = ds
                .rep_rig
                .rest_pos(&arm_name)
                .zip(ds.rep_rig.rest_pos(&wrist_name))
                .map(|(a, w)| (w - a).length())
                .unwrap_or(5.0)
                .max(0.5);
            let arm_ratio = (rep_arm_len / org_arm_len).clamp(0.1, 5.0);

            if (options.wrist || options.floor)
                && let (Some(org_ch), Some(rep_ch)) = (
                    ds.org_rig.chain_to_root(&wrist_name),
                    ds.rep_rig.chain_to_root(&wrist_name),
                )
            {
                endpoints.push(Endpoint {
                    dataset_idx: ds_idx,
                    side,
                    kind: EndpointKind::Wrist,
                    org_chain: org_ch,
                    rep_chain: rep_ch,
                    rep_arm_root_chain: rep_arm_root_chain.clone(),
                    org_palm_radius: org_palm,
                    rep_palm_radius: rep_palm,
                    scale_ratio: arm_ratio,
                    max_reach: rep_arm_len,
                    shoulder_id,
                    arm_id,
                    elbow_id,
                    wrist_id,
                });
            }

            if options.finger {
                for (f_idx, fname) in FINGER_NAMES.iter().enumerate() {
                    let tip_name = format!("{side_str}{fname}先実体");
                    if let (Some(org_ch), Some(rep_ch)) = (
                        ds.org_rig.chain_to_root(&tip_name),
                        ds.rep_rig.chain_to_root(&tip_name),
                    ) {
                        let tip_reach = ds
                            .rep_rig
                            .rest_pos(&arm_name)
                            .zip(ds.rep_rig.rest_pos(&tip_name))
                            .map(|(a, t)| (t - a).length())
                            .unwrap_or(rep_arm_len + 0.5);
                        endpoints.push(Endpoint {
                            dataset_idx: ds_idx,
                            side,
                            kind: EndpointKind::Finger(f_idx),
                            org_chain: org_ch,
                            rep_chain: rep_ch,
                            rep_arm_root_chain: rep_arm_root_chain.clone(),
                            org_palm_radius: org_palm,
                            rep_palm_radius: rep_palm,
                            scale_ratio: arm_ratio,
                            max_reach: tip_reach,
                            shoulder_id,
                            arm_id,
                            elbow_id,
                            wrist_id,
                        });
                    }
                }
            }
        }
    }

    if endpoints.is_empty() {
        return AlignmentStats::default();
    }

    // Collect sorted union of active frames across all participating datasets
    let mut frame_set = BTreeSet::new();
    for ds in datasets.iter() {
        for bname in [
            "センター",
            "グルーブ",
            "左肩",
            "右肩",
            "左腕",
            "右腕",
            "左ひじ",
            "右ひじ",
            "左手首",
            "右手首",
        ] {
            if let Some(id) = ds.rep_rig.id(bname) {
                let tn = ds.rep_rig.resolve_track_name(id, ds.rep_motion);
                if let Some(track) = ds.rep_motion.bones.get(tn) {
                    for kf in track.keyframes() {
                        frame_set.insert(kf.frame);
                    }
                }
            }
        }
    }
    if frame_set.is_empty() {
        return AlignmentStats::default();
    }
    let frames: Vec<u32> = frame_set.into_iter().collect();

    #[derive(Clone, Copy)]
    struct FloorTask {
        ep_idx: usize,
        weight: f64,
        target_y: f64,
    }

    #[derive(Clone, Copy)]
    struct PairTask {
        a_idx: usize,
        b_idx: usize,
        weight: f64,
        org_delta: DVec3,
        scale_ratio: f64,
        is_finger: bool,
    }

    struct FrameTasks {
        frame: u32,
        floors: Vec<FloorTask>,
        pairs: Vec<PairTask>,
    }

    // Pass 1: Parallel source-pose contact detection
    let org_views: Vec<(&SizingRig, &VmdMotion, LegRatios)> = datasets
        .iter()
        .map(|d| (d.org_rig, d.org_motion, d.ratios))
        .collect();

    let all_tasks: Vec<FrameTasks> = frames
        .par_iter()
        .map(|&fno| {
            let org_positions: Vec<DVec3> = endpoints
                .iter()
                .map(|ep| {
                    let (org_rig, org_motion, _) = org_views[ep.dataset_idx];
                    eval_chain_fk(org_rig, &ep.org_chain, org_motion, fno, None).last_pos()
                })
                .collect();

            let mut floors = Vec::new();
            let mut pairs = Vec::new();

            // 1. Floor contacts (wrists only)
            if options.floor {
                for (idx, ep) in endpoints.iter().enumerate() {
                    if ep.kind != EndpointKind::Wrist {
                        continue;
                    }
                    let org_pos = org_positions[idx];
                    let clearance = (org_pos.y - ep.org_palm_radius).max(0.0);
                    let norm_d = clearance / ep.org_palm_radius.max(0.25);
                    let w = smoothstep_weight(norm_d, options.floor_distance, options.blend_window);
                    if w > 1e-4 {
                        let y_ratio = org_views[ep.dataset_idx].2.y_ratio;
                        let target_y = ep.rep_palm_radius + clearance * y_ratio;
                        floors.push(FloorTask {
                            ep_idx: idx,
                            weight: w,
                            target_y,
                        });
                    }
                }
            }

            // 2. Wrist-to-wrist & multi-character wrist contacts
            if options.wrist {
                for i in 0..endpoints.len() {
                    if endpoints[i].kind != EndpointKind::Wrist {
                        continue;
                    }
                    for j in (i + 1)..endpoints.len() {
                        if endpoints[j].kind != EndpointKind::Wrist {
                            continue;
                        }
                        let a = &endpoints[i];
                        let b = &endpoints[j];
                        if a.dataset_idx == b.dataset_idx && a.side == b.side {
                            continue;
                        }
                        let delta = org_positions[j] - org_positions[i];
                        let dist = delta.length();
                        let mean_palm = (a.org_palm_radius + b.org_palm_radius) * 0.5;
                        let norm_d = dist / mean_palm.max(0.35);
                        let w =
                            smoothstep_weight(norm_d, options.wrist_distance, options.blend_window);
                        if w > 1e-4 {
                            let ratio = if a.dataset_idx == b.dataset_idx {
                                (a.scale_ratio + b.scale_ratio) * 0.5
                            } else {
                                (org_views[a.dataset_idx].2.xz_ratio
                                    + org_views[b.dataset_idx].2.xz_ratio)
                                    * 0.5
                            };
                            pairs.push(PairTask {
                                a_idx: i,
                                b_idx: j,
                                weight: w,
                                org_delta: delta,
                                scale_ratio: ratio,
                                is_finger: false,
                            });
                        }
                    }
                }
            }

            // 3. Finger-to-finger contacts (pick closest pair per opposing hand)
            if options.finger {
                let mut best_finger: Option<(f64, PairTask)> = None;
                for i in 0..endpoints.len() {
                    if !matches!(endpoints[i].kind, EndpointKind::Finger(_)) {
                        continue;
                    }
                    for j in (i + 1)..endpoints.len() {
                        if !matches!(endpoints[j].kind, EndpointKind::Finger(_)) {
                            continue;
                        }
                        let a = &endpoints[i];
                        let b = &endpoints[j];
                        if a.dataset_idx == b.dataset_idx && a.side == b.side {
                            continue;
                        }
                        let delta = org_positions[j] - org_positions[i];
                        let dist = delta.length();
                        let mean_palm = (a.org_palm_radius + b.org_palm_radius) * 0.5;
                        let norm_d = dist / mean_palm.max(0.35);
                        let w =
                            smoothstep_weight(norm_d, options.finger_distance, options.blend_window);
                        if w > 1e-4 {
                            let ratio = (a.scale_ratio + b.scale_ratio) * 0.5;
                            let task = PairTask {
                                a_idx: i,
                                b_idx: j,
                                weight: w,
                                org_delta: delta,
                                scale_ratio: ratio,
                                is_finger: true,
                            };
                            if best_finger.as_ref().is_none_or(|(bd, _)| norm_d < *bd) {
                                best_finger = Some((norm_d, task));
                            }
                        }
                    }
                }
                if let Some((_, task)) = best_finger {
                    pairs.push(task);
                }
            }

            FrameTasks {
                frame: fno,
                floors,
                pairs,
            }
        })
        .collect();

    // Pass 2: Execute IK adjustments per frame
    let mut stats = AlignmentStats::default();

    for ft in all_tasks {
        if ft.floors.is_empty() && ft.pairs.is_empty() {
            continue;
        }
        let fno = ft.frame;
        let mut frame_touched = false;

        // Solve floor contacts
        for floor in &ft.floors {
            let ep = &endpoints[floor.ep_idx];
            let ds = &mut datasets[ep.dataset_idx];
            let cur = eval_chain_fk(ds.rep_rig, &ep.rep_chain, ds.rep_motion, fno, None).last_pos();
            let arm_root =
                eval_chain_fk(ds.rep_rig, &ep.rep_arm_root_chain, ds.rep_motion, fno, None)
                    .last_pos();
            let desired = DVec3::new(cur.x, cur.y + (floor.target_y - cur.y) * floor.weight, cur.z);
            let target = clamp_reach(desired, arm_root, ep.max_reach);
            solve_arm_endpoint_ik(ds.rep_rig, ds.rep_motion, ep, fno, target, options, quality);
            stats.floor_contacts += 1;
            frame_touched = true;
        }

        // Solve wrist / multi-character / finger pairs
        for pair in &ft.pairs {
            let ep_a = &endpoints[pair.a_idx];
            let ep_b = &endpoints[pair.b_idx];

            let pos_a = eval_chain_fk(
                datasets[ep_a.dataset_idx].rep_rig,
                &ep_a.rep_chain,
                datasets[ep_a.dataset_idx].rep_motion,
                fno,
                None,
            )
            .last_pos();
            let pos_b = eval_chain_fk(
                datasets[ep_b.dataset_idx].rep_rig,
                &ep_b.rep_chain,
                datasets[ep_b.dataset_idx].rep_motion,
                fno,
                None,
            )
            .last_pos();

            let mid = (pos_a + pos_b) * 0.5;
            let scaled_sep = pair.org_delta * pair.scale_ratio;
            let min_gap = if pair.is_finger {
                0.05
            } else {
                (ep_a.rep_palm_radius + ep_b.rep_palm_radius) * 0.4
            };
            let sep_len = scaled_sep.length();
            let final_sep = if sep_len < min_gap {
                let dir = if sep_len > EPSILON {
                    scaled_sep / sep_len
                } else {
                    (pos_b - pos_a).normalize_or_zero()
                };
                dir * min_gap
            } else {
                scaled_sep
            };

            let des_a = mid - final_sep * 0.5;
            let des_b = mid + final_sep * 0.5;

            let root_a = eval_chain_fk(
                datasets[ep_a.dataset_idx].rep_rig,
                &ep_a.rep_arm_root_chain,
                datasets[ep_a.dataset_idx].rep_motion,
                fno,
                None,
            )
            .last_pos();
            let root_b = eval_chain_fk(
                datasets[ep_b.dataset_idx].rep_rig,
                &ep_b.rep_arm_root_chain,
                datasets[ep_b.dataset_idx].rep_motion,
                fno,
                None,
            )
            .last_pos();

            let tgt_a = clamp_reach(pos_a.lerp(des_a, pair.weight), root_a, ep_a.max_reach * 0.99);
            let tgt_b = clamp_reach(pos_b.lerp(des_b, pair.weight), root_b, ep_b.max_reach * 0.99);

            {
                let ds_a = &mut datasets[ep_a.dataset_idx];
                solve_arm_endpoint_ik(ds_a.rep_rig, ds_a.rep_motion, ep_a, fno, tgt_a, options, quality);
            }
            {
                let ds_b = &mut datasets[ep_b.dataset_idx];
                solve_arm_endpoint_ik(ds_b.rep_rig, ds_b.rep_motion, ep_b, fno, tgt_b, options, quality);
            }

            if pair.is_finger {
                stats.finger_contacts += 1;
            } else {
                stats.wrist_contacts += 1;
            }
            frame_touched = true;
        }

        if frame_touched {
            stats.frames_adjusted += 1;
        }
    }

    stats
}

#[inline]
fn clamp_reach(target: DVec3, arm_root: DVec3, max_reach: f64) -> DVec3 {
    let rel = target - arm_root;
    let len = rel.length();
    if len > max_reach && len > EPSILON {
        arm_root + (rel / len) * max_reach
    } else {
        target
    }
}

fn solve_arm_endpoint_ik(
    rig: &SizingRig,
    motion: &mut VmdMotion,
    ep: &Endpoint,
    frame: u32,
    target_pos: DVec3,
    options: &ArmAlignmentOptions,
    quality: &QualityOptions,
) {
    let mut joints = Vec::with_capacity(4);
    if matches!(ep.kind, EndpointKind::Finger(_)) {
        joints.push(CcdJointSpec {
            bone_id: ep.wrist_id,
            max_step_deg: 15.0,
            angle_limit_deg: None,
        });
    }
    joints.push(CcdJointSpec {
        bone_id: ep.elbow_id,
        max_step_deg: 25.0,
        angle_limit_deg: None,
    });
    joints.push(CcdJointSpec {
        bone_id: ep.arm_id,
        max_step_deg: 25.0,
        angle_limit_deg: None,
    });
    if options.allow_shoulder_ik
        && let Some(sh_id) = ep.shoulder_id
    {
        joints.push(CcdJointSpec {
            bone_id: sh_id,
            max_step_deg: 8.0,
            angle_limit_deg: None,
        });
    }

    solve_ccd_ik(
        rig,
        &ep.rep_chain,
        &joints,
        motion,
        frame,
        target_pos,
        quality.ik_max_iterations,
        quality.ik_damping,
    );
}
