use glam::{DMat4, DQuat, DVec3, DVec4};
use kururi_mmd::{CameraKeyframe, VmdMotion};
use rayon::prelude::*;

use crate::config::CameraOptions;
use crate::kinematics::eval_chain_fk;
use crate::math::{EPSILON, quat_from_euler_qt, sanitize_vec3};
use crate::rig::{BoneChain, SizingRig};

const HEAD_ANCHORS: &[&str] = &["頭頂実体", "頭", "首", "左目", "右目", "首根元"];
const TRUNK_ANCHORS: &[&str] = &["上半身2", "上半身"];
const FOOT_ANCHORS: &[&str] = &["左足底実体", "右足底実体"];

/// Read-only view of one character participating in camera framing retargeting.
pub struct CameraDataset<'a> {
    pub org_rig: &'a SizingRig,
    pub rep_rig: &'a SizingRig,
    pub org_motion: &'a VmdMotion,
    pub rep_motion: &'a VmdMotion,
    pub camera_offset_y: f64,
}

/// Summary report emitted after camera retargeting.
#[derive(Debug, Clone, Default)]
pub struct CameraReport {
    pub keyframes_processed: usize,
    pub copied_static_frames: usize,
    pub refined_framing_frames: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AnchorGroup {
    Head,
    Trunk,
    Foot,
}

struct TrackedAnchor {
    dataset_idx: usize,
    group: AnchorGroup,
    org_chain: BoneChain,
    rep_chain: BoneChain,
}

struct DatasetRatios {
    body_ratio: f64,
    head_ratio: f64,
    offset_y: f64,
}

/// Converts MMD camera Euler radians `(x, y, z)` to the MMD world-space camera rotation quaternion.
pub fn camera_quat(euler_rad: DVec3) -> DQuat {
    let q = quat_from_euler_qt(
        -euler_rad.x.to_degrees(),
        euler_rad.y.to_degrees(),
        euler_rad.z.to_degrees(),
    );
    DQuat::from_xyzw(-q.x, q.y, q.z, -q.w).normalize()
}

/// Computes world-space camera eye position from an MMD camera keyframe.
#[inline]
pub fn camera_eye_position(cf: &CameraKeyframe) -> DVec3 {
    let q = camera_quat(cf.rotation.as_dvec3());
    let dist = if cf.distance.abs() < 1e-6 {
        -1e-5
    } else {
        f64::from(cf.distance)
    };
    cf.position.as_dvec3() + q * DVec3::new(0.0, 0.0, dist)
}

/// Builds the MMD camera view matrix matching standard right-handed LookAt.
pub fn camera_view_matrix(cf: &CameraKeyframe) -> DMat4 {
    let q = camera_quat(cf.rotation.as_dvec3());
    let eye = camera_eye_position(cf);
    let target = cf.position.as_dvec3();
    let up = (q * DVec3::Y).normalize_or_zero();
    let up = if up.length_squared() < EPSILON {
        DVec3::Y
    } else {
        up
    };
    let forward = (target - eye).normalize_or_zero();
    if forward.length_squared() < EPSILON {
        return DMat4::from_translation(-eye);
    }
    let side = forward.cross(up).normalize_or_zero();
    let up_vec = side.cross(forward);
    let rot = DMat4::from_rows(
        side.extend(0.0),
        up_vec.extend(0.0),
        (-forward).extend(0.0),
        DVec4::W,
    );
    rot * DMat4::from_translation(-eye)
}

/// Builds the MMD perspective projection matrix (`fov * 0.98`, near `0.001`, far `50000`).
pub fn camera_projection_matrix(cf: &CameraKeyframe, aspect_ratio: f64) -> DMat4 {
    let aspect = if aspect_ratio.is_finite() && aspect_ratio > 0.05 {
        aspect_ratio
    } else {
        16.0 / 9.0
    };
    let fov_deg = (f64::from(cf.fov.max(1)) * 0.98).clamp(1.0, 175.0);
    let half_rad = (fov_deg * 0.5).to_radians();
    let cotan = half_rad.cos() / half_rad.sin().max(1e-9);
    let near = 0.001_f64;
    let far = 50_000.0_f64;
    let clip = far - near;
    DMat4::from_rows(
        DVec4::new(cotan / aspect, 0.0, 0.0, 0.0),
        DVec4::new(0.0, cotan, 0.0, 0.0),
        DVec4::new(0.0, 0.0, -(near + far) / clip, -(2.0 * near * far) / clip),
        DVec4::new(0.0, 0.0, -1.0, 0.0),
    )
}

/// Projects a 3D world point to normalized screen coordinates `[0, 1] x [0, 1]` and depth `z ∈ [0, 1]`.
pub fn project_to_screen(
    world_pos: DVec3,
    view: &DMat4,
    proj: &DMat4,
    distance: f64,
) -> Option<DVec3> {
    let clip = (*proj * *view) * world_pos.extend(1.0);
    if !clip.w.is_finite() || clip.w.abs() < 1e-9 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    let sx = (ndc.x + 1.0) * 0.5;
    let sy_raw = (ndc.y + 1.0) * 0.5;
    let sy = if distance <= 0.0 {
        1.0 - sy_raw
    } else {
        sy_raw
    };
    let sz = (ndc.z + 1.0) * 0.5;
    Some(DVec3::new(sx, sy, sz))
}

/// Retargets a camera `VmdMotion` in place to preserve framing across 1 or more models.
pub fn execute_camera_sizing(
    datasets: &[CameraDataset<'_>],
    camera_motion: &mut VmdMotion,
    options: &CameraOptions,
) -> CameraReport {
    if datasets.is_empty() || camera_motion.cameras.is_empty() {
        return CameraReport::default();
    }

    let mut anchors = Vec::new();
    let mut ds_ratios = Vec::with_capacity(datasets.len());

    for (ds_idx, ds) in datasets.iter().enumerate() {
        let org_h = (ds.org_rig.proportions.total_height + ds.camera_offset_y).max(1.0);
        let rep_h = (ds.rep_rig.proportions.total_height + ds.camera_offset_y).max(1.0);
        let org_face = ds.org_rig.proportions.face_length.max(0.2);
        let rep_face = ds.rep_rig.proportions.face_length.max(0.2);

        ds_ratios.push(DatasetRatios {
            body_ratio: (rep_h / org_h).clamp(0.1, 10.0),
            head_ratio: (rep_face / org_face).clamp(0.1, 10.0),
            offset_y: ds.camera_offset_y,
        });

        let mut add_group = |names: &[&str], group: AnchorGroup| {
            for &name in names {
                if let (Some(org_ch), Some(rep_ch)) =
                    (ds.org_rig.chain_to_root(name), ds.rep_rig.chain_to_root(name))
                {
                    anchors.push(TrackedAnchor {
                        dataset_idx: ds_idx,
                        group,
                        org_chain: org_ch,
                        rep_chain: rep_ch,
                    });
                }
            }
        };
        add_group(HEAD_ANCHORS, AnchorGroup::Head);
        add_group(TRUNK_ANCHORS, AnchorGroup::Trunk);
        add_group(FOOT_ANCHORS, AnchorGroup::Foot);
    }

    if anchors.is_empty() {
        return CameraReport::default();
    }

    // Preserve original camera frames for identical-pose detection & parallel framing evaluation
    let orig_cameras = camera_motion.cameras.clone();
    let distance_limit = options.distance_limit.filter(|&l| l > 0.0 && l < 5.0);

    // Parallel per-frame camera solution
    let solved: Vec<(CameraKeyframe, bool)> = orig_cameras
        .par_iter()
        .map(|orig_cf| {
            solve_single_camera_frame(
                orig_cf,
                datasets,
                &anchors,
                &ds_ratios,
                distance_limit,
                options.aspect_ratio,
                options.refine_vertical_framing,
            )
        })
        .collect();

    // Assemble final camera track, copying exact position/distance on consecutive static shots
    let mut report = CameraReport {
        keyframes_processed: solved.len(),
        copied_static_frames: 0,
        refined_framing_frames: 0,
    };

    for idx in 0..camera_motion.cameras.len() {
        if idx > 0 {
            let prev_orig = &orig_cameras[idx - 1];
            let cur_orig = &orig_cameras[idx];
            if (prev_orig.distance - cur_orig.distance).abs() < 1e-6
                && prev_orig.position.distance_squared(cur_orig.position) < 1e-10
                && prev_orig.rotation.distance_squared(cur_orig.rotation) < 1e-10
            {
                let prev_solved = &camera_motion.cameras[idx - 1];
                let pos = prev_solved.position;
                let dist = prev_solved.distance;
                let fov = prev_solved.fov;
                let cur = &mut camera_motion.cameras[idx];
                cur.position = pos;
                cur.distance = dist;
                cur.fov = fov;
                report.copied_static_frames += 1;
                continue;
            }
        }

        let (new_cf, refined) = &solved[idx];
        camera_motion.cameras[idx] = new_cf.clone();
        if *refined {
            report.refined_framing_frames += 1;
        }
    }

    report
}

fn solve_single_camera_frame(
    orig_cf: &CameraKeyframe,
    datasets: &[CameraDataset<'_>],
    anchors: &[TrackedAnchor],
    ds_ratios: &[DatasetRatios],
    distance_limit: Option<f64>,
    aspect_ratio: f64,
    refine_vertical: bool,
) -> (CameraKeyframe, bool) {
    let mut cf = orig_cf.clone();
    let fno = cf.frame;
    let orig_dist = if cf.distance.abs() < 1e-6 {
        -1e-5
    } else {
        f64::from(cf.distance)
    };

    let view = camera_view_matrix(&cf);
    let proj = camera_projection_matrix(&cf, aspect_ratio);

    // Evaluate all anchors in source & target world space + source screen space
    struct AnchorEval {
        dataset_idx: usize,
        group: AnchorGroup,
        org_world: DVec3,
        rep_world: DVec3,
        org_screen: DVec3,
        in_frame: bool,
        center_dist_sq: f64,
    }

    let mut evals = Vec::with_capacity(anchors.len());
    for a in anchors {
        let ds = &datasets[a.dataset_idx];
        let off = DVec3::new(0.0, ds_ratios[a.dataset_idx].offset_y, 0.0);
        let org_w = eval_chain_fk(ds.org_rig, &a.org_chain, ds.org_motion, fno, None).last_pos() + off;
        let rep_w = eval_chain_fk(ds.rep_rig, &a.rep_chain, ds.rep_motion, fno, None).last_pos() + off;
        let Some(scr) = project_to_screen(org_w, &view, &proj, orig_dist) else {
            continue;
        };
        let in_frame = (0.0..=1.0).contains(&scr.x)
            && (0.0..=1.0).contains(&scr.y)
            && (0.0..=1.0).contains(&scr.z);
        let dx = scr.x - 0.5;
        let dy = scr.y - 0.5;
        let dz = scr.z - 1.0;
        evals.push(AnchorEval {
            dataset_idx: a.dataset_idx,
            group: a.group,
            org_world: org_w,
            rep_world: rep_w,
            org_screen: scr,
            in_frame,
            center_dist_sq: dx * dx + dy * dy + dz * dz,
        });
    }

    if evals.is_empty() {
        return (cf, false);
    }

    // Collect in-frame anchors; fall back to closest anchors to screen center if none are in-frame
    let mut selected_indices: Vec<usize> = evals
        .iter()
        .enumerate()
        .filter_map(|(i, e)| e.in_frame.then_some(i))
        .collect();

    if selected_indices.is_empty() {
        let mut order: Vec<usize> = (0..evals.len()).collect();
        order.sort_by(|&a, &b| evals[a].center_dist_sq.total_cmp(&evals[b].center_dist_sq));
        selected_indices = order.into_iter().take(4).collect();
    }

    // Focus anchor (closest to center)
    let focus_idx = *selected_indices
        .iter()
        .min_by(|&&a, &&b| evals[a].center_dist_sq.total_cmp(&evals[b].center_dist_sq))
        .unwrap();
    let focus_ds = evals[focus_idx].dataset_idx;

    // Determine vertical top & bottom visible anchors
    let top_idx = *selected_indices
        .iter()
        .min_by(|&&a, &&b| evals[a].org_screen.y.total_cmp(&evals[b].org_screen.y))
        .unwrap();
    let bottom_idx = *selected_indices
        .iter()
        .max_by(|&&a, &&b| evals[a].org_screen.y.total_cmp(&evals[b].org_screen.y))
        .unwrap();

    // Determine framing scale ratio:
    // Close-up (only head anchors visible) -> head_ratio;
    // Full / medium shot -> body_ratio / world span ratio between top and bottom anchors.
    let only_head = selected_indices
        .iter()
        .all(|&i| evals[i].group == AnchorGroup::Head);

    let ratio = if only_head {
        ds_ratios[focus_ds].head_ratio
    } else {
        let org_span = evals[top_idx].org_world.distance(evals[bottom_idx].org_world);
        let rep_span = evals[top_idx].rep_world.distance(evals[bottom_idx].rep_world);
        if org_span > 1e-3 && rep_span > 1e-3 {
            (rep_span / org_span).clamp(0.1, 10.0)
        } else {
            let sum_body: f64 = selected_indices
                .iter()
                .map(|&i| ds_ratios[evals[i].dataset_idx].body_ratio)
                .sum();
            sum_body / selected_indices.len() as f64
        }
    };

    // Compute visible centroid in source and target worlds
    let mut org_centroid = DVec3::ZERO;
    let mut rep_centroid = DVec3::ZERO;
    for &i in &selected_indices {
        org_centroid += evals[i].org_world;
        rep_centroid += evals[i].rep_world;
    }
    let inv_n = 1.0 / selected_indices.len() as f64;
    org_centroid *= inv_n;
    rep_centroid *= inv_n;

    let cam_q = camera_quat(cf.rotation.as_dvec3());
    let org_eye = cf.position.as_dvec3() + cam_q * DVec3::new(0.0, 0.0, orig_dist);
    let new_eye = rep_centroid + (org_eye - org_centroid) * ratio;

    let (length_ratio, pos_ratio) = if let Some(limit) = distance_limit {
        let lr = ratio.clamp(1.0 / limit, limit);
        let br = ds_ratios[focus_ds].body_ratio;
        let pr = if (lr - ratio).abs() < 1e-9 {
            ratio
        } else {
            ratio.clamp(br.min(1.0 / br), br.max(1.0 / br))
        };
        (lr, pr)
    } else {
        (ratio, ratio)
    };

    let new_pos = sanitize_vec3(new_eye - cam_q * DVec3::new(0.0, 0.0, orig_dist * pos_ratio));
    let new_dist = orig_dist * length_ratio;

    cf.position = new_pos.as_vec3();
    cf.distance = new_dist as f32;

    // Optional iterative vertical framing refinement (only when unlimited)
    let mut refined = false;
    if refine_vertical && distance_limit.is_none() && top_idx != bottom_idx {
        let org_v_span = (evals[bottom_idx].org_screen.y - evals[top_idx].org_screen.y).abs();
        let rep_top_w = evals[top_idx].rep_world;
        let rep_bot_w = evals[bottom_idx].rep_world;

        let step_unit = ((ds_ratios[evals[top_idx].dataset_idx].body_ratio
            + ds_ratios[evals[bottom_idx].dataset_idx].body_ratio)
            * 0.1)
            * orig_dist.signum();

        for iter in 0..20 {
            let v = camera_view_matrix(&cf);
            let p = camera_projection_matrix(&cf, aspect_ratio);
            let (Some(st), Some(sb)) = (
                project_to_screen(rep_top_w, &v, &p, f64::from(cf.distance)),
                project_to_screen(rep_bot_w, &v, &p, f64::from(cf.distance)),
            ) else {
                break;
            };
            let rep_v_span = (sb.y - st.y).abs();
            if rep_v_span <= org_v_span + 0.1 {
                break;
            }
            cf.distance = (f64::from(cf.distance) + step_unit) as f32;
            if iter % 9 == 0 && cf.fov < 120 {
                cf.fov += 1;
            }
            refined = true;
        }
    }

    (cf, refined)
}
