use criterion::{Criterion, criterion_group, criterion_main};
use glam::{Quat, Vec2, Vec3};
use kururi_core::bezier::evaluate;
use kururi_core::kinematics::eval_chain_fk;
use kururi_core::service::arm_alignment::{AlignmentDataset, execute_arm_alignment};
use kururi_core::service::arm_avoidance::execute_arm_avoidance;
use kururi_core::service::camera_service::{CameraDataset, execute_camera_sizing};
use kururi_core::service::leg_ratio::compute_raw_leg_ratios;
use kururi_core::{
    ArmAlignmentOptions, ArmAvoidanceOptions, BoneAliasResolver, CameraOptions, LegOptions,
    QualityOptions, SizingRig, StanceOptions, size_motion_in_memory,
};
use kururi_mmd::{
    Bone, BoneFlags, BoneInterpolation, BoneKeyframe, BoneTail, BoneTrack, CameraInterpolation,
    CameraKeyframe, CubicBezier, PmxHeader, PmxModel, PmxTextEncoding, Vertex, VertexDeform,
    VmdMotion,
};

fn bench_pmx(scale: f32, arm_drop_deg: f32) -> PmxModel {
    let mut bones = Vec::new();
    let mut add = |jp: &str, pos: Vec3, parent: i32, fixed_axis: Option<Vec3>| -> i32 {
        let idx = bones.len() as i32;
        bones.push(Bone {
            name: jp.into(),
            english_name: String::new(),
            position: pos * scale,
            parent_index: parent,
            layer: 0,
            flags: BoneFlags(
                BoneFlags::ROTATABLE
                    | BoneFlags::TRANSLATABLE
                    | if fixed_axis.is_some() {
                        BoneFlags::FIXED_AXIS
                    } else {
                        0
                    },
            ),
            tail: BoneTail::PositionOffset(Vec3::ZERO),
            grant: None,
            fixed_axis,
            local_axes: None,
            external_parent_key: None,
            ik: None,
        });
        idx
    };

    let root = add("全ての親", Vec3::ZERO, -1, None);
    let center = add("センター", Vec3::new(0.0, 8.0, 0.0), root, None);
    let groove = add("グルーブ", Vec3::new(0.0, 8.2, 0.0), center, None);
    let upper = add("上半身", Vec3::new(0.0, 9.5, 0.0), groove, None);
    let upper2 = add("上半身2", Vec3::new(0.0, 11.5, 0.0), upper, None);
    let neck = add("首", Vec3::new(0.0, 13.5, 0.0), upper2, None);
    let head = add("頭", Vec3::new(0.0, 14.5, 0.0), neck, None);
    let lower = add("下半身", Vec3::new(0.0, 9.5, 0.0), groove, None);

    let rad = arm_drop_deg.to_radians();
    let dl = Vec3::new(rad.cos(), -rad.sin(), 0.0);
    let dr = Vec3::new(-rad.cos(), -rad.sin(), 0.0);

    let l_sh = add("左肩", Vec3::new(0.6, 13.0, 0.0), upper2, None);
    let l_arm = add("左腕", Vec3::new(1.5, 12.8, 0.0), l_sh, None);
    let l_at = add("左腕捩", Vec3::new(1.5, 12.8, 0.0) + dl * 1.2, l_arm, Some(dl));
    let l_el = add("左ひじ", Vec3::new(1.5, 12.8, 0.0) + dl * 2.5, l_at, None);
    let l_wt = add("左手捩", Vec3::new(1.5, 12.8, 0.0) + dl * 3.7, l_el, Some(dl));
    let _l_wr = add("左手首", Vec3::new(1.5, 12.8, 0.0) + dl * 4.9, l_wt, None);

    let r_sh = add("右肩", Vec3::new(-0.6, 13.0, 0.0), upper2, None);
    let r_arm = add("右腕", Vec3::new(-1.5, 12.8, 0.0), r_sh, None);
    let r_at = add("右腕捩", Vec3::new(-1.5, 12.8, 0.0) + dr * 1.2, r_arm, Some(dr));
    let r_el = add("右ひじ", Vec3::new(-1.5, 12.8, 0.0) + dr * 2.5, r_at, None);
    let r_wt = add("右手捩", Vec3::new(-1.5, 12.8, 0.0) + dr * 3.7, r_el, Some(dr));
    let _r_wr = add("右手首", Vec3::new(-1.5, 12.8, 0.0) + dr * 4.9, r_wt, None);

    let l_leg = add("左足", Vec3::new(0.9, 8.5, 0.0), lower, None);
    let l_knee = add("左ひざ", Vec3::new(0.9, 4.5, -0.1), l_leg, None);
    let l_ankle = add("左足首", Vec3::new(0.9, 0.8, 0.0), l_knee, None);
    let _l_ik = add("左足ＩＫ", Vec3::new(0.9, 0.8, 0.0), root, None);

    let r_leg = add("右足", Vec3::new(-0.9, 8.5, 0.0), lower, None);
    let r_knee = add("右ひざ", Vec3::new(-0.9, 4.5, -0.1), r_leg, None);
    let r_ankle = add("右足首", Vec3::new(-0.9, 0.8, 0.0), r_knee, None);
    let _r_ik = add("右足ＩＫ", Vec3::new(-0.9, 0.8, 0.0), root, None);

    PmxModel {
        header: PmxHeader {
            version: 2.1,
            encoding: PmxTextEncoding::Utf8,
            extended_uv_count: 0,
            vertex_index_size: 2,
            texture_index_size: 2,
            material_index_size: 2,
            bone_index_size: 2,
            morph_index_size: 2,
            rigidbody_index_size: 2,
            name: "Bench".into(),
            english_name: "Bench".into(),
            comment: String::new(),
            english_comment: String::new(),
        },
        vertices: vec![
            Vertex {
                position: Vec3::new(0.0, 17.0, 0.0) * scale,
                normal: Vec3::Y,
                uv: Vec2::ZERO,
                extended_uvs: Vec::new(),
                deform: VertexDeform::Bdef1 { bone0: head },
                edge_factor: 1.0,
            },
            Vertex {
                position: Vec3::new(0.9, 0.0, 0.0) * scale,
                normal: Vec3::Y,
                uv: Vec2::ZERO,
                extended_uvs: Vec::new(),
                deform: VertexDeform::Bdef1 { bone0: l_ankle },
                edge_factor: 1.0,
            },
            Vertex {
                position: Vec3::new(-0.9, 0.0, 0.0) * scale,
                normal: Vec3::Y,
                uv: Vec2::ZERO,
                extended_uvs: Vec::new(),
                deform: VertexDeform::Bdef1 { bone0: r_ankle },
                edge_factor: 1.0,
            },
        ],
        indices: Vec::new(),
        textures: Vec::new(),
        materials: Vec::new(),
        bones,
        morphs: Vec::new(),
        display_slots: Vec::new(),
        rigidbodies: Vec::new(),
        joints: Vec::new(),
        softbodies: Vec::new(),
    }
}

fn bench_motion(frames: u32) -> VmdMotion {
    let mut m = VmdMotion::default();
    let mut center = BoneTrack::new();
    let mut l_ik = BoneTrack::new();
    let mut r_ik = BoneTrack::new();
    let mut l_arm = BoneTrack::new();
    let mut l_elbow = BoneTrack::new();
    let mut l_wrist = BoneTrack::new();
    let mut r_arm = BoneTrack::new();
    let mut r_elbow = BoneTrack::new();
    let mut r_wrist = BoneTrack::new();

    for f in 0..frames {
        let t = f as f32 * 0.05;
        center.insert(BoneKeyframe {
            frame: f,
            position: Vec3::new(t.sin(), t.cos() * 0.2, t.cos()),
            rotation: Quat::from_rotation_y(t.sin() * 0.2),
            interpolation: BoneInterpolation::default(),
        });
        l_ik.insert(BoneKeyframe {
            frame: f,
            position: Vec3::new(t.sin(), t.sin().max(0.0), 0.0),
            rotation: Quat::IDENTITY,
            interpolation: BoneInterpolation::default(),
        });
        r_ik.insert(BoneKeyframe {
            frame: f,
            position: Vec3::new(-t.sin(), (-t.sin()).max(0.0), 0.0),
            rotation: Quat::IDENTITY,
            interpolation: BoneInterpolation::default(),
        });
        let q_arm = (Quat::from_rotation_z(0.3 * t.sin()) * Quat::from_rotation_x(0.5 * t.cos()))
            .normalize();
        let q_el = Quat::from_rotation_y(0.4 * t.sin().abs());
        let q_wr = Quat::from_rotation_x(0.4 * t.sin());
        l_arm.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: q_arm,
            interpolation: BoneInterpolation::default(),
        });
        l_elbow.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: q_el,
            interpolation: BoneInterpolation::default(),
        });
        l_wrist.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: q_wr,
            interpolation: BoneInterpolation::default(),
        });
        r_arm.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: q_arm,
            interpolation: BoneInterpolation::default(),
        });
        r_elbow.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: q_el,
            interpolation: BoneInterpolation::default(),
        });
        r_wrist.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: q_wr,
            interpolation: BoneInterpolation::default(),
        });
    }

    m.bones.insert("センター".into(), center);
    m.bones.insert("左足ＩＫ".into(), l_ik);
    m.bones.insert("右足ＩＫ".into(), r_ik);
    m.bones.insert("左腕".into(), l_arm);
    m.bones.insert("左ひじ".into(), l_elbow);
    m.bones.insert("左手首".into(), l_wrist);
    m.bones.insert("右腕".into(), r_arm);
    m.bones.insert("右ひじ".into(), r_elbow);
    m.bones.insert("右手首".into(), r_wrist);
    m
}

fn benchmarks(c: &mut Criterion) {
    let org = bench_pmx(1.0, 35.0);
    let rep = bench_pmx(0.8, 15.0);
    let motion_5k = bench_motion(5_000);
    let aliases = BoneAliasResolver::with_custom(&Default::default());
    let rig = SizingRig::from_pmx(&org, &aliases);
    let wrist_chain = rig.chain_to_root("左手首").unwrap();

    c.bench_function("bezier_eval_1000", |b| {
        let curve = CubicBezier::new(20, 0, 107, 127);
        b.iter(|| {
            let mut acc = 0.0;
            for f in 0..1000 {
                acc += evaluate(curve, 0, f, 1000).1;
            }
            acc
        });
    });

    c.bench_function("fk_chain_5000_frames", |b| {
        b.iter(|| {
            let mut sum = 0.0;
            for f in 0..5000 {
                sum += eval_chain_fk(&rig, &wrist_chain, &motion_5k, f, None)
                    .last_pos()
                    .y;
            }
            sum
        });
    });

    c.bench_function("full_pipeline_5000_frames_with_twist", |b| {
        let stance = StanceOptions {
            twist_dispersion: true,
            ..StanceOptions::default()
        };
        let leg = LegOptions::default();
        let quality = QualityOptions::default();
        b.iter(|| size_motion_in_memory(&org, &rep, &motion_5k, &stance, &leg, &quality, &[]));
    });

    let rep_rig = SizingRig::from_pmx(&rep, &aliases);
    c.bench_function("arm_avoidance_5000_frames", |b| {
        let opts = ArmAvoidanceOptions {
            enabled: true,
            auto_head: true,
            target_rigidbodies: Vec::new(),
            margin_scale: 1.05,
        };
        let quality = QualityOptions::default();
        b.iter(|| {
            let mut m = motion_5k.clone();
            execute_arm_avoidance(&rep_rig, &mut m, &opts, &quality)
        });
    });

    c.bench_function("arm_alignment_5000_frames", |b| {
        let opts = ArmAlignmentOptions {
            enabled: true,
            wrist: true,
            finger: false,
            floor: true,
            ..Default::default()
        };
        let quality = QualityOptions::default();
        let ratios = compute_raw_leg_ratios(&rig, &rep_rig);
        b.iter(|| {
            let mut m = motion_5k.clone();
            execute_arm_alignment(
                &mut [AlignmentDataset {
                    org_rig: &rig,
                    rep_rig: &rep_rig,
                    org_motion: &motion_5k,
                    rep_motion: &mut m,
                    ratios,
                    skip_arm_check: false,
                }],
                &opts,
                &quality,
            )
        });
    });

    let mut cam_1k = VmdMotion::default();
    for f in 0..1000u32 {
        let t = f as f32 * 0.03;
        cam_1k.cameras.push(CameraKeyframe {
            frame: f,
            distance: -40.0 - t.sin() * 5.0,
            position: Vec3::new(t.sin() * 2.0, 9.5, 0.0),
            rotation: Vec3::new(0.0, t * 0.1, 0.0),
            interpolation: CameraInterpolation::default(),
            fov: 30,
            orthographic: false,
        });
    }
    c.bench_function("camera_sizing_1000_keys", |b| {
        let opts = CameraOptions::default();
        b.iter(|| {
            let mut c_m = cam_1k.clone();
            execute_camera_sizing(
                &[CameraDataset {
                    org_rig: &rig,
                    rep_rig: &rep_rig,
                    org_motion: &motion_5k,
                    rep_motion: &motion_5k,
                    camera_offset_y: 0.0,
                }],
                &mut c_m,
                &opts,
            )
        });
    });
}

criterion_group!(benches, benchmarks);
criterion_main!(benches);
