use glam::{Quat, Vec2, Vec3};
use kururi_core::kinematics::eval_chain_fk;
use kururi_core::service::arm_alignment::{AlignmentDataset, execute_arm_alignment};
use kururi_core::service::arm_avoidance::execute_arm_avoidance;
use kururi_core::service::camera_service::{
    CameraDataset, camera_projection_matrix, camera_view_matrix, execute_camera_sizing,
    project_to_screen,
};
use kururi_core::service::leg_ratio::compute_raw_leg_ratios;
use kururi_core::{
    ArmAlignmentOptions, ArmAvoidanceOptions, BoneAliasResolver, CameraOptions, QualityOptions,
    SizingRig,
};
use kururi_mmd::{
    Bone, BoneFlags, BoneInterpolation, BoneKeyframe, BoneTail, BoneTrack, CameraInterpolation,
    CameraKeyframe, PmxHeader, PmxModel, PmxTextEncoding, RigidBody, RigidBodyMode, RigidBodyShape,
    Vertex, VertexDeform, VmdMotion,
};

fn build_test_rig_pmx(name: &str, scale: f32, shoulder_width_mul: f32) -> PmxModel {
    let mut bones = Vec::new();
    let mut add = |jp: &str, pos: Vec3, parent: i32| -> i32 {
        let idx = bones.len() as i32;
        bones.push(Bone {
            name: jp.into(),
            english_name: String::new(),
            position: pos * scale,
            parent_index: parent,
            layer: 0,
            flags: BoneFlags(BoneFlags::ROTATABLE | BoneFlags::TRANSLATABLE | BoneFlags::VISIBLE),
            tail: BoneTail::PositionOffset(Vec3::ZERO),
            grant: None,
            fixed_axis: None,
            local_axes: None,
            external_parent_key: None,
            ik: None,
        });
        idx
    };

    let root = add("全ての親", Vec3::ZERO, -1);
    let center = add("センター", Vec3::new(0.0, 8.0, 0.0), root);
    let groove = add("グルーブ", Vec3::new(0.0, 8.2, 0.0), center);
    let upper = add("上半身", Vec3::new(0.0, 9.5, 0.0), groove);
    let upper2 = add("上半身2", Vec3::new(0.0, 11.5, 0.0), upper);
    let neck = add("首", Vec3::new(0.0, 13.5, 0.0), upper2);
    let head = add("頭", Vec3::new(0.0, 14.5, 0.0), neck);
    let lower = add("下半身", Vec3::new(0.0, 9.5, 0.0), groove);

    let sw = shoulder_width_mul;
    let l_sh = add("左肩", Vec3::new(0.6 * sw, 13.0, 0.0), upper2);
    let l_arm_x = 1.5 * sw;
    let l_arm = add("左腕", Vec3::new(l_arm_x, 12.8, 0.0), l_sh);
    let l_el = add("左ひじ", Vec3::new(l_arm_x + 2.5, 12.8, 0.0), l_arm);
    let l_wr = add("左手首", Vec3::new(l_arm_x + 4.9, 12.8, 0.0), l_el);

    let r_sh = add("右肩", Vec3::new(-0.6 * sw, 13.0, 0.0), upper2);
    let r_arm_x = -1.5 * sw;
    let r_arm = add("右腕", Vec3::new(r_arm_x, 12.8, 0.0), r_sh);
    let r_el = add("右ひじ", Vec3::new(r_arm_x - 2.5, 12.8, 0.0), r_arm);
    let r_wr = add("右手首", Vec3::new(r_arm_x - 4.9, 12.8, 0.0), r_el);

    let l_leg = add("左足", Vec3::new(0.9, 8.5, 0.0), lower);
    let l_knee = add("左ひざ", Vec3::new(0.9, 4.5, 0.0), l_leg);
    let l_ankle = add("左足首", Vec3::new(0.9, 0.8, 0.0), l_knee);
    let _l_ik = add("左足ＩＫ", Vec3::new(0.9, 0.8, 0.0), root);

    let r_leg = add("右足", Vec3::new(-0.9, 8.5, 0.0), lower);
    let r_knee = add("右ひざ", Vec3::new(-0.9, 4.5, 0.0), r_leg);
    let r_ankle = add("右足首", Vec3::new(-0.9, 0.8, 0.0), r_knee);
    let _r_ik = add("右足ＩＫ", Vec3::new(-0.9, 0.8, 0.0), root);

    let mk_v = |pos: Vec3, b: i32| Vertex {
        position: pos * scale,
        normal: Vec3::Y,
        uv: Vec2::ZERO,
        extended_uvs: Vec::new(),
        deform: VertexDeform::Bdef1 { bone0: b },
        edge_factor: 1.0,
    };
    let vertices = vec![
        // Head bounding box vertices (radius ~ 2.0 * scale)
        mk_v(Vec3::new(0.0, 17.5, 0.0), head),
        mk_v(Vec3::new(2.0, 15.5, 0.0), head),
        mk_v(Vec3::new(-2.0, 15.5, 0.0), head),
        mk_v(Vec3::new(0.0, 15.5, -2.0), head),
        mk_v(Vec3::new(0.0, 15.5, 2.0), head),
        mk_v(Vec3::new(0.0, 13.8, 0.0), head),
        // Soles
        mk_v(Vec3::new(0.9, 0.0, 0.0), l_ankle),
        mk_v(Vec3::new(-0.9, 0.0, 0.0), r_ankle),
        // Wrist palm thickness hints
        mk_v(Vec3::new(l_arm_x + 4.9, 13.1, 0.0), l_wr),
        mk_v(Vec3::new(r_arm_x - 4.9, 13.1, 0.0), r_wr),
    ];

    let rigidbodies = vec![RigidBody {
        name: "上半身胸剛体".into(),
        english_name: "chest".into(),
        bone_index: upper2,
        collision_group: 0,
        collision_mask: 0xFFFF,
        shape: RigidBodyShape::Box,
        size: Vec3::new(1.2, 1.5, 1.0) * scale,
        position: Vec3::new(0.0, 11.5, 0.0) * scale,
        rotation: Vec3::ZERO,
        mass: 0.0,
        linear_damping: 0.0,
        angular_damping: 0.0,
        restitution: 0.0,
        friction: 0.0,
        mode: RigidBodyMode::Static,
    }];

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
            name: name.into(),
            english_name: name.into(),
            comment: String::new(),
            english_comment: String::new(),
        },
        vertices,
        indices: Vec::new(),
        textures: Vec::new(),
        materials: Vec::new(),
        bones,
        morphs: Vec::new(),
        display_slots: Vec::new(),
        rigidbodies,
        joints: Vec::new(),
        softbodies: Vec::new(),
    }
}

#[test]
fn arm_avoidance_pushes_penetrating_wrist_outside_head_sphere() {
    let pmx = build_test_rig_pmx("BigHead", 1.0, 1.0);
    let aliases = BoneAliasResolver::with_custom(&Default::default());
    let rig = SizingRig::from_pmx(&pmx, &aliases);

    // Pose left arm bent sharply inward so left wrist penetrates the head sphere around (0, 15.65, 0)
    let mut motion = VmdMotion::default();
    let mut arm_track = BoneTrack::new();
    let mut elbow_track = BoneTrack::new();
    for f in [0u32, 5, 10] {
        arm_track.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: Quat::from_rotation_z(60.0_f32.to_radians()),
            interpolation: BoneInterpolation::default(),
        });
        elbow_track.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: Quat::from_rotation_z(115.0_f32.to_radians()),
            interpolation: BoneInterpolation::default(),
        });
    }
    motion.bones.insert("左腕".into(), arm_track);
    motion.bones.insert("左ひじ".into(), elbow_track);

    let head_rb = rig.head_avoidance_sphere.as_ref().expect("head sphere");
    let wrist_chain = rig.chain_to_root("左手首").unwrap();
    let before_pos = eval_chain_fk(&rig, &wrist_chain, &motion, 5, None).last_pos();
    let before_dist = before_pos.distance(head_rb.position);
    assert!(
        before_dist < head_rb.size.x,
        "setup should penetrate head sphere: dist={before_dist}, r={}",
        head_rb.size.x
    );

    let opts = ArmAvoidanceOptions {
        enabled: true,
        auto_head: true,
        target_rigidbodies: vec!["上半身胸剛体".into()],
        margin_scale: 1.05,
    };
    let stats = execute_arm_avoidance(&rig, &mut motion, &opts, &QualityOptions::default());
    assert!(stats.frames_adjusted > 0, "expected avoidance adjustment");

    let after_pos = eval_chain_fk(&rig, &wrist_chain, &motion, 5, None).last_pos();
    let after_dist = after_pos.distance(head_rb.position);
    assert!(
        after_dist > before_dist + 0.5,
        "expected wrist pushed outward from head: before={before_dist:.3}, after={after_dist:.3}"
    );
}

#[test]
fn arm_alignment_preserves_wrist_clap_and_floor_contact() {
    let org_pmx = build_test_rig_pmx("Org", 1.0, 1.0);
    let rep_pmx = build_test_rig_pmx("Wide", 1.0, 1.25);
    let aliases = BoneAliasResolver::with_custom(&Default::default());
    let org_rig = SizingRig::from_pmx(&org_pmx, &aliases);
    let rep_rig = SizingRig::from_pmx(&rep_pmx, &aliases);

    // Frame 0: both arms stretched forward/inward so Org's hands clap near (0, 12.8, -4.6)
    let mut org_motion = VmdMotion::default();
    let mut l_arm = BoneTrack::new();
    let mut r_arm = BoneTrack::new();
    let mut center = BoneTrack::new();

    // Frame 0: clap
    l_arm.insert(BoneKeyframe {
        frame: 0,
        position: Vec3::ZERO,
        rotation: Quat::from_rotation_y(108.0_f32.to_radians()),
        interpolation: BoneInterpolation::default(),
    });
    r_arm.insert(BoneKeyframe {
        frame: 0,
        position: Vec3::ZERO,
        rotation: Quat::from_rotation_y((-108.0_f32).to_radians()),
        interpolation: BoneInterpolation::default(),
    });
    center.insert(BoneKeyframe::identity(0));

    // Frame 10: crouch low so wrists touch the floor (Y ~ 0.2)
    center.insert(BoneKeyframe {
        frame: 10,
        position: Vec3::new(0.0, -7.8, 0.0),
        rotation: Quat::IDENTITY,
        interpolation: BoneInterpolation::default(),
    });
    l_arm.insert(BoneKeyframe {
        frame: 10,
        position: Vec3::ZERO,
        rotation: Quat::from_rotation_z((-90.0_f32).to_radians()),
        interpolation: BoneInterpolation::default(),
    });
    r_arm.insert(BoneKeyframe {
        frame: 10,
        position: Vec3::ZERO,
        rotation: Quat::from_rotation_z(90.0_f32.to_radians()),
        interpolation: BoneInterpolation::default(),
    });

    org_motion.bones.insert("センター".into(), center);
    org_motion.bones.insert("左腕".into(), l_arm);
    org_motion.bones.insert("右腕".into(), r_arm);

    let mut rep_motion = org_motion.clone();
    // Angle target arms slightly outward at frame 10 so hands float above floor while still reachable
    rep_motion
        .bones
        .get_mut("左腕")
        .unwrap()
        .get_mut(10)
        .unwrap()
        .rotation = Quat::from_rotation_z((-60.0_f32).to_radians());
    rep_motion
        .bones
        .get_mut("右腕")
        .unwrap()
        .get_mut(10)
        .unwrap()
        .rotation = Quat::from_rotation_z(60.0_f32.to_radians());

    let lw_ch = rep_rig.chain_to_root("左手首").unwrap();
    let rw_ch = rep_rig.chain_to_root("右手首").unwrap();
    let before_gap = eval_chain_fk(&rep_rig, &lw_ch, &rep_motion, 0, None)
        .last_pos()
        .distance(eval_chain_fk(&rep_rig, &rw_ch, &rep_motion, 0, None).last_pos());
    let before_floor_y = eval_chain_fk(&rep_rig, &lw_ch, &rep_motion, 10, None)
        .last_pos()
        .y;

    let ratios = compute_raw_leg_ratios(&org_rig, &rep_rig);
    let align_opts = ArmAlignmentOptions {
        enabled: true,
        wrist: true,
        finger: false,
        floor: true,
        wrist_distance: 2.5,
        floor_distance: 2.5,
        ..Default::default()
    };

    let stats = execute_arm_alignment(
        &mut [AlignmentDataset {
            org_rig: &org_rig,
            rep_rig: &rep_rig,
            org_motion: &org_motion,
            rep_motion: &mut rep_motion,
            ratios,
            skip_arm_check: false,
        }],
        &align_opts,
        &QualityOptions::default(),
    );
    assert!(stats.wrist_contacts > 0, "expected wrist contact detection");
    assert!(stats.floor_contacts > 0, "expected floor contact detection");

    let after_gap = eval_chain_fk(&rep_rig, &lw_ch, &rep_motion, 0, None)
        .last_pos()
        .distance(eval_chain_fk(&rep_rig, &rw_ch, &rep_motion, 0, None).last_pos());
    let after_floor_y = eval_chain_fk(&rep_rig, &lw_ch, &rep_motion, 10, None)
        .last_pos()
        .y;

    assert!(
        after_gap < before_gap - 0.3,
        "expected clap gap significantly reduced: before={before_gap:.3}, after={after_gap:.3}"
    );
    assert!(
        after_floor_y < before_floor_y,
        "expected hand brought closer to floor: before={before_floor_y:.3}, after={after_floor_y:.3}"
    );
}

#[test]
fn multi_character_alignment_connects_two_models_holding_hands() {
    let org_a = build_test_rig_pmx("OrgA", 1.0, 1.0);
    let org_b = build_test_rig_pmx("OrgB", 1.0, 1.0);
    let rep_a = build_test_rig_pmx("RepA", 1.0, 1.0);
    let rep_b = build_test_rig_pmx("RepB", 0.85, 1.0);
    let aliases = BoneAliasResolver::with_custom(&Default::default());

    let org_rig_a = SizingRig::from_pmx(&org_a, &aliases);
    let org_rig_b = SizingRig::from_pmx(&org_b, &aliases);
    let rep_rig_a = SizingRig::from_pmx(&rep_a, &aliases);
    let rep_rig_b = SizingRig::from_pmx(&rep_b, &aliases);

    // Character A stands at X = -6.4, Character B stands at X = +6.4 so A's left wrist (+6.4)
    // meets B's right wrist (-6.4) at world X = 0.0 in the source motion.
    let mut org_m_a = VmdMotion::default();
    let mut c_a = BoneTrack::new();
    c_a.insert(BoneKeyframe {
        frame: 0,
        position: Vec3::new(-6.4, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        interpolation: BoneInterpolation::default(),
    });
    org_m_a.bones.insert("センター".into(), c_a);
    let mut la_a = BoneTrack::new();
    la_a.insert(BoneKeyframe::identity(0));
    org_m_a.bones.insert("左腕".into(), la_a);

    let mut org_m_b = VmdMotion::default();
    let mut c_b = BoneTrack::new();
    c_b.insert(BoneKeyframe {
        frame: 0,
        position: Vec3::new(6.4, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        interpolation: BoneInterpolation::default(),
    });
    org_m_b.bones.insert("センター".into(), c_b);
    let mut ra_b = BoneTrack::new();
    ra_b.insert(BoneKeyframe::identity(0));
    org_m_b.bones.insert("右腕".into(), ra_b);

    // In target space, B is shorter (0.85x), so its right hand is lower & farther from A's left hand.
    let mut rep_m_a = org_m_a.clone();
    let mut rep_m_b = org_m_b.clone();

    let lw_a = rep_rig_a.chain_to_root("左手首").unwrap();
    let rw_b = rep_rig_b.chain_to_root("右手首").unwrap();
    let before_dist = eval_chain_fk(&rep_rig_a, &lw_a, &rep_m_a, 0, None)
        .last_pos()
        .distance(eval_chain_fk(&rep_rig_b, &rw_b, &rep_m_b, 0, None).last_pos());
    assert!(before_dist > 1.5, "expected noticeable height/reach gap before alignment: {before_dist}");

    let r_a = compute_raw_leg_ratios(&org_rig_a, &rep_rig_a);
    let r_b = compute_raw_leg_ratios(&org_rig_b, &rep_rig_b);
    let align_opts = ArmAlignmentOptions {
        enabled: true,
        wrist: true,
        finger: false,
        floor: false,
        wrist_distance: 2.0,
        ..Default::default()
    };

    let stats = execute_arm_alignment(
        &mut [
            AlignmentDataset {
                org_rig: &org_rig_a,
                rep_rig: &rep_rig_a,
                org_motion: &org_m_a,
                rep_motion: &mut rep_m_a,
                ratios: r_a,
                skip_arm_check: false,
            },
            AlignmentDataset {
                org_rig: &org_rig_b,
                rep_rig: &rep_rig_b,
                org_motion: &org_m_b,
                rep_motion: &mut rep_m_b,
                ratios: r_b,
                skip_arm_check: false,
            },
        ],
        &align_opts,
        &QualityOptions::default(),
    );

    assert!(stats.wrist_contacts > 0);
    let after_dist = eval_chain_fk(&rep_rig_a, &lw_a, &rep_m_a, 0, None)
        .last_pos()
        .distance(eval_chain_fk(&rep_rig_b, &rw_b, &rep_m_b, 0, None).last_pos());
    assert!(
        after_dist < before_dist * 0.6,
        "expected multi-character hand gap closed: before={before_dist:.3}, after={after_dist:.3}"
    );
}

#[test]
fn camera_sizing_reframes_shorter_model_and_respects_distance_limit() {
    let org_pmx = build_test_rig_pmx("Tall", 1.0, 1.0);
    let rep_pmx = build_test_rig_pmx("Short", 0.6, 1.0);
    let aliases = BoneAliasResolver::with_custom(&Default::default());
    let org_rig = SizingRig::from_pmx(&org_pmx, &aliases);
    let rep_rig = SizingRig::from_pmx(&rep_pmx, &aliases);

    let org_motion = VmdMotion::default();
    let rep_motion = VmdMotion::default();

    let mut cam_motion = VmdMotion::default();
    let cf0 = CameraKeyframe {
        frame: 0,
        distance: -45.0,
        position: Vec3::new(0.0, 9.0, 0.0),
        rotation: Vec3::ZERO,
        interpolation: CameraInterpolation::default(),
        fov: 30,
        orthographic: false,
    };
    let mut cf1 = cf0.clone();
    cf1.frame = 30; // Identical static shot
    cam_motion.cameras = vec![cf0.clone(), cf1];

    // Sanity check: source head projects inside [0, 1]^2
    let v = camera_view_matrix(&cf0);
    let p = camera_projection_matrix(&cf0, 16.0 / 9.0);
    let head_scr = project_to_screen(org_rig.rest_pos("頭").unwrap(), &v, &p, -45.0).unwrap();
    assert!((0.0..=1.0).contains(&head_scr.x) && (0.0..=1.0).contains(&head_scr.y));

    let opts = CameraOptions {
        distance_limit: None,
        aspect_ratio: 16.0 / 9.0,
        refine_vertical_framing: true,
        ..Default::default()
    };
    let report = execute_camera_sizing(
        &[CameraDataset {
            org_rig: &org_rig,
            rep_rig: &rep_rig,
            org_motion: &org_motion,
            rep_motion: &rep_motion,
            camera_offset_y: 0.0,
        }],
        &mut cam_motion,
        &opts,
    );

    assert_eq!(report.keyframes_processed, 2);
    assert_eq!(report.copied_static_frames, 1);

    // For a 0.6x height model, camera should move closer (|distance| ~ 27) and lower Y (~ 5.4)
    let sized0 = &cam_motion.cameras[0];
    assert!(
        sized0.distance.abs() < 32.0 && sized0.distance.abs() > 20.0,
        "unexpected sized distance: {}",
        sized0.distance
    );
    assert!(
        sized0.position.y < 7.0 && sized0.position.y > 4.0,
        "unexpected sized Y: {}",
        sized0.position.y
    );
    assert_eq!(cam_motion.cameras[1].position, sized0.position);
    assert_eq!(cam_motion.cameras[1].distance, sized0.distance);

    // Now test distance_limit = 1.2 (clamps 0.6 -> 1/1.2 = 0.8333, so |distance| >= 37.5)
    let mut cam_limited = VmdMotion {
        cameras: vec![cf0],
        ..Default::default()
    };
    let opts_lim = CameraOptions {
        distance_limit: Some(1.2),
        aspect_ratio: 16.0 / 9.0,
        refine_vertical_framing: false,
        ..Default::default()
    };
    execute_camera_sizing(
        &[CameraDataset {
            org_rig: &org_rig,
            rep_rig: &rep_rig,
            org_motion: &org_motion,
            rep_motion: &rep_motion,
            camera_offset_y: 0.0,
        }],
        &mut cam_limited,
        &opts_lim,
    );
    assert!(
        cam_limited.cameras[0].distance.abs() >= 37.0,
        "expected distance clamped by limit 1.2, got {}",
        cam_limited.cameras[0].distance
    );

    // Verify sized camera VMD round-trips losslessly
    let bytes = cam_motion.to_bytes().unwrap();
    let reloaded = VmdMotion::from_bytes(&bytes).unwrap();
    assert_eq!(reloaded.cameras.len(), 2);
    assert!((reloaded.cameras[0].distance - sized0.distance).abs() < 1e-5);
}
