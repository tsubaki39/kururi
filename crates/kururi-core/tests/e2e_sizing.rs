use glam::{Quat, Vec2, Vec3};
use kururi_core::{
    LegOptions, MorphRule, QualityOptions, StanceOptions, size_motion_in_memory,
};
use kururi_mmd::{
    Bone, BoneFlags, BoneInterpolation, BoneKeyframe, BoneTail, BoneTrack, MorphKeyframe,
    MorphTrack, PmxHeader, PmxModel, PmxTextEncoding, Vertex, VertexDeform, VmdMotion,
};

/// Builds a realistic synthetic humanoid PMX skeleton scaled by `scale` with configurable
/// arm A-pose drop angle (`arm_drop_deg`) and optional English-only bone naming.
fn build_humanoid_pmx(
    name: &str,
    scale: f32,
    arm_drop_deg: f32,
    english_only: bool,
) -> PmxModel {
    let mut bones = Vec::new();
    let mut add = |jp: &str, en: &str, pos: Vec3, parent: i32, fixed_axis: Option<Vec3>| -> i32 {
        let idx = bones.len() as i32;
        bones.push(Bone {
            name: if english_only { en.into() } else { jp.into() },
            english_name: en.into(),
            position: pos * scale,
            parent_index: parent,
            layer: 0,
            flags: BoneFlags(
                BoneFlags::ROTATABLE
                    | BoneFlags::TRANSLATABLE
                    | BoneFlags::VISIBLE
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

    let root = add("全ての親", "mother", Vec3::ZERO, -1, None);
    let center = add("センター", "center", Vec3::new(0.0, 8.0, 0.0), root, None);
    let groove = add("グルーブ", "groove", Vec3::new(0.0, 8.2, 0.0), center, None);
    let upper = add("上半身", "upper body", Vec3::new(0.0, 9.5, 0.0), groove, None);
    let upper2 = add("上半身2", "upper body2", Vec3::new(0.0, 11.5, 0.0), upper, None);
    let neck = add("首", "neck", Vec3::new(0.0, 13.5, 0.0), upper2, None);
    let head = add("頭", "head", Vec3::new(0.0, 14.5, 0.0), neck, None);
    let lower = add("下半身", "lower body", Vec3::new(0.0, 9.5, 0.0), groove, None);

    let rad = arm_drop_deg.to_radians();
    let arm_dir_l = Vec3::new(rad.cos(), -rad.sin(), 0.0);
    let arm_dir_r = Vec3::new(-rad.cos(), -rad.sin(), 0.0);

    // Left arm chain
    let l_sh = add("左肩", "left shoulder", Vec3::new(0.6, 13.0, 0.0), upper2, None);
    let l_arm_pos = Vec3::new(1.5, 12.8, 0.0);
    let l_arm = add("左腕", "left arm", l_arm_pos, l_sh, None);
    let l_at = add(
        "左腕捩",
        "left arm twist",
        l_arm_pos + arm_dir_l * 1.2,
        l_arm,
        Some(arm_dir_l),
    );
    let l_elbow_pos = l_arm_pos + arm_dir_l * 2.5;
    let l_elbow = add("左ひじ", "left elbow", l_elbow_pos, l_at, None);
    let l_wt = add(
        "左手捩",
        "left wrist twist",
        l_elbow_pos + arm_dir_l * 1.2,
        l_elbow,
        Some(arm_dir_l),
    );
    let _l_wrist = add("左手首", "left wrist", l_elbow_pos + arm_dir_l * 2.4, l_wt, None);

    // Right arm chain
    let r_sh = add("右肩", "right shoulder", Vec3::new(-0.6, 13.0, 0.0), upper2, None);
    let r_arm_pos = Vec3::new(-1.5, 12.8, 0.0);
    let r_arm = add("右腕", "right arm", r_arm_pos, r_sh, None);
    let r_at = add(
        "右腕捩",
        "right arm twist",
        r_arm_pos + arm_dir_r * 1.2,
        r_arm,
        Some(arm_dir_r),
    );
    let r_elbow_pos = r_arm_pos + arm_dir_r * 2.5;
    let r_elbow = add("右ひじ", "right elbow", r_elbow_pos, r_at, None);
    let r_wt = add(
        "右手捩",
        "right wrist twist",
        r_elbow_pos + arm_dir_r * 1.2,
        r_elbow,
        Some(arm_dir_r),
    );
    let _r_wrist = add("右手首", "right wrist", r_elbow_pos + arm_dir_r * 2.4, r_wt, None);

    // Legs & IKs
    let l_leg = add("左足", "left leg", Vec3::new(0.9, 8.5, 0.0), lower, None);
    let l_knee = add("左ひざ", "left knee", Vec3::new(0.9, 4.5, -0.1), l_leg, None);
    let l_ankle = add("左足首", "left ankle", Vec3::new(0.9, 0.8, 0.0), l_knee, None);
    let l_toe = add("左つま先", "left toe", Vec3::new(0.9, 0.1, -1.2), l_ankle, None);
    let l_ik = add("左足ＩＫ", "left leg IK", Vec3::new(0.9, 0.8, 0.0), root, None);
    let _l_tik = add("左つま先ＩＫ", "left toe IK", Vec3::new(0.9, 0.0, -1.2), l_ik, None);

    let r_leg = add("右足", "right leg", Vec3::new(-0.9, 8.5, 0.0), lower, None);
    let r_knee = add("右ひざ", "right knee", Vec3::new(-0.9, 4.5, -0.1), r_leg, None);
    let r_ankle = add("右足首", "right ankle", Vec3::new(-0.9, 0.8, 0.0), r_knee, None);
    let r_toe = add("右つま先", "right toe", Vec3::new(-0.9, 0.1, -1.2), r_ankle, None);
    let r_ik = add("右足ＩＫ", "right leg IK", Vec3::new(-0.9, 0.8, 0.0), root, None);
    let _r_tik = add("右つま先ＩＫ", "right toe IK", Vec3::new(-0.9, 0.0, -1.2), r_ik, None);

    // Vertices anchoring head top, soles, and toes
    let mk_vert = |pos: Vec3, bone_idx: i32| Vertex {
        position: pos * scale,
        normal: Vec3::Y,
        uv: Vec2::ZERO,
        extended_uvs: Vec::new(),
        deform: VertexDeform::Bdef1 { bone0: bone_idx },
        edge_factor: 1.0,
    };
    let vertices = vec![
        mk_vert(Vec3::new(0.0, 17.0, 0.0), head),
        mk_vert(Vec3::new(0.9, 0.0, 0.0), l_ankle),
        mk_vert(Vec3::new(-0.9, 0.0, 0.0), r_ankle),
        mk_vert(Vec3::new(0.9, 0.0, -1.4), l_toe),
        mk_vert(Vec3::new(-0.9, 0.0, -1.4), r_toe),
    ];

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
        rigidbodies: Vec::new(),
        joints: Vec::new(),
        softbodies: Vec::new(),
    }
}

fn build_dance_motion(frame_count: u32) -> VmdMotion {
    let mut motion = VmdMotion {
        model_name: "Source".into(),
        ..Default::default()
    };

    let mut center = BoneTrack::new();
    let mut l_ik = BoneTrack::new();
    let mut r_ik = BoneTrack::new();
    let mut l_arm = BoneTrack::new();
    let mut l_elbow = BoneTrack::new();
    let mut l_wrist = BoneTrack::new();

    for f in (0..=frame_count).step_by(5) {
        let phase = f as f32 * 0.1;
        center.insert(BoneKeyframe {
            frame: f,
            position: Vec3::new(phase.sin() * 2.0, phase.cos() * 0.5, phase.cos() * 1.5),
            rotation: Quat::from_rotation_y(phase.sin() * 0.2),
            interpolation: BoneInterpolation::default(),
        });
        l_ik.insert(BoneKeyframe {
            frame: f,
            position: Vec3::new(phase.sin() * 1.5, phase.sin().max(0.0) * 1.2, 0.0),
            rotation: Quat::IDENTITY,
            interpolation: BoneInterpolation::default(),
        });
        r_ik.insert(BoneKeyframe {
            frame: f,
            position: Vec3::new(-phase.sin() * 1.5, (-phase.sin()).max(0.0) * 1.2, 0.0),
            rotation: Quat::IDENTITY,
            interpolation: BoneInterpolation::default(),
        });
        // Arm with combined swing + axial X twist
        l_arm.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: (Quat::from_rotation_z(0.4 * phase.sin())
                * Quat::from_rotation_x(0.6 * phase.cos()))
            .normalize(),
            interpolation: BoneInterpolation::default(),
        });
        l_elbow.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: Quat::from_rotation_y(0.5 * phase.sin().abs()),
            interpolation: BoneInterpolation::default(),
        });
        l_wrist.insert(BoneKeyframe {
            frame: f,
            position: Vec3::ZERO,
            rotation: Quat::from_rotation_x(0.5 * phase.sin()),
            interpolation: BoneInterpolation::default(),
        });
    }

    motion.bones.insert("センター".into(), center);
    motion.bones.insert("左足ＩＫ".into(), l_ik);
    motion.bones.insert("右足ＩＫ".into(), r_ik);
    motion.bones.insert("左腕".into(), l_arm);
    motion.bones.insert("左ひじ".into(), l_elbow);
    motion.bones.insert("左手首".into(), l_wrist);

    let mut smile = MorphTrack::new();
    smile.insert(MorphKeyframe {
        frame: 0,
        weight: 0.0,
    });
    smile.insert(MorphKeyframe {
        frame: 10,
        weight: 1.0,
    });
    motion.morphs.insert("笑い".into(), smile);

    motion
}

#[test]
fn e2e_sizing_japanese_to_english_scaled_model_with_twist_and_morph() {
    let org = build_humanoid_pmx("TallJP", 1.0, 35.0, false);
    let rep = build_humanoid_pmx("ChibiEN", 0.75, 10.0, true);
    let org_motion = build_dance_motion(120);

    let stance = StanceOptions {
        twist_dispersion: true,
        ..StanceOptions::default()
    };
    let morphs = vec![MorphRule {
        source: "笑い".into(),
        target: "smile".into(),
        scale: 0.8,
    }];

    let (sized, ratios, _offsets) = size_motion_in_memory(
        &org,
        &rep,
        &org_motion,
        &stance,
        &LegOptions::default(),
        &QualityOptions::default(),
        &morphs,
    );

    // 1. Proportions accurately reflect 0.75 scale
    assert!((ratios.xz_ratio - 0.75).abs() < 1e-3, "xz={}", ratios.xz_ratio);
    assert!((ratios.y_ratio - 0.75).abs() < 1e-3, "y={}", ratios.y_ratio);

    // 2. Bone names automatically mapped onto English target PMX bone names
    assert!(sized.bones.contains_key("center"));
    assert!(sized.bones.contains_key("left arm"));
    assert!(
        sized.bones.contains_key("left arm twist"),
        "expected twist dispersion track 'left arm twist'"
    );
    assert!(
        sized.bones.contains_key("left wrist twist"),
        "expected twist dispersion track 'left wrist twist'"
    );

    // 3. No NaN / Inf anywhere in output tracks
    for track in sized.bones.values() {
        for kf in track.keyframes() {
            assert!(kf.position.is_finite(), "non-finite position: {:?}", kf);
            assert!(kf.rotation.is_finite(), "non-finite rotation: {:?}", kf);
        }
    }

    // 4. Morph rule applied accurately
    assert!(!sized.morphs.contains_key("笑い"));
    assert!((sized.morphs["smile"].evaluate(10) - 0.8).abs() < 1e-5);

    // 5. Output VMD binary round-trips cleanly
    let bytes = sized.to_bytes().expect("vmd serialize");
    let reloaded = VmdMotion::from_bytes(&bytes).expect("vmd deserialize");
    assert_eq!(reloaded.bone_frame_count(), sized.bone_frame_count());
    assert_eq!(reloaded.morph_frame_count(), sized.morph_frame_count());
}
