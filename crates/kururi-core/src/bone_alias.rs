use std::collections::HashMap;

/// Resolves standard Japanese MMD bone names, English PMX bone names, half/full-width variants,
/// and user-defined custom aliases into canonical MMD Japanese bone names.
#[derive(Debug, Clone, Default)]
pub struct BoneAliasResolver {
    /// Lowercased / normalized alias -> canonical Japanese bone name.
    alias_to_canonical: HashMap<String, String>,
}

impl BoneAliasResolver {
    /// Creates a resolver populated with built-in MMD JP/EN standard bone aliases
    /// plus optional user overrides (`alias -> canonical`).
    pub fn with_custom(custom: &HashMap<String, String>) -> Self {
        let mut map = HashMap::new();
        for &(canonical, aliases) in BUILTIN_ALIASES {
            map.insert(normalize_key(canonical), canonical.to_string());
            for &alias in aliases {
                map.insert(normalize_key(alias), canonical.to_string());
            }
        }
        for (alias, canonical) in custom {
            map.insert(normalize_key(alias), canonical.clone());
        }
        Self {
            alias_to_canonical: map,
        }
    }

    /// Resolves a bone name (Japanese or English) to its canonical MMD bone name if known.
    pub fn canonicalize<'a>(&'a self, name: &'a str) -> &'a str {
        let key = normalize_key(name);
        self.alias_to_canonical
            .get(&key)
            .map(String::as_str)
            .unwrap_or(name)
    }
}

fn normalize_key(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.trim().chars() {
        let mapped = match ch {
            // Normalize full-width ASCII letters & digits to half-width ASCII
            '\u{FF01}'..='\u{FF5E}' => char::from_u32(ch as u32 - 0xFEE0).unwrap_or(ch),
            '\u{3000}' => ' ',
            other => other,
        };
        for lc in mapped.to_lowercase() {
            out.push(lc);
        }
    }
    out
}

const BUILTIN_ALIASES: &[(&str, &[&str])] = &[
    ("全ての親", &["mother", "motherbone", "all parent", "root"]),
    ("センター", &["center"]),
    ("グルーブ", &["groove"]),
    ("腰", &["waist", "hips"]),
    ("上半身", &["upper body", "upperbody", "spine"]),
    ("上半身2", &["upper body2", "upper body 2", "upperbody2", "chest"]),
    ("下半身", &["lower body", "lowerbody", "pelvis"]),
    ("首", &["neck"]),
    ("頭", &["head"]),
    ("左目", &["left eye", "eye_l"]),
    ("右目", &["right eye", "eye_r"]),
    ("両目", &["eyes", "both eyes"]),
    ("左肩P", &["left shoulder p", "shoulderp_l", "left shoulderp"]),
    ("右肩P", &["right shoulder p", "shoulderp_r", "right shoulderp"]),
    ("左肩", &["left shoulder", "shoulder_l"]),
    ("右肩", &["right shoulder", "shoulder_r"]),
    ("左腕", &["left arm", "arm_l", "left upper arm"]),
    ("右腕", &["right arm", "arm_r", "right upper arm"]),
    ("左腕捩", &["left arm twist", "arm twist_l", "left armtwist"]),
    ("右腕捩", &["right arm twist", "arm twist_r", "right armtwist"]),
    ("左ひじ", &["left elbow", "elbow_l", "left forearm", "左肘"]),
    ("右ひじ", &["right elbow", "elbow_r", "right forearm", "右肘"]),
    ("左手捩", &["left wrist twist", "wrist twist_l", "left hand twist"]),
    ("右手捩", &["right wrist twist", "wrist twist_r", "right hand twist"]),
    ("左手首", &["left wrist", "wrist_l", "left hand"]),
    ("右手首", &["right wrist", "wrist_r", "right hand"]),
    ("左足", &["left leg", "leg_l", "left thigh"]),
    ("右足", &["right leg", "leg_r", "right thigh"]),
    ("左ひざ", &["left knee", "knee_l", "左膝"]),
    ("右ひざ", &["right knee", "knee_r", "右膝"]),
    ("左足首", &["left ankle", "ankle_l", "left foot"]),
    ("右足首", &["right ankle", "ankle_r", "right foot"]),
    ("左つま先", &["left toe", "toe_l"]),
    ("右つま先", &["right toe", "toe_r"]),
    ("左足先EX", &["left toe ex", "toe ex_l"]),
    ("右足先EX", &["right toe ex", "toe ex_r"]),
    ("左足IK親", &["左足ＩＫ親", "left leg ik parent", "leg ikp_l"]),
    ("右足IK親", &["右足ＩＫ親", "right leg ik parent", "leg ikp_r"]),
    ("左足ＩＫ", &["左足IK", "left leg ik", "leg ik_l", "legik_l"]),
    ("右足ＩＫ", &["右足IK", "right leg ik", "leg ik_r", "legik_r"]),
    ("左つま先ＩＫ", &["左つま先IK", "left toe ik", "toe ik_l", "toeik_l"]),
    ("右つま先ＩＫ", &["右つま先IK", "right toe ik", "toe ik_r", "toeik_r"]),
    // Fingers
    ("左親指０", &["left thumb0", "thumb0_l"]),
    ("左親指１", &["left thumb1", "thumb1_l"]),
    ("左親指２", &["left thumb2", "thumb2_l"]),
    ("左人指１", &["left index1", "index1_l"]),
    ("左人指２", &["left index2", "index2_l"]),
    ("左人指３", &["left index3", "index3_l"]),
    ("左中指１", &["left middle1", "middle1_l"]),
    ("左中指２", &["left middle2", "middle2_l"]),
    ("左中指３", &["left middle3", "middle3_l"]),
    ("左薬指１", &["left ring1", "ring1_l"]),
    ("左薬指２", &["left ring2", "ring2_l"]),
    ("左薬指３", &["left ring3", "ring3_l"]),
    ("左小指１", &["left pinky1", "pinky1_l", "left little1"]),
    ("左小指２", &["left pinky2", "pinky2_l", "left little2"]),
    ("左小指３", &["left pinky3", "pinky3_l", "left little3"]),
    ("右親指０", &["right thumb0", "thumb0_r"]),
    ("右親指１", &["right thumb1", "thumb1_r"]),
    ("右親指２", &["right thumb2", "thumb2_r"]),
    ("右人指１", &["right index1", "index1_r"]),
    ("右人指２", &["right index2", "index2_r"]),
    ("右人指３", &["right index3", "index3_r"]),
    ("右中指１", &["right middle1", "middle1_r"]),
    ("右中指２", &["right middle2", "middle2_r"]),
    ("右中指３", &["right middle3", "middle3_r"]),
    ("右薬指１", &["right ring1", "ring1_r"]),
    ("右薬指２", &["right ring2", "ring2_r"]),
    ("右薬指３", &["right ring3", "ring3_r"]),
    ("右小指１", &["right pinky1", "pinky1_r", "right little1"]),
    ("右小指２", &["right pinky2", "pinky2_r", "right little2"]),
    ("右小指３", &["right pinky3", "pinky3_r", "right little3"]),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolves_en_fullwidth_and_custom_aliases() {
        let mut custom = HashMap::new();
        custom.insert("my_custom_arm_l".to_string(), "左腕".to_string());
        let resolver = BoneAliasResolver::with_custom(&custom);

        assert_eq!(resolver.canonicalize("left leg IK"), "左足ＩＫ");
        assert_eq!(resolver.canonicalize("左足IK"), "左足ＩＫ");
        assert_eq!(resolver.canonicalize("Upper Body2"), "上半身2");
        assert_eq!(resolver.canonicalize("my_custom_arm_l"), "左腕");
        assert_eq!(resolver.canonicalize("未知のボーン"), "未知のボーン");
    }
}
