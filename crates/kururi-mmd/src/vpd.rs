use std::path::Path;

use glam::{Quat, Vec3};

use crate::encoding::decode_text_auto;
use crate::error::{MmdError, Result};
use crate::vmd::{BoneInterpolation, BoneKeyframe, BoneTrack, VmdMotion};

/// Loads a Vocaloid Pose Data (`.vpd`) file as a single-frame (frame 0) `VmdMotion`.
pub fn read_vpd_file(path: impl AsRef<Path>) -> Result<VmdMotion> {
    let bytes = std::fs::read(path)?;
    read_vpd_bytes(&bytes)
}

/// Parses a `.vpd` byte buffer (auto-detecting UTF-8 vs Shift_JIS).
pub fn read_vpd_bytes(bytes: &[u8]) -> Result<VmdMotion> {
    let text = decode_text_auto(bytes);
    read_vpd_str(&text)
}

/// Parses a `.vpd` string into a `VmdMotion`.
pub fn read_vpd_str(text: &str) -> Result<VmdMotion> {
    let mut lines = text.lines();
    let first = lines.next().unwrap_or_default().trim();
    if !first.starts_with("Vocaloid Pose Data file") {
        return Err(MmdError::Parse(format!(
            "invalid VPD header: expected 'Vocaloid Pose Data file', found '{first}'"
        )));
    }

    let mut motion = VmdMotion::default();
    let mut current_bone: Option<String> = None;
    let mut current_pos: Option<Vec3> = None;
    let mut current_rot: Option<Quat> = None;

    for raw_line in lines {
        let line = raw_line.split("//").next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }

        if current_bone.is_none() {
            if let Some(model) = line.strip_suffix(".osm;") {
                motion.model_name = model.trim().to_owned();
                continue;
            }
            if let Some((_, bone_part)) = line.split_once('{') {
                let bone_name = bone_part.trim().to_owned();
                if !bone_name.is_empty() {
                    current_bone = Some(bone_name);
                    current_pos = None;
                    current_rot = None;
                }
            }
            continue;
        }

        if line == "}" {
            if let Some(bone_name) = current_bone.take() {
                let position = current_pos.unwrap_or(Vec3::ZERO);
                let rotation = current_rot.unwrap_or(Quat::IDENTITY);
                let mut track = BoneTrack::new();
                track.insert(BoneKeyframe {
                    frame: 0,
                    position,
                    rotation,
                    interpolation: BoneInterpolation::default(),
                });
                motion.bones.insert(bone_name, track);
            }
            continue;
        }

        let clean = line.trim_end_matches(';');
        let nums: Vec<f32> = clean
            .split(',')
            .filter_map(|s| s.trim().parse::<f32>().ok())
            .collect();

        if current_pos.is_none() && nums.len() == 3 {
            current_pos = Some(Vec3::new(nums[0], nums[1], nums[2]));
        } else if current_rot.is_none() && nums.len() == 4 {
            let q = Quat::from_xyzw(nums[0], nums[1], nums[2], nums[3]);
            current_rot = Some(if q.length_squared() > 1e-12 {
                q.normalize()
            } else {
                Quat::IDENTITY
            });
        }
    }

    Ok(motion)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_vpd_pose() {
        let sample = r#"Vocaloid Pose Data file

初音ミク.osm;		// 親ファイル名
2;				// 総ポーズボーン数

Bone0{センター
  0.000000,1.250000,-0.500000;				// trans x,y,z
  0.000000,0.000000,0.000000,1.000000;		// Quaternion x,y,z,w
}

Bone1{左腕
  0.000000,0.000000,0.000000;
  0.000000,0.000000,0.382683,0.923880;
}
"#;
        let motion = read_vpd_str(sample).unwrap();
        assert_eq!(motion.model_name, "初音ミク");
        assert_eq!(motion.bone_frame_count(), 2);
        let center = motion.bones["センター"].get(0).unwrap();
        assert!((center.position.y - 1.25).abs() < 1e-6);
        assert!((center.position.z + 0.5).abs() < 1e-6);
    }
}
