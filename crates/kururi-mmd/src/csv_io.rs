use std::io::Write;
use std::path::Path;

use encoding_rs::SHIFT_JIS;
use glam::{Quat, Vec3};
use serde::{Deserialize, Serialize};

use crate::encoding::decode_text_auto;
use crate::error::Result;
use crate::vmd::{
    BoneInterpolation, BoneKeyframe, CameraInterpolation, CameraKeyframe, CubicBezier,
    MorphKeyframe, VmdMotion,
};

/// Output character encoding for CSV exports.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CsvEncoding {
    #[default]
    Utf8,
    ShiftJis,
}

#[derive(Debug, Serialize, Deserialize)]
struct BoneCsvRow {
    bone: String,
    frame: u32,
    pos_x: f32,
    pos_y: f32,
    pos_z: f32,
    quat_x: f32,
    quat_y: f32,
    quat_z: f32,
    quat_w: f32,
    interp_x: String,
    interp_y: String,
    interp_z: String,
    interp_r: String,
}

#[derive(Debug, Serialize, Deserialize)]
struct MorphCsvRow {
    morph: String,
    frame: u32,
    weight: f32,
}

#[derive(Debug, Serialize, Deserialize)]
struct CameraCsvRow {
    frame: u32,
    distance: f32,
    pos_x: f32,
    pos_y: f32,
    pos_z: f32,
    rot_x: f32,
    rot_y: f32,
    rot_z: f32,
    fov: u32,
    orthographic: bool,
    interp_x: String,
    interp_y: String,
    interp_z: String,
    interp_r: String,
    interp_dist: String,
    interp_fov: String,
}

fn fmt_bz(b: CubicBezier) -> String {
    format!("{}:{}:{}:{}", b.x1, b.y1, b.x2, b.y2)
}

fn parse_bz(s: &str) -> CubicBezier {
    let parts: Vec<u8> = s.split(':').filter_map(|p| p.trim().parse().ok()).collect();
    if parts.len() == 4 {
        CubicBezier::new(parts[0], parts[1], parts[2], parts[3])
    } else {
        CubicBezier::LINEAR
    }
}

fn write_encoded(path: impl AsRef<Path>, utf8_data: &[u8], encoding: CsvEncoding) -> Result<()> {
    let mut file = std::fs::File::create(path)?;
    match encoding {
        CsvEncoding::Utf8 => {
            file.write_all(utf8_data)?;
        }
        CsvEncoding::ShiftJis => {
            let text = String::from_utf8_lossy(utf8_data);
            let (sjis, _, _) = SHIFT_JIS.encode(&text);
            file.write_all(&sjis)?;
        }
    }
    Ok(())
}

/// Exports bone keyframes from a `VmdMotion` to CSV.
pub fn write_bones_csv(
    motion: &VmdMotion,
    path: impl AsRef<Path>,
    encoding: CsvEncoding,
) -> Result<usize> {
    let mut wtr = csv::Writer::from_writer(Vec::new());
    let mut count = 0usize;
    for (bone_name, track) in &motion.bones {
        for kf in track.keyframes() {
            wtr.serialize(BoneCsvRow {
                bone: bone_name.clone(),
                frame: kf.frame,
                pos_x: kf.position.x,
                pos_y: kf.position.y,
                pos_z: kf.position.z,
                quat_x: kf.rotation.x,
                quat_y: kf.rotation.y,
                quat_z: kf.rotation.z,
                quat_w: kf.rotation.w,
                interp_x: fmt_bz(kf.interpolation.x),
                interp_y: fmt_bz(kf.interpolation.y),
                interp_z: fmt_bz(kf.interpolation.z),
                interp_r: fmt_bz(kf.interpolation.r),
            })?;
            count += 1;
        }
    }
    let data = wtr.into_inner().map_err(|e| e.into_error())?;
    write_encoded(path, &data, encoding)?;
    Ok(count)
}

/// Exports morph keyframes from a `VmdMotion` to CSV.
pub fn write_morphs_csv(
    motion: &VmdMotion,
    path: impl AsRef<Path>,
    encoding: CsvEncoding,
) -> Result<usize> {
    let mut wtr = csv::Writer::from_writer(Vec::new());
    let mut count = 0usize;
    for (morph_name, track) in &motion.morphs {
        for kf in track.keyframes() {
            wtr.serialize(MorphCsvRow {
                morph: morph_name.clone(),
                frame: kf.frame,
                weight: kf.weight,
            })?;
            count += 1;
        }
    }
    let data = wtr.into_inner().map_err(|e| e.into_error())?;
    write_encoded(path, &data, encoding)?;
    Ok(count)
}

/// Exports camera keyframes from a `VmdMotion` to CSV.
pub fn write_cameras_csv(
    motion: &VmdMotion,
    path: impl AsRef<Path>,
    encoding: CsvEncoding,
) -> Result<usize> {
    let mut wtr = csv::Writer::from_writer(Vec::new());
    for cam in &motion.cameras {
        wtr.serialize(CameraCsvRow {
            frame: cam.frame,
            distance: cam.distance,
            pos_x: cam.position.x,
            pos_y: cam.position.y,
            pos_z: cam.position.z,
            rot_x: cam.rotation.x,
            rot_y: cam.rotation.y,
            rot_z: cam.rotation.z,
            fov: cam.fov,
            orthographic: cam.orthographic,
            interp_x: fmt_bz(cam.interpolation.x),
            interp_y: fmt_bz(cam.interpolation.y),
            interp_z: fmt_bz(cam.interpolation.z),
            interp_r: fmt_bz(cam.interpolation.r),
            interp_dist: fmt_bz(cam.interpolation.distance),
            interp_fov: fmt_bz(cam.interpolation.fov),
        })?;
    }
    let data = wtr.into_inner().map_err(|e| e.into_error())?;
    write_encoded(path, &data, encoding)?;
    Ok(motion.cameras.len())
}

/// Imports bone keyframes from CSV into `motion` (auto-detecting UTF-8 vs Shift_JIS).
pub fn read_bones_csv(path: impl AsRef<Path>, motion: &mut VmdMotion) -> Result<usize> {
    let text = decode_text_auto(&std::fs::read(path)?);
    let mut rdr = csv::Reader::from_reader(text.as_bytes());
    let mut count = 0usize;
    for row in rdr.deserialize::<BoneCsvRow>() {
        let row = row?;
        let q = Quat::from_xyzw(row.quat_x, row.quat_y, row.quat_z, row.quat_w);
        let rotation = if q.length_squared() > 1e-12 {
            q.normalize()
        } else {
            Quat::IDENTITY
        };
        motion
            .bones
            .entry(row.bone)
            .or_default()
            .insert(BoneKeyframe {
                frame: row.frame,
                position: Vec3::new(row.pos_x, row.pos_y, row.pos_z),
                rotation,
                interpolation: BoneInterpolation {
                    x: parse_bz(&row.interp_x),
                    y: parse_bz(&row.interp_y),
                    z: parse_bz(&row.interp_z),
                    r: parse_bz(&row.interp_r),
                },
            });
        count += 1;
    }
    Ok(count)
}

/// Imports morph keyframes from CSV into `motion`.
pub fn read_morphs_csv(path: impl AsRef<Path>, motion: &mut VmdMotion) -> Result<usize> {
    let text = decode_text_auto(&std::fs::read(path)?);
    let mut rdr = csv::Reader::from_reader(text.as_bytes());
    let mut count = 0usize;
    for row in rdr.deserialize::<MorphCsvRow>() {
        let row = row?;
        motion
            .morphs
            .entry(row.morph)
            .or_default()
            .insert(MorphKeyframe {
                frame: row.frame,
                weight: row.weight,
            });
        count += 1;
    }
    Ok(count)
}

/// Imports camera keyframes from CSV into `motion`.
pub fn read_cameras_csv(path: impl AsRef<Path>, motion: &mut VmdMotion) -> Result<usize> {
    let text = decode_text_auto(&std::fs::read(path)?);
    let mut rdr = csv::Reader::from_reader(text.as_bytes());
    let mut count = 0usize;
    for row in rdr.deserialize::<CameraCsvRow>() {
        let row = row?;
        motion.cameras.push(CameraKeyframe {
            frame: row.frame,
            distance: row.distance,
            position: Vec3::new(row.pos_x, row.pos_y, row.pos_z),
            rotation: Vec3::new(row.rot_x, row.rot_y, row.rot_z),
            interpolation: CameraInterpolation {
                x: parse_bz(&row.interp_x),
                y: parse_bz(&row.interp_y),
                z: parse_bz(&row.interp_z),
                r: parse_bz(&row.interp_r),
                distance: parse_bz(&row.interp_dist),
                fov: parse_bz(&row.interp_fov),
            },
            fov: row.fov,
            orthographic: row.orthographic,
        });
        count += 1;
    }
    motion.cameras.sort_by_key(|c| c.frame);
    Ok(count)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vmd::BoneTrack;

    #[test]
    fn csv_bones_and_morphs_roundtrip() {
        let dir = std::env::temp_dir().join("kururi_mmd_csv_test");
        std::fs::create_dir_all(&dir).unwrap();
        let bone_csv = dir.join("bones.csv");
        let morph_csv = dir.join("morphs.csv");

        let mut motion = VmdMotion::default();
        let mut bt = BoneTrack::new();
        bt.insert(BoneKeyframe {
            frame: 12,
            position: Vec3::new(1.0, 2.0, 3.0),
            rotation: Quat::from_rotation_x(0.3).normalize(),
            interpolation: BoneInterpolation {
                x: CubicBezier::new(10, 20, 100, 110),
                ..Default::default()
            },
        });
        motion.bones.insert("センター".to_string(), bt);
        motion
            .morphs
            .entry("あ".to_string())
            .or_default()
            .insert(MorphKeyframe {
                frame: 5,
                weight: 0.8,
            });

        assert_eq!(
            write_bones_csv(&motion, &bone_csv, CsvEncoding::Utf8).unwrap(),
            1
        );
        assert_eq!(
            write_morphs_csv(&motion, &morph_csv, CsvEncoding::ShiftJis).unwrap(),
            1
        );

        let mut loaded = VmdMotion::default();
        assert_eq!(read_bones_csv(&bone_csv, &mut loaded).unwrap(), 1);
        assert_eq!(read_morphs_csv(&morph_csv, &mut loaded).unwrap(), 1);
        assert_eq!(loaded.bones["センター"].get(12).unwrap().position, Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(loaded.morphs["あ"].evaluate(5), 0.8);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
