use std::f64::consts::FRAC_PI_2;

use glam::{DMat3, DQuat, DVec3};

pub const EPSILON: f64 = 1e-7;

#[inline]
pub fn is_almost_zero(v: f64) -> bool {
    v.abs() < EPSILON
}

/// Replaces NaN / infinite components with `0.0`.
#[inline]
pub fn sanitize_vec3(v: DVec3) -> DVec3 {
    DVec3::new(
        if v.x.is_finite() { v.x } else { 0.0 },
        if v.y.is_finite() { v.y } else { 0.0 },
        if v.z.is_finite() { v.z } else { 0.0 },
    )
}

/// Normalizes a quaternion safely, falling back to `DQuat::IDENTITY` on degenerate inputs.
#[inline]
pub fn sanitize_quat(q: DQuat) -> DQuat {
    let x = if q.x.is_finite() { q.x } else { 0.0 };
    let y = if q.y.is_finite() { q.y } else { 0.0 };
    let z = if q.z.is_finite() { q.z } else { 0.0 };
    let w = if q.w.is_finite() { q.w } else { 1.0 };
    let clean = DQuat::from_xyzw(x, y, z, w);
    let len_sq = clean.length_squared();
    if len_sq > 1e-14 {
        clean / len_sq.sqrt()
    } else {
        DQuat::IDENTITY
    }
}

/// Converts a quaternion to Qt-style YXZ Euler angles in degrees `(pitch_x, yaw_y, roll_z)`.
pub fn quat_to_euler_qt(q: DQuat) -> DVec3 {
    let q = sanitize_quat(q);
    let (xp, yp, zp, wp) = (q.x, q.y, q.z, q.w);
    let xx = xp * xp;
    let xy = xp * yp;
    let xz = xp * zp;
    let xw = xp * wp;
    let yy = yp * yp;
    let yz = yp * zp;
    let yw = yp * wp;
    let zz = zp * zp;
    let zw = zp * wp;

    let pitch = (-2.0 * (yz - xw)).clamp(-1.0, 1.0).asin();
    let (yaw, roll) = if pitch < FRAC_PI_2 - 1e-12 {
        if pitch > -FRAC_PI_2 + 1e-12 {
            let yaw = (2.0 * (xz + yw)).atan2(1.0 - 2.0 * (xx + yy));
            let roll = (2.0 * (xy + zw)).atan2(1.0 - 2.0 * (xx + zz));
            (yaw, roll)
        } else {
            let yaw = -(-2.0 * (xy - zw)).atan2(1.0 - 2.0 * (yy + zz));
            (yaw, 0.0)
        }
    } else {
        let yaw = (-2.0 * (xy - zw)).atan2(1.0 - 2.0 * (yy + zz));
        (yaw, 0.0)
    };

    DVec3::new(pitch.to_degrees(), yaw.to_degrees(), roll.to_degrees())
}

/// Converts a quaternion to MMD UI Euler degrees `(x, -y, -z)`.
#[inline]
pub fn quat_to_euler_mmd(q: DQuat) -> DVec3 {
    let e = quat_to_euler_qt(q);
    DVec3::new(e.x, -e.y, -e.z)
}

/// Constructs a quaternion from Qt-style YXZ Euler angles in degrees `(pitch_x, yaw_y, roll_z)`.
pub fn quat_from_euler_qt(pitch_deg: f64, yaw_deg: f64, roll_deg: f64) -> DQuat {
    let p = pitch_deg.to_radians() * 0.5;
    let y = yaw_deg.to_radians() * 0.5;
    let r = roll_deg.to_radians() * 0.5;

    let (sy, cy) = y.sin_cos();
    let (sr, cr) = r.sin_cos();
    let (sp, cp) = p.sin_cos();

    let c1c2 = cy * cr;
    let s1s2 = sy * sr;

    let w = c1c2 * cp + s1s2 * sp;
    let x = c1c2 * sp + s1s2 * cp;
    let y_out = sy * cr * cp - cy * sr * sp;
    let z = cy * sr * cp - sy * cr * sp;

    sanitize_quat(DQuat::from_xyzw(x, y_out, z, w))
}

/// Constructs a quaternion from MMD UI Euler degrees `(x, y, z)`.
#[inline]
pub fn quat_from_euler_mmd(euler_deg: DVec3) -> DQuat {
    quat_from_euler_qt(euler_deg.x, -euler_deg.y, -euler_deg.z)
}

/// Computes the shortest-arc rotation quaternion aligning `from` onto `to`.
pub fn quat_rotation_to(from: DVec3, to: DVec3) -> DQuat {
    let f_len = from.length();
    let t_len = to.length();
    if f_len < EPSILON || t_len < EPSILON {
        return DQuat::IDENTITY;
    }
    let v0 = from / f_len;
    let v1 = to / t_len;
    let d = v0.dot(v1) + 1.0;

    if is_almost_zero(d) {
        let mut axis = DVec3::X.cross(v0);
        if is_almost_zero(axis.length_squared()) {
            axis = DVec3::Y.cross(v0);
        }
        axis = axis.normalize();
        return DQuat::from_xyzw(axis.x, axis.y, axis.z, 0.0);
    }

    let s = (2.0 * d).sqrt();
    let axis = v0.cross(v1) / s;
    sanitize_quat(DQuat::from_xyzw(axis.x, axis.y, axis.z, s * 0.5))
}

/// Builds a rotation aligning `+Z` with `direction` and `+Y` approximately with `up`.
pub fn quat_from_direction(direction: DVec3, up: DVec3) -> DQuat {
    if direction.length_squared() < EPSILON * EPSILON {
        return DQuat::IDENTITY;
    }
    let z_axis = direction.normalize();
    let x_raw = up.cross(z_axis);
    if is_almost_zero(x_raw.length_squared()) {
        return quat_rotation_to(DVec3::Z, z_axis);
    }
    let x_axis = x_raw.normalize();
    let y_axis = z_axis.cross(x_axis);
    let rot3 = DMat3::from_cols(x_axis, y_axis, z_axis);
    sanitize_quat(DQuat::from_mat3(&rot3))
}

/// Returns the unsigned rotation angle in degrees `[0, 360]`.
#[inline]
pub fn quat_to_degree(q: DQuat) -> f64 {
    let q = sanitize_quat(q);
    (2.0 * q.w.clamp(-1.0, 1.0).acos()).to_degrees()
}

/// Returns the signed rotation angle in degrees around `local_axis` in `[-180, 180]`.
pub fn quat_to_degree_signed(q: DQuat, local_axis: DVec3) -> f64 {
    let q = sanitize_quat(q);
    let axis_norm = local_axis.normalize_or_zero();
    if axis_norm.length_squared() < EPSILON {
        return 0.0;
    }
    let (q_axis, angle) = q.to_axis_angle();
    let sign = if q_axis.dot(axis_norm) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let mut deg = angle.to_degrees() * sign;
    if deg > 180.0 {
        deg -= 360.0;
    } else if deg < -180.0 {
        deg += 360.0;
    }
    deg
}

/// Twist/swing decomposition of a bone rotation relative to its local X axis.
#[derive(Debug, Clone, Copy)]
pub struct LocalQuatDecomp {
    /// Twist around the bone's local X axis.
    pub x: DQuat,
    /// Swing around the bone's local Y axis.
    pub y: DQuat,
    /// Swing around the bone's local Z axis.
    pub z: DQuat,
    /// Combined YZ swing (twist-free).
    pub yz: DQuat,
}

/// Decomposes quaternion `q` into twist (`x`) along `global_x_axis` and swing (`y`, `z`, `yz`)
/// such that `y * x * z ≈ q`.
pub fn separate_local_quat(q: DQuat, global_x_axis: DVec3) -> LocalQuatDecomp {
    let q = sanitize_quat(q);
    let gx = global_x_axis.normalize_or_zero();
    if gx.length_squared() < EPSILON {
        return LocalQuatDecomp {
            x: DQuat::IDENTITY,
            y: DQuat::IDENTITY,
            z: DQuat::IDENTITY,
            yz: DQuat::IDENTITY,
        };
    }

    let local_axis = DVec3::X;
    let global_to_local = quat_rotation_to(gx, local_axis);
    let local_to_global = quat_rotation_to(local_axis, gx);

    // 1. Extract twist-free YZ swing
    let rotated_x = q * gx;
    let yz = quat_rotation_to(gx, rotated_x);

    // 2. Project YZ swing into the XY plane in local coordinates to isolate Z swing
    let local_dir = (yz * global_to_local) * local_axis;
    let projected_z = DVec3::new(local_dir.x, local_dir.y, 0.0);
    let local_z = if projected_z.length_squared() > EPSILON * EPSILON {
        quat_rotation_to(local_axis, projected_z)
    } else {
        DQuat::IDENTITY
    };
    let z = sanitize_quat(local_z * local_to_global);

    // 3. Extract pure Y swing with twist cancelled
    let rem_y = sanitize_quat(yz * z.inverse());
    let y_vec = rem_y * gx;
    let y = quat_rotation_to(gx, y_vec);

    // 4. Recompute exact X twist so that y * x * z == q
    let x = sanitize_quat(y.inverse() * q * z.inverse());

    LocalQuatDecomp { x, y, z, yz }
}

/// Projects a rotation quaternion onto a bone's fixed axis (e.g., twist bones `腕捩` / `手捩`).
pub fn project_fixed_axis(bone_name: &str, fixed_axis: DVec3, rot: DQuat) -> DQuat {
    let axis = fixed_axis.normalize_or_zero();
    if axis.length_squared() < EPSILON {
        return sanitize_quat(rot);
    }
    let mut r = sanitize_quat(rot);
    if r.w < 0.0 {
        r = -r;
    }

    // Preserve canonical MMD left/right twist direction conventions
    let is_right = bone_name.contains('右') || bone_name.to_ascii_lowercase().contains("right");
    let is_left = bone_name.contains('左') || bone_name.to_ascii_lowercase().contains("left");
    let flip = (is_right && ((r.x > 0.0 && axis.x <= 0.0) || (r.x < 0.0 && axis.x > 0.0)))
        || (is_left && ((r.x < 0.0 && axis.x >= 0.0) || (r.x > 0.0 && axis.x < 0.0)));
    if flip {
        r = sanitize_quat(DQuat::from_xyzw(-r.x, r.y, r.z, -r.w));
    }

    // Project quaternion onto fixed axis via swing-twist extraction
    let proj = DVec3::new(r.x, r.y, r.z).dot(axis) * axis;
    let twist = DQuat::from_xyzw(proj.x, proj.y, proj.z, r.w);
    sanitize_quat(twist)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_mmd_roundtrip() {
        let euler = DVec3::new(25.0, -40.0, 15.0);
        let q = quat_from_euler_mmd(euler);
        let recovered = quat_to_euler_mmd(q);
        assert!((euler - recovered).length() < 1e-6);
    }

    #[test]
    fn rotation_to_handles_antiparallel() {
        let q = quat_rotation_to(DVec3::X, -DVec3::X);
        let mapped = q * DVec3::X;
        assert!((mapped + DVec3::X).length() < 1e-9);
    }

    #[test]
    fn separate_local_quat_reconstructs_original() {
        let gx = DVec3::new(0.8, -0.6, 0.0).normalize();
        let q = quat_from_euler_qt(30.0, -25.0, 40.0);
        let decomp = separate_local_quat(q, gx);
        let rebuilt = decomp.y * decomp.x * decomp.z;
        // Quaternions q and -q represent the same rotation
        assert!(q.dot(rebuilt).abs() > 0.99999);
    }
}
