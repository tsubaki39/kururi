use glam::{DMat4, DVec3};
use kururi_mmd::RigidBodyShape;

use crate::math::EPSILON;
use crate::rig::RigRigidBody;

/// Candidate push-out axis in rigid-body local space.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AvoidanceAxis {
    /// Push outward away from torso center (`+X` for left arm, `-X` for right arm).
    OutwardX,
    /// Push toward model front (`-Z` in MMD coordinates).
    FrontNegZ,
    /// Push toward model back (`+Z` in MMD coordinates).
    BackPosZ,
}

/// World-space transform of a rigid body evaluated at a specific animation frame.
#[derive(Debug, Clone, Copy)]
pub struct RigidBodyWorldTransform {
    /// World transform including rigid-body local rotation (used for Box and Capsule).
    pub rotated_matrix: DMat4,
    pub inv_rotated_matrix: DMat4,
    /// World transform aligned with the parent bone (without shape rotation; used for Sphere).
    pub bone_aligned_matrix: DMat4,
    pub inv_bone_aligned_matrix: DMat4,
    /// World-space origin of the rigid body.
    pub origin: DVec3,
}

impl RigidBodyWorldTransform {
    /// Computes the world-space transform of `rb` given its attached bone's rest position and
    /// animated world matrix `bone_world_mat`.
    pub fn evaluate(rb: &RigRigidBody, bone_rest_pos: DVec3, bone_world_mat: DMat4) -> Self {
        let local_offset = rb.position - bone_rest_pos;
        let bone_aligned_matrix = bone_world_mat * DMat4::from_translation(local_offset);
        let rotated_matrix = bone_aligned_matrix * DMat4::from_quat(rb.rotation);
        let origin = bone_aligned_matrix.transform_point3(DVec3::ZERO);
        Self {
            rotated_matrix,
            inv_rotated_matrix: rotated_matrix.inverse(),
            bone_aligned_matrix,
            inv_bone_aligned_matrix: bone_aligned_matrix.inverse(),
            origin,
        }
    }
}

/// Result of querying a 3D arm point against a rigid body's SDF.
#[derive(Debug, Clone, Copy)]
pub struct CollisionQuery {
    /// True when the point penetrates the inner core volume.
    pub is_colliding: bool,
    /// True when the point lies inside the outer proximity buffer (for block continuity).
    pub is_near: bool,
    /// Push-out distance & world target point for `[OutwardX, FrontNegZ, BackPosZ]`.
    pub candidates: [(AvoidanceAxis, f64, DVec3); 3],
}

impl CollisionQuery {
    pub fn candidate_for(&self, axis: AvoidanceAxis) -> (f64, DVec3) {
        for &(a, d, p) in &self.candidates {
            if a == axis {
                return (d, p);
            }
        }
        (self.candidates[0].1, self.candidates[0].2)
    }
}

/// Clamps a candidate avoidance point to stay within `max_reach` of `arm_root_world`.
#[inline]
fn clamp_to_arm_reach(
    candidate_world: DVec3,
    arm_root_world: DVec3,
    max_reach: f64,
    reach_safety: f64,
) -> DVec3 {
    let rel = candidate_world - arm_root_world;
    let len = rel.length();
    let limit = (max_reach * reach_safety).max(1e-4);
    if len > limit && len > EPSILON {
        arm_root_world + (rel / len) * limit
    } else {
        candidate_world
    }
}

/// Evaluates exact analytical collision and surface push-out candidates for `point_world`
/// against rigid body `rb` positioned at `xform`.
pub fn query_rigidbody_collision(
    rb: &RigRigidBody,
    xform: &RigidBodyWorldTransform,
    point_world: DVec3,
    arm_root_world: DVec3,
    max_arm_reach: f64,
    margin_scale: f64,
    is_left_arm: bool,
) -> CollisionQuery {
    let h_sign = if is_left_arm { 1.0 } else { -1.0 };
    let inner_scale = (margin_scale - 0.02).max(0.5);
    let outer_scale = (margin_scale + 0.04).max(inner_scale + 0.02);

    match rb.shape {
        RigidBodyShape::Sphere => query_sphere(
            rb.size.x.max(1e-4),
            xform,
            point_world,
            arm_root_world,
            max_arm_reach,
            inner_scale,
            outer_scale,
            h_sign,
        ),
        RigidBodyShape::Box => query_box(
            rb.size,
            xform,
            point_world,
            arm_root_world,
            max_arm_reach,
            inner_scale,
            outer_scale,
            h_sign,
        ),
        RigidBodyShape::Capsule => query_capsule(
            rb.size.x.max(1e-4),
            rb.size.y.max(0.0),
            xform,
            point_world,
            arm_root_world,
            max_arm_reach,
            inner_scale,
            outer_scale,
            h_sign,
        ),
    }
}

#[allow(clippy::too_many_arguments)]
fn query_sphere(
    radius: f64,
    xform: &RigidBodyWorldTransform,
    point_world: DVec3,
    arm_root_world: DVec3,
    max_arm_reach: f64,
    inner_scale: f64,
    outer_scale: f64,
    h_sign: f64,
) -> CollisionQuery {
    let local = xform.inv_bone_aligned_matrix.transform_point3(point_world);
    let dist = local.length();
    let r_inner = radius * inner_scale;
    let r_outer = radius * outer_scale;

    let is_colliding = dist < r_inner;
    let is_near = dist <= r_outer;

    if !is_colliding && !is_near {
        return CollisionQuery {
            is_colliding: false,
            is_near: false,
            candidates: [
                (AvoidanceAxis::OutwardX, 0.0, point_world),
                (AvoidanceAxis::FrontNegZ, 0.0, point_world),
                (AvoidanceAxis::BackPosZ, 0.0, point_world),
            ],
        };
    }

    // Horizontal cross-section radius at current local Y
    let slice_r = (r_outer * r_outer - local.y * local.y).max(0.0).sqrt();

    let x_target_local = DVec3::new(
        (slice_r * slice_r - local.z * local.z)
            .max(0.0)
            .sqrt()
            .max(slice_r * 0.5)
            * h_sign,
        local.y,
        local.z,
    );
    let z_front_local = DVec3::new(
        local.x,
        local.y,
        -(slice_r * slice_r - local.x * local.x)
            .max(0.0)
            .sqrt()
            .max(slice_r * 0.5),
    );
    let z_back_local = DVec3::new(
        local.x,
        local.y,
        (slice_r * slice_r - local.x * local.x)
            .max(0.0)
            .sqrt()
            .max(slice_r * 0.5),
    );

    let to_candidate = |axis: AvoidanceAxis, cand_local: DVec3| -> (AvoidanceAxis, f64, DVec3) {
        let world_raw = xform.bone_aligned_matrix.transform_point3(cand_local);
        let world = clamp_to_arm_reach(world_raw, arm_root_world, max_arm_reach, 0.98);
        let cost = world.distance(point_world);
        (axis, cost, world)
    };

    CollisionQuery {
        is_colliding,
        is_near,
        candidates: [
            to_candidate(AvoidanceAxis::OutwardX, x_target_local),
            to_candidate(AvoidanceAxis::FrontNegZ, z_front_local),
            to_candidate(AvoidanceAxis::BackPosZ, z_back_local),
        ],
    }
}

#[allow(clippy::too_many_arguments)]
fn query_box(
    half_extents: DVec3,
    xform: &RigidBodyWorldTransform,
    point_world: DVec3,
    arm_root_world: DVec3,
    max_arm_reach: f64,
    inner_scale: f64,
    outer_scale: f64,
    h_sign: f64,
) -> CollisionQuery {
    let local = xform.inv_rotated_matrix.transform_point3(point_world);
    let hi = half_extents * inner_scale;
    let ho = half_extents * outer_scale;

    let is_colliding = local.x.abs() < hi.x && local.y.abs() < hi.y && local.z.abs() < hi.z;
    let is_near = local.x.abs() <= ho.x && local.y.abs() <= ho.y && local.z.abs() <= ho.z;

    if !is_colliding && !is_near {
        return CollisionQuery {
            is_colliding: false,
            is_near: false,
            candidates: [
                (AvoidanceAxis::OutwardX, 0.0, point_world),
                (AvoidanceAxis::FrontNegZ, 0.0, point_world),
                (AvoidanceAxis::BackPosZ, 0.0, point_world),
            ],
        };
    }

    let x_local = DVec3::new(ho.x * h_sign, local.y, local.z);
    let z_front_local = DVec3::new(local.x, local.y, -ho.z);
    let z_back_local = DVec3::new(local.x, local.y, ho.z);

    let to_candidate = |axis: AvoidanceAxis, cand_local: DVec3| -> (AvoidanceAxis, f64, DVec3) {
        let world_raw = xform.rotated_matrix.transform_point3(cand_local);
        let world = clamp_to_arm_reach(world_raw, arm_root_world, max_arm_reach, 0.98);
        let cost = world.distance(point_world);
        (axis, cost, world)
    };

    CollisionQuery {
        is_colliding,
        is_near,
        candidates: [
            to_candidate(AvoidanceAxis::OutwardX, x_local),
            to_candidate(AvoidanceAxis::FrontNegZ, z_front_local),
            to_candidate(AvoidanceAxis::BackPosZ, z_back_local),
        ],
    }
}

#[allow(clippy::too_many_arguments)]
fn query_capsule(
    radius: f64,
    height: f64,
    xform: &RigidBodyWorldTransform,
    point_world: DVec3,
    arm_root_world: DVec3,
    max_arm_reach: f64,
    inner_scale: f64,
    outer_scale: f64,
    h_sign: f64,
) -> CollisionQuery {
    let local = xform.inv_rotated_matrix.transform_point3(point_world);
    let half_h = (height * 0.5).max(0.0);
    let clamped_y = local.y.clamp(-half_h, half_h);
    let closest_on_axis = DVec3::new(0.0, clamped_y, 0.0);
    let radial = local - closest_on_axis;
    let dist = radial.length();

    let r_inner = radius * inner_scale;
    let r_outer = radius * outer_scale;
    let is_colliding = dist < r_inner;
    let is_near = dist <= r_outer;

    if !is_colliding && !is_near {
        return CollisionQuery {
            is_colliding: false,
            is_near: false,
            candidates: [
                (AvoidanceAxis::OutwardX, 0.0, point_world),
                (AvoidanceAxis::FrontNegZ, 0.0, point_world),
                (AvoidanceAxis::BackPosZ, 0.0, point_world),
            ],
        };
    }

    let dy = local.y - clamped_y;
    let slice_r = (r_outer * r_outer - dy * dy).max(0.0).sqrt();

    let x_local = DVec3::new(
        (slice_r * slice_r - local.z * local.z)
            .max(0.0)
            .sqrt()
            .max(slice_r * 0.5)
            * h_sign,
        local.y,
        local.z,
    );
    let z_front_local = DVec3::new(
        local.x,
        local.y,
        -(slice_r * slice_r - local.x * local.x)
            .max(0.0)
            .sqrt()
            .max(slice_r * 0.5),
    );
    let z_back_local = DVec3::new(
        local.x,
        local.y,
        (slice_r * slice_r - local.x * local.x)
            .max(0.0)
            .sqrt()
            .max(slice_r * 0.5),
    );

    let to_candidate = |axis: AvoidanceAxis, cand_local: DVec3| -> (AvoidanceAxis, f64, DVec3) {
        let world_raw = xform.rotated_matrix.transform_point3(cand_local);
        let world = clamp_to_arm_reach(world_raw, arm_root_world, max_arm_reach, 0.98);
        let cost = world.distance(point_world);
        (axis, cost, world)
    };

    CollisionQuery {
        is_colliding,
        is_near,
        candidates: [
            to_candidate(AvoidanceAxis::OutwardX, x_local),
            to_candidate(AvoidanceAxis::FrontNegZ, z_front_local),
            to_candidate(AvoidanceAxis::BackPosZ, z_back_local),
        ],
    }
}

/// Helper to build a default `RigidBodyWorldTransform` at the origin for testing.
#[cfg(test)]
fn identity_xform() -> RigidBodyWorldTransform {
    RigidBodyWorldTransform {
        rotated_matrix: DMat4::IDENTITY,
        inv_rotated_matrix: DMat4::IDENTITY,
        bone_aligned_matrix: DMat4::IDENTITY,
        inv_bone_aligned_matrix: DMat4::IDENTITY,
        origin: DVec3::ZERO,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rig::BoneId;
    use glam::DQuat;

    fn mk_rb(shape: RigidBodyShape, size: DVec3) -> RigRigidBody {
        RigRigidBody {
            name: "test".into(),
            bone_id: BoneId(0),
            shape,
            size,
            position: DVec3::ZERO,
            rotation: DQuat::IDENTITY,
            is_chibi: false,
        }
    }

    #[test]
    fn sphere_box_capsule_collision_and_pushout() {
        let xform = identity_xform();
        let arm_root = DVec3::new(3.0, 0.0, 0.0);

        // Sphere radius 2.0: point at (0.5, 0.0, -0.5) must collide and push outside
        let sp = mk_rb(RigidBodyShape::Sphere, DVec3::new(2.0, 0.0, 0.0));
        let q_sp = query_rigidbody_collision(
            &sp,
            &xform,
            DVec3::new(0.5, 0.0, -0.5),
            arm_root,
            10.0,
            1.05,
            true,
        );
        assert!(q_sp.is_colliding);
        let (_, push_x) = q_sp.candidate_for(AvoidanceAxis::OutwardX);
        assert!(push_x.length() >= 2.0, "pushed point still inside sphere: {push_x:?}");

        // Box half-extents (1.0, 2.0, 1.0): point inside vs outside
        let bx = mk_rb(RigidBodyShape::Box, DVec3::new(1.0, 2.0, 1.0));
        let q_in = query_rigidbody_collision(
            &bx,
            &xform,
            DVec3::new(0.2, 0.0, -0.8),
            arm_root,
            10.0,
            1.05,
            true,
        );
        assert!(q_in.is_colliding);
        let (d_front, p_front) = q_in.candidate_for(AvoidanceAxis::FrontNegZ);
        let (d_back, _) = q_in.candidate_for(AvoidanceAxis::BackPosZ);
        assert!(d_front < d_back);
        assert!(p_front.z <= -1.05);

        let q_out = query_rigidbody_collision(
            &bx,
            &xform,
            DVec3::new(5.0, 0.0, 0.0),
            arm_root,
            10.0,
            1.05,
            true,
        );
        assert!(!q_out.is_colliding && !q_out.is_near);

        // Capsule radius 1.0, height 4.0: point near top cap
        let cap = mk_rb(RigidBodyShape::Capsule, DVec3::new(1.0, 4.0, 0.0));
        let q_cap = query_rigidbody_collision(
            &cap,
            &xform,
            DVec3::new(0.3, 1.5, 0.0),
            arm_root,
            10.0,
            1.05,
            true,
        );
        assert!(q_cap.is_colliding);
        let (_, p_out) = q_cap.candidate_for(AvoidanceAxis::OutwardX);
        assert!(p_out.x >= 1.05);
    }
}
