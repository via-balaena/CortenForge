//! Ray casting for physics queries.
//!
//! This module provides ray casting functionality for distance queries against
//! collision shapes, for visibility checks and other distance-based queries.
//! [`raycast_scene`] and a site's rangefinder (`sensor::ray_geom`) both cast
//! MuJoCo 3.5.0's `mj_ray` (`engine_ray.c:1308-1351`) throughout:
//! `ray_eliminate` (`:68-99`: body exclusion, zero-alpha exclusion with
//! material-over-geom precedence, static/world-welded/mocap exclusion when
//! `!include_static`, and `0..=5` group clamping), `mju_rayGeom` on primitives
//! (a plane bounded along each positive size axis and hit on its +z front face
//! only), `mj_rayMesh` down a mesh's BVH (`Model::mesh_bvhadr`),
//! `mj_rayHfield` centred on the height-field geom, `mj_raySdf` on a signed
//! distance field loaded from MJCF, and `raycast_geom`'s grid march on a
//! signed distance field given a shape of its own (`Model::shape_data`,
//! registry `D-SDF-RAY`).
//!
//! [`raycast_shape`] casts a standalone [`Shape`] in its own frame through
//! [`cf_geometry::ray_cast`] (supporting all 10 `cf-geometry` shape types,
//! with an unbounded double-sided plane and a height-field grid from the
//! pose's origin).

use nalgebra::{Point3, Rotation3, UnitQuaternion, UnitVector3, Vector3};
use sim_types::Pose;

use cf_geometry::{Ray, Shape, ray_cast, ray_triangle};

use crate::collision::sdf_collide::is_loaded_sdf;
use crate::sensor::{mj_ray_hfield, mj_ray_mesh, mj_ray_sdf, ray_geom_with_normal};
use crate::types::{Data, GeomType, Model};

/// Result of a ray cast against a shape.
#[derive(Debug, Clone, Copy)]
pub struct RaycastHit {
    /// Distance from ray origin to hit point.
    pub distance: f64,
    /// Hit point in world coordinates.
    pub point: Point3<f64>,
    /// Surface normal at hit point (pointing away from surface).
    pub normal: Vector3<f64>,
}

impl RaycastHit {
    /// Create a new ray hit.
    #[must_use]
    pub fn new(distance: f64, point: Point3<f64>, normal: Vector3<f64>) -> Self {
        Self {
            distance,
            point,
            normal,
        }
    }
}

/// Safe vector normalization with fallback.
/// Returns the normalized vector if norm > threshold, otherwise returns the fallback.
#[inline]
fn safe_normalize(v: &Vector3<f64>, fallback: Vector3<f64>) -> Vector3<f64> {
    let n = v.norm();
    if n > 1e-10 { v / n } else { fallback }
}

/// Cast a ray against a collision shape.
///
/// Transforms the ray to the shape's local frame, delegates to
/// [`cf_geometry::ray_cast`] for the intersection test, and transforms
/// the result back to world coordinates.
///
/// # Arguments
///
/// * `shape` - The collision shape to test
/// * `shape_pose` - World pose of the shape
/// * `ray_origin` - Ray origin in world coordinates
/// * `ray_direction` - Ray direction (unit vector) in world coordinates
/// * `max_distance` - Maximum ray distance
///
/// # Returns
///
/// The closest ray hit, or `None` if the ray doesn't intersect within `max_distance`.
#[must_use]
pub fn raycast_shape(
    shape: &Shape,
    shape_pose: &Pose,
    ray_origin: Point3<f64>,
    ray_direction: UnitVector3<f64>,
    max_distance: f64,
) -> Option<RaycastHit> {
    // Transform ray to shape's local space
    let local_origin = shape_pose.inverse_transform_point(&ray_origin);
    let local_dir = shape_pose.inverse_transform_vector(ray_direction.as_ref());
    let local_ray = Ray::new(local_origin, local_dir);

    // Delegate to cf-geometry (all 10 shapes, local-space)
    let hit = ray_cast(&local_ray, shape, max_distance)?;

    // Transform hit back to world space
    let world_point = shape_pose.transform_point(&hit.point);
    let world_normal = safe_normalize(&shape_pose.transform_vector(&hit.normal), hit.normal);
    Some(RaycastHit::new(hit.distance, world_point, world_normal))
}

/// Ray-triangle mesh intersection using BVH with early termination.
///
/// Uses `query_ray_closest` for optimal pruning: as closer hits are found,
/// distant BVH nodes are automatically culled. This is O(log n) average case.
#[must_use]
pub fn raycast_triangle_mesh_data(
    pose: &Pose,
    data: &crate::mesh::TriangleMeshData,
    ray_origin: Point3<f64>,
    ray_direction: UnitVector3<f64>,
    max_distance: f64,
) -> Option<RaycastHit> {
    // Validate max_distance
    if !max_distance.is_finite() || max_distance <= 0.0 {
        return None;
    }

    // Transform ray to local space
    let inv_pose = pose.inverse();
    let local_origin = inv_pose.transform_point(&ray_origin);
    let local_dir = inv_pose.transform_vector(ray_direction.as_ref());

    // Check for degenerate ray (zero direction after transform)
    let dir_norm = local_dir.norm();
    if dir_norm < 1e-10 {
        return None;
    }

    let local_ray = Ray::new(local_origin, local_dir);

    // Use BVH with early termination if available
    if let Some(bvh) = data.bvh() {
        // Precompute inverse direction for slab test
        // IEEE 754: 1.0/0.0 = ±∞, which the slab test handles correctly for axis-aligned rays
        let ray_dir_inv = Vector3::new(1.0 / local_dir.x, 1.0 / local_dir.y, 1.0 / local_dir.z);

        // Track the closest hit for both result and early termination
        let mut closest_hit: Option<(f64, Point3<f64>, Vector3<f64>)> = None;
        let mut cutoff = max_distance;

        // Use query_ray_closest with a callback that tests triangles and updates cutoff
        let result = bvh.query_ray_closest(&local_origin, &ray_dir_inv, max_distance, |tri_idx| {
            let (v0, v1, v2) = data.triangle_vertices(tri_idx)?;

            if let Some(hit) = ray_triangle(&local_ray, v0, v1, v2, cutoff)
                && hit.distance < cutoff
            {
                cutoff = hit.distance;
                closest_hit = Some((hit.distance, hit.point, hit.normal));
                return Some(hit.distance);
            }
            None
        });

        // Use either the callback result or our tracked closest_hit
        let hit = closest_hit.or_else(|| {
            result.and_then(|(tri_idx, _)| {
                let (v0, v1, v2) = data.triangle_vertices(tri_idx)?;
                let h = ray_triangle(&local_ray, v0, v1, v2, max_distance)?;
                Some((h.distance, h.point, h.normal))
            })
        });

        hit.map(|(t, local_pt, local_normal)| {
            let world_pt = pose.transform_point(&local_pt);
            let world_normal = safe_normalize(&pose.transform_vector(&local_normal), local_normal);
            RaycastHit::new(t, world_pt, world_normal)
        })
    } else {
        // Fallback: brute force test all triangles
        let mut closest_hit: Option<(f64, Point3<f64>, Vector3<f64>)> = None;

        for (face_idx, face) in data.triangles().iter().enumerate() {
            let v0 = data.vertices()[face[0] as usize];
            let v1 = data.vertices()[face[1] as usize];
            let v2 = data.vertices()[face[2] as usize];
            let _ = face_idx; // Index available if needed
            let cutoff = closest_hit.as_ref().map_or(max_distance, |h| h.0);

            if let Some(hit) = ray_triangle(&local_ray, v0, v1, v2, cutoff)
                && (closest_hit.is_none()
                    || hit.distance < closest_hit.as_ref().map_or(f64::MAX, |h| h.0))
            {
                closest_hit = Some((hit.distance, hit.point, hit.normal));
            }
        }

        closest_hit.map(|(t, local_pt, local_normal)| {
            let world_pt = pose.transform_point(&local_pt);
            let world_normal = safe_normalize(&pose.transform_vector(&local_normal), local_normal);
            RaycastHit::new(t, world_pt, world_normal)
        })
    }
}

/// Result of a scene-level ray cast, identifying both the hit geom and
/// the intersection details.
#[derive(Debug, Clone, Copy)]
pub struct SceneRayHit {
    /// Index of the geom that was hit.
    pub geom_id: usize,
    /// Intersection details in world coordinates.
    pub hit: RaycastHit,
}

/// Build a world-space [`Pose`] from a geom's position and rotation matrix.
fn geom_pose(data: &Data, geom_id: usize) -> Pose {
    let pos = data.geom_xpos[geom_id];
    let mat = data.geom_xmat[geom_id];
    let quat = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(mat));
    Pose::from_position_rotation(Point3::from(pos), quat)
}

/// Track a closer hit, tightening the search cutoff.
#[inline]
fn track_closest(
    hit: RaycastHit,
    geom_id: usize,
    cutoff: &mut f64,
    closest: &mut Option<SceneRayHit>,
) {
    if hit.distance < *cutoff {
        *cutoff = hit.distance;
        *closest = Some(SceneRayHit { geom_id, hit });
    }
}

/// Whether `mj_ray` skips `geom_id` (`ray_eliminate`, `engine_ray.c:68-99`).
fn ray_eliminate(
    model: &Model,
    geom_id: usize,
    include_static: bool,
    bodyexclude: Option<usize>,
    geomgroup: Option<&[bool; 6]>,
) -> bool {
    let body = model.geom_body[geom_id];
    if bodyexclude == Some(body) {
        return true;
    }
    let alpha = match model.geom_matid.get(geom_id).copied().flatten() {
        Some(mat) => model.mat_rgba[mat][3],
        None => model.geom_rgba.get(geom_id).map_or(1.0, |c| c[3]),
    };
    if alpha == 0.0 {
        return true;
    }
    if !include_static
        && model
            .body_weldid
            .get(body)
            .copied()
            .unwrap_or_else(|| usize::from(body != 0))
            == 0
    {
        return true;
    }
    if let Some(groups) = geomgroup {
        let gid = usize::try_from(
            model
                .geom_group
                .get(geom_id)
                .copied()
                .unwrap_or(0)
                .clamp(0, 5),
        )
        .unwrap_or(0);
        if !groups[gid] {
            return true;
        }
    }
    false
}

/// Cast a ray against all geoms in the scene as MuJoCo 3.5.0's `mj_ray`
/// (`engine_ray.c:1308-1351`), returning the closest hit nearer than
/// `max_distance`.
///
/// # Filters (`ray_eliminate`, `engine_ray.c:68-99`)
///
/// - `include_static` — when `false`, skip geoms on bodies welded to the world
///   (`body_weldid == 0`, including `worldbody`, static child bodies, and
///   mocap bodies), matching MuJoCo's `flg_static`.
/// - `bodyexclude` — skip all geoms attached to this body (e.g., to avoid
///   self-intersection).
/// - Zero-alpha exclusion — a geom whose effective alpha is `0.0` (`mat_rgba`
///   when `geom_matid` is `Some`, else `geom_rgba`) is skipped.
/// - `geomgroup` — 6-element boolean array. A geom is skipped if
///   `!geomgroup[geom_group.clamp(0, 5)]`. Pass `None` to include all groups.
///
/// # Geoms
///
/// Primitives cast `mju_rayGeom` (a plane hits its +z front face only, bounded
/// along each positive `geom_size[0..2]` half-extent); meshes cast
/// `mj_rayMesh` down `Model::mesh_bvhadr`; height fields cast `mj_rayHfield`
/// centred on the geom (`hfield_size` sets the half-extents, top and base, and
/// `Model::hfield_data`'s grid counts set the cells, its own spacing ignored
/// and heights outside `0..=hfield_size[2]` met as `mj_rayHfield` meets them);
/// signed distance fields loaded from MJCF cast `mj_raySdf`, and those given
/// `Model::shape_data` cast their grid (`D-SDF-RAY`).
///
/// # Returns
///
/// The closest [`SceneRayHit`], or `None` if no geom is hit nearer than
/// `max_distance`.
// Mirrors MuJoCo's `mj_ray` parameter list (model, data, ray, cutoff, and `ray_eliminate` filters).
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn raycast_scene(
    model: &Model,
    data: &Data,
    ray_origin: Point3<f64>,
    ray_direction: UnitVector3<f64>,
    max_distance: f64,
    include_static: bool,
    bodyexclude: Option<usize>,
    geomgroup: Option<&[bool; 6]>,
) -> Option<SceneRayHit> {
    let mut closest: Option<SceneRayHit> = None;
    let mut cutoff = max_distance;

    for geom_id in 0..model.ngeom {
        if ray_eliminate(model, geom_id, include_static, bodyexclude, geomgroup) {
            continue;
        }
        if let Some(hit) = raycast_geom(model, data, geom_id, ray_origin, ray_direction, cutoff) {
            track_closest(hit, geom_id, &mut cutoff, &mut closest);
        }
    }

    closest
}

/// The hit `distance` along the ray from `origin` in `direction`, with
/// `normal`, where it is at or past the start and within `max_distance`.
fn hit_along(
    origin: Point3<f64>,
    direction: UnitVector3<f64>,
    distance: f64,
    normal: [f64; 3],
    max_distance: f64,
) -> Option<RaycastHit> {
    (distance >= 0.0 && distance <= max_distance).then(|| {
        RaycastHit::new(
            distance,
            origin + direction.into_inner() * distance,
            Vector3::from(normal),
        )
    })
}

/// Geom `geom_id`'s nearest hit along a ray within `max_distance`, as
/// [`raycast_scene`] casts it at each geom (`mj_ray`, `engine_ray.c:1329-1339`).
pub(crate) fn raycast_geom(
    model: &Model,
    data: &Data,
    geom_id: usize,
    ray_origin: Point3<f64>,
    ray_direction: UnitVector3<f64>,
    max_distance: f64,
) -> Option<RaycastHit> {
    let dir = ray_direction.into_inner();
    match model.geom_type[geom_id] {
        GeomType::Mesh => model.geom_mesh[geom_id].and_then(|mesh_id| {
            let (distance, normal) = mj_ray_mesh(
                model,
                mesh_id,
                &data.geom_xpos[geom_id],
                &data.geom_xmat[geom_id],
                &ray_origin.coords,
                &dir,
            );
            hit_along(ray_origin, ray_direction, distance, normal, max_distance)
        }),
        GeomType::Hfield => model.geom_hfield[geom_id].and_then(|hfield_id| {
            let (distance, normal) = mj_ray_hfield(
                &model.hfield_data[hfield_id],
                &model.hfield_size[hfield_id],
                &data.geom_xpos[geom_id],
                &data.geom_xmat[geom_id],
                &ray_origin.coords,
                &dir,
            );
            hit_along(ray_origin, ray_direction, distance, normal, max_distance)
        }),
        GeomType::Sdf if is_loaded_sdf(model, geom_id) => {
            let octree = model.mesh_data[model.geom_mesh[geom_id]?].octree()?;
            let (distance, normal) = mj_ray_sdf(
                octree,
                &model.geom_size[geom_id],
                &data.geom_xpos[geom_id],
                &data.geom_xmat[geom_id],
                &ray_origin.coords,
                &dir,
            );
            hit_along(ray_origin, ray_direction, distance, normal, max_distance)
        }
        GeomType::Sdf => model.geom_shape[geom_id].and_then(|shape_id| {
            let pose = geom_pose(data, geom_id);
            let shape = Shape::sdf(model.shape_data[shape_id].sdf_grid_arc());
            let rbound = model.geom_rbound[geom_id];
            let limit = if rbound > 0.0 {
                max_distance.min((ray_origin.coords - data.geom_xpos[geom_id]).norm() + rbound)
            } else {
                max_distance
            };
            raycast_shape(&shape, &pose, ray_origin, ray_direction, limit)
        }),
        geom_type => {
            let (distance, normal) = ray_geom_with_normal(
                &data.geom_xpos[geom_id],
                &data.geom_xmat[geom_id],
                &model.geom_size[geom_id],
                &ray_origin.coords,
                &dir,
                geom_type,
            );
            hit_along(ray_origin, ray_direction, distance, normal, max_distance)
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::float_cmp)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_raycast_sphere_hit() {
        let shape = Shape::sphere(1.0);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0).unwrap();

        assert_relative_eq!(hit.distance, 4.0, epsilon = 1e-6);
        assert_relative_eq!(hit.point.z, 4.0, epsilon = 1e-6);
        assert_relative_eq!(hit.normal.z, -1.0, epsilon = 1e-6);
    }

    #[test]
    fn test_raycast_sphere_miss() {
        let shape = Shape::sphere(1.0);
        let pose = Pose::from_position(Point3::new(5.0, 0.0, 0.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0);
        assert!(hit.is_none());
    }

    #[test]
    fn test_raycast_sphere_max_distance() {
        let shape = Shape::sphere(1.0);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 10.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        // Hit is at t=9, which is beyond max_distance=5
        let hit = raycast_shape(&shape, &pose, origin, direction, 5.0);
        assert!(hit.is_none());
    }

    #[test]
    fn test_raycast_plane_hit() {
        let shape = Shape::plane(Vector3::z(), 0.0);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0).unwrap();

        assert_relative_eq!(hit.distance, 5.0, epsilon = 1e-6);
        assert_relative_eq!(hit.normal.z, -1.0, epsilon = 1e-6);
    }

    #[test]
    fn test_raycast_plane_parallel() {
        let shape = Shape::plane(Vector3::z(), 0.0);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::x()); // Parallel to plane

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0);
        assert!(hit.is_none());
    }

    #[test]
    fn test_raycast_box_hit() {
        let shape = Shape::box_shape(Vector3::new(1.0, 1.0, 1.0));
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0).unwrap();

        assert_relative_eq!(hit.distance, 4.0, epsilon = 1e-6);
        assert_relative_eq!(hit.normal.z, -1.0, epsilon = 1e-6);
    }

    #[test]
    fn test_raycast_box_miss() {
        let shape = Shape::box_shape(Vector3::new(1.0, 1.0, 1.0));
        let pose = Pose::from_position(Point3::new(5.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0);
        assert!(hit.is_none());
    }

    #[test]
    fn test_raycast_capsule_hit_body() {
        let shape = Shape::capsule(2.0, 0.5);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0).unwrap();

        // Should hit the cap sphere at z = 5 - 2 - 0.5 = 2.5
        assert_relative_eq!(hit.distance, 2.5, epsilon = 1e-4);
    }

    #[test]
    fn test_raycast_cylinder_hit() {
        let shape = Shape::cylinder(1.0, 0.5);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0).unwrap();

        // Should hit the bottom cap at z = 5 - 1 = 4
        assert_relative_eq!(hit.distance, 4.0, epsilon = 1e-6);
        assert_relative_eq!(hit.normal.z, -1.0, epsilon = 1e-6);
    }

    #[test]
    fn test_raycast_ellipsoid_hit() {
        let shape = Shape::ellipsoid(Vector3::new(1.0, 1.0, 2.0));
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0).unwrap();

        // Should hit at z = 5 - 2 = 3
        assert_relative_eq!(hit.distance, 3.0, epsilon = 1e-4);
    }

    #[test]
    fn test_raycast_shape_dispatch() {
        let sphere = Shape::sphere(1.0);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&sphere, &pose, origin, direction, 10.0).unwrap();

        assert_relative_eq!(hit.distance, 4.0, epsilon = 1e-6);
    }

    #[test]
    fn test_ray_triangle_intersection() {
        let ray = Ray::new(Point3::new(0.0, 0.0, 1.0), -Vector3::z());
        let v0 = Point3::new(-1.0, -1.0, 0.0);
        let v1 = Point3::new(1.0, -1.0, 0.0);
        let v2 = Point3::new(0.0, 1.0, 0.0);

        let hit = ray_triangle(&ray, v0, v1, v2, 10.0).unwrap();

        assert_relative_eq!(hit.distance, 1.0, epsilon = 1e-6);
        assert_relative_eq!(hit.normal.z, 1.0, epsilon = 1e-6);
    }

    // =========================================================================
    // Edge case tests
    // =========================================================================

    #[test]
    fn test_raycast_sphere_inside() {
        // Ray origin inside sphere — should return exit point
        let shape = Shape::sphere(1.0);
        let pose = Pose::identity();
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());
        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0);
        assert!(hit.is_some());
    }

    #[test]
    fn test_raycast_flat_heightfield() {
        // Flat heightfield at z=0 — ray from (0,0,3) in -Z should hit at distance ≈ 3.0
        let hfield = cf_geometry::HeightFieldData::flat(10, 10, 1.0, 0.0);
        let shape = Shape::height_field(Arc::new(hfield));
        let pose = Pose::identity();
        let origin = Point3::new(4.0, 4.0, 3.0); // center of 10×10 field
        let direction = UnitVector3::new_normalize(-Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 10.0).unwrap();

        assert_relative_eq!(hit.distance, 3.0, epsilon = 0.01);
        assert_relative_eq!(hit.point.z, 0.0, epsilon = 0.01);
        // Normal should point upward (+Z) for a flat surface
        assert!(
            hit.normal.z > 0.9,
            "normal should point up, got {:?}",
            hit.normal
        );
    }

    // The two zero-input panic tests below verify cf-geometry's `debug_assert!`
    // contracts on `Shape::ellipsoid` / `Shape::plane`. `debug_assert!` is
    // elided under `--release`, so these tests must be gated to debug-only —
    // otherwise `cargo test --release` (and `cargo llvm-cov --release`) report
    // them as failed `should_panic` cases. Re-running under `cargo test`
    // (debug) still exercises them.
    #[test]
    #[cfg(debug_assertions)]
    #[should_panic(expected = "all radii must be positive")]
    fn test_raycast_ellipsoid_zero_radius() {
        // Ellipsoid with zero radius panics at construction (cf-geometry invariant)
        let _shape = Shape::ellipsoid(Vector3::new(0.0, 1.0, 1.0));
    }

    #[test]
    #[cfg(debug_assertions)]
    #[should_panic(expected = "normal must be non-zero")]
    fn test_raycast_plane_zero_normal() {
        // Plane with zero normal panics at construction (cf-geometry invariant)
        let _shape = Shape::plane(Vector3::zeros(), 0.0);
    }

    #[test]
    fn test_raycast_max_distance_zero() {
        // Zero max_distance should return None
        let shape = Shape::sphere(1.0);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 0.5));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, 0.0);
        assert!(hit.is_none());
    }

    #[test]
    fn test_raycast_negative_max_distance() {
        // Negative max_distance should return None
        let shape = Shape::sphere(1.0);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let hit = raycast_shape(&shape, &pose, origin, direction, -10.0);
        assert!(hit.is_none());
    }

    // =========================================================================
    // Scene-level raycast tests
    // =========================================================================

    /// Push a sphere geom attached to `body_id` at the given local position.
    fn push_sphere_geom(model: &mut Model, body_id: usize, pos: Vector3<f64>, radius: f64) {
        model.geom_type.push(GeomType::Sphere);
        model.geom_body.push(body_id);
        model.geom_pos.push(pos);
        model.geom_quat.push(UnitQuaternion::identity());
        model.geom_size.push(Vector3::new(radius, radius, radius));
        model.geom_friction.push(Vector3::new(1.0, 0.005, 0.0001));
        model.geom_condim.push(3);
        model.geom_contype.push(1);
        model.geom_conaffinity.push(1);
        model.geom_margin.push(0.0);
        model.geom_gap.push(0.0);
        model.geom_priority.push(0);
        model.geom_solmix.push(1.0);
        model.geom_solimp.push([0.9, 0.95, 0.001, 0.5, 2.0]);
        model.geom_solref.push([0.02, 1.0]);
        model.geom_name.push(None);
        model.geom_rbound.push(radius);
        model.geom_mesh.push(None);
        model.geom_hfield.push(None);
        model.geom_shape.push(None);
        model.geom_group.push(0);
        model.geom_rgba.push([0.5, 0.5, 0.5, 1.0]);
        model.ngeom += 1;
    }

    /// Build a minimal model+data with two sphere geoms along +Z.
    /// Geom 0: sphere r=1 at z=3. Geom 1: sphere r=1 at z=8.
    fn make_scene_model() -> (Model, Data) {
        let mut model = Model::empty();
        model.nbody = 1; // just world body

        // Two sphere geoms — body IDs 1 and 2 (for exclusion tests)
        push_sphere_geom(&mut model, 1, Vector3::zeros(), 1.0);
        push_sphere_geom(&mut model, 2, Vector3::zeros(), 1.0);

        let mut data = model.make_data();

        // Manually place geom world positions (skip forward kinematics)
        data.geom_xpos = vec![
            Vector3::new(0.0, 0.0, 3.0), // geom 0 at z=3
            Vector3::new(0.0, 0.0, 8.0), // geom 1 at z=8
        ];
        data.geom_xmat = vec![nalgebra::Matrix3::identity(); 2];

        (model, data)
    }

    #[test]
    fn test_raycast_scene_hits_closest() {
        let (model, data) = make_scene_model();
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        let result = raycast_scene(&model, &data, origin, direction, 100.0, true, None, None);
        let hit = result.unwrap();

        // Closer sphere at z=3 (r=1) → hit at z=2
        assert_eq!(hit.geom_id, 0);
        assert_relative_eq!(hit.hit.distance, 2.0, epsilon = 1e-4);
    }

    #[test]
    fn test_raycast_scene_bodyexclude() {
        let (model, data) = make_scene_model();
        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        // Exclude body 1 (has geom 0) — should hit the farther sphere on body 2
        let result = raycast_scene(&model, &data, origin, direction, 100.0, true, Some(1), None);
        let hit = result.unwrap();

        assert_eq!(hit.geom_id, 1);
        assert_relative_eq!(hit.hit.distance, 7.0, epsilon = 1e-4);
    }

    #[test]
    fn test_raycast_scene_geomgroup_filter() {
        let (mut model, mut data) = make_scene_model();

        // Put geom 0 in group 1, geom 1 in group 0
        model.geom_group[0] = 1;
        model.geom_group[1] = 0;

        // Re-set positions (make_scene_model already did this, but model changed)
        data.geom_xpos = vec![Vector3::new(0.0, 0.0, 3.0), Vector3::new(0.0, 0.0, 8.0)];
        data.geom_xmat = vec![nalgebra::Matrix3::identity(); 2];

        let origin = Point3::origin();
        let direction = UnitVector3::new_normalize(Vector3::z());

        // Only include group 0 → geom 0 (group 1) is filtered out
        let groups = [true, false, false, false, false, false];
        let result = raycast_scene(
            &model,
            &data,
            origin,
            direction,
            100.0,
            true,
            None,
            Some(&groups),
        );
        let hit = result.unwrap();

        assert_eq!(hit.geom_id, 1); // The farther sphere in group 0
    }

    #[test]
    fn test_raycast_scene_no_hit() {
        let (model, data) = make_scene_model();
        let origin = Point3::origin();
        // Fire ray in -Z — away from both spheres
        let direction = UnitVector3::new_normalize(-Vector3::z());

        let result = raycast_scene(&model, &data, origin, direction, 100.0, true, None, None);
        assert!(result.is_none());
    }

    #[test]
    fn test_raycast_convex_mesh_not_bounding_sphere() {
        // A long thin tetrahedron along Z. Its bounding sphere is much larger
        // than the hull in the X/Y directions. A ray aimed at (0.8, 0, 5) in +Z
        // would hit the bounding sphere but must miss the actual hull.
        let vertices = vec![
            Point3::new(0.0, 0.0, -2.0),
            Point3::new(0.1, 0.0, 2.0),
            Point3::new(-0.05, 0.087, 2.0),
            Point3::new(-0.05, -0.087, 2.0),
        ];
        let hull = cf_geometry::convex_hull(&vertices, None).unwrap();
        let shape = Shape::convex_mesh(hull);
        let pose = Pose::from_position(Point3::new(0.0, 0.0, 5.0));

        // Ray at x=0.8 — well outside the thin hull but inside its bounding sphere
        let origin = Point3::new(0.8, 0.0, 0.0);
        let direction = UnitVector3::new_normalize(Vector3::z());
        let hit = raycast_shape(&shape, &pose, origin, direction, 20.0);
        assert!(hit.is_none(), "Ray should miss the thin hull");

        // Ray at x=0 — should hit the hull
        let origin_center = Point3::new(0.0, 0.0, 0.0);
        let hit_center = raycast_shape(&shape, &pose, origin_center, direction, 20.0);
        assert!(hit_center.is_some(), "Ray along center should hit the hull");
    }

    #[test]
    fn test_raycast_scene_plane_geom() {
        let mut model = Model::empty();
        model.nbody = 1;

        // Add a plane geom (ground at z=0)
        model.geom_type.push(GeomType::Plane);
        model.geom_body.push(0);
        model.geom_pos.push(Vector3::zeros());
        model.geom_quat.push(UnitQuaternion::identity());
        model.geom_size.push(Vector3::new(10.0, 10.0, 0.01)); // MuJoCo plane size
        model.geom_friction.push(Vector3::new(1.0, 0.005, 0.0001));
        model.geom_condim.push(3);
        model.geom_contype.push(1);
        model.geom_conaffinity.push(1);
        model.geom_margin.push(0.0);
        model.geom_gap.push(0.0);
        model.geom_priority.push(0);
        model.geom_solmix.push(1.0);
        model.geom_solimp.push([0.9, 0.95, 0.001, 0.5, 2.0]);
        model.geom_solref.push([0.02, 1.0]);
        model.geom_name.push(None);
        model.geom_rbound.push(0.0);
        model.geom_mesh.push(None);
        model.geom_hfield.push(None);
        model.geom_shape.push(None);
        model.geom_group.push(0);
        model.geom_rgba.push([0.5, 0.5, 0.5, 1.0]);
        model.ngeom = 1;

        let mut data = model.make_data();
        // Plane at z=2 with identity orientation (normal = +Z)
        data.geom_xpos = vec![Vector3::new(0.0, 0.0, 2.0)];
        data.geom_xmat = vec![nalgebra::Matrix3::identity()];

        // Front-face hit within 10×10 half-extents: from z=4 down to z=2
        let front = raycast_scene(
            &model,
            &data,
            Point3::new(0.0, 0.0, 4.0),
            UnitVector3::new_normalize(-Vector3::z()),
            100.0,
            true,
            None,
            None,
        )
        .unwrap();
        assert_eq!(front.geom_id, 0);
        assert_relative_eq!(front.hit.distance, 2.0, epsilon = 1e-12);
        assert_eq!(front.hit.normal, Vector3::z());

        // Back-face miss (ray_plane hits +Z front face only)
        assert!(
            raycast_scene(
                &model,
                &data,
                Point3::new(0.0, 0.0, 0.0),
                UnitVector3::new_normalize(Vector3::z()),
                100.0,
                true,
                None,
                None,
            )
            .is_none()
        );

        // Outside positive plane bounds (|x| = 15 > size[0] = 10)
        assert!(
            raycast_scene(
                &model,
                &data,
                Point3::new(15.0, 0.0, 4.0),
                UnitVector3::new_normalize(-Vector3::z()),
                100.0,
                true,
                None,
                None,
            )
            .is_none()
        );
    }

    #[test]
    fn test_raycast_scene_mesh_geom() {
        let model = Model::one_mesh(
            &[
                -1.0, -1.0, 0.0, //
                1.0, -1.0, 0.0, //
                1.0, 1.0, 0.0, //
                -1.0, 1.0, 0.0,
            ],
            &[0, 1, 2, 0, 2, 3],
        );

        let mut data = model.make_data();
        // Mesh at z=3
        data.geom_xpos = vec![Vector3::new(0.0, 0.0, 3.0)];
        data.geom_xmat = vec![nalgebra::Matrix3::identity()];

        let origin = Point3::new(0.0, 0.0, 0.0);
        let direction = UnitVector3::new_normalize(Vector3::z());

        let result = raycast_scene(&model, &data, origin, direction, 100.0, true, None, None);
        let hit = result.unwrap();
        assert_eq!(hit.geom_id, 0);
        assert_relative_eq!(hit.hit.distance, 3.0, epsilon = 1e-6);
    }

    #[test]
    fn test_raycast_scene_shape_data_sdf_rbound() {
        use crate::sdf::SdfGrid;
        use crate::sdf::shapes::ShapeConvex;
        use std::sync::Arc;

        // Solid slab at z <= -2.0 inside [-3, 3]^3; ray from z = 1.0 along -Z
        // reaches the surface at distance 3.0 (|origin - geom_xpos| = 1.0).
        let grid = Arc::new(SdfGrid::from_fn(
            25,
            25,
            25,
            0.25,
            Point3::new(-3.0, -3.0, -3.0),
            |p| p.z + 2.0,
        ));
        let mut model = Model::empty();
        model.ngeom = 1;
        model.nshape = 1;
        model.geom_type = vec![GeomType::Sdf];
        model.geom_body = vec![0];
        model.geom_size = vec![Vector3::new(3.0, 3.0, 3.0)];
        model.geom_mesh = vec![None];
        model.geom_shape = vec![Some(0)];
        model.geom_rbound = vec![1.5];
        model.shape_data = vec![Arc::new(ShapeConvex::new(grid))];

        let mut data = model.make_data();
        data.geom_xpos = vec![Vector3::zeros()];
        data.geom_xmat = vec![nalgebra::Matrix3::identity()];

        let origin = Point3::new(0.0, 0.0, 1.0);
        let dir = UnitVector3::new_normalize(-Vector3::z());

        // rbound = 1.5 > 0 caps reach to |origin - xpos| + rbound = 2.5 < 3.0 -> miss.
        assert!(raycast_scene(&model, &data, origin, dir, 100.0, true, None, None).is_none());

        // rbound = 0.0 falls back to max_distance = 100.0 -> hits slab at ~3.0.
        model.geom_rbound[0] = 0.0;
        let hit = raycast_scene(&model, &data, origin, dir, 100.0, true, None, None).unwrap();
        assert_eq!(hit.geom_id, 0);
        assert_relative_eq!(hit.hit.distance, 3.0, epsilon = 1e-3);
    }
}
