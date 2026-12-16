//! Ray casting adapters over [`mujoco::ray`] and [`cf_geometry::Shape`].
//!
//! Provides `nalgebra`-typed ray-scene and ray-shape queries returning
//! [`RaycastHit`] and [`SceneRayHit`].

use cf_geometry::Shape;
use mujoco::{GeomType, MjData, MjModel};
use nalgebra::{Point3, UnitVector3, Vector3};
use sim_types::Pose;

/// Result of intersecting a ray with a single shape or scene geom.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaycastHit {
    /// Distance along the unit ray direction from the origin (`>= 0.0`).
    pub distance: f64,
    /// World-space intersection point (`origin + direction * distance`).
    pub point: Point3<f64>,
    /// Outward unit surface normal at the intersection point (facing the ray).
    pub normal: Vector3<f64>,
}

/// Result of intersecting a ray against all visible geoms in an [`MjModel`] scene.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SceneRayHit {
    /// Index of the hit geom (`0..model.ngeom`).
    pub geom_id: usize,
    /// Index of the body owning the hit geom (`model.geom_bodyid[geom_id]`).
    pub body_id: usize,
    /// Geometric intersection details (distance, point, normal).
    pub hit: RaycastHit,
}

/// Cast a ray against all visible geoms in `(model, data)` via [`mujoco::ray::ray`].
///
/// - `origin`: ray start point in world coordinates.
/// - `direction`: unit ray direction in world coordinates.
/// - `max_dist`: maximum hit distance; hits strictly beyond `max_dist` are rejected.
/// - `include_static`: if `false`, geoms welded to the world body are skipped.
/// - `exclude_body`: optional body index whose geoms are excluded from intersection.
/// - `geom_group`: optional 6-element visibility mask (`0` = skip, non-zero = test).
#[must_use]
// Mirrors MuJoCo's `mj_ray` parameter signature (scene, origin, dir, filters, max distance).
#[allow(clippy::too_many_arguments)]
pub fn raycast_scene(
    model: &MjModel,
    data: &MjData,
    origin: Point3<f64>,
    direction: UnitVector3<f64>,
    max_dist: f64,
    include_static: bool,
    exclude_body: Option<usize>,
    geom_group: Option<&[u8]>,
) -> Option<SceneRayHit> {
    if !max_dist.is_finite() || max_dist < 0.0 {
        return None;
    }
    let pnt = [origin.x, origin.y, origin.z];
    let dir = direction.into_inner();
    let vec = [dir.x, dir.y, dir.z];
    let bodyexclude = exclude_body
        .and_then(|b| i32::try_from(b).ok())
        .unwrap_or(-1);
    let mut geomid = -1_i32;
    let mut raw_nrm = [0.0_f64; 3];

    let dist = mujoco::ray::ray(
        model,
        data,
        &pnt,
        &vec,
        geom_group,
        include_static,
        bodyexclude,
        &mut geomid,
        Some(&mut raw_nrm),
    );
    if dist < 0.0 || dist > max_dist || geomid < 0 {
        return None;
    }
    let gid = usize::try_from(geomid).ok()?;
    let bid = usize::try_from(model.geom_bodyid.get(gid).copied().unwrap_or(0)).unwrap_or(0);
    let mut normal = Vector3::new(raw_nrm[0], raw_nrm[1], raw_nrm[2]);
    let length = normal.norm();
    if length > 1e-12 {
        normal /= length;
    } else {
        normal = -dir;
    }
    if normal.dot(&dir) > 0.0 {
        normal = -normal;
    }
    Some(SceneRayHit {
        geom_id: gid,
        body_id: bid,
        hit: RaycastHit {
            distance: dist,
            point: origin + dir * dist,
            normal,
        },
    })
}

/// Intersect a single [`cf_geometry::Shape`] placed at `pose` with a ray.
///
/// Delegates analytic primitives to [`mujoco::ray::ray_geom`] and handles planes,
/// convex/triangle meshes, heightfields, and SDF grids cleanly in `nalgebra`.
#[must_use]
// Exhaustive per-variant analytic ray intersection dispatch across all `cf_geometry::Shape` primitives.
#[allow(clippy::too_many_lines)]
pub fn raycast_shape(
    shape: &Shape,
    pose: &Pose,
    origin: Point3<f64>,
    direction: UnitVector3<f64>,
    max_dist: f64,
) -> Option<RaycastHit> {
    if !max_dist.is_finite() || max_dist < 0.0 {
        return None;
    }
    let dir = direction.into_inner();
    let pos = [pose.position.x, pose.position.y, pose.position.z];
    let rot = pose.rotation.to_rotation_matrix();
    let rm = rot.matrix();
    let mat = [
        rm[(0, 0)],
        rm[(0, 1)],
        rm[(0, 2)],
        rm[(1, 0)],
        rm[(1, 1)],
        rm[(1, 2)],
        rm[(2, 0)],
        rm[(2, 1)],
        rm[(2, 2)],
    ];
    let pnt = [origin.x, origin.y, origin.z];
    let vec = [dir.x, dir.y, dir.z];

    match shape {
        Shape::Sphere { radius } => ray_primitive(
            &pos,
            &mat,
            &[*radius, 0.0, 0.0],
            &pnt,
            &vec,
            GeomType::Sphere,
            origin,
            dir,
            max_dist,
        ),
        Shape::Box { half_extents } => ray_primitive(
            &pos,
            &mat,
            &[half_extents.x, half_extents.y, half_extents.z],
            &pnt,
            &vec,
            GeomType::Box,
            origin,
            dir,
            max_dist,
        ),
        Shape::Capsule {
            half_length,
            radius,
        } => ray_primitive(
            &pos,
            &mat,
            &[*radius, *half_length, 0.0],
            &pnt,
            &vec,
            GeomType::Capsule,
            origin,
            dir,
            max_dist,
        ),
        Shape::Cylinder {
            half_length,
            radius,
        } => ray_primitive(
            &pos,
            &mat,
            &[*radius, *half_length, 0.0],
            &pnt,
            &vec,
            GeomType::Cylinder,
            origin,
            dir,
            max_dist,
        ),
        Shape::Ellipsoid { radii } => ray_primitive(
            &pos,
            &mat,
            &[radii.x, radii.y, radii.z],
            &pnt,
            &vec,
            GeomType::Ellipsoid,
            origin,
            dir,
            max_dist,
        ),
        Shape::Plane { normal, distance } => {
            let world_n = pose.rotation * normal;
            let n_norm = world_n.norm();
            if n_norm < 1e-12 {
                return None;
            }
            let n = world_n / n_norm;
            let denom = n.dot(&dir);
            if denom.abs() < 1e-12 {
                return None;
            }
            let plane_point = pose.position + pose.rotation * (normal * *distance);
            let t = (plane_point - origin).dot(&n) / denom;
            if t < 0.0 || t > max_dist {
                return None;
            }
            let face_n = if denom < 0.0 { n } else { -n };
            Some(RaycastHit {
                distance: t,
                point: origin + dir * t,
                normal: face_n,
            })
        }
        Shape::ConvexMesh { hull } => {
            ray_triangles(&hull.vertices, &hull.faces, pose, origin, dir, max_dist)
        }
        Shape::TriangleMesh { mesh, .. } => {
            ray_triangles(&mesh.vertices, &mesh.faces, pose, origin, dir, max_dist)
        }
        Shape::HeightField { data } => ray_heightfield(data, pose, origin, dir, max_dist),
        Shape::Sdf { data } => ray_sdf_grid(data, pose, origin, dir, max_dist),
    }
}

// Wraps `mujoco::ray::ray_geom` with pose, size, ray origin/direction, geom type, and hit cutoff.
#[allow(clippy::too_many_arguments)]
fn ray_primitive(
    pos: &[f64; 3],
    mat: &[f64; 9],
    size: &[f64; 3],
    pnt: &[f64; 3],
    vec: &[f64; 3],
    kind: GeomType,
    origin: Point3<f64>,
    dir: Vector3<f64>,
    max_dist: f64,
) -> Option<RaycastHit> {
    let mut raw_nrm = [0.0_f64; 3];
    let dist = mujoco::ray::ray_geom(pos, mat, size, pnt, vec, kind as i32, Some(&mut raw_nrm));
    if dist < 0.0 || dist > max_dist {
        return None;
    }
    let mut normal = Vector3::new(raw_nrm[0], raw_nrm[1], raw_nrm[2]);
    let length = normal.norm();
    if length > 1e-12 {
        normal /= length;
    } else {
        normal = -dir;
    }
    if normal.dot(&dir) > 0.0 {
        normal = -normal;
    }
    Some(RaycastHit {
        distance: dist,
        point: origin + dir * dist,
        normal,
    })
}

fn ray_triangles(
    vertices: &[Point3<f64>],
    faces: &[[u32; 3]],
    pose: &Pose,
    origin: Point3<f64>,
    dir: Vector3<f64>,
    max_dist: f64,
) -> Option<RaycastHit> {
    let inv_rot = pose.rotation.inverse();
    let local_o = inv_rot * (origin - pose.position);
    let local_d = inv_rot * dir;

    let mut best_t = max_dist;
    let mut best_n: Option<Vector3<f64>> = None;

    for &[i0, i1, i2] in faces {
        let (Some(v0), Some(v1), Some(v2)) = (
            vertices.get(i0 as usize),
            vertices.get(i1 as usize),
            vertices.get(i2 as usize),
        ) else {
            continue;
        };
        let edge1 = v1.coords - v0.coords;
        let edge2 = v2.coords - v0.coords;
        let pvec = local_d.cross(&edge2);
        let det = edge1.dot(&pvec);
        if det.abs() < 1e-12 {
            continue;
        }
        let inv_det = 1.0 / det;
        let tvec = local_o - v0.coords;
        let bary_u = tvec.dot(&pvec) * inv_det;
        if !(0.0..=1.0).contains(&bary_u) {
            continue;
        }
        let qvec = tvec.cross(&edge1);
        let bary_v = local_d.dot(&qvec) * inv_det;
        if bary_v < 0.0 || bary_u + bary_v > 1.0 {
            continue;
        }
        let hit_t = edge2.dot(&qvec) * inv_det;
        if hit_t >= 0.0 && hit_t <= best_t {
            let n_raw = edge1.cross(&edge2);
            let n_len = n_raw.norm();
            if n_len > 1e-12 {
                let mut tri_n = n_raw / n_len;
                if tri_n.dot(&local_d) > 0.0 {
                    tri_n = -tri_n;
                }
                best_t = hit_t;
                best_n = Some(tri_n);
            }
        }
    }

    let local_n = best_n?;
    Some(RaycastHit {
        distance: best_t,
        point: origin + dir * best_t,
        normal: (pose.rotation * local_n).normalize(),
    })
}

fn ray_heightfield(
    hf: &cf_geometry::HeightFieldData,
    pose: &Pose,
    origin: Point3<f64>,
    dir: Vector3<f64>,
    max_dist: f64,
) -> Option<RaycastHit> {
    let inv_rot = pose.rotation.inverse();
    let local_o = inv_rot * (origin - pose.position);
    let local_d = inv_rot * dir;

    let [sx, sy] = hf.spacing();
    let step = (sx.min(sy) * 0.25).max(1e-3);
    let mut prev_t = 0.0_f64;
    let mut prev_diff: Option<f64> = None;

    let mut t = 0.0_f64;
    loop {
        if t > max_dist {
            break;
        }
        let p = local_o + local_d * t;
        if let Some(h) = hf.sample(p.x, p.y) {
            let diff = p.z - h;
            if diff <= 0.0 {
                let hit_t = prev_diff.map_or(t, |pd| {
                    if pd > 0.0 {
                        let mut lo = prev_t;
                        let mut hi = t;
                        for _ in 0..20 {
                            let mid = 0.5 * (lo + hi);
                            let pm = local_o + local_d * mid;
                            let hm = hf.sample(pm.x, pm.y).unwrap_or(h);
                            if pm.z - hm > 0.0 {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        0.5 * (lo + hi)
                    } else {
                        t
                    }
                });
                let hp = local_o + local_d * hit_t;
                let mut local_n = hf.normal_clamped(hp.x, hp.y);
                let norm = local_n.norm();
                if norm > 1e-12 {
                    local_n /= norm;
                } else {
                    local_n = Vector3::z();
                }
                if local_n.dot(&local_d) > 0.0 {
                    local_n = -local_n;
                }
                return Some(RaycastHit {
                    distance: hit_t,
                    point: origin + dir * hit_t,
                    normal: pose.rotation.transform_vector(&local_n).normalize(),
                });
            }
            prev_diff = Some(diff);
            prev_t = t;
        }
        t += step;
    }
    None
}

fn ray_sdf_grid(
    grid: &cf_geometry::SdfGrid,
    pose: &Pose,
    origin: Point3<f64>,
    dir: Vector3<f64>,
    max_dist: f64,
) -> Option<RaycastHit> {
    let inv_rot = pose.rotation.inverse();
    let local_o = inv_rot * (origin - pose.position);
    let local_d = inv_rot * dir;

    let min_step = (grid.cell_size() * 0.25).max(1e-4);
    let mut t = 0.0_f64;
    for _ in 0..4096 {
        if t > max_dist {
            break;
        }
        let p = Point3::from(local_o + local_d * t);
        if let Some(d) = grid.distance(p) {
            if d <= 1e-5 {
                let mut local_n = grid.gradient(p).unwrap_or(-local_d);
                let norm = local_n.norm();
                if norm > 1e-12 {
                    local_n /= norm;
                } else {
                    local_n = -local_d;
                }
                if local_n.dot(&local_d) > 0.0 {
                    local_n = -local_n;
                }
                return Some(RaycastHit {
                    distance: t,
                    point: origin + dir * t,
                    normal: (pose.rotation * local_n).normalize(),
                });
            }
            t += d.max(min_step);
        } else {
            t += min_step;
        }
    }
    None
}

#[cfg(test)]
#[allow(clippy::expect_used, clippy::unwrap_used)]
mod tests {
    use std::sync::Arc;

    use cf_geometry::{HeightFieldData, Shape};
    use nalgebra::{Point3, UnitVector3, Vector3};
    use sim_types::Pose;

    use super::*;
    use crate::load_xml;

    #[test]
    fn raycast_scene_hits_sphere_and_excludes_body() {
        let xml = r#"
<mujoco model="ray_scene">
  <worldbody>
    <body name="s1" pos="0 0 5">
      <geom name="g1" type="sphere" size="1.0" rgba="0.5 0.5 0.5 1"/>
    </body>
    <body name="s2" pos="0 0 10">
      <geom name="g2" type="sphere" size="1.0" rgba="0.5 0.5 0.5 1"/>
    </body>
  </worldbody>
</mujoco>
"#;
        let model = load_xml(xml).expect("compile");
        let mut data = mujoco::make_data(&model);
        mujoco::forward(&model, &mut data);
        let o = Point3::origin();
        let d = UnitVector3::new_normalize(Vector3::z());

        let h1 = raycast_scene(&model, &data, o, d, 20.0, true, None, None).expect("hit s1");
        assert_eq!(h1.geom_id, 0);
        assert_eq!(h1.body_id, 1);
        assert!((h1.hit.distance - 4.0).abs() < 1e-6);
        assert!((h1.hit.normal.z + 1.0).abs() < 1e-6);

        let h2 = raycast_scene(&model, &data, o, d, 20.0, true, Some(1), None).expect("hit s2");
        assert_eq!(h2.geom_id, 1);
        assert_eq!(h2.body_id, 2);
        assert!((h2.hit.distance - 9.0).abs() < 1e-6);

        assert!(raycast_scene(&model, &data, o, d, 2.0, true, None, None).is_none());
    }

    #[test]
    fn raycast_shape_covers_primitives_plane_hull_and_heightfield() {
        let o = Point3::origin();
        let dz = UnitVector3::new_normalize(Vector3::z());
        let p5 = Pose::from_position(Point3::new(0.0, 0.0, 5.0));

        let sph = raycast_shape(&Shape::sphere(1.0), &p5, o, dz, 20.0).expect("sphere");
        assert!((sph.distance - 4.0).abs() < 1e-6);

        let bx = raycast_shape(
            &Shape::box_shape(Vector3::new(1.0, 1.0, 1.0)),
            &p5,
            o,
            dz,
            20.0,
        )
        .expect("box");
        assert!((bx.distance - 4.0).abs() < 1e-6);

        let cap = raycast_shape(&Shape::capsule(1.0, 0.3), &p5, o, dz, 20.0).expect("capsule");
        assert!((cap.distance - 3.7).abs() < 1e-3);

        let cyl = raycast_shape(&Shape::cylinder(1.0, 0.5), &p5, o, dz, 20.0).expect("cylinder");
        assert!((cyl.distance - 4.0).abs() < 1e-6);

        let ell = raycast_shape(
            &Shape::ellipsoid(Vector3::new(1.0, 1.0, 2.0)),
            &p5,
            o,
            dz,
            20.0,
        )
        .expect("ellipsoid");
        assert!((ell.distance - 3.0).abs() < 1e-3);

        let pln = raycast_shape(
            &Shape::plane(Vector3::z(), 0.0),
            &Pose::from_position(Point3::new(0.0, 0.0, 3.0)),
            o,
            dz,
            20.0,
        )
        .expect("plane");
        assert!((pln.distance - 3.0).abs() < 1e-6);
        assert!(pln.normal.dot(&dz) < 0.0);

        let verts = vec![
            Point3::new(0.0, 0.0, -2.0),
            Point3::new(0.1, 0.0, 2.0),
            Point3::new(-0.05, 0.087, 2.0),
            Point3::new(-0.05, -0.087, 2.0),
        ];
        let hull = cf_geometry::convex_hull(&verts, None).expect("hull");
        let convex = Shape::convex_mesh(hull);
        assert!(raycast_shape(&convex, &p5, o, dz, 20.0).is_some());
        assert!(raycast_shape(&convex, &p5, Point3::new(0.8, 0.0, 0.0), dz, 20.0).is_none());

        let hf = HeightFieldData::flat(10, 10, 1.0, 0.0);
        let hf_hit = raycast_shape(
            &Shape::height_field(Arc::new(hf)),
            &Pose::identity(),
            Point3::new(4.0, 4.0, 3.0),
            UnitVector3::new_normalize(-Vector3::z()),
            20.0,
        )
        .expect("hfield");
        assert!((hf_hit.distance - 3.0).abs() < 1e-2);
    }
}
