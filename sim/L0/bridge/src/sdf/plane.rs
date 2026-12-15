//! SDF-vs-plane grid surface-tracing fallback used by [`super::compute_shape_plane_contact`].

// Grid cell coordinates are bounded 3D indices converted to local f64 coordinates.
#![allow(
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap
)]

use nalgebra::{Point3, Vector3};
use sim_types::Pose;

use super::SdfContact;
use super::shape::PhysicsShape;

/// Maximum number of contacts returned by [`sdf_plane_contact`].
const MAX_SDF_PLANE_CONTACTS: usize = 4;

/// Query an SDF-backed shape for multi-contact penetration against an infinite plane.
///
/// Samples grid cells near the surface, projects onto the shape surface using
/// `shape.gradient`/`shape.distance`, and keeps up to 4 spatially separated
/// deepest contacts.
#[must_use]
pub fn sdf_plane_contact(
    shape: &dyn PhysicsShape,
    sdf_pose: &Pose,
    plane_normal: &Vector3<f64>,
    plane_offset: f64,
) -> Vec<SdfContact> {
    let sdf = shape.sdf_grid();
    let mut contacts: Vec<SdfContact> = Vec::new();
    let surface_threshold = sdf.cell_size() * 2.0;

    for z in 0..sdf.depth() {
        for y in 0..sdf.height() {
            for x in 0..sdf.width() {
                let sdf_value = sdf.get(x, y, z).unwrap_or(f64::MAX);
                if sdf_value > surface_threshold {
                    continue;
                }

                let local_point = Point3::new(
                    sdf.origin().x + x as f64 * sdf.cell_size(),
                    sdf.origin().y + y as f64 * sdf.cell_size(),
                    sdf.origin().z + z as f64 * sdf.cell_size(),
                );

                let world_point = sdf_pose.transform_point(&local_point);
                let dist_to_plane = plane_normal.dot(&world_point.coords) - plane_offset;
                let penetration = -dist_to_plane;

                if penetration.is_nan() || penetration > 0.0 {
                    let surface_point = shape.gradient(&local_point).map_or(world_point, |grad| {
                        let src_dist = shape.distance(&local_point).unwrap_or(sdf_value);
                        let surface_local = local_point - grad * src_dist;
                        sdf_pose.transform_point(&surface_local)
                    });

                    let surface_dist = plane_normal.dot(&surface_point.coords) - plane_offset;
                    let surface_penetration = -surface_dist;

                    if surface_penetration.is_nan() || surface_penetration > 0.0 {
                        contacts.push(SdfContact {
                            point: surface_point,
                            normal: *plane_normal,
                            penetration: surface_penetration,
                        });
                    }
                }
            }
        }
    }

    contacts.sort_by(|a, b| super::cmp_penetration_desc(a.penetration, b.penetration));
    let min_dist_sq = (sdf.cell_size() * 2.0) * (sdf.cell_size() * 2.0);
    let mut kept: Vec<&SdfContact> = Vec::with_capacity(MAX_SDF_PLANE_CONTACTS);
    for c in &contacts {
        let too_close = kept
            .iter()
            .any(|k| (k.point - c.point).norm_squared() < min_dist_sq);
        if !too_close {
            kept.push(c);
            if kept.len() >= MAX_SDF_PLANE_CONTACTS {
                break;
            }
        }
    }
    kept.into_iter().cloned().collect()
}
