//! Signed Distance Field (SDF) collision bridge: [`CsgSdfPlugin`] adapter
//! implementing [`mujoco::SdfPlugin`] over [`PhysicsShape`], plus standalone
//! shape-vs-shape and shape-vs-plane contact queries.

pub mod octree_detect;
mod operations;
mod plane;
pub mod shape;
pub mod shapes;

pub use cf_geometry::SdfGrid;
pub use octree_detect::{OctreeStats, octree_contact_detect, octree_contact_detect_with_stats};
pub use operations::sdf_sdf_contact;
pub use plane::sdf_plane_contact;
pub use shape::{PhysicsShape, compute_shape_contact, compute_shape_plane_contact};
pub use shapes::{ShapeConcave, ShapeConvex, ShapeSphere};

use std::sync::Arc;

use cf_geometry::Aabb as CfAabb;
use mujoco::{Aabb as MjAabb, MjModel, Real, SdfPlugin};
use nalgebra::{Point3, Vector3};

/// Result of a standalone SDF contact query.
#[derive(Debug, Clone)]
pub struct SdfContact {
    /// Contact point on the SDF surface (world space).
    pub point: Point3<f64>,
    /// Surface normal at contact point (pointing outward from SDF A toward B).
    pub normal: Vector3<f64>,
    /// Penetration depth (positive when overlapping).
    pub penetration: f64,
}

/// Order penetration depths deepest-first, placing `NaN` ahead of finite values
/// so spatial deduplication and contact capping never drop a `NaN` penetration.
pub(crate) fn cmp_penetration_desc(a: f64, b: f64) -> std::cmp::Ordering {
    match (a.is_nan(), b.is_nan()) {
        (true, true) => std::cmp::Ordering::Equal,
        (true, false) => std::cmp::Ordering::Less,
        (false, true) => std::cmp::Ordering::Greater,
        (false, false) => b.total_cmp(&a),
    }
}

/// Adapter exposing any CortenForge [`PhysicsShape`] (analytical CSG solid or
/// sampled [`SdfGrid`]) to the pure-Rust engine via [`mujoco::SdfPlugin`].
///
/// Preserves conservative interval pruning (`evaluate_interval`) and supports
/// concrete downcasting back to `&Arc<dyn PhysicsShape>` through
/// [`geom_physics_shape`].
#[derive(Debug, Clone)]
pub struct CsgSdfPlugin {
    shape: Arc<dyn PhysicsShape>,
}

impl CsgSdfPlugin {
    /// Wrap a [`PhysicsShape`] as a [`mujoco::SdfPlugin`].
    #[must_use]
    pub const fn new(shape: Arc<dyn PhysicsShape>) -> Self {
        Self { shape }
    }

    /// Borrow the underlying [`PhysicsShape`] handle.
    #[must_use]
    pub const fn shape(&self) -> &Arc<dyn PhysicsShape> {
        &self.shape
    }
}

impl SdfPlugin for CsgSdfPlugin {
    fn distance(&self, point: [Real; 3]) -> Real {
        if point.iter().any(|v| v.is_nan()) {
            return Real::NAN;
        }
        let p = Point3::new(point[0], point[1], point[2]);
        self.shape.distance(&p).unwrap_or_else(|| {
            // Outside grid bounds: add Euclidean distance from box to clamped
            // boundary value so out-of-box queries stay monotonically positive.
            let bounds = self.shape.bounds();
            let clamped = Point3::new(
                p.x.clamp(bounds.min.x, bounds.max.x),
                p.y.clamp(bounds.min.y, bounds.max.y),
                p.z.clamp(bounds.min.z, bounds.max.z),
            );
            let outside_dist = (p - clamped).norm();
            let boundary_val = self.shape.sdf_grid().distance_clamped(p);
            if boundary_val.is_nan() {
                Real::NAN
            } else {
                boundary_val.max(0.0) + outside_dist
            }
        })
    }

    fn gradient(&self, point: [Real; 3]) -> [Real; 3] {
        if point.iter().any(|v| v.is_nan()) {
            return [Real::NAN; 3];
        }
        let p = Point3::new(point[0], point[1], point[2]);
        let g = self
            .shape
            .gradient(&p)
            .unwrap_or_else(|| self.shape.sdf_grid().gradient_clamped(p));
        [g.x, g.y, g.z]
    }

    fn aabb(&self) -> MjAabb {
        let b = self.shape.bounds();
        MjAabb::new([b.min.x, b.min.y, b.min.z], [b.max.x, b.max.y, b.max.z])
    }

    fn evaluate_interval(&self, box_region: &MjAabb) -> Option<(Real, Real)> {
        let cf_box = CfAabb::new(
            Point3::new(box_region.min[0], box_region.min[1], box_region.min[2]),
            Point3::new(box_region.max[0], box_region.max[1], box_region.max[2]),
        );
        self.shape.evaluate_interval(&cf_box)
    }
}

/// Attach a [`PhysicsShape`] to `geom_id` on `model` via [`CsgSdfPlugin`].
///
/// Switches the geom to [`mujoco::GeomType::Sdf`] (`geom_dataid = -1`) and
/// recomputes `geom_aabb` / `geom_rbound` via `mujoco::set_const_groups`.
/// Returns the assigned plugin instance index, or `None` if `geom_id` is out of
/// bounds.
#[must_use]
pub fn attach_physics_shape(
    model: &mut MjModel,
    geom_id: usize,
    shape: Arc<dyn PhysicsShape>,
) -> Option<usize> {
    let inst = attach_physics_shape_raw(model, geom_id, shape)?;
    let mut data = mujoco::make_data(model);
    mujoco::set_const_groups(model, &mut data, mujoco::SCGROUP_FIXED);
    Some(inst)
}

/// Attach multiple `(geom_id, shape)` pairs via [`CsgSdfPlugin`] and run
/// `mujoco::set_const_groups` once at the end.
#[must_use]
pub fn attach_physics_shapes(
    model: &mut MjModel,
    pairs: Vec<(usize, Arc<dyn PhysicsShape>)>,
) -> Vec<Option<usize>> {
    let mut instances = Vec::with_capacity(pairs.len());
    let mut attached_any = false;
    for (geom_id, shape) in pairs {
        let inst = attach_physics_shape_raw(model, geom_id, shape);
        attached_any |= inst.is_some();
        instances.push(inst);
    }
    if attached_any {
        let mut data = mujoco::make_data(model);
        mujoco::set_const_groups(model, &mut data, mujoco::SCGROUP_FIXED);
    }
    instances
}

fn attach_physics_shape_raw(
    model: &mut MjModel,
    geom_id: usize,
    shape: Arc<dyn PhysicsShape>,
) -> Option<usize> {
    if geom_id >= model.geom_type.len() {
        return None;
    }
    model.geom_type[geom_id] = mujoco::GeomType::Sdf as i32;
    model.geom_dataid[geom_id] = -1;
    model.attach_sdf_plugin(geom_id, Arc::new(CsgSdfPlugin::new(shape)))
}

/// Retrieve the [`PhysicsShape`] attached to `geom_id` on `model`, if that geom
/// carries a [`CsgSdfPlugin`].
#[must_use]
pub fn geom_physics_shape(model: &MjModel, geom_id: usize) -> Option<&Arc<dyn PhysicsShape>> {
    model
        .geom_sdf_plugin(geom_id)?
        .downcast_ref::<CsgSdfPlugin>()
        .map(CsgSdfPlugin::shape)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn csg_sdf_plugin_distance_gradient_bounds_and_interval() {
        let radius = 0.25;
        let grid = Arc::new(SdfGrid::sphere(Point3::origin(), radius, 16, 0.1));
        let shape: Arc<dyn PhysicsShape> = Arc::new(ShapeSphere::new(grid, radius));
        let plugin = CsgSdfPlugin::new(shape);

        assert_relative_eq!(plugin.distance([radius, 0.0, 0.0]), 0.0, epsilon = 1e-12);
        assert_relative_eq!(plugin.distance([0.0, 0.0, 0.0]), -radius, epsilon = 1e-12);
        let normal = plugin.gradient([1.0, 0.0, 0.0]);
        assert_relative_eq!(normal[0], 1.0, epsilon = 1e-12);
        assert_relative_eq!(normal[1], 0.0, epsilon = 1e-12);
        assert_relative_eq!(normal[2], 0.0, epsilon = 1e-12);

        let aabb = plugin.aabb();
        assert_relative_eq!(aabb.min[0], -radius, epsilon = 1e-12);
        assert_relative_eq!(aabb.max[0], radius, epsilon = 1e-12);

        let interval = plugin
            .evaluate_interval(&MjAabb::new([0.5, 0.0, 0.0], [1.0, 0.5, 0.5]))
            .expect("sphere supports interval");
        assert!(interval.0 > 0.0);
        assert!(interval.1 >= interval.0);
    }

    #[test]
    fn csg_sdf_plugin_propagates_nan() {
        let grid = Arc::new(SdfGrid::from_fn(
            6,
            6,
            6,
            0.2,
            Point3::new(-0.5, -0.5, -0.5),
            |p| if p.x > 0.0 { f64::NAN } else { -0.1 },
        ));
        let shape: Arc<dyn PhysicsShape> = Arc::new(ShapeConvex::new(grid));
        let plugin = CsgSdfPlugin::new(shape);

        assert!(plugin.distance([f64::NAN, 0.0, 0.0]).is_nan());
        assert!(
            plugin
                .gradient([0.0, f64::NAN, 0.0])
                .iter()
                .all(|v| v.is_nan())
        );
        assert!(plugin.distance([0.2, 0.0, 0.0]).is_nan());
        // Out-of-bounds query stays positive and finite on clean side.
        let far = plugin.distance([-2.0, 0.0, 0.0]);
        assert!(far.is_finite() && far > 1.0);
    }

    #[test]
    fn attach_and_downcast_physics_shape_updates_bounds_and_collides() {
        let xml = r#"
<mujoco model="sdf_plugin_bridge">
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="ball" pos="0 0 0.22">
      <freejoint/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.02 0.02 0.02"/>
      <geom name="sdf_ball" type="sphere" size="0.25"/>
    </body>
  </worldbody>
</mujoco>
"#;
        let mut model = mujoco::load_model_xml_str(xml, None).expect("compile");
        let geom_idx = crate::views::geom_id(&model, "sdf_ball").expect("sdf_ball geom");
        let grid = Arc::new(SdfGrid::sphere(Point3::origin(), 0.25, 16, 0.05));
        let shape: Arc<dyn PhysicsShape> = Arc::new(ShapeSphere::new(grid, 0.25));

        let inst = attach_physics_shape(&mut model, geom_idx, shape).expect("attach");
        assert_eq!(model.geom_plugin[geom_idx], i32::try_from(inst).unwrap());
        assert!(model.geom_rbound[geom_idx] > 0.25);
        assert!(geom_physics_shape(&model, geom_idx).is_some());
        assert!(geom_physics_shape(&model, 0).is_none());

        let mut data = mujoco::make_data(&model);
        mujoco::forward(&model, &mut data);
        // Sphere radius 0.25 at z=0.22 penetrates the z=0 plane by 0.03.
        assert!(
            data.ncon > 0,
            "expected SDF-vs-plane contact through CsgSdfPlugin"
        );
    }
}
