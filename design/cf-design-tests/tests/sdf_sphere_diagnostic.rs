//! SDF sphere stacking diagnostic — compares `cf-design`'s `to_model()` output
//! against an MJCF-loaded `MjModel` with the same SDF sphere geoms.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::sync::Arc;

use cf_design::{JointDef, JointKind, Material, Mechanism, Part, Solid};
use mujoco::MjData;
use nalgebra::{Point3, Vector3};
use sim_bridge::{
    PhysicsShape, SdfGrid, ShapeSphere, add_ground_plane, attach_physics_shape, body_id,
    body_inertia, body_xpos, forward_checked, geom_id, load_xml, step_checked,
};

fn ray_radius(sdf: &SdfGrid) -> f64 {
    let dir = Vector3::z();
    let mut t = 0.0_f64;
    for _ in 0..200 {
        let point = Point3::from(dir * t);
        let Some(dist) = sdf.distance(point) else {
            return t;
        };
        assert!(
            dist.is_finite(),
            "non-finite SDF sample at {point:?}: {dist}"
        );
        if dist >= 0.0 {
            return t;
        }
        t += (-dist).max(sdf.cell_size() * 0.01);
    }
    t
}

/// Compare `cf-design`'s `to_model()` sphere SDF stacking against an equivalent
/// MJCF-loaded `MjModel` with `CsgSdfPlugin` sphere shapes.
#[test]
fn diagnose_sdf_sphere_gap() {
    // 1. Compare SDF grid radial sampling.
    let conformance_sdf = SdfGrid::sphere(Point3::origin(), 5.0, 20, 2.0);
    let cfdesign_sdf = Solid::sphere(5.0).sdf_grid_at(1.0).unwrap();

    let r_conf = ray_radius(&conformance_sdf);
    let r_cfd = ray_radius(&cfdesign_sdf);
    assert!(
        (r_conf - 5.0).abs() < 0.5 && (r_cfd - 5.0).abs() < 0.5,
        "SDF ray radius mismatch: conf={r_conf:.4}, cfd={r_cfd:.4}"
    );

    // 2. Build both models (MJCF + CsgSdfPlugin vs cf-design to_model) with
    //    vertical prismatic stacking so both settle into a stable 1D stack.
    let mjcf = r#"
        <mujoco model="diag_mjcf">
            <option gravity="0 0 -9810" timestep="0.0005"/>
            <worldbody>
                <geom name="floor" type="plane" size="40 40 0.1"/>
                <body name="lower" pos="0 0 5.5">
                    <joint type="slide" axis="0 0 1"/>
                    <inertial pos="0 0 0" mass="0.000655" diaginertia="0.00655 0.00655 0.00655"/>
                    <geom name="lo_sphere" type="sphere" size="5"/>
                </body>
                <body name="upper" pos="0 0 15.5">
                    <joint type="slide" axis="0 0 1"/>
                    <inertial pos="0 0 0" mass="0.000655" diaginertia="0.00655 0.00655 0.00655"/>
                    <geom name="up_sphere" type="sphere" size="5"/>
                </body>
            </worldbody>
        </mujoco>
    "#;
    let mut mjcf_model = load_xml(mjcf).expect("load MJCF");
    let grid = Arc::new(conformance_sdf);
    let lo_gid = geom_id(&mjcf_model, "lo_sphere").expect("lo_sphere");
    let up_gid = geom_id(&mjcf_model, "up_sphere").expect("up_sphere");
    let lo_shape: Arc<dyn PhysicsShape> = Arc::new(ShapeSphere::new(Arc::clone(&grid), 5.0));
    let up_shape: Arc<dyn PhysicsShape> = Arc::new(ShapeSphere::new(grid, 5.0));
    attach_physics_shape(&mut mjcf_model, lo_gid, lo_shape).expect("attach lo");
    attach_physics_shape(&mut mjcf_model, up_gid, up_shape).expect("attach up");

    let material = Material::new("PLA", 1250.0);
    let m = Mechanism::builder("pair")
        .part(Part::new("lower", Solid::sphere(5.0), material.clone()))
        .part(Part::new("upper", Solid::sphere(5.0), material))
        .joint(JointDef::new(
            "slide_lower",
            "world",
            "lower",
            JointKind::Prismatic,
            Point3::new(0.0, 0.0, 5.5),
            Vector3::z(),
        ))
        .joint(JointDef::new(
            "slide_upper",
            "world",
            "upper",
            JointKind::Prismatic,
            Point3::new(0.0, 0.0, 15.5),
            Vector3::z(),
        ))
        .build();
    let mut cfd_model = m.to_model(1.0, 0.3).unwrap();
    add_ground_plane(&mut cfd_model);

    assert_eq!(mjcf_model.nbody, cfd_model.nbody);
    assert_eq!(mjcf_model.njnt, cfd_model.njnt);
    assert_eq!(mjcf_model.nv, cfd_model.nv);
    assert!((mjcf_model.opt.timestep - cfd_model.opt.timestep).abs() < 1e-12);
    assert!((mjcf_model.opt.gravity[2] - cfd_model.opt.gravity[2]).abs() < 1e-9);
    assert!(body_inertia(&cfd_model, 1).x > 0.0);

    // 3. Step both models and confirm both settle cleanly at z_lo ≈ 5, z_up ≈ 15.
    for (label, model) in [("mjcf", &mjcf_model), ("cf-design", &cfd_model)] {
        let lo = body_id(model, "lower").expect("lower");
        let up = body_id(model, "upper").expect("upper");
        let mut data = MjData::new(model);
        forward_checked(model, &mut data).expect("forward");
        for _ in 0..800 {
            step_checked(model, &mut data).expect("step");
        }
        let z_lo = body_xpos(&data, lo).z;
        let z_up = body_xpos(&data, up).z;
        assert!(
            (z_lo - 5.0).abs() < 1.0,
            "{label}: lower sphere z={z_lo:.3}, expected ~5.0"
        );
        assert!(
            (z_up - 15.0).abs() < 2.0,
            "{label}: upper sphere z={z_up:.3}, expected ~15.0"
        );
    }
}
