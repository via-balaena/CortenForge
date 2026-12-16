//! Integration tests for CortenForge `sim-bridge` domain plugins:
//! - `CsgSdfPlugin` attached to `MjModel` via `add_sdf_geom_on_body`
//! - `HillMusclePlugin` and `MillardMusclePlugin` running inside `mujoco::step`
//! - OpenSim 4.6 `millard_curves_opensim.json` reference curve cross-check
//! - `param_fd` finite-difference parameter sensitivities

use std::path::Path;
use std::sync::Arc;

use approx::assert_relative_eq;
use cf_geometry::SdfGrid;
use nalgebra::{Point3, Vector3};
use sim_bridge::{
    DerivativeConfig, HillMuscleParams, HillMusclePlugin, MillardMuscleParams, MillardMusclePlugin,
    PhysicsShape, ShapeSphere, add_sdf_geom_on_body, attach_hill_muscle, attach_millard_muscle,
    damping_jacobian, default_millard_curves, forward_checked, geom_physics_shape, load_xml,
    step_checked,
};

#[test]
fn csg_sdf_plugin_collides_with_ground_and_downcasts() {
    let xml = r#"
    <mujoco model="sdf_drop">
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="ball" pos="0 0 0.25">
          <freejoint/>
          <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let mut model = load_xml(xml).expect("XML compiles");
    let grid = Arc::new(SdfGrid::sphere(Point3::origin(), 0.2, 16, 0.05));
    let shape: Arc<dyn PhysicsShape> = Arc::new(ShapeSphere::new(grid, 0.2));

    let geom_id = add_sdf_geom_on_body(&mut model, 1, [0.0; 3], [1.0, 0.0, 0.0, 0.0], shape, 0.0)
        .expect("attach SDF geom");

    let recovered = geom_physics_shape(&model, geom_id).expect("downcast CsgSdfPlugin");
    assert_relative_eq!(
        recovered.effective_radius(&Vector3::z()).unwrap_or(0.0),
        0.2,
        epsilon = 1e-12
    );

    let mut data = mujoco::make_data(&model);
    let mut saw_contact = false;
    for _ in 0..400 {
        step_checked(&model, &mut data).expect("step");
        if data.ncon > 0 {
            saw_contact = true;
        }
    }

    assert!(saw_contact, "falling SDF sphere must contact ground plane");
    assert!(
        data.qpos[2] > 0.15 && data.qpos[2] < 0.26,
        "SDF sphere should settle on plane near z=0.2, got z={}",
        data.qpos[2]
    );
}

#[test]
fn hill_and_millard_muscle_plugins_actuate_joint_in_mujoco() {
    let xml = r#"
    <mujoco model="muscle_actuated">
      <option gravity="0 0 0" timestep="0.002"/>
      <worldbody>
        <body name="slider" pos="0 0 0">
          <joint name="s" type="slide" axis="1 0 0"/>
          <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
          <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
        </body>
      </worldbody>
      <actuator>
        <general name="m_hill" joint="s" dyntype="muscle" dynprm="0.01 0.04 0" ctrllimited="true" ctrlrange="0 1"/>
        <general name="m_millard" joint="s" dyntype="muscle" dynprm="0.01 0.04 0" ctrllimited="true" ctrlrange="0 1"/>
      </actuator>
    </mujoco>"#;

    let mut model = load_xml(xml).expect("XML compiles");
    let hill_params = HillMuscleParams {
        f0: 500.0,
        scale: 200.0,
        optimal_fiber_length: 0.1,
        tendon_slack_length: 0.2,
        max_contraction_velocity: 10.0,
        pennation_angle: 0.0,
    };
    assert!(attach_hill_muscle(&mut model, 0, HillMusclePlugin::new(hill_params)).is_some());
    let millard_params = MillardMuscleParams {
        f0: 500.0,
        l0: 0.1,
        lts: 0.2,
        penn0: 0.0,
        vmax: 10.0,
    };
    assert!(
        attach_millard_muscle(&mut model, 1, MillardMusclePlugin::new(millard_params)).is_some()
    );

    let mut data = mujoco::make_data(&model);
    // Set qpos = lts + l0 = 0.3 so normalized fiber length = 1.0 (isometric optimal).
    data.qpos[0] = 0.3;
    data.act[0] = 0.5;
    data.act[1] = 0.5;
    data.ctrl[0] = 0.8;
    data.ctrl[1] = 0.8;
    forward_checked(&model, &mut data).expect("forward");

    assert!(
        data.actuator_force[0].is_finite() && data.actuator_force[0].abs() > 100.0,
        "Hill muscle should generate force, got {}",
        data.actuator_force[0]
    );
    assert!(
        data.actuator_force[1].is_finite() && data.actuator_force[1].abs() > 100.0,
        "Millard muscle should generate force, got {}",
        data.actuator_force[1]
    );

    for _ in 0..50 {
        step_checked(&model, &mut data).expect("step");
    }
    assert!(data.qpos[0].is_finite() && (data.qpos[0] - 0.3).abs() > 1e-4);
}

#[test]
fn millard_default_curves_match_opensim_4_6_reference() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("assets/opensim_gait2392/millard_curves_opensim.json");
    let text = std::fs::read_to_string(&path).expect("read millard_curves_opensim.json");
    let json: serde_json::Value = serde_json::from_str(&text).expect("parse json");

    let curves = default_millard_curves();

    let cases: [(&str, fn(&sim_bridge::MillardCurves, f64) -> f64); 3] = [
        ("active_force_length", |c, x| c.active_fl(x)),
        ("passive_force_length", |c, x| c.passive_fl(x)),
        ("force_velocity", |c, x| c.force_velocity(x)),
    ];

    for (key, eval) in cases {
        let samples = json[key].as_array().expect("curve sample array");
        assert!(!samples.is_empty());
        let mut max_err = 0.0_f64;
        for pt in samples {
            let x = pt["x"].as_f64().expect("x");
            let y_ref = pt["y"].as_f64().expect("y");
            let y_ours = eval(curves, x);
            assert!(y_ours.is_finite(), "{key}({x}) was non-finite");
            let err = (y_ours - y_ref).abs();
            if err > max_err {
                max_err = err;
            }
        }
        assert!(
            max_err < 1e-5,
            "Millard {key} max error vs OpenSim 4.6 exceeded 1e-5: {max_err:.3e}"
        );
    }
}

#[test]
fn param_fd_damping_jacobian_is_accurate() {
    let xml = r#"
    <mujoco model="damped_pendulum">
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="link" pos="0 0 1">
          <joint name="hinge" type="hinge" axis="0 1 0" damping="0.5"/>
          <geom type="sphere" pos="0 0 -0.5" size="0.08" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let model = load_xml(xml).expect("XML compiles");
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.4;
    data.qvel[0] = 1.5;
    forward_checked(&model, &mut data).expect("forward");

    let cfg = DerivativeConfig::default();
    let jac = damping_jacobian(&model, &data, &cfg).expect("damping jacobian");
    assert_eq!(jac.nrows(), 2);
    assert_eq!(jac.ncols(), 1);
    // Increasing damping slows positive qvel: ∂qvel_next/∂damping < 0.
    assert!(
        jac[(1, 0)].is_finite() && jac[(1, 0)] < 0.0,
        "expected negative velocity sensitivity to damping, got {}",
        jac[(1, 0)]
    );
}
