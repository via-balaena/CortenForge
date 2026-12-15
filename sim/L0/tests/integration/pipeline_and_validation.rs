//! End-to-end MJCF & URDF compilation, analytical forward kinematics, and
//! `sim_bridge::validation` tracker integration tests.

use std::f64::consts::PI;

use approx::assert_relative_eq;
use mujoco::EnableFlags;
use nalgebra::{UnitQuaternion, Vector3};
use sim_bridge::{
    EnergyConservationTracker, LimitTracker, QuaternionNormTracker, body_xpos, body_xquat,
    forward_checked, load_urdf, load_xml, max_or_nan, min_or_nan, step_checked, total_energy,
};

#[test]
fn fk_single_hinge_and_double_pendulum_match_analytical() {
    let xml = r#"
    <mujoco model="double_pendulum_fk">
      <option gravity="0 0 0" timestep="0.001"/>
      <worldbody>
        <body name="link1" pos="0 0 1">
          <joint type="hinge" axis="0 1 0"/>
          <geom type="capsule" size="0.05 0.4" mass="1.0"/>
          <body name="link2" pos="0 0 1">
            <joint type="hinge" axis="0 1 0"/>
            <geom type="capsule" size="0.05 0.4" mass="1.0"/>
          </body>
        </body>
      </worldbody>
    </mujoco>"#;

    let model = load_xml(xml).expect("load");
    let mut data = mujoco::make_data(&model);

    forward_checked(&model, &mut data).expect("forward");
    assert_relative_eq!(
        body_xpos(&data, 1),
        Vector3::new(0.0, 0.0, 1.0),
        epsilon = 1e-10
    );
    assert_relative_eq!(
        body_xpos(&data, 2),
        Vector3::new(0.0, 0.0, 2.0),
        epsilon = 1e-10
    );

    data.qpos[0] = PI / 2.0;
    forward_checked(&model, &mut data).expect("forward");
    assert_relative_eq!(
        body_xpos(&data, 1),
        Vector3::new(0.0, 0.0, 1.0),
        epsilon = 1e-10
    );
    assert_relative_eq!(
        body_xpos(&data, 2),
        Vector3::new(1.0, 0.0, 1.0),
        epsilon = 1e-10
    );

    let expected_q = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI / 2.0);
    let actual_q = body_xquat(&data, 1);
    assert_relative_eq!(actual_q.angle_to(&expected_q), 0.0, epsilon = 1e-10);
}

#[test]
fn urdf_pendulum_loads_and_swings_under_gravity() {
    let urdf = r#"<?xml version="1.0"?>
    <robot name="urdf_pendulum">
      <link name="base_link"/>
      <link name="pendulum">
        <inertial>
          <origin xyz="0 0 -0.5" rpy="0 0 0"/>
          <mass value="1.0"/>
          <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.001"/>
        </inertial>
        <collision>
          <origin xyz="0 0 -0.5" rpy="0 0 0"/>
          <geometry><sphere radius="0.08"/></geometry>
        </collision>
      </link>
      <joint name="hinge" type="revolute">
        <parent link="base_link"/>
        <child link="pendulum"/>
        <origin xyz="0 0 1" rpy="0 0 0"/>
        <axis xyz="0 1 0"/>
        <limit lower="-3.14" upper="3.14" effort="10" velocity="10"/>
      </joint>
    </robot>"#;

    let model = load_urdf(urdf).expect("URDF compiles");
    assert_eq!(model.njnt, 1);

    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.8;
    for _ in 0..200 {
        step_checked(&model, &mut data).expect("step");
    }
    assert!(
        data.qpos[0] < 0.8,
        "URDF pendulum should swing downward from 0.8, got {}",
        data.qpos[0]
    );
}

#[test]
fn validation_trackers_verify_energy_limits_and_quaternions() {
    let xml = r#"
    <mujoco model="validation_trackers">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.001" integrator="RK4"/>
      <worldbody>
        <body name="pend" pos="0 0 2">
          <joint name="hinge" type="hinge" axis="0 1 0" limited="true" range="-1.5 1.5"/>
          <geom type="sphere" pos="0 0 -0.5" size="0.06" mass="1.0"/>
        </body>
        <body name="free_box" pos="1 0 3">
          <freejoint/>
          <geom type="box" size="0.1 0.1 0.1" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let mut model = load_xml(xml).expect("load");
    model.opt.enableflags |= EnableFlags::ENERGY.bits().cast_signed();

    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    data.qvel[4] = 2.0; // angular velocity on free body
    forward_checked(&model, &mut data).expect("forward");

    let mut energy = EnergyConservationTracker::new();
    energy.sample(total_energy(&data));
    let mut limits = LimitTracker::new();
    let mut quats = QuaternionNormTracker::new();

    let mut q_max = f64::NEG_INFINITY;
    let mut q_min = f64::INFINITY;
    for _ in 0..300 {
        step_checked(&model, &mut data).expect("step");
        energy.sample(total_energy(&data));
        limits.sample(data.qpos[0], -1.5, 1.5);
        quats.sample(data.qpos[4], data.qpos[5], data.qpos[6], data.qpos[7]);
        q_max = max_or_nan(q_max, data.qpos[0]);
        q_min = min_or_nan(q_min, data.qpos[0]);
    }

    let energy_check = energy.check(1.0);
    let limits_check = limits.check(0.05);
    let quats_check = quats.check(1e-6);
    assert!(energy_check.pass, "energy: {}", energy_check.detail);
    assert!(limits_check.pass, "limits: {}", limits_check.detail);
    assert!(quats_check.pass, "quats: {}", quats_check.detail);
    assert!(q_max.is_finite() && q_min.is_finite() && q_max > q_min);
}
