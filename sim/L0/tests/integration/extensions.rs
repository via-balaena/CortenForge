//! Integration tests for CortenForge's opt-in `mujoco` `extensions` feature:
//! - `<equality><distance>` scalar geom-center distance constraints
//! - Degree-8/degree-10 `polycoef` on `<equality><joint>` (biomechanical splines)
//! - `MjData::energy_initial` baseline tracking

use approx::assert_relative_eq;
use mujoco::EnableFlags;
use sim_bridge::{body_xpos, forward_checked, geom_xpos, load_xml, step_checked, total_energy};

#[test]
fn equality_distance_enforces_geom_separation() {
    let xml = r#"
    <mujoco model="distance_eq">
      <option gravity="0 0 -9.81" timestep="0.001"/>
      <worldbody>
        <body name="anchor" pos="0 0 2">
          <geom name="g_anchor" type="sphere" size="0.05"/>
        </body>
        <body name="bob" pos="0.5 0 2">
          <freejoint/>
          <geom name="g_bob" type="sphere" size="0.1" mass="1.0"/>
        </body>
      </worldbody>
      <equality>
        <distance geom1="g_anchor" geom2="g_bob" distance="0.5"/>
      </equality>
    </mujoco>"#;

    let model = load_xml(xml).expect("distance equality XML compiles");
    assert_eq!(model.neq, 1);

    let mut data = mujoco::make_data(&model);
    for _ in 0..500 {
        step_checked(&model, &mut data).expect("step");
    }

    let sep = (geom_xpos(&data, 0) - geom_xpos(&data, 1)).norm();
    assert!(
        (sep - 0.5).abs() < 0.05,
        "distance equality should maintain separation ≈ 0.5 m, got {sep}"
    );
    // Bob should have swung downward under gravity while staying tethered.
    assert!(body_xpos(&data, 2).z < 2.0);
}

#[test]
fn degree_8_polycoef_joint_coupling_enforces_polynomial() {
    // 9-coefficient (degree-8) polynomial coupling: q1 = 0.0 + 0.5*q2 + 0.1*q2^2 + 1e-3*q2^8
    let xml = r#"
    <mujoco model="polycoef_deg8">
      <option gravity="0 0 0" timestep="0.001"/>
      <worldbody>
        <body name="driver" pos="0 0 1">
          <joint name="j_driver" type="hinge" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.03" mass="1.0"/>
        </body>
        <body name="follower" pos="1 0 1">
          <joint name="j_follower" type="hinge" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.03" mass="1.0"/>
        </body>
      </worldbody>
      <equality>
        <joint joint1="j_follower" joint2="j_driver"
               polycoef="0 0.5 0.1 0 0 0 0 0 0.001"/>
      </equality>
    </mujoco>"#;

    let model = load_xml(xml).expect("degree-8 polycoef XML compiles");
    assert_eq!(model.neq, 1);

    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.8;
    // Let follower converge to the coupled angle via equality constraint.
    for _ in 0..1000 {
        data.qpos[0] = 0.8;
        data.qvel[0] = 0.0;
        step_checked(&model, &mut data).expect("step");
    }

    let q_driver = 0.8_f64;
    let expected_follower = 0.5 * q_driver + 0.1 * q_driver.powi(2) + 0.001 * q_driver.powi(8);
    assert_relative_eq!(data.qpos[1], expected_follower, epsilon = 1e-2);
}

#[test]
fn energy_initial_tracks_baseline_and_conserves_energy() {
    let xml = r#"
    <mujoco model="energy_ext">
      <option gravity="0 0 -9.81" timestep="0.0005" integrator="RK4"/>
      <worldbody>
        <body name="pend" pos="0 0 1">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="sphere" pos="0 0 -0.5" size="0.08" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let mut model = load_xml(xml).expect("XML compiles");
    model.opt.enableflags |= EnableFlags::ENERGY.bits().cast_signed();

    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.6;
    forward_checked(&model, &mut data).expect("forward");

    let e0 = total_energy(&data);
    data.energy_initial = Some(e0);

    for _ in 0..500 {
        step_checked(&model, &mut data).expect("step");
    }

    let e_end = total_energy(&data);
    let baseline = data.energy_initial.expect("energy_initial set");
    assert_relative_eq!(baseline, e0, epsilon = 1e-12);
    assert!(
        (e_end - baseline).abs() < 1e-4,
        "RK4 undamped pendulum should conserve energy: e0={baseline}, e_end={e_end}"
    );
}
