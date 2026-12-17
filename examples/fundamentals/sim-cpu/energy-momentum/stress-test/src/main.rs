//! Stress test — headless validation of all energy-momentum conservation concepts.
//!
//! 12 checks covering: free-flight conservation (KE, linear momentum, angular
//! momentum, velocity components), pendulum energy exchange, elastic bounce,
//! damped dissipation, energy flag, and multi-body conservation.
//!
//! Run: `cargo run -p example-energy-stress-test --release`

#![allow(
    clippy::doc_markdown,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::similar_names,
    clippy::too_many_lines,
    clippy::suboptimal_flops,
    clippy::needless_range_loop,
    clippy::cast_sign_loss,
    clippy::cast_lossless
)]

use mujoco::EnableFlags;
use sim_bridge::{forward_checked, load_xml, sensor_slice, step_checked, total_energy};

// ── MJCF Models ────────────────────────────────────────────────────────────

/// Free body in zero gravity with initial linear + angular velocity.
const FREE_FLIGHT_MJCF: &str = r#"
<mujoco model="free-flight">
  <compiler angle="radian"/>
  <option gravity="0 0 0" timestep="0.001" integrator="RK4">
    <flag energy="enable"/>
  </option>

  <worldbody>
    <body name="box" pos="0 0 0">
      <freejoint name="free"/>
      <inertial pos="0 0 0" mass="2.0" diaginertia="0.05 0.03 0.02"/>
      <geom type="box" size="0.15 0.1 0.08" contype="0" conaffinity="0"/>
    </body>
  </worldbody>

  <sensor>
    <subtreeangmom name="angmom" body="box"/>
  </sensor>
</mujoco>
"#;

/// Undamped pendulum for energy conservation.
const PENDULUM_MJCF: &str = r#"
<mujoco model="pendulum-energy">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.001" integrator="RK4">
    <flag energy="enable"/>
  </option>

  <worldbody>
    <body name="arm" pos="0 0 0">
      <joint name="hinge" type="hinge" axis="0 1 0" damping="0"/>
      <inertial pos="0 0 -0.2" mass="1.0" diaginertia="0.02 0.02 0.002"/>
      <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -0.4" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"#;

/// Damped pendulum for dissipation check.
const DAMPED_MJCF: &str = r#"
<mujoco model="damped-pendulum">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.001" integrator="RK4">
    <flag energy="enable"/>
  </option>

  <worldbody>
    <body name="arm" pos="0 0 0">
      <joint name="hinge" type="hinge" axis="0 1 0" damping="0.5"/>
      <inertial pos="0 0 -0.2" mass="1.0" diaginertia="0.02 0.02 0.002"/>
      <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -0.4" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"#;

/// Ball dropped onto plane for elastic bounce.
const BOUNCE_MJCF: &str = r#"
<mujoco model="elastic-bounce">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.0005" integrator="RK4">
    <flag energy="enable"/>
  </option>

  <default>
    <geom solref="-10000 -0.99" solimp="0.99 0.99 0.001 0.5 2"/>
  </default>

  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1" pos="0 0 0"/>
    <body name="ball" pos="0 0 0.55">
      <freejoint name="free"/>
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.001 0.001 0.001"/>
      <geom name="sphere" type="sphere" size="0.05" condim="1"/>
    </body>
  </worldbody>
</mujoco>
"#;

/// Multi-body free flight (3 bodies, zero gravity).
const MULTI_BODY_MJCF: &str = r#"
<mujoco model="multi-body">
  <compiler angle="radian"/>
  <option gravity="0 0 0" timestep="0.001" integrator="RK4">
    <flag energy="enable"/>
  </option>

  <worldbody>
    <body name="a" pos="0 0 0">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
    <body name="b" pos="1 0 0">
      <freejoint/>
      <inertial pos="0 0 0" mass="2.0" diaginertia="0.02 0.03 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
    <body name="c" pos="0 1 0">
      <freejoint/>
      <inertial pos="0 0 0" mass="0.5" diaginertia="0.005 0.005 0.005"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"#;

/// Energy flag disabled — verify fields stay zero.
const NO_ENERGY_MJCF: &str = r#"
<mujoco model="no-energy">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.001" integrator="RK4"/>

  <worldbody>
    <body name="arm" pos="0 0 0">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <inertial pos="0 0 -0.2" mass="1.0" diaginertia="0.02 0.02 0.002"/>
      <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -0.4" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"#;

// ── Helpers ────────────────────────────────────────────────────────────────

fn check(name: &str, pass: bool, detail: &str) -> bool {
    let tag = if pass { "PASS" } else { "FAIL" };
    println!("  [{tag}] {name}: {detail}");
    pass
}

// ── Check 1: Free-flight KE conservation ───────────────────────────────────

fn check_1_free_flight_ke() -> (u32, u32) {
    let model = load_xml(FREE_FLIGHT_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Initial velocity: linear [0.5, 0.3, 0] + angular [0.2, 0.1, 0.4]
    data.qvel[0] = 0.5;
    data.qvel[1] = 0.3;
    data.qvel[2] = 0.0;
    data.qvel[3] = 0.2;
    data.qvel[4] = 0.1;
    data.qvel[5] = 0.4;

    forward_checked(&model, &mut data).expect("forward");
    let ke_initial = data.energy[1];

    // Simulate 10 seconds
    let steps = 10_000; // 10s at dt=0.001
    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
    }

    let ke_final = data.energy[1];
    let drift = (ke_final - ke_initial).abs();

    let p = check(
        "Free-flight KE",
        drift < 1e-10,
        &format!("initial={ke_initial:.12}, final={ke_final:.12}, drift={drift:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Check 2: Free-flight linear momentum ───────────────────────────────────

fn check_2_free_flight_linear_momentum() -> (u32, u32) {
    let model = load_xml(FREE_FLIGHT_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    data.qvel[0] = 0.5;
    data.qvel[1] = 0.3;
    data.qvel[2] = 0.0;
    data.qvel[3] = 0.2;
    data.qvel[4] = 0.1;
    data.qvel[5] = 0.4;

    let mass = model.body_mass[1]; // body 0 is world
    let p_initial = [
        mass * data.qvel[0],
        mass * data.qvel[1],
        mass * data.qvel[2],
    ];

    let steps = 10_000;
    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
    }

    let p_final = [
        mass * data.qvel[0],
        mass * data.qvel[1],
        mass * data.qvel[2],
    ];

    let drift = ((p_final[0] - p_initial[0]).powi(2)
        + (p_final[1] - p_initial[1]).powi(2)
        + (p_final[2] - p_initial[2]).powi(2))
    .sqrt();

    let p = check(
        "Free-flight linear momentum",
        drift < 1e-10,
        &format!(
            "p_init=[{:.6}, {:.6}, {:.6}], p_final=[{:.6}, {:.6}, {:.6}], drift={drift:.2e}",
            p_initial[0], p_initial[1], p_initial[2], p_final[0], p_final[1], p_final[2]
        ),
    );
    (u32::from(p), 1)
}

// ── Check 3: Free-flight angular momentum ──────────────────────────────────

fn check_3_free_flight_angular_momentum() -> (u32, u32) {
    let model = load_xml(FREE_FLIGHT_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    data.qvel[0] = 0.5;
    data.qvel[1] = 0.3;
    data.qvel[2] = 0.0;
    data.qvel[3] = 0.2;
    data.qvel[4] = 0.1;
    data.qvel[5] = 0.4;

    // Run forward to populate sensor data (triggers mj_subtree_vel)
    forward_checked(&model, &mut data).expect("forward");
    let l_slice = sensor_slice(&model, &data, 0).expect("subtreeangmom sensor");
    let l_initial = [l_slice[0], l_slice[1], l_slice[2]];
    let l_initial_mag = (l_initial[0].powi(2) + l_initial[1].powi(2) + l_initial[2].powi(2)).sqrt();

    let steps = 10_000;
    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
    }
    // Need a forward() to recompute sensors after final step
    forward_checked(&model, &mut data).expect("forward");

    let l_slice = sensor_slice(&model, &data, 0).expect("subtreeangmom sensor");
    let l_final = [l_slice[0], l_slice[1], l_slice[2]];
    let l_final_mag = (l_final[0].powi(2) + l_final[1].powi(2) + l_final[2].powi(2)).sqrt();

    let drift = (l_final_mag - l_initial_mag).abs();

    let p = check(
        "Free-flight angular momentum",
        drift < 1e-8,
        &format!("|L_init|={l_initial_mag:.10}, |L_final|={l_final_mag:.10}, drift={drift:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Check 4: Free-flight velocity components constant (symmetric body) ─────

/// Symmetric body — angular velocity is constant in world frame (no precession).
const SYMMETRIC_MJCF: &str = r#"
<mujoco model="symmetric-free">
  <compiler angle="radian"/>
  <option gravity="0 0 0" timestep="0.001" integrator="RK4">
    <flag energy="enable"/>
  </option>

  <worldbody>
    <body name="sphere" pos="0 0 0">
      <freejoint name="free"/>
      <inertial pos="0 0 0" mass="2.0" diaginertia="0.04 0.04 0.04"/>
      <geom type="sphere" size="0.1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"#;

fn check_4_free_flight_velocity_components() -> (u32, u32) {
    let model = load_xml(SYMMETRIC_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    let init_vel = [0.5, 0.3, 0.0, 0.2, 0.1, 0.4];
    data.qvel[..6].copy_from_slice(&init_vel);

    let steps = 10_000;
    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
    }

    let mut max_drift: f64 = 0.0;
    for i in 0..6 {
        let drift = (data.qvel[i] - init_vel[i]).abs();
        max_drift = sim_bridge::validation::max_or_nan(max_drift, drift);
    }

    let p = check(
        "Free-flight velocity components (symmetric)",
        max_drift < 1e-10,
        &format!(
            "qvel=[{:.10}, {:.10}, {:.10}, {:.10}, {:.10}, {:.10}], max_drift={max_drift:.2e}",
            data.qvel[0], data.qvel[1], data.qvel[2], data.qvel[3], data.qvel[4], data.qvel[5]
        ),
    );
    (u32::from(p), 1)
}

// ── Check 5: Undamped pendulum energy conservation ─────────────────────────

fn check_5_pendulum_energy_conservation() -> (u32, u32) {
    let model = load_xml(PENDULUM_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Start at 45 degrees
    data.qpos[0] = std::f64::consts::FRAC_PI_4;
    forward_checked(&model, &mut data).expect("forward");
    let e_initial = total_energy(&data);

    let steps = 10_000; // 10s
    let mut max_drift_pct: f64 = 0.0;
    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
        let drift_pct = ((total_energy(&data) - e_initial) / e_initial.abs()).abs() * 100.0;
        max_drift_pct = sim_bridge::validation::max_or_nan(max_drift_pct, drift_pct);
    }

    let p = check(
        "Undamped pendulum energy",
        max_drift_pct < 0.5,
        &format!(
            "E_init={e_initial:.6}, E_final={:.6}, max_drift={max_drift_pct:.4}%",
            total_energy(&data)
        ),
    );
    (u32::from(p), 1)
}

// ── Check 6: Pendulum energy partition ─────────────────────────────────────

fn check_6_pendulum_energy_partition() -> (u32, u32) {
    let model = load_xml(PENDULUM_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Start at 90 degrees (horizontal) for large energy partition
    data.qpos[0] = std::f64::consts::FRAC_PI_2;
    forward_checked(&model, &mut data).expect("forward");
    let pe_initial = data.energy[0];

    // Simulate until pendulum reaches bottom (qpos crosses 0 going negative)
    let mut prev_qpos = data.qpos[0];
    let mut found_bottom = false;
    for _ in 0..5_000 {
        step_checked(&model, &mut data).expect("step");
        let q = data.qpos[0];
        if prev_qpos > 0.0 && q <= 0.0 {
            found_bottom = true;
            break;
        }
        prev_qpos = q;
    }

    // At bottom: all PE drop should have converted to KE
    let pe_drop = pe_initial - data.energy[0];
    let ke_ratio = if pe_drop.abs() > 1e-12 {
        data.energy[1] / pe_drop
    } else {
        0.0
    };

    let p = check(
        "Pendulum energy partition",
        found_bottom && ke_ratio > 0.9,
        &format!(
            "at bottom: KE={:.6}, PE_drop={pe_drop:.6}, KE/PE_drop={ke_ratio:.4} (need >0.9)",
            data.energy[1],
        ),
    );
    (u32::from(p), 1)
}

// ── Check 7: Elastic bounce energy ─────────────────────────────────────────

fn check_7_elastic_bounce_energy() -> (u32, u32) {
    let model = load_xml(BOUNCE_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    forward_checked(&model, &mut data).expect("forward");
    let e_initial = total_energy(&data);

    // Simulate to the apex after first bounce (vz crosses zero going negative).
    // Energy measured at apex is in free flight — no contact spring artifacts.
    let mut hit_ground = false;
    let mut rising = false;
    let mut found_apex = false;
    let mut prev_vz: f64 = 0.0;
    let mut e_at_apex = e_initial;

    for _ in 0..40_000 {
        // 20s at dt=0.0005
        step_checked(&model, &mut data).expect("step");
        let z = data.qpos[2];
        let vz = data.qvel[2];

        if z < 0.1 && vz < 0.0 {
            hit_ground = true;
        }
        if hit_ground && vz > 0.0 {
            rising = true;
        }
        // Apex: was rising, now falling (vz crosses zero going negative)
        if rising && prev_vz > 0.0 && vz <= 0.0 {
            found_apex = true;
            e_at_apex = total_energy(&data);
            break;
        }
        prev_vz = vz;
    }

    let loss_pct = if e_initial.abs() > 1e-12 {
        ((e_initial - e_at_apex) / e_initial.abs()).abs() * 100.0
    } else {
        100.0
    };

    let p = check(
        "Elastic bounce energy",
        found_apex && loss_pct < 5.0,
        &format!("E_init={e_initial:.6}, E_apex={e_at_apex:.6}, loss={loss_pct:.2}%"),
    );
    (u32::from(p), 1)
}

// ── Check 8: Bounce height (restitution) ───────────────────────────────────

fn check_8_bounce_height() -> (u32, u32) {
    let model = load_xml(BOUNCE_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    let z_drop = data.qpos[2]; // initial height
    let sphere_r = 0.05;

    // Simulate and track max height after first bounce
    let mut hit_ground = false;
    let mut max_z_after_bounce: f64 = 0.0;
    let mut tracking_rise = false;
    let mut prev_vz = 0.0;

    for _ in 0..40_000 {
        // 20s at dt=0.0005
        step_checked(&model, &mut data).expect("step");
        let z = data.qpos[2];
        let vz = data.qvel[2];

        if !z.is_finite() || !vz.is_finite() {
            max_z_after_bounce = f64::NAN;
            break;
        }

        if z < sphere_r + 0.02 && vz < 0.0 {
            hit_ground = true;
        }
        if hit_ground && vz > 0.0 {
            tracking_rise = true;
        }
        if tracking_rise {
            max_z_after_bounce = sim_bridge::validation::max_or_nan(max_z_after_bounce, z);
            // Stop when ball starts falling again after bounce
            if prev_vz > 0.0 && vz <= 0.0 {
                break;
            }
        }
        prev_vz = vz;
    }

    let restitution = if z_drop > sphere_r {
        (max_z_after_bounce - sphere_r) / (z_drop - sphere_r)
    } else {
        0.0
    };

    let p = check(
        "Bounce height",
        hit_ground
            && max_z_after_bounce.is_finite()
            && restitution.is_finite()
            && restitution > 0.85,
        &format!(
            "drop={z_drop:.4}, bounce_apex={max_z_after_bounce:.4}, restitution={restitution:.4}"
        ),
    );
    (u32::from(p), 1)
}

// ── Check 9: Damped pendulum monotonic ─────────────────────────────────────

fn check_9_damped_monotonic() -> (u32, u32) {
    let model = load_xml(DAMPED_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    data.qpos[0] = std::f64::consts::FRAC_PI_4;
    forward_checked(&model, &mut data).expect("forward");
    let mut prev_energy = total_energy(&data);

    let steps = 10_000;
    let mut violations = 0u32;
    let mut max_increase: f64 = 0.0;

    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
        let e = total_energy(&data);
        let increase = e - prev_energy;
        if !increase.is_finite() || increase > 1e-12 {
            violations += 1;
            max_increase = sim_bridge::validation::max_or_nan(max_increase, increase);
        }
        prev_energy = e;
    }

    let p = check(
        "Damped pendulum monotonic",
        violations == 0,
        &format!("violations={violations}, max_increase={max_increase:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Check 10: Damped pendulum dissipation ──────────────────────────────────

fn check_10_damped_dissipation() -> (u32, u32) {
    let model = load_xml(DAMPED_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    data.qpos[0] = std::f64::consts::FRAC_PI_4;
    forward_checked(&model, &mut data).expect("forward");

    // Track max KE (occurs at first bottom swing) and final KE
    let steps = 10_000;
    let mut ke_max: f64 = 0.0;
    let mut all_ke_finite = true;
    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
        if !data.energy[1].is_finite() {
            all_ke_finite = false;
        }
        ke_max = sim_bridge::validation::max_or_nan(ke_max, data.energy[1]);
    }
    let ke_final = data.energy[1];

    let remaining_pct = if !all_ke_finite || !ke_max.is_finite() || !ke_final.is_finite() {
        f64::NAN
    } else if ke_max > 1e-12 {
        (ke_final / ke_max) * 100.0
    } else {
        0.0
    };

    let p = check(
        "Damped pendulum dissipation",
        all_ke_finite
            && ke_max.is_finite()
            && ke_final.is_finite()
            && ke_max > 0.01
            && remaining_pct.is_finite()
            && remaining_pct < 20.0,
        &format!("KE_max={ke_max:.6}, KE_final={ke_final:.8}, remaining={remaining_pct:.2}%"),
    );
    (u32::from(p), 1)
}

// ── Check 11: Energy flag disabled ─────────────────────────────────────────

fn check_11_energy_flag_disabled() -> (u32, u32) {
    let model = load_xml(NO_ENERGY_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Verify flag is not set
    assert!(
        model.opt.enableflags & EnableFlags::ENERGY.bits().cast_signed() == 0,
        "energy should be disabled"
    );

    data.qpos[0] = std::f64::consts::FRAC_PI_4;

    for _ in 0..100 {
        step_checked(&model, &mut data).expect("step");
    }

    let p = check(
        "Energy flag disabled",
        data.energy[1] == 0.0 && data.energy[0] == 0.0,
        &format!(
            "KE={}, PE={} (both should be 0.0)",
            data.energy[1], data.energy[0]
        ),
    );
    (u32::from(p), 1)
}

// ── Check 12: Multi-body conservation ──────────────────────────────────────

fn check_12_multi_body_conservation() -> (u32, u32) {
    let model = load_xml(MULTI_BODY_MJCF).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Give each body different velocities
    // Body 0 (world) has no DOFs. Bodies 1,2,3 each have 6 DOFs.
    // qvel layout: [body1_lin(3), body1_ang(3), body2_lin(3), body2_ang(3), body3_lin(3), body3_ang(3)]
    let velocities = [
        0.3, 0.1, -0.2, 0.1, 0.0, 0.3, // body a
        -0.2, 0.4, 0.1, 0.0, -0.2, 0.1, // body b
        0.1, -0.1, 0.5, 0.2, 0.1, -0.1, // body c
    ];
    for (i, &v) in velocities.iter().enumerate() {
        data.qvel[i] = v;
    }

    forward_checked(&model, &mut data).expect("forward");
    let ke_initial = data.energy[1];

    let steps = 10_000;
    for _ in 0..steps {
        step_checked(&model, &mut data).expect("step");
    }

    let ke_final = data.energy[1];
    let drift = (ke_final - ke_initial).abs();

    let p = check(
        "Multi-body conservation",
        drift < 1e-10,
        &format!("KE_init={ke_initial:.10}, KE_final={ke_final:.10}, drift={drift:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Main ───────────────────────────────────────────────────────────────────

fn main() {
    println!("=== Energy-Momentum — Stress Test ===\n");

    let mut total = 0u32;
    let mut passed = 0u32;

    println!("-- 1. Free-flight KE conservation --");
    let (p, t) = check_1_free_flight_ke();
    passed += p;
    total += t;

    println!("\n-- 2. Free-flight linear momentum --");
    let (p, t) = check_2_free_flight_linear_momentum();
    passed += p;
    total += t;

    println!("\n-- 3. Free-flight angular momentum --");
    let (p, t) = check_3_free_flight_angular_momentum();
    passed += p;
    total += t;

    println!("\n-- 4. Free-flight velocity components --");
    let (p, t) = check_4_free_flight_velocity_components();
    passed += p;
    total += t;

    println!("\n-- 5. Undamped pendulum energy --");
    let (p, t) = check_5_pendulum_energy_conservation();
    passed += p;
    total += t;

    println!("\n-- 6. Pendulum energy partition --");
    let (p, t) = check_6_pendulum_energy_partition();
    passed += p;
    total += t;

    println!("\n-- 7. Elastic bounce energy --");
    let (p, t) = check_7_elastic_bounce_energy();
    passed += p;
    total += t;

    println!("\n-- 8. Bounce height --");
    let (p, t) = check_8_bounce_height();
    passed += p;
    total += t;

    println!("\n-- 9. Damped pendulum monotonic --");
    let (p, t) = check_9_damped_monotonic();
    passed += p;
    total += t;

    println!("\n-- 10. Damped pendulum dissipation --");
    let (p, t) = check_10_damped_dissipation();
    passed += p;
    total += t;

    println!("\n-- 11. Energy flag disabled --");
    let (p, t) = check_11_energy_flag_disabled();
    passed += p;
    total += t;

    println!("\n-- 12. Multi-body conservation --");
    let (p, t) = check_12_multi_body_conservation();
    passed += p;
    total += t;

    println!("\n============================================================");
    println!("  TOTAL: {passed}/{total} checks passed");
    if passed == total {
        println!("  ALL PASS");
    } else {
        println!("  {} FAILED", total - passed);
        std::process::exit(1);
    }
}
