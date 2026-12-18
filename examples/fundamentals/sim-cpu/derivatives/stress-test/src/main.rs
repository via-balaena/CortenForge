//! Stress test — headless validation of finite-difference and analytical derivatives.
//!
//! 32 checks covering: dimensions (4), eigenvalue analysis (3), FD convergence (3),
//! hybrid vs FD agreement (3), sensor derivatives (3), inverse dynamics (3),
//! integrator coverage (4), quaternion handling (3), actuator/activation (3),
//! contact sensitivity (2), config edge cases (1).
//!
//! Run: `cargo run -p example-derivatives-stress-test --release`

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
    clippy::cast_lossless,
    clippy::option_if_let_else,
    non_snake_case
)]

use std::f64::consts::PI;

use mujoco::{DerivativeFdError, MjModel};
use nalgebra::DMatrix;
use sim_bridge::fixtures::n_link_pendulum;
use sim_bridge::{
    DerivativeConfig, ParamJacobianError, dense_mass_matrix, dim, fd_convergence_check,
    forward_checked, inverse_derivatives_fd, load_xml, max_relative_error, smooth_vel_dense,
    smooth_vel_fd_dense, step_checked, transition_derivatives_fd,
};

// ── Helpers ────────────────────────────────────────────────────────────────

fn check(name: &str, pass: bool, detail: &str) -> bool {
    let tag = if pass { "PASS" } else { "FAIL" };
    println!("  [{tag}] {name}: {detail}");
    pass
}

/// Build a pendulum with a filter actuator (has activation dynamics, na=1).
fn pendulum_with_activation() -> MjModel {
    let mjcf = r#"
    <mujoco model="pendulum-activation">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
          <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -1" rgba="0.5 0.5 0.5 1"/>
        </body>
      </worldbody>
      <actuator>
        <general name="filtered" joint="hinge" dyntype="filter" dynprm="0.1"
                 gainprm="1" biastype="none"/>
      </actuator>
    </mujoco>
    "#;
    load_xml(mjcf).expect("MJCF should parse")
}

/// Build a pendulum with a motor (stateless, na=0).
fn pendulum_with_motor() -> MjModel {
    let mjcf = r#"
    <mujoco model="pendulum-motor">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
          <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -1" rgba="0.5 0.5 0.5 1"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="torque" joint="hinge" gear="1"/>
      </actuator>
    </mujoco>
    "#;
    load_xml(mjcf).expect("MJCF should parse")
}

/// Build a pendulum with sensors (jointpos + jointvel) and a motor.
fn pendulum_with_sensors() -> MjModel {
    let mjcf = r#"
    <mujoco model="pendulum-sensors">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
          <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -1" rgba="0.5 0.5 0.5 1"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="torque" joint="hinge" gear="1"/>
      </actuator>
      <sensor>
        <jointpos name="pos" joint="hinge"/>
        <jointvel name="vel" joint="hinge"/>
      </sensor>
    </mujoco>
    "#;
    load_xml(mjcf).expect("MJCF should parse")
}

/// Build a ball-joint pendulum.
fn ball_pendulum() -> MjModel {
    let mjcf = r#"
    <mujoco model="ball-pendulum">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="ball" type="ball"/>
          <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
          <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -1" rgba="0.5 0.5 0.5 1"/>
        </body>
      </worldbody>
    </mujoco>
    "#;
    load_xml(mjcf).expect("MJCF should parse")
}

/// Build a free-joint body.
fn free_body() -> MjModel {
    let mjcf = r#"
    <mujoco model="free-body">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="box" pos="0 0 1">
          <freejoint name="free"/>
          <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
          <geom type="box" size="0.1 0.1 0.1" rgba="0.5 0.5 0.5 1"
                contype="0" conaffinity="0"/>
        </body>
      </worldbody>
    </mujoco>
    "#;
    load_xml(mjcf).expect("MJCF should parse")
}

/// Build a pendulum with damping.
fn pendulum_with_damping() -> MjModel {
    let mjcf = r#"
    <mujoco model="pendulum-damped">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0" damping="0.5"/>
          <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
          <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -1" rgba="0.5 0.5 0.5 1"/>
        </body>
      </worldbody>
    </mujoco>
    "#;
    load_xml(mjcf).expect("MJCF should parse")
}

/// Contact damping of [`contact_model`], the same at every stiffness.
const CONTACT_DAMPING: f64 = 50.0;

/// Build a model with contact (box on plane), its solref in direct format
/// (`-stiffness -damping`, both negative: MuJoCo replaces a mixed solref by the
/// default).
fn contact_model(stiffness: f64) -> MjModel {
    let mjcf = format!(
        r#"
    <mujoco model="contact-box">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.01"
              rgba="0.3 0.3 0.3 1"/>
        <body name="box" pos="0 0 0.15">
          <freejoint name="free"/>
          <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
          <geom name="cube" type="box" size="0.1 0.1 0.1"
                solref="{} {}" rgba="0.8 0.3 0.3 1"/>
        </body>
      </worldbody>
    </mujoco>
    "#,
        -stiffness, -CONTACT_DAMPING
    );
    load_xml(&mjcf).expect("MJCF should parse")
}

/// Build a multi-actuator model (3 hinges, 2 motors).
fn multi_actuator() -> MjModel {
    let mjcf = r#"
    <mujoco model="multi-actuator">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002"/>
      <worldbody>
        <body name="link1" pos="0 0 0">
          <joint name="j1" type="hinge" axis="0 1 0"/>
          <inertial pos="0 0 -0.3" mass="0.5" diaginertia="0.01 0.01 0.001"/>
          <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -0.5" rgba="0.5 0.5 0.5 1"/>
          <body name="link2" pos="0 0 -0.5">
            <joint name="j2" type="hinge" axis="0 1 0"/>
            <inertial pos="0 0 -0.3" mass="0.5" diaginertia="0.01 0.01 0.001"/>
            <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -0.5" rgba="0.5 0.5 0.5 1"/>
            <body name="link3" pos="0 0 -0.5">
              <joint name="j3" type="hinge" axis="0 1 0"/>
              <inertial pos="0 0 -0.3" mass="0.5" diaginertia="0.01 0.01 0.001"/>
              <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -0.5" rgba="0.5 0.5 0.5 1"/>
            </body>
          </body>
        </body>
      </worldbody>
      <actuator>
        <motor name="m1" joint="j1" gear="1"/>
        <motor name="m2" joint="j2" gear="1"/>
      </actuator>
    </mujoco>
    "#;
    load_xml(mjcf).expect("MJCF should parse")
}

/// Build a pendulum with a given integrator.
fn pendulum_with_integrator(integrator: &str) -> MjModel {
    let mjcf = format!(
        r#"
    <mujoco model="pendulum-{integrator}">
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="0.002" integrator="{integrator}"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
          <geom type="capsule" size="0.02" fromto="0 0 0  0 0 -1" rgba="0.5 0.5 0.5 1"/>
        </body>
      </worldbody>
    </mujoco>
    "#
    );
    load_xml(&mjcf).expect("MJCF should parse")
}

/// Compute eigenvalues of a 2×2 matrix via the quadratic formula.
/// Returns (λ1, λ2) as complex numbers (real, imag).
fn eigenvalues_2x2(mat: &DMatrix<f64>) -> [(f64, f64); 2] {
    assert_eq!(mat.nrows(), 2, "eigenvalues_2x2 requires a 2-row matrix");
    assert_eq!(mat.ncols(), 2, "eigenvalues_2x2 requires a 2-column matrix");
    let m00 = mat[(0, 0)];
    let m01 = mat[(0, 1)];
    let m10 = mat[(1, 0)];
    let m11 = mat[(1, 1)];
    let trace = m00 + m11;
    let det = m00 * m11 - m01 * m10;
    let disc = trace * trace - 4.0 * det;
    if disc >= 0.0 {
        let sqrt_disc = disc.sqrt();
        [
            (f64::midpoint(trace, sqrt_disc), 0.0),
            (f64::midpoint(trace, -sqrt_disc), 0.0),
        ]
    } else {
        let sqrt_disc = (-disc).sqrt();
        [
            (trace / 2.0, sqrt_disc / 2.0),
            (trace / 2.0, -sqrt_disc / 2.0),
        ]
    }
}

/// Magnitude of a complex number, propagating non-finite components as `NaN`
/// (unlike IEEE-754 `hypot`, where `(+inf).hypot(NaN) == +inf`).
fn complex_mag(c: (f64, f64)) -> f64 {
    if !c.0.is_finite() || !c.1.is_finite() {
        f64::NAN
    } else {
        c.0.hypot(c.1)
    }
}

// ── Dimensions (4 checks) ─────────────────────────────────────────────────

fn check_1_a_dim_with_activation() -> (u32, u32) {
    let model = pendulum_with_activation();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    // nv=1, na=1 → state_dim = 2*1+1 = 3
    let nv = dim(model.nv);
    let na = dim(model.na);
    let state_dim = 2 * nv + na;
    let a_ok = d.a.nrows() == state_dim && d.a.ncols() == state_dim;
    let detail = format!(
        "A: {}×{}, expected {}×{} (nv={nv}, na={na})",
        d.a.nrows(),
        d.a.ncols(),
        state_dim,
        state_dim,
    );
    let p = check("A dim with activation", a_ok, &detail);
    (u32::from(p), 1)
}

fn check_2_b_dim_with_motor() -> (u32, u32) {
    let model = pendulum_with_motor();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    let state_dim = 2 * dim(model.nv) + dim(model.na);
    let nu = dim(model.nu);
    let b_ok = d.b.nrows() == state_dim && d.b.ncols() == nu;
    let detail = format!(
        "B: {}×{}, expected {}×{} (nu={nu})",
        d.b.nrows(),
        d.b.ncols(),
        state_dim,
        nu,
    );
    let p = check("B dim with motor", b_ok, &detail);
    (u32::from(p), 1)
}

fn check_3_free_joint_dims() -> (u32, u32) {
    let model = free_body();
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    // Free joint: nq=7 but nv=6, na=0, nu=0
    let nv = dim(model.nv);
    let na = dim(model.na);
    let nu = dim(model.nu);
    let state_dim = 2 * nv + na; // 12
    let a_ok = d.a.nrows() == state_dim && d.a.ncols() == state_dim;
    let b_ok = d.b.nrows() == state_dim && d.b.ncols() == nu;
    let detail = format!(
        "A: {}×{} (expected 12×12), B: {}×{} (nv={nv}, nu={nu})",
        d.a.nrows(),
        d.a.ncols(),
        d.b.nrows(),
        d.b.ncols(),
    );
    let p = check("Free joint dims", a_ok && b_ok, &detail);
    (u32::from(p), 1)
}

fn check_4_ball_joint_dims() -> (u32, u32) {
    let model = ball_pendulum();
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    // Ball joint: nq=4 but nv=3, na=0, nu=0
    let state_dim = 2 * dim(model.nv) + dim(model.na); // 6
    let a_ok = d.a.nrows() == state_dim && d.a.ncols() == state_dim;
    let detail = format!(
        "A: {}×{} (expected 6×6, nq={}, nv={})",
        d.a.nrows(),
        d.a.ncols(),
        model.nq,
        model.nv
    );
    let p = check("Ball joint dims", a_ok, &detail);
    (u32::from(p), 1)
}

// ── Eigenvalue analysis (3 checks) ────────────────────────────────────────

fn check_5_unstable_upright() -> (u32, u32) {
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = PI; // upright (unstable equilibrium)
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    let eigs = eigenvalues_2x2(&d.a);
    let max_mag = sim_bridge::validation::max_or_nan(complex_mag(eigs[0]), complex_mag(eigs[1]));
    let p = check(
        "Upright → unstable (|λ| > 1)",
        max_mag.is_finite() && max_mag > 1.0,
        &format!("max |λ| = {max_mag:.6}"),
    );
    (u32::from(p), 1)
}

fn check_6_stable_downward() -> (u32, u32) {
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.0; // hanging down (stable equilibrium)
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    let eigs = eigenvalues_2x2(&d.a);
    let max_mag = sim_bridge::validation::max_or_nan(complex_mag(eigs[0]), complex_mag(eigs[1]));
    // Discrete-time stable: all |λ| ≤ 1 (with small margin for FD noise)
    let p = check(
        "Downward → stable (|λ| ≤ 1)",
        max_mag <= 1.0 + 1e-6,
        &format!("max |λ| = {max_mag:.6}"),
    );
    (u32::from(p), 1)
}

fn check_7_eigenvalues_real() -> (u32, u32) {
    // Undamped 1-DOF pendulum at upright: eigenvalues should be real
    // (one > 1, one < 1 — saddle point in discrete time).
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = PI;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    let eigs = eigenvalues_2x2(&d.a);
    let imag_mag = sim_bridge::validation::max_or_nan(eigs[0].1.abs(), eigs[1].1.abs());
    let p = check(
        "1-DOF upright eigenvalues real",
        imag_mag < 1e-6,
        &format!("max |imag| = {imag_mag:.2e}"),
    );
    (u32::from(p), 1)
}

// ── FD convergence (3 checks) ────────────────────────────────��────────────

fn check_8_centered_convergence() -> (u32, u32) {
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    forward_checked(&model, &mut data).expect("forward");

    let gt_config = DerivativeConfig {
        eps: 1e-8,
        centered: true,
    };
    let gt = transition_derivatives_fd(&model, &data, &gt_config, false).expect("fd");

    // Coarse eps values so centered O(eps²) convergence is visible.
    let eps1 = 1e-2;
    let eps2 = eps1 / 2.0;

    let c1 = DerivativeConfig {
        eps: eps1,
        centered: true,
    };
    let c2 = DerivativeConfig {
        eps: eps2,
        centered: true,
    };

    let d1 = transition_derivatives_fd(&model, &data, &c1, false).expect("fd");
    let d2 = transition_derivatives_fd(&model, &data, &c2, false).expect("fd");

    let (err1, _) = max_relative_error(&d1.a, &gt.a, 1e-10);
    let (err2, _) = max_relative_error(&d2.a, &gt.a, 1e-10);

    // Centered: O(eps²). Halving eps should ~quarter the error.
    // Ratio should be ~4, accept > 2 to be robust.
    // A non-finite error forces ratio to NaN so the check fails.
    let ratio = if !err1.is_finite() || !err2.is_finite() {
        f64::NAN
    } else if err2 > 1e-14 {
        err1 / err2
    } else {
        4.0
    };
    let p = check(
        "Centered O(eps²) convergence",
        ratio.is_finite() && ratio > 2.0,
        &format!("err({eps1:.0e}) = {err1:.2e}, err({eps2:.0e}) = {err2:.2e}, ratio = {ratio:.1}"),
    );
    (u32::from(p), 1)
}

fn check_9_forward_convergence() -> (u32, u32) {
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    forward_checked(&model, &mut data).expect("forward");

    // Ground truth: centered at small eps
    let gt_config = DerivativeConfig {
        eps: 1e-7,
        centered: true,
    };
    let gt = transition_derivatives_fd(&model, &data, &gt_config, false).expect("fd");

    let eps1 = 1e-4;
    let eps2 = eps1 / 2.0;

    let c1 = DerivativeConfig {
        eps: eps1,
        centered: false,
    };
    let c2 = DerivativeConfig {
        eps: eps2,
        centered: false,
    };

    let d1 = transition_derivatives_fd(&model, &data, &c1, false).expect("fd");
    let d2 = transition_derivatives_fd(&model, &data, &c2, false).expect("fd");

    let (err1, _) = max_relative_error(&d1.a, &gt.a, 1e-10);
    let (err2, _) = max_relative_error(&d2.a, &gt.a, 1e-10);

    // Forward: O(eps). Halving eps should ~halve the error.
    // Ratio should be ~2, accept > 1.5 to be robust.
    // A non-finite error forces ratio to NaN so the check fails.
    let ratio = if !err1.is_finite() || !err2.is_finite() {
        f64::NAN
    } else if err2 > 1e-14 {
        err1 / err2
    } else {
        2.0
    };
    let p = check(
        "Forward O(eps) convergence",
        ratio.is_finite() && ratio > 1.5,
        &format!("err({eps1:.0e}) = {err1:.2e}, err({eps2:.0e}) = {err2:.2e}, ratio = {ratio:.1}"),
    );
    (u32::from(p), 1)
}

fn check_10_fd_convergence_utility() -> (u32, u32) {
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    forward_checked(&model, &mut data).expect("forward");

    let ok = fd_convergence_check(&model, &data, 1e-6, 0.1).expect("convergence check");
    let p = check(
        "fd_convergence_check at default eps",
        ok,
        &format!("converged = {ok}"),
    );
    (u32::from(p), 1)
}

// ── Analytical vs FD agreement (3 checks) ─────────────────────────────────

fn check_11_hybrid_vs_fd_A() -> (u32, u32) {
    let model = n_link_pendulum(3, 1.0, 0.5);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    data.qpos[1] = -0.5;
    data.qpos[2] = 0.7;
    data.qvel[0] = 0.4;
    data.qvel[1] = -0.3;
    data.qvel[2] = 0.2;
    forward_checked(&model, &mut data).expect("forward");

    let ana = smooth_vel_dense(&model, &data);
    let fd = smooth_vel_fd_dense(&model, &data, 1e-6).expect("smooth_vel_fd");

    let (err, loc) = max_relative_error(&fd, &ana, 1e-10);
    let p = check(
        "Analytical vs FD: smooth_vel (3-link)",
        err < 1e-4,
        &format!("max rel err = {err:.2e} at ({}, {})", loc.0, loc.1),
    );
    (u32::from(p), 1)
}

fn check_12_hybrid_vs_fd_actuated() -> (u32, u32) {
    let model = multi_actuator();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    data.qpos[1] = -0.5;
    data.qpos[2] = 0.7;
    data.qvel[0] = 0.5;
    data.qvel[1] = -0.2;
    data.qvel[2] = 0.3;
    forward_checked(&model, &mut data).expect("forward");

    let ana = smooth_vel_dense(&model, &data);
    let fd_v = smooth_vel_fd_dense(&model, &data, 1e-6).expect("smooth_vel_fd");
    let (err_v, _) = max_relative_error(&fd_v, &ana, 1e-6);

    let centered = transition_derivatives_fd(
        &model,
        &data,
        &DerivativeConfig {
            eps: 1e-6,
            centered: true,
        },
        false,
    )
    .expect("centered fd");
    let forward = transition_derivatives_fd(
        &model,
        &data,
        &DerivativeConfig {
            eps: 1e-7,
            centered: false,
        },
        false,
    )
    .expect("forward fd");
    let (err_a, _) = max_relative_error(&centered.a, &forward.a, 1e-6);
    let (err_b, _) = max_relative_error(&centered.b, &forward.b, 1e-6);

    let ok = err_v < 1e-4 && err_a < 1e-3 && err_b < 1e-3;
    let p = check(
        "Analytical vs FD: actuated smooth_vel + A/B",
        ok,
        &format!(
            "err_vel = {err_v:.2e}, err_A = {err_a:.2e}, err_B = {err_b:.2e} (nu={})",
            model.nu
        ),
    );
    (u32::from(p), 1)
}

fn check_13_validate_utility() -> (u32, u32) {
    let model = n_link_pendulum(2, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    data.qpos[1] = -0.3;
    data.qvel[0] = 0.6;
    data.qvel[1] = -0.4;
    forward_checked(&model, &mut data).expect("forward");

    let ana = smooth_vel_dense(&model, &data);
    let fd_v = smooth_vel_fd_dense(&model, &data, 1e-7).expect("smooth_vel_fd");
    let (err_v, _) = max_relative_error(&fd_v, &ana, 1e-6);

    let centered = transition_derivatives_fd(
        &model,
        &data,
        &DerivativeConfig {
            eps: 1e-6,
            centered: true,
        },
        false,
    )
    .expect("centered fd");
    let forward = transition_derivatives_fd(
        &model,
        &data,
        &DerivativeConfig {
            eps: 1e-7,
            centered: false,
        },
        false,
    )
    .expect("forward fd");
    let (err_a, _) = max_relative_error(&centered.a, &forward.a, 1e-6);

    let ok = err_v < 1e-4 && err_a < 1e-3;
    let p = check(
        "Analytical vs FD: 2-link smooth_vel + A",
        ok,
        &format!("err_vel = {err_v:.2e}, err_A = {err_a:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Sensor derivatives (3 checks) ─────────────────────────────────────────

fn check_14_C_some_when_enabled() -> (u32, u32) {
    let model = pendulum_with_sensors();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    data.ctrl[0] = 0.1;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, true).expect("fd");

    let p = check(
        "C is Some when enabled",
        d.c.is_some(),
        &format!(
            "C = {}, nsensordata = {}",
            if d.c.is_some() { "Some" } else { "None" },
            model.nsensordata
        ),
    );
    (u32::from(p), 1)
}

fn check_15_D_some_when_enabled() -> (u32, u32) {
    let model = pendulum_with_sensors();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    data.ctrl[0] = 0.1;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, true).expect("fd");

    let p = check(
        "D is Some when enabled",
        d.d.is_some(),
        &format!(
            "D = {}, nu = {}",
            if d.d.is_some() { "Some" } else { "None" },
            model.nu
        ),
    );
    (u32::from(p), 1)
}

fn check_16_CD_none_by_default() -> (u32, u32) {
    let model = pendulum_with_sensors();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    let ok = d.c.is_none() && d.d.is_none();
    let p = check(
        "C, D are None by default",
        ok,
        &format!(
            "C = {}, D = {}",
            if d.c.is_some() { "Some" } else { "None" },
            if d.d.is_some() { "Some" } else { "None" }
        ),
    );
    (u32::from(p), 1)
}

// ── Inverse dynamics (3 checks) ───────────────────────────────────────────

fn check_17_inverse_dims() -> (u32, u32) {
    let model = n_link_pendulum(2, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    data.qpos[1] = -0.5;
    data.qvel[0] = 1.0;
    data.qvel[1] = -0.5;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let inv = inverse_derivatives_fd(&model, &data, &config, false).expect("inverse fd");

    let nv = dim(model.nv);
    let ok = inv.df_dq.nrows() == nv
        && inv.df_dq.ncols() == nv
        && inv.df_dv.nrows() == nv
        && inv.df_dv.ncols() == nv
        && inv.df_da.nrows() == nv
        && inv.df_da.ncols() == nv;
    let p = check(
        "Inverse dims (nv × nv)",
        ok,
        &format!(
            "DfDq: {}×{}, DfDv: {}×{}, DfDa: {}×{} (nv={nv})",
            inv.df_dq.nrows(),
            inv.df_dq.ncols(),
            inv.df_dv.nrows(),
            inv.df_dv.ncols(),
            inv.df_da.nrows(),
            inv.df_da.ncols(),
        ),
    );
    (u32::from(p), 1)
}

fn check_18_dfda_approx_mass_matrix() -> (u32, u32) {
    let model = n_link_pendulum(2, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    data.qpos[1] = -0.5;
    data.qvel[0] = 1.0;
    data.qvel[1] = -0.5;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let inv = inverse_derivatives_fd(&model, &data, &config, false).expect("inverse fd");

    // DfDa ≈ M (inverse dynamics: f = M*qacc + bias → ∂f/∂a = M)
    let mass_matrix = dense_mass_matrix(&model, &data);
    let (err, loc) = max_relative_error(&inv.df_da, &mass_matrix, 1e-10);
    let p = check(
        "DfDa ≈ mass matrix M",
        err < 1e-4,
        &format!("max rel err = {err:.2e} at ({}, {})", loc.0, loc.1),
    );
    (u32::from(p), 1)
}

fn check_19_dfdv_nonzero_with_damping() -> (u32, u32) {
    let model = pendulum_with_damping();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    data.qvel[0] = 1.0;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let inv = inverse_derivatives_fd(&model, &data, &config, false).expect("inverse fd");

    let dfdv_norm = inv.df_dv.norm();
    let p = check(
        "DfDv nonzero with damping",
        dfdv_norm > 1e-6,
        &format!("‖DfDv‖ = {dfdv_norm:.6}"),
    );
    (u32::from(p), 1)
}

// ── Integrator coverage (4 checks) ────────────────────────────────────────

fn check_integrator(name: &str, mjcf_name: &str) -> (u32, u32) {
    let model = pendulum_with_integrator(mjcf_name);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let result = transition_derivatives_fd(&model, &data, &config, false);
    let ok = result.is_ok();
    let detail = match &result {
        Ok(d) => format!("A: {}×{}", d.a.nrows(), d.a.ncols()),
        Err(e) => format!("error: {e:?}"),
    };
    let p = check(&format!("{name} derivatives"), ok, &detail);
    (u32::from(p), 1)
}

fn check_20_euler() -> (u32, u32) {
    check_integrator("Euler", "Euler")
}

fn check_21_implicit() -> (u32, u32) {
    check_integrator("Implicit", "implicit")
}

fn check_22_implicit_fast() -> (u32, u32) {
    check_integrator("ImplicitFast", "implicitfast")
}

fn check_23_rk4() -> (u32, u32) {
    // Finite differences refuse RK4, as MuJoCo's mjd_transitionFD does.
    let model = pendulum_with_integrator("RK4");
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    forward_checked(&model, &mut data).expect("forward");
    let result = transition_derivatives_fd(&model, &data, &DerivativeConfig::default(), false);
    let refused = matches!(
        result,
        Err(ParamJacobianError::MuJoCoFd(
            DerivativeFdError::Rk4NotSupported
        ))
    );
    let detail = match &result {
        Ok(_) => "computed".to_string(),
        Err(e) => format!("error: {e}"),
    };
    let p = check("RK4 refused", refused, &detail);
    (u32::from(p), 1)
}

// ── Quaternion handling (3 checks) ────────────────────────────────────────

fn check_24_ball_tangent_space() -> (u32, u32) {
    let model = ball_pendulum();
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    // Ball: nq=4, nv=3. A should be 6×6 (2*3), NOT 8×8 (2*4).
    let a_size = d.a.nrows();
    let expected = 2 * dim(model.nv); // 6
    let p = check(
        "Ball: A is 6×6 not 8×8",
        a_size == expected,
        &format!("A: {a_size}×{a_size}, nq={}, nv={}", model.nq, model.nv),
    );
    (u32::from(p), 1)
}

fn check_25_free_tangent_space() -> (u32, u32) {
    let model = free_body();
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    // Free: nq=7, nv=6. A should be 12×12 (2*6), NOT 14×14 (2*7).
    let a_size = d.a.nrows();
    let expected = 2 * dim(model.nv); // 12
    let p = check(
        "Free: A is 12×12 not 14×14",
        a_size == expected,
        &format!("A: {a_size}×{a_size}, nq={}, nv={}", model.nq, model.nv),
    );
    (u32::from(p), 1)
}

fn check_26_ball_hybrid_vs_fd() -> (u32, u32) {
    let model = ball_pendulum();
    let mut data = mujoco::make_data(&model);
    data.qvel[0] = 0.5;
    data.qvel[1] = -0.3;
    data.qvel[2] = 0.2;
    forward_checked(&model, &mut data).expect("forward");

    let ana = smooth_vel_dense(&model, &data);
    let fd_v = smooth_vel_fd_dense(&model, &data, 1e-6).expect("smooth_vel_fd");
    let (err_v, _) = max_relative_error(&fd_v, &ana, 1e-6);

    let centered = transition_derivatives_fd(
        &model,
        &data,
        &DerivativeConfig {
            eps: 1e-6,
            centered: true,
        },
        false,
    )
    .expect("centered fd");
    let forward = transition_derivatives_fd(
        &model,
        &data,
        &DerivativeConfig {
            eps: 1e-6,
            centered: false,
        },
        false,
    )
    .expect("forward fd");

    // Use floor=1e-6 to avoid false alarms from FD noise on near-zero
    // entries. Extreme inertia ratios (e.g. diaginertia 0.1/0.1/0.001)
    // produce coupling entries of order 1e-10 where sign differences
    // inflate max_relative_error to ~1.0 with a tight floor.
    let (err_a, _) = max_relative_error(&centered.a, &forward.a, 1e-6);
    let p = check(
        "Ball: analytical smooth_vel + centered vs forward A (floor=1e-6)",
        err_v < 2e-3 && err_a < 2e-3,
        &format!(
            "err_vel = {err_v:.2e}, err_A = {err_a:.2e} (nq={}, nv={})",
            model.nq, model.nv
        ),
    );
    (u32::from(p), 1)
}

// ── Actuator / activation (3 checks) ──────────────────────────────────────

fn check_27_B_columns_multi_actuator() -> (u32, u32) {
    let model = multi_actuator();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    let nu = dim(model.nu);
    let ok = d.b.ncols() == nu;
    let p = check(
        "B columns = nu (multi-actuator)",
        ok,
        &format!("B: {}×{}, nu={nu}", d.b.nrows(), d.b.ncols()),
    );
    (u32::from(p), 1)
}

fn check_28_activation_filter_in_A() -> (u32, u32) {
    let model = pendulum_with_activation();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.3;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    // State = [dq, qvel, act]. The act block is the last na rows/cols.
    // For filter dynamics act_dot = (ctrl - act) / tau, the discrete
    // A diagonal entry for act should be < 1 (exponential decay).
    let nv = dim(model.nv);
    let act_idx = 2 * nv; // index of first activation state
    let a_act = d.a[(act_idx, act_idx)];
    let ok = a_act < 1.0 && a_act > 0.0;
    let p = check(
        "Filter activation in A diagonal",
        ok,
        &format!("A[act,act] = {a_act:.6} (expected 0 < val < 1 for filter decay)"),
    );
    (u32::from(p), 1)
}

fn check_29_zero_control_passive() -> (u32, u32) {
    let model = pendulum_with_motor();
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    data.ctrl[0] = 0.0; // zero control
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig::default();
    let d = transition_derivatives_fd(&model, &data, &config, false).expect("fd");

    // With zero control, the B contribution is zero. The A matrix should
    // reflect only passive dynamics (gravity). Verify A is nontrivial.
    let a_norm = d.a.norm();
    let p = check(
        "Zero-control A reflects passive dynamics",
        a_norm > 0.1,
        &format!("‖A‖ = {a_norm:.6} (should be nontrivial from gravity)"),
    );
    (u32::from(p), 1)
}

// ── Contact sensitivity (2 checks) ────────────────────────────────────────

fn check_30_contact_stiffness_affects_A() -> (u32, u32) {
    let model1 = contact_model(500.0);
    let mut data1 = mujoco::make_data(&model1);
    // Start box right at the floor surface so contact is immediate
    data1.qpos[2] = 0.1; // z position: box half-size is 0.1, so bottom touches floor
    forward_checked(&model1, &mut data1).expect("forward");
    // Step until settled in contact
    for _ in 0..200 {
        step_checked(&model1, &mut data1).expect("step");
    }

    let model2 = contact_model(2000.0);
    let mut data2 = mujoco::make_data(&model2);
    data2.qpos[2] = 0.1;
    forward_checked(&model2, &mut data2).expect("forward");
    for _ in 0..200 {
        step_checked(&model2, &mut data2).expect("step");
    }

    let config = DerivativeConfig::default();
    let d1 = transition_derivatives_fd(&model1, &data1, &config, false).expect("fd1");
    let d2 = transition_derivatives_fd(&model2, &data2, &config, false).expect("fd2");

    let (diff, _) = max_relative_error(&d1.a, &d2.a, 1e-10);
    let p = check(
        "Contact stiffness affects A",
        diff > 1e-6,
        &format!("max rel diff between stiffness=500 and stiffness=2000: {diff:.2e}"),
    );
    (u32::from(p), 1)
}

fn check_31_contact_vs_no_contact() -> (u32, u32) {
    // With contact: box sitting on floor
    let model_c = contact_model(500.0);
    let mut data_c = mujoco::make_data(&model_c);
    data_c.qpos[2] = 0.1; // start at floor
    forward_checked(&model_c, &mut data_c).expect("forward");
    for _ in 0..200 {
        step_checked(&model_c, &mut data_c).expect("step");
    }

    // Without contact: free body high in the air (no floor to collide with)
    let model_nc = free_body();
    let mut data_nc = mujoco::make_data(&model_nc);
    data_nc.qpos[2] = 5.0; // well above any surface
    forward_checked(&model_nc, &mut data_nc).expect("forward");

    let config = DerivativeConfig::default();
    let d_c = transition_derivatives_fd(&model_c, &data_c, &config, false).expect("fd contact");
    let d_nc =
        transition_derivatives_fd(&model_nc, &data_nc, &config, false).expect("fd no-contact");

    // Both are 12×12 (free joint), but A should differ due to contact forces.
    let same_dims = d_c.a.nrows() == d_nc.a.nrows();
    let (diff, _) = if same_dims {
        max_relative_error(&d_c.a, &d_nc.a, 1e-10)
    } else {
        (f64::INFINITY, (0, 0))
    };

    let p = check(
        "Contact vs no-contact A differs",
        diff > 1e-3,
        &format!("max rel diff = {diff:.2e}, same_dims = {same_dims}"),
    );
    (u32::from(p), 1)
}

// ── Config edge cases (1 check) ───────────────────────────────────────────

fn check_32_tiny_epsilon() -> (u32, u32) {
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    forward_checked(&model, &mut data).expect("forward");

    let config = DerivativeConfig {
        eps: 1e-8,
        centered: true,
    };
    let result = transition_derivatives_fd(&model, &data, &config, false);

    let ok = match &result {
        Ok(d) => d.a.iter().all(|v| v.is_finite()),
        Err(_) => false,
    };
    let detail = match &result {
        Ok(d) => {
            let max_val = d.a.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            format!("all finite, max |A_ij| = {max_val:.6}")
        }
        Err(e) => format!("error: {e:?}"),
    };
    let p = check("eps=1e-8 produces finite results", ok, &detail);
    (u32::from(p), 1)
}

// ── Main ───────────────────────────────────────────────────────────────────

fn main() {
    println!("=== Derivatives — Stress Test ===\n");

    let checks: Vec<(&str, fn() -> (u32, u32))> = vec![
        // Dimensions (4)
        ("A dim with activation", check_1_a_dim_with_activation),
        ("B dim with motor", check_2_b_dim_with_motor),
        ("Free joint dims", check_3_free_joint_dims),
        ("Ball joint dims", check_4_ball_joint_dims),
        // Eigenvalue analysis (3)
        ("Upright unstable", check_5_unstable_upright),
        ("Downward stable", check_6_stable_downward),
        ("Eigenvalues real", check_7_eigenvalues_real),
        // FD convergence (3)
        ("Centered convergence", check_8_centered_convergence),
        ("Forward convergence", check_9_forward_convergence),
        ("fd_convergence_check", check_10_fd_convergence_utility),
        // Analytical vs FD (3)
        ("Analytical vs FD: smooth_vel", check_11_hybrid_vs_fd_A),
        ("Analytical vs FD: actuated", check_12_hybrid_vs_fd_actuated),
        ("Analytical vs FD: 2-link", check_13_validate_utility),
        // Sensor derivatives (3)
        ("C Some when enabled", check_14_C_some_when_enabled),
        ("D Some when enabled", check_15_D_some_when_enabled),
        ("C,D None by default", check_16_CD_none_by_default),
        // Inverse dynamics (3)
        ("Inverse dims", check_17_inverse_dims),
        ("DfDa ≈ M", check_18_dfda_approx_mass_matrix),
        (
            "DfDv nonzero with damping",
            check_19_dfdv_nonzero_with_damping,
        ),
        // Integrator coverage (4)
        ("Euler", check_20_euler),
        ("Implicit", check_21_implicit),
        ("ImplicitFast", check_22_implicit_fast),
        ("RK4", check_23_rk4),
        // Quaternion handling (3)
        ("Ball tangent space", check_24_ball_tangent_space),
        ("Free tangent space", check_25_free_tangent_space),
        ("Ball analytical vs FD", check_26_ball_hybrid_vs_fd),
        // Actuator / activation (3)
        ("B cols = nu", check_27_B_columns_multi_actuator),
        ("Filter activation in A", check_28_activation_filter_in_A),
        ("Zero-control passive", check_29_zero_control_passive),
        // Contact sensitivity (2)
        ("Contact stiffness", check_30_contact_stiffness_affects_A),
        ("Contact vs no-contact", check_31_contact_vs_no_contact),
        // Config edge cases (1)
        ("Tiny epsilon", check_32_tiny_epsilon),
    ];

    let mut total = 0u32;
    let mut passed = 0u32;

    for (i, (label, func)) in checks.iter().enumerate() {
        println!("-- {}. {} --", i + 1, label);
        let (p, t) = func();
        passed += p;
        total += t;
        println!();
    }

    println!("============================================================");
    println!("  TOTAL: {passed}/{total} checks passed");
    if passed == total {
        println!("  ALL PASS");
    } else {
        println!("  {} FAILED", total - passed);
        std::process::exit(1);
    }
}
