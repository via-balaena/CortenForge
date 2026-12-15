//! Canonical test-model fixtures compiled via pure-Rust `mujoco` (`MjSpec` / MJCF).
//!
//! Replaces legacy `sim_core::test_fixtures` for L0 crates (`sim-thermostat`,
//! `sim-ml-chassis`, `sim-rl`, `sim-opt`, `cf-codesign`). Every fixture is
//! compiled with zero third-party I/O dependencies through `mujoco::load_model_xml_str`.

use std::fmt::Write as _;

use mujoco::MjModel;
use nalgebra::Vector3;

pub use crate::conformance;

/// Compile a static canonical MJCF fixture string.
///
/// Only valid compile-time-verified fixture XML strings pass through this helper.
// Static test-fixture XML strings are verified by unit tests in this module.
#[allow(clippy::expect_used)]
fn compile_fixture(xml: &str) -> MjModel {
    mujoco::load_model_xml_str(xml, None).expect("canonical bridge fixture XML must compile")
}

// ── Single-DOF Slide-Axis Particle Presets ──────────────────────────────────

/// 1D simple harmonic oscillator: slide joint `x` on body `particle`,
/// `stiffness = 1`, `damping = 0`, `timestep = 0.001`, zero gravity.
#[must_use]
pub fn sho_1d() -> MjModel {
    compile_fixture(
        r#"<mujoco model="sho_1d">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="particle" pos="0 0 0">
      <joint name="x" type="slide" axis="1 0 0" stiffness="1" damping="0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>"#,
    )
}

/// Brownian-ratchet particle: slide joint `x` on body `particle` plus inert
/// `ratchet_ctrl` actuator (`gainprm = 0`, `ctrlrange = "0 1"`).
#[must_use]
pub fn ratchet() -> MjModel {
    compile_fixture(
        r#"<mujoco model="ratchet">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler">
    <flag contact="disable"/>
  </option>
  <worldbody>
    <body name="particle" pos="0 0 0">
      <joint name="x" type="slide" axis="1 0 0" stiffness="0" damping="0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <actuator>
    <general name="ratchet_ctrl" joint="x" ctrllimited="true" ctrlrange="0 1" gainprm="0"/>
  </actuator>
</mujoco>"#,
    )
}

/// Stochastic-resonance particle: slide joint `x` on body `particle` plus inert
/// `temp_ctrl` actuator (`gainprm = 0`, `ctrlrange = "0 10"`).
#[must_use]
pub fn stochastic_resonance() -> MjModel {
    compile_fixture(
        r#"<mujoco model="stochastic_resonance">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler">
    <flag contact="disable"/>
  </option>
  <worldbody>
    <body name="particle" pos="0 0 0">
      <joint name="x" type="slide" axis="1 0 0" stiffness="0" damping="0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <actuator>
    <general name="temp_ctrl" joint="x" ctrllimited="true" ctrlrange="0 10" gainprm="0"/>
  </actuator>
</mujoco>"#,
    )
}

/// Bistable 1-DOF particle: slide joint `x` on body `particle`, zero spring/damping.
#[must_use]
pub fn bistable_1dof() -> MjModel {
    compile_fixture(
        r#"<mujoco model="bistable_1dof">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="particle" pos="0 0 0">
      <joint name="x" type="slide" axis="1 0 0" stiffness="0" damping="0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>"#,
    )
}

/// Single slide particle named `p0` on joint `x0`.
#[must_use]
pub fn single_slide() -> MjModel {
    compile_fixture(
        r#"<mujoco model="single_slide">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="p0" pos="0 0 0">
      <joint name="x0" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>"#,
    )
}

/// Two slide particles `e0` and `e1` on joints `x0` and `x1`, spaced 0.2 m along X.
#[must_use]
pub fn ising_pair() -> MjModel {
    compile_fixture(
        r#"<mujoco model="ising_pair">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="e0" pos="0 0 0">
      <joint name="x0" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
    <body name="e1" pos="0.2 0 0">
      <joint name="x1" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>"#,
    )
}

// ── Single-Hinge Pendulum Variants ──────────────────────────────────────────

const PENDULUM_BODY: &str = r#"    <body name="pendulum" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.010416666666666666 0.010416666666666666 0.00010416666666666667"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.5" size="0.05" contype="0" conaffinity="0"/>
    </body>"#;

/// 1-DOF pendulum, hinge joint, capsule geom, unlimited motor actuator (`dt = 0.01`).
#[must_use]
pub fn pendulum_basic() -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="pendulum_basic">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
{PENDULUM_BODY}
  </worldbody>
  <actuator>
    <motor name="motor" joint="hinge" gear="1"/>
  </actuator>
</mujoco>"#
    ))
}

/// [`pendulum_basic`] plus a `jointpos` sensor named `angle`.
#[must_use]
pub fn pendulum_with_angle_sensor() -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="pendulum_with_angle_sensor">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
{PENDULUM_BODY}
  </worldbody>
  <actuator>
    <motor name="motor" joint="hinge" gear="1"/>
  </actuator>
  <sensor>
    <jointpos name="angle" joint="hinge"/>
  </sensor>
</mujoco>"#
    ))
}

/// [`pendulum_basic`] with clamped motor `ctrlrange = "-1 1"`.
#[must_use]
pub fn pendulum_clamped() -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="pendulum_clamped">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
{PENDULUM_BODY}
  </worldbody>
  <actuator>
    <motor name="motor" joint="hinge" gear="1" ctrllimited="true" ctrlrange="-1 1"/>
  </actuator>
</mujoco>"#
    ))
}

/// [`pendulum_basic`] plus a mocap body named `target` at `(0.5, 0, 0.5)`.
#[must_use]
pub fn pendulum_mocap() -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="pendulum_mocap">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body name="target" mocap="true" pos="0.5 0 0.5">
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
{PENDULUM_BODY}
  </worldbody>
  <actuator>
    <motor name="motor" joint="hinge" gear="1"/>
  </actuator>
</mujoco>"#
    ))
}

/// [`pendulum_with_angle_sensor`] plus a `tip` site at `(0, 0, -0.5)`.
#[must_use]
pub fn pendulum_with_tip_site() -> MjModel {
    compile_fixture(
        r#"<mujoco model="pendulum_with_tip_site">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body name="pendulum" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.010416666666666666 0.010416666666666666 0.00010416666666666667"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.5" size="0.05" contype="0" conaffinity="0"/>
      <site name="tip" pos="0 0 -0.5" size="0.01"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor" joint="hinge" gear="1"/>
  </actuator>
  <sensor>
    <jointpos name="angle" joint="hinge"/>
  </sensor>
</mujoco>"#,
    )
}

/// Bench-timestep pendulum (`dt = 0.002`, clamped motor, `angle` and `angvel` sensors).
#[must_use]
pub fn pendulum_bench() -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="pendulum_bench">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
{PENDULUM_BODY}
  </worldbody>
  <actuator>
    <motor name="motor" joint="hinge" gear="1" ctrllimited="true" ctrlrange="-1 1"/>
  </actuator>
  <sensor>
    <jointpos name="angle" joint="hinge"/>
    <jointvel name="angvel" joint="hinge"/>
  </sensor>
</mujoco>"#
    ))
}

// ── Multi-Link Reaching Arms ────────────────────────────────────────────────

/// 2-link planar reaching arm (`upper_arm`, `forearm`, `fingertip`, RK4, `dt = 0.002`).
#[must_use]
pub fn reaching_2dof() -> MjModel {
    compile_fixture(
        r#"<mujoco model="reaching_2dof">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4">
    <flag contact="disable"/>
  </option>
  <worldbody>
    <body name="upper_arm" pos="0 0 0">
      <joint name="shoulder" type="hinge" axis="0 -1 0" damping="2.0" limited="true" range="-3.141592653589793 3.141592653589793"/>
      <inertial pos="0.25 0 0" mass="0.5" diaginertia="0.00010416666666666667 0.010416666666666666 0.010416666666666666"/>
      <geom name="upper_geom" type="capsule" fromto="0 0 0 0.5 0 0" size="0.03" contype="0" conaffinity="0"/>
      <body name="forearm" pos="0.5 0 0">
        <joint name="elbow" type="hinge" axis="0 -1 0" damping="1.0" limited="true" range="-2.6 2.6"/>
        <inertial pos="0.2 0 0" mass="0.3" diaginertia="0.00004 0.004 0.004"/>
        <geom name="forearm_geom" type="capsule" fromto="0 0 0 0.4 0 0" size="0.025" contype="0" conaffinity="0"/>
        <site name="fingertip" pos="0.4 0 0" size="0.015"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="shoulder_motor" joint="shoulder" gear="10" ctrllimited="true" ctrlrange="-1 1"/>
    <motor name="elbow_motor" joint="elbow" gear="5" ctrllimited="true" ctrlrange="-1 1"/>
  </actuator>
</mujoco>"#,
    )
}

const ARM_6DOF_SEGMENTS: &str = r#"    <body name="seg1" pos="0 0 0">
      <joint name="j1" type="hinge" axis="0 -1 0" damping="2.0" armature="0.01" limited="true" range="-3.141592653589793 3.141592653589793"/>
      <joint name="j2" type="hinge" axis="0 0 1" damping="1.5" armature="0.01" limited="true" range="-1.57 1.57"/>
      <inertial pos="0.15 0 0" mass="0.5" diaginertia="0.0000375 0.00375 0.00375"/>
      <geom name="seg1_geom" type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" contype="0" conaffinity="0"/>
      <body name="seg2" pos="0.3 0 0">
        <joint name="j3" type="hinge" axis="0 -1 0" damping="1.5" armature="0.01" limited="true" range="-2.6 2.6"/>
        <joint name="j4" type="hinge" axis="0 0 1" damping="1.0" armature="0.01" limited="true" range="-1.57 1.57"/>
        <inertial pos="0.125 0 0" mass="0.3" diaginertia="0.000015625 0.0015625 0.0015625"/>
        <geom name="seg2_geom" type="capsule" fromto="0 0 0 0.25 0 0" size="0.025" contype="0" conaffinity="0"/>
        <body name="seg3" pos="0.25 0 0">
          <joint name="j5" type="hinge" axis="0 -1 0" damping="1.0" armature="0.01" limited="true" range="-2.6 2.6"/>
          <joint name="j6" type="hinge" axis="0 0 1" damping="0.5" armature="0.01" limited="true" range="-1.57 1.57"/>
          <inertial pos="0.1 0 0" mass="0.2" diaginertia="0.000006666666666666667 0.0006666666666666667 0.0006666666666666667"/>
          <geom name="seg3_geom" type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" contype="0" conaffinity="0"/>
          <site name="fingertip" pos="0.2 0 0" size="0.015"/>
        </body>
      </body>
    </body>"#;

const ARM_6DOF_MOTORS: &str = r#"  <actuator>
    <motor name="m1" joint="j1" gear="10" ctrllimited="true" ctrlrange="-1 1"/>
    <motor name="m2" joint="j2" gear="8" ctrllimited="true" ctrlrange="-1 1"/>
    <motor name="m3" joint="j3" gear="6" ctrllimited="true" ctrlrange="-1 1"/>
    <motor name="m4" joint="j4" gear="5" ctrllimited="true" ctrlrange="-1 1"/>
    <motor name="m5" joint="j5" gear="4" ctrllimited="true" ctrlrange="-1 1"/>
    <motor name="m6" joint="j6" gear="3" ctrllimited="true" ctrlrange="-1 1"/>
  </actuator>"#;

/// 3-segment 6-DOF reaching arm (`seg1`, `seg2`, `seg3`, `fingertip`, RK4).
#[must_use]
pub fn reaching_6dof() -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="reaching_6dof">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4">
    <flag contact="disable"/>
  </option>
  <worldbody>
{ARM_6DOF_SEGMENTS}
  </worldbody>
{ARM_6DOF_MOTORS}
</mujoco>"#
    ))
}

/// 6-DOF reaching arm plus world `target` site and static `obstacle` body.
#[must_use]
pub fn reaching_6dof_obstacle() -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="reaching_6dof_obstacle">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4">
    <flag contact="disable"/>
  </option>
  <worldbody>
    <site name="target" pos="0.681474 0.154033 0.101028" size="0.015"/>
{ARM_6DOF_SEGMENTS}
    <body name="obstacle" pos="0.730 0.046 0.030">
      <geom name="obstacle" type="sphere" size="0.06" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
{ARM_6DOF_MOTORS}
</mujoco>"#
    ))
}

// ── Multi-Element Chains ────────────────────────────────────────────────────

/// Bistable chain of `n` slide-axis particles (`p0..p{n-1}`, `x0..x{n-1}`),
/// spaced 1 m apart along Y (`n` clamped to at least 1).
#[must_use]
pub fn bistable_chain(n: usize) -> MjModel {
    let count = n.max(1);
    let mut xml = String::from(
        "<mujoco model=\"bistable_chain\">\n\
         <option timestep=\"0.001\" gravity=\"0 0 0\" integrator=\"Euler\"/>\n\
         <worldbody>\n",
    );
    for i in 0..count {
        writeln!(
            xml,
            "  <body name=\"p{i}\" pos=\"0 {i} 0\">\n\
                 <joint name=\"x{i}\" type=\"slide\" axis=\"1 0 0\"/>\n\
                 <inertial pos=\"0 0 0\" mass=\"1\" diaginertia=\"0.01 0.01 0.01\"/>\n\
                 <geom type=\"sphere\" size=\"0.05\" contype=\"0\" conaffinity=\"0\"/>\n\
               </body>"
        )
        .unwrap_or(());
    }
    xml.push_str("</worldbody>\n</mujoco>");
    compile_fixture(&xml)
}

/// Serial `n`-link hinge chain (`link0..link{n-1}`, `j0..j{n-1}`, `m0..m{n-1}`)
/// above a ground plane under gravity (`n` clamped to at least 1).
#[must_use]
pub fn hinge_chain(n: usize) -> MjModel {
    let count = n.max(1);
    let mut xml = String::from(
        "<mujoco model=\"hinge_chain\">\n\
         <option timestep=\"0.002\" gravity=\"0 0 -9.81\" integrator=\"Euler\"/>\n\
         <worldbody>\n\
           <geom name=\"ground\" type=\"plane\" size=\"5 5 0.1\"/>\n",
    );
    for i in 0..count {
        let pos = if i == 0 { "0 0 1.5" } else { "0 0 -0.15" };
        writeln!(
            xml,
            "  <body name=\"link{i}\" pos=\"{pos}\">\n\
                 <joint name=\"j{i}\" type=\"hinge\" axis=\"0 1 0\" damping=\"0.5\"/>\n\
                 <inertial pos=\"0 0 -0.075\" mass=\"0.5\" diaginertia=\"0.0009375 0.0009375 0.000009375\"/>\n\
                 <geom type=\"capsule\" fromto=\"0 0 0 0 0 -0.15\" size=\"0.04\"/>"
        )
        .unwrap_or(());
    }
    for _ in 0..count {
        xml.push_str("  </body>\n");
    }
    xml.push_str("</worldbody>\n<actuator>\n");
    for i in 0..count {
        writeln!(
            xml,
            "  <motor name=\"m{i}\" joint=\"j{i}\" gear=\"1\" ctrllimited=\"true\" ctrlrange=\"-1 1\"/>"
        )
        .unwrap_or(());
    }
    xml.push_str("</actuator>\n</mujoco>");
    compile_fixture(&xml)
}

/// Serial `n`-link unactuated pendulum with configurable link length and mass
/// (used by system-ID and co-design tests, `n` clamped to at least 1).
#[must_use]
pub fn n_link_pendulum(n: usize, length: f64, mass: f64) -> MjModel {
    let count = n.max(1);
    let i_t = (mass * length * length / 12.0).max(1e-6);
    let i_a = (0.01 * i_t).max(1e-8);
    let mut xml = String::from(
        "<mujoco model=\"n_link_pendulum\">\n\
         <option timestep=\"0.01\" gravity=\"0 0 -9.81\" integrator=\"Euler\"/>\n\
         <worldbody>\n",
    );
    for i in 0..count {
        let z_pos = if i == 0 { 2.0 } else { -length };
        let half = -0.5 * length;
        writeln!(
            xml,
            "  <body name=\"link{i}\" pos=\"0 0 {z_pos}\">\n\
                 <joint name=\"j{i}\" type=\"hinge\" axis=\"0 1 0\"/>\n\
                 <inertial pos=\"0 0 {half}\" mass=\"{mass}\" diaginertia=\"{i_t} {i_t} {i_a}\"/>\n\
                 <geom type=\"capsule\" fromto=\"0 0 0 0 0 -{length}\" size=\"0.02\" contype=\"0\" conaffinity=\"0\"/>"
        )
        .unwrap_or(());
    }
    for _ in 0..count {
        xml.push_str("  </body>\n");
    }
    xml.push_str("</worldbody>\n</mujoco>");
    compile_fixture(&xml)
}

// ── Free-Body, Cart-Pole & Misc Fixtures ────────────────────────────────────

/// 6-DOF free-floating box body with explicit mass and diagonal inertia
/// (`gravity = 0`, `timestep = 0.001`).
#[must_use]
pub fn free_body_diag(mass: f64, diag_inertia: Vector3<f64>) -> MjModel {
    compile_fixture(&format!(
        r#"<mujoco model="free_body_diag">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="box" pos="0 0 1">
      <freejoint name="free"/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="{} {} {}"/>
      <geom type="box" size="0.1 0.1 0.1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>"#,
        diag_inertia.x, diag_inertia.y, diag_inertia.z
    ))
}

/// 6-DOF free-floating rigid body with zero geoms, gravity `[0, 0, -9.81]`,
/// and `timestep = 1/240` (canonical GPU/CPU dynamics fixture).
#[must_use]
pub fn free_body(mass: f64, diag_inertia: Vector3<f64>) -> MjModel {
    let dt = 1.0 / 240.0;
    compile_fixture(&format!(
        r#"<mujoco model="free_body">
  <option timestep="{dt}" gravity="0 0 -9.81" integrator="Euler" solver="Newton" iterations="10" tolerance="1e-8"/>
  <worldbody>
    <body name="free_body" pos="0 0 0">
      <freejoint name="free"/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="{} {} {}"/>
    </body>
  </worldbody>
</mujoco>"#,
        diag_inertia.x, diag_inertia.y, diag_inertia.z
    ))
}

/// Single body on a 3-DOF ball joint at the origin with `CoM` at `(0, 0, -length)`.
#[must_use]
pub fn spherical_pendulum(length: f64, mass: f64) -> MjModel {
    let dt = 1.0 / 240.0;
    let i_t = (mass * length * length / 12.0).max(1e-6);
    let i_a = (0.01 * i_t).max(1e-8);
    compile_fixture(&format!(
        r#"<mujoco model="spherical_pendulum">
  <option timestep="{dt}" gravity="0 0 -9.81" integrator="Euler" solver="Newton" iterations="10" tolerance="1e-8"/>
  <worldbody>
    <body name="bob" pos="0 0 0">
      <joint name="ball" type="ball"/>
      <inertial pos="0 0 {}" mass="{mass}" diaginertia="{i_t} {i_t} {i_a}"/>
    </body>
  </worldbody>
</mujoco>"#,
        -length
    ))
}

/// Single off-CoM body carrying three scalar joints (`hinge → slide → hinge`)
/// with non-parallel axes at offset pivots (`nq = nv = 3`).
#[must_use]
pub fn multi_joint_body() -> MjModel {
    let dt = 1.0 / 240.0;
    let a0 = Vector3::new(1.0, 0.3, 0.0).normalize();
    let a1 = Vector3::new(0.2, 1.0, 0.1).normalize();
    let a2 = Vector3::new(0.0, 0.2, 1.0).normalize();
    compile_fixture(&format!(
        r#"<mujoco model="multi_joint_body">
  <compiler angle="radian"/>
  <option timestep="{dt}" gravity="0 0 -9.81" integrator="Euler" solver="Newton" iterations="10" tolerance="1e-8"/>
  <worldbody>
    <body name="multi" pos="0.1 -0.05 0.2">
      <joint name="h0" type="hinge" pos="0 0.02 -0.03" axis="{} {} {}"/>
      <joint name="s1" type="slide" pos="0.01 0 0.04" axis="{} {} {}"/>
      <joint name="h2" type="hinge" pos="-0.02 0.03 0" axis="{} {} {}"/>
      <inertial pos="0.05 0.1 -0.15" mass="1.3" diaginertia="0.02 0.03 0.04"/>
    </body>
  </worldbody>
</mujoco>"#,
        a0.x, a0.y, a0.z, a1.x, a1.y, a1.z, a2.x, a2.y, a2.z
    ))
}

/// 2-link hinge chain with explicit inertial blocks and `stiffness = 20`.
#[must_use]
pub fn hinge_chain_2dof_inertial() -> MjModel {
    compile_fixture(
        r#"<mujoco model="hinge_chain_2dof_inertial">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="link1" pos="0 0 0">
      <joint name="j1" type="hinge" axis="0 1 0" stiffness="20"/>
      <inertial pos="0.25 0 0" mass="1" diaginertia="0.01 0.1 0.1"/>
      <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.05" contype="0" conaffinity="0"/>
      <body name="link2" pos="0.5 0 0">
        <joint name="j2" type="hinge" axis="0 1 0" stiffness="20"/>
        <inertial pos="0.25 0 0" mass="1" diaginertia="0.01 0.1 0.1"/>
        <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.05" contype="0" conaffinity="0"/>
      </body>
    </body>
  </worldbody>
</mujoco>"#,
    )
}

/// Cart-pole: cart on slide joint `slide`, pole on hinge `hinge`, `force` motor,
/// `cart_pos` and `pole_vel` sensors.
#[must_use]
pub fn cart_pole() -> MjModel {
    compile_fixture(
        r#"<mujoco model="cart_pole">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body name="cart" pos="0 0 0.5">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.1" contype="0" conaffinity="0"/>
      <body name="pole" pos="0 0 0.1">
        <joint name="hinge" type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 0.25" mass="0.1" diaginertia="0.0020833333333333333 0.0020833333333333333 0.001"/>
        <geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.02" contype="0" conaffinity="0"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="force" joint="slide" gear="1"/>
  </actuator>
  <sensor>
    <jointpos name="cart_pos" joint="slide"/>
    <jointvel name="pole_vel" joint="hinge"/>
  </sensor>
</mujoco>"#,
    )
}

/// Smallest valid actuated model: 1 body, 1 hinge joint, 1 sphere, 1 motor.
#[must_use]
pub fn builder_test_minimal() -> MjModel {
    compile_fixture(
        r#"<mujoco model="builder_test_minimal">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body name="b" pos="0 0 0">
      <joint name="j" type="hinge" axis="0 1 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <actuator>
    <motor joint="j" gear="1"/>
  </actuator>
</mujoco>"#,
    )
}

/// Free box falling onto a ground plane (canonical contact fixture).
#[must_use]
pub fn contact_box_plane() -> MjModel {
    compile_fixture(
        r#"<mujoco model="contact_box_plane">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <geom name="ground" type="plane" size="5 5 0.1"/>
    <body name="box" pos="0 0 0.5">
      <freejoint name="free"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.006666666666666667 0.006666666666666667 0.006666666666666667"/>
      <geom name="box_geom" type="box" size="0.1 0.1 0.1"/>
    </body>
  </worldbody>
</mujoco>"#,
    )
}

/// World-attached sphere geoms with default contact parameters (narrowphase fixture).
#[must_use]
pub fn collision_geoms(ngeom: usize) -> MjModel {
    let mut xml = String::from("<mujoco model=\"collision_geoms\">\n<worldbody>\n");
    for i in 0..ngeom {
        writeln!(xml, "  <geom name=\"g{i}\" type=\"sphere\" size=\"1\"/>").unwrap_or(());
    }
    xml.push_str("</worldbody>\n</mujoco>");
    compile_fixture(&xml)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::views::{actuator_name, body_name, joint_name, sensor_name, site_name};

    fn step_once(model: &MjModel) {
        let mut data = mujoco::make_data(model);
        mujoco::forward(model, &mut data);
        mujoco::step(model, &mut data);
    }

    #[test]
    fn all_canonical_fixtures_compile_and_step() {
        let m = sho_1d();
        assert_eq!((m.nbody, m.njnt, m.nq, m.nv, m.nu), (2, 1, 1, 1, 0));
        assert_eq!(body_name(&m, 1), Some("particle"));
        assert_eq!(joint_name(&m, 0), Some("x"));
        step_once(&m);

        let m = ratchet();
        assert_eq!(actuator_name(&m, 0), Some("ratchet_ctrl"));
        step_once(&m);

        let m = stochastic_resonance();
        assert_eq!(actuator_name(&m, 0), Some("temp_ctrl"));
        step_once(&m);

        step_once(&bistable_1dof());
        step_once(&single_slide());
        let m = ising_pair();
        assert_eq!((m.nbody, m.njnt, m.nq, m.nv), (3, 2, 2, 2));
        step_once(&m);

        step_once(&pendulum_basic());
        let m = pendulum_with_angle_sensor();
        assert_eq!(sensor_name(&m, 0), Some("angle"));
        step_once(&m);
        step_once(&pendulum_clamped());
        let m = pendulum_mocap();
        assert_eq!(m.nmocap, 1);
        step_once(&m);
        let m = pendulum_with_tip_site();
        assert_eq!(site_name(&m, 0), Some("tip"));
        step_once(&m);
        let m = pendulum_bench();
        assert_eq!(m.nsensor, 2);
        step_once(&m);

        let m = reaching_2dof();
        assert_eq!((m.nbody, m.njnt, m.nu, m.nsite), (3, 2, 2, 1));
        step_once(&m);
        let m = reaching_6dof();
        assert_eq!((m.nbody, m.njnt, m.nu, m.nsite), (4, 6, 6, 1));
        step_once(&m);
        let m = reaching_6dof_obstacle();
        assert_eq!((m.nbody, m.njnt, m.nu, m.nsite), (5, 6, 6, 2));
        step_once(&m);

        let m = bistable_chain(4);
        assert_eq!((m.nbody, m.njnt), (5, 4));
        step_once(&m);
        let m = hinge_chain(5);
        assert_eq!((m.nbody, m.njnt, m.nu), (6, 5, 5));
        step_once(&m);
        let m = n_link_pendulum(3, 0.5, 1.0);
        assert_eq!((m.nbody, m.njnt), (4, 3));
        step_once(&m);

        let m = free_body_diag(2.0, Vector3::new(0.1, 0.2, 0.3));
        assert_eq!((m.nq, m.nv), (7, 6));
        step_once(&m);
        step_once(&hinge_chain_2dof_inertial());
        let m = cart_pole();
        assert_eq!((m.nbody, m.njnt, m.nu, m.nsensor), (3, 2, 1, 2));
        step_once(&m);
        step_once(&builder_test_minimal());
        step_once(&contact_box_plane());
        let m = collision_geoms(3);
        assert_eq!(m.ngeom, 3);
    }
}
