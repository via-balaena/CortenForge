//! Stress test — headless validation of all tendon system invariants.
//!
//! 16 checks covering: fixed tendon length/velocity, sensor readback,
//! spatial tendon length, sphere/cylinder wrap non-penetration, tendon limits,
//! pulley divisor scaling, tendon-driven actuators, spring/damper passive forces,
//! fixed vs spatial Jacobian properties, multi-tendon composition, and
//! configuration-dependent moment arms.
//!
//! Run: `cargo run -p example-tendon-stress-test --release`

#![allow(
    clippy::doc_markdown,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::similar_names,
    clippy::too_many_lines,
    clippy::needless_range_loop,
    clippy::cast_sign_loss,
    clippy::cast_lossless,
    clippy::suboptimal_flops
)]

use mujoco::{ConstraintType, MjData, MjModel};
use nalgebra::Vector3;
use sim_bridge::{
    dim, forward_checked, geom_size, geom_xmat, geom_xpos, joint_id, load_xml, sensor_id,
    sensor_slice, site_id, site_xpos, step_checked, tendon_id, tendon_jacobian_entry,
    tendon_jacobian_row, wrap_xpos,
};

// ── MJCF Models ────────────────────────────────────────────────────────────

/// Model A — Fixed tendon coupling two hinges (checks 1–4, 13).
/// Coefficients [1.0, −0.5]. Includes TendonPos and TendonVel sensors.
const MODEL_FIXED: &str = r#"
<mujoco model="fixed-tendon">
  <option gravity="0 0 -9.81" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="a" pos="-0.3 0 1">
      <joint name="j_a" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.03" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
    </body>
    <body name="b" pos="0.3 0 1">
      <joint name="j_b" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.03" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
    </body>
  </worldbody>
  <tendon>
    <fixed name="t1">
      <joint joint="j_a" coef="1.0"/>
      <joint joint="j_b" coef="-0.5"/>
    </fixed>
  </tendon>
  <sensor>
    <tendonpos name="tp" tendon="t1"/>
    <tendonvel name="tv" tendon="t1"/>
  </sensor>
</mujoco>
"#;

/// Model B — Spatial tendon through 3 sites on a 2-link arm (checks 5, 14).
/// No wrapping — pure straight-line segments.
const MODEL_SPATIAL: &str = r#"
<mujoco model="spatial-tendon">
  <option gravity="0 0 -9.81" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="upper" pos="0 0 1">
      <joint name="shoulder" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.04" fromto="0 0 0 0 0 -0.5" mass="1.0"/>
      <site name="s1" pos="0.06 0 -0.05"/>
      <site name="s2" pos="0.06 0 -0.45"/>
      <body name="lower" pos="0 0 -0.5">
        <joint name="elbow" type="hinge" axis="0 1 0"/>
        <geom type="capsule" size="0.03" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
        <site name="s3" pos="0.05 0 -0.2"/>
      </body>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t1">
      <site site="s1"/>
      <site site="s2"/>
      <site site="s3"/>
    </spatial>
  </tendon>
</mujoco>
"#;

/// Model C — Sphere wrapping (check 6).
/// Sites on opposite sides of the sphere so the straight-line path crosses
/// through it, triggering wrapping. Zero gravity.
const MODEL_SPHERE: &str = r#"
<mujoco model="sphere-wrap">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="wrap_body" pos="0 0 0.8">
      <geom name="wrap_sphere" type="sphere" size="0.1"
            contype="0" conaffinity="0"/>
    </body>
    <body name="arm" pos="0 0 0.8">
      <joint name="j1" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.025" fromto="0 0 0 0.25 0 0" mass="0.5"/>
      <site name="s_origin" pos="0.2 0 0"/>
    </body>
    <body name="anchor" pos="-0.2 0 0.8">
      <site name="s_insert" pos="0 0 0"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t1">
      <site site="s_origin"/>
      <geom geom="wrap_sphere"/>
      <site site="s_insert"/>
    </spatial>
  </tendon>
</mujoco>
"#;

/// Model D — Cylinder wrapping (check 7).
/// Two bodies on opposite sides of a cylinder. Zero gravity.
const MODEL_CYLINDER: &str = r#"
<mujoco model="cylinder-wrap">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="cyl_body" pos="0 0 0.6">
      <geom name="wrap_cyl" type="cylinder" size="0.08 0.3"
            contype="0" conaffinity="0"/>
    </body>
    <body name="b1" pos="-0.3 0.1 0.8">
      <joint name="j1" type="slide" axis="1 0 0"/>
      <geom type="sphere" size="0.02" mass="0.5"/>
      <site name="s1" pos="0 0 0"/>
    </body>
    <body name="b2" pos="0.3 -0.05 0.4">
      <joint name="j2" type="slide" axis="1 0 0"/>
      <geom type="sphere" size="0.02" mass="0.5"/>
      <site name="s2" pos="0 0 0"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t1">
      <site site="s1"/>
      <geom geom="wrap_cyl"/>
      <site site="s2"/>
    </spatial>
  </tendon>
</mujoco>
"#;

/// Model E — Tendon limits (checks 8, 9).
/// Spatial tendon with limited=true, range="0.2 0.8". Motor on shoulder.
const MODEL_LIMITS: &str = r#"
<mujoco model="tendon-limits">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="upper" pos="0 0 1">
      <joint name="shoulder" type="hinge" axis="0 1 0" damping="1.0"/>
      <geom type="capsule" size="0.04" fromto="0 0 0 0 0 -0.5" mass="1.0"/>
      <site name="s1" pos="0.06 0 -0.05"/>
      <body name="lower" pos="0 0 -0.5">
        <joint name="elbow" type="hinge" axis="0 1 0" damping="1.0"/>
        <geom type="capsule" size="0.03" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
        <site name="s2" pos="0.05 0 -0.35"/>
      </body>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t1" limited="true" range="0.2 0.9">
      <site site="s1"/>
      <site site="s2"/>
    </spatial>
  </tendon>
  <sensor>
    <tendonlimitfrc name="tlf" tendon="t1"/>
  </sensor>
  <actuator>
    <motor name="drive_sh" joint="shoulder" gear="5"/>
    <motor name="drive_el" joint="elbow" gear="5"/>
  </actuator>
</mujoco>
"#;

/// Model F — Pulley with divisor=2 (check 10).
/// Three bodies vertically: top (slide), middle (fixed), bottom (slide).
/// Branch 1: s1→s2, Branch 2: s3→s4 scaled by 1/2.
const MODEL_PULLEY: &str = r#"
<mujoco model="pulley">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="top" pos="0 0 1">
      <joint name="j_top" type="slide" axis="0 0 1"/>
      <geom type="sphere" size="0.02" mass="0.5"/>
      <site name="s1" pos="0 0 0"/>
    </body>
    <body name="mid" pos="0 0 0.5">
      <geom type="sphere" size="0.01" mass="0.1" contype="0" conaffinity="0"/>
      <site name="s2" pos="0 0 0"/>
      <site name="s3" pos="0 0 0"/>
    </body>
    <body name="bot" pos="0 0 0">
      <joint name="j_bot" type="slide" axis="0 0 1"/>
      <geom type="sphere" size="0.02" mass="0.5"/>
      <site name="s4" pos="0 0 0"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t1">
      <site site="s1"/>
      <site site="s2"/>
      <pulley divisor="2"/>
      <site site="s3"/>
      <site site="s4"/>
    </spatial>
  </tendon>
</mujoco>
"#;

/// Model G — Tendon-driven actuator (check 11).
/// Motor with tendon="t1" transmission on a 2-link arm.
const MODEL_ACTUATOR: &str = r#"
<mujoco model="tendon-actuator">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="upper" pos="0 0 1">
      <joint name="shoulder" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.04" fromto="0 0 0 0 0 -0.5" mass="1.0"/>
      <site name="s1" pos="0.06 0 -0.05"/>
      <body name="lower" pos="0 0 -0.5">
        <joint name="elbow" type="hinge" axis="0 1 0"/>
        <geom type="capsule" size="0.03" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
        <site name="s2" pos="0.05 0 -0.2"/>
      </body>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t1">
      <site site="s1"/>
      <site site="s2"/>
    </spatial>
  </tendon>
  <actuator>
    <motor name="a1" tendon="t1" gear="50"/>
  </actuator>
</mujoco>
"#;

/// Model H — Fixed tendon with spring and damper (check 12).
/// stiffness=100, damping=5, coef=1.0, springlength="0" (rest at L=0).
const MODEL_SPRING: &str = r#"
<mujoco model="tendon-spring">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <joint name="j" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.03" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
    </body>
  </worldbody>
  <tendon>
    <fixed name="t1" stiffness="100" damping="5" springlength="0">
      <joint joint="j" coef="1.0"/>
    </fixed>
  </tendon>
</mujoco>
"#;

/// Model I — Two fixed tendons on the same joint (check 15).
/// t1: coef=2.0, t2: coef=-3.0.
const MODEL_MULTI: &str = r#"
<mujoco model="multi-tendon">
  <option gravity="0 0 -9.81" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <joint name="j" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.03" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
    </body>
  </worldbody>
  <tendon>
    <fixed name="t1">
      <joint joint="j" coef="2.0"/>
    </fixed>
    <fixed name="t2">
      <joint joint="j" coef="-3.0"/>
    </fixed>
  </tendon>
</mujoco>
"#;

/// Model J — Spatial tendon on a hinge for moment arm check (check 16).
/// One site fixed in world, one on the rotating arm, so the tendon Jacobian
/// (moment arm) changes with joint angle.
const MODEL_MOMENT_ARM: &str = r#"
<mujoco model="moment-arm">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <site name="s_world" pos="0 0 1.05"/>
    <body name="arm" pos="0 0 1">
      <joint name="j" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.03" fromto="0 0 0 0.3 0 0" mass="0.5"/>
      <site name="s_arm" pos="0.25 0 0"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="t1">
      <site site="s_world"/>
      <site site="s_arm"/>
    </spatial>
  </tendon>
</mujoco>
"#;

// ── Helpers ────────────────────────────────────────────────────────────────

fn check(name: &str, pass: bool, detail: &str) -> bool {
    let tag = if pass { "PASS" } else { "FAIL" };
    println!("  [{tag}] {name}: {detail}");
    pass
}

fn dist(a: &Vector3<f64>, b: &Vector3<f64>) -> f64 {
    (a - b).norm()
}

fn sensor_scalar(model: &MjModel, data: &MjData, name: &str) -> Option<f64> {
    let id = sensor_id(model, name)?;
    sensor_slice(model, data, id)?.first().copied()
}

fn tendon_limit_force(data: &MjData, tid: usize) -> f64 {
    let nefc = usize::try_from(data.nefc.max(0)).unwrap_or(0);
    let tid_i32 = i32::try_from(tid).unwrap_or(-1);
    let total: f64 = (0..nefc)
        .filter(|&r| {
            data.efc_type[r] == ConstraintType::LimitTendon as i32 && data.efc_id[r] == tid_i32
        })
        .map(|r| {
            let f = data.efc_force[r];
            if f.is_finite() { f } else { f64::NAN }
        })
        .sum();
    if total.is_finite() { total } else { f64::NAN }
}

// ── Check 1: Fixed tendon length ───────────────────────────────────────────

/// L = 1.0 * qpos\[j_a\] + (-0.5) * qpos\[j_b\] — exact for fixed tendons.
fn check_1_fixed_length() -> (u32, u32) {
    let model = load_xml(MODEL_FIXED).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Step to get non-zero joint positions
    for _ in 0..200 {
        step_checked(&model, &mut data).expect("step");
    }
    forward_checked(&model, &mut data).expect("forward");

    let ja = joint_id(&model, "j_a").expect("j_a");
    let jb = joint_id(&model, "j_b").expect("j_b");
    let qa = data.qpos[usize::try_from(model.jnt_qposadr[ja]).unwrap_or(0)];
    let qb = data.qpos[usize::try_from(model.jnt_qposadr[jb]).unwrap_or(0)];
    let expected = 1.0 * qa + (-0.5) * qb;
    let actual = data.ten_length[0];
    let err = (actual - expected).abs();

    let p = check(
        "Fixed tendon length",
        err < 1e-12,
        &format!("|error| = {err:.2e} < 1.00e-12"),
    );
    (u32::from(p), 1)
}

// ── Check 2: Fixed tendon velocity ─────────────────────────────────────────

/// V = 1.0 * qvel\[j_a\] + (-0.5) * qvel\[j_b\] — exact for fixed tendons.
fn check_2_fixed_velocity() -> (u32, u32) {
    let model = load_xml(MODEL_FIXED).expect("parse");
    let mut data = mujoco::make_data(&model);

    for _ in 0..200 {
        step_checked(&model, &mut data).expect("step");
    }
    forward_checked(&model, &mut data).expect("forward");

    let ja = joint_id(&model, "j_a").expect("j_a");
    let jb = joint_id(&model, "j_b").expect("j_b");
    let va = data.qvel[usize::try_from(model.jnt_dofadr[ja]).unwrap_or(0)];
    let vb = data.qvel[usize::try_from(model.jnt_dofadr[jb]).unwrap_or(0)];
    let expected = 1.0 * va + (-0.5) * vb;
    let actual = data.ten_velocity[0];
    let err = (actual - expected).abs();

    let p = check(
        "Fixed tendon velocity",
        err < 1e-12,
        &format!("|error| = {err:.2e} < 1.00e-12"),
    );
    (u32::from(p), 1)
}

// ── Check 3: TendonPos sensor matches data.ten_length ──────────────────────

fn check_3_sensor_pos() -> (u32, u32) {
    let model = load_xml(MODEL_FIXED).expect("parse");
    let mut data = mujoco::make_data(&model);

    for _ in 0..200 {
        step_checked(&model, &mut data).expect("step");
    }
    forward_checked(&model, &mut data).expect("forward");

    let sensor_val = sensor_scalar(&model, &data, "tp").expect("sensor tp");
    let direct_val = data.ten_length[0];
    let err = (sensor_val - direct_val).abs();

    let p = check(
        "TendonPos sensor matches ten_length",
        err == 0.0,
        &format!("sensor = {sensor_val:.10}, direct = {direct_val:.10}, diff = {err:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Check 4: TendonVel sensor matches data.ten_velocity ────────────────────

fn check_4_sensor_vel() -> (u32, u32) {
    let model = load_xml(MODEL_FIXED).expect("parse");
    let mut data = mujoco::make_data(&model);

    for _ in 0..200 {
        step_checked(&model, &mut data).expect("step");
    }
    forward_checked(&model, &mut data).expect("forward");

    let sensor_val = sensor_scalar(&model, &data, "tv").expect("sensor tv");
    let direct_val = data.ten_velocity[0];
    let err = (sensor_val - direct_val).abs();

    let p = check(
        "TendonVel sensor matches ten_velocity",
        err == 0.0,
        &format!("sensor = {sensor_val:.10}, direct = {direct_val:.10}, diff = {err:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Check 5: Spatial tendon length (no wrap) ───────────────────────────────

/// For a spatial tendon with only sites (no wrapping), the length equals the
/// sum of Euclidean distances between consecutive sites.
fn check_5_spatial_length() -> (u32, u32) {
    let model = load_xml(MODEL_SPATIAL).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Step to get a non-trivial configuration
    for _ in 0..100 {
        step_checked(&model, &mut data).expect("step");
    }
    forward_checked(&model, &mut data).expect("forward");

    let s1 = site_id(&model, "s1").expect("s1");
    let s2 = site_id(&model, "s2").expect("s2");
    let s3 = site_id(&model, "s3").expect("s3");
    let p1 = site_xpos(&data, s1);
    let p2 = site_xpos(&data, s2);
    let p3 = site_xpos(&data, s3);
    let expected = dist(&p1, &p2) + dist(&p2, &p3);
    let actual = data.ten_length[0];
    let err = (actual - expected).abs();

    let p = check(
        "Spatial length = Σ segment distances",
        err < 1e-10,
        &format!("|error| = {err:.2e} < 1.00e-10 (L = {actual:.6})"),
    );
    (u32::from(p), 1)
}

// ── Check 6: Sphere wrap non-penetration ───────────────────────────────────

/// All wrap path points must lie at distance ≥ sphere radius from center.
fn check_6_sphere_non_penetration() -> (u32, u32) {
    let model = load_xml(MODEL_SPHERE).expect("parse");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let tid = 0;
    let adr = usize::try_from(data.ten_wrapadr[tid]).unwrap_or(0);
    let num = usize::try_from(data.ten_wrapnum[tid]).unwrap_or(0);

    // Find the wrapping geom (wrap_obj >= 0)
    let mut min_dist = f64::INFINITY;
    let mut geom_id = None;
    for i in 0..num {
        let obj = data.wrap_obj[adr + i];
        if obj >= 0 {
            let gid = obj as usize;
            geom_id = Some(gid);
            let center = geom_xpos(&data, gid);
            let point = wrap_xpos(&data, adr + i);
            let d = dist(&point, &center);
            min_dist = if d.is_finite() {
                sim_bridge::validation::min_or_nan(min_dist, d)
            } else {
                f64::NAN
            };
        }
    }

    let (pass, detail) = geom_id.map_or_else(
        || (false, format!("No wrapping detected (wrapnum = {num})")),
        |gid| {
            let radius = geom_size(&model, gid).x;
            let margin = min_dist - radius;
            (
                min_dist.is_finite() && margin.is_finite() && margin >= -1e-6,
                format!(
                    "min_dist = {min_dist:.8}, radius = {radius:.4}, margin = {margin:.2e} (wrap_points = {num})"
                ),
            )
        },
    );

    let p = check("Sphere wrap: no penetration", pass, &detail);
    (u32::from(p), 1)
}

// ── Check 7: Cylinder wrap non-penetration ─────────────────────────────────

/// All wrap path points must lie at radial distance ≥ cylinder radius in the
/// cylinder's local XY plane.
fn check_7_cylinder_non_penetration() -> (u32, u32) {
    let model = load_xml(MODEL_CYLINDER).expect("parse");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let tid = 0;
    let adr = usize::try_from(data.ten_wrapadr[tid]).unwrap_or(0);
    let num = usize::try_from(data.ten_wrapnum[tid]).unwrap_or(0);

    let mut min_radial = f64::INFINITY;
    let mut geom_id = None;
    for i in 0..num {
        let obj = data.wrap_obj[adr + i];
        if obj >= 0 {
            let gid = obj as usize;
            geom_id = Some(gid);
            let center = geom_xpos(&data, gid);
            let mat = geom_xmat(&data, gid);
            let p_local = mat.transpose() * (wrap_xpos(&data, adr + i) - center);
            min_radial = if p_local.x.is_finite() && p_local.y.is_finite() {
                let radial = p_local.x.hypot(p_local.y);
                if radial.is_finite() {
                    sim_bridge::validation::min_or_nan(min_radial, radial)
                } else {
                    f64::NAN
                }
            } else {
                f64::NAN
            };
        }
    }

    let (pass, detail) = geom_id.map_or_else(
        || (false, format!("No wrapping detected (wrapnum = {num})")),
        |gid| {
            let radius = geom_size(&model, gid).x;
            let margin = min_radial - radius;
            (
                min_radial.is_finite() && margin.is_finite() && margin >= -1e-6,
                format!(
                    "min_radial = {min_radial:.8}, radius = {radius:.4}, margin = {margin:.2e} (wrap_points = {num})"
                ),
            )
        },
    );

    let p = check("Cylinder wrap: no penetration", pass, &detail);
    (u32::from(p), 1)
}

// ── Check 8: Tendon limit activates at range ───────────────────────────────

/// Drive the arm so the tendon stretches beyond the upper limit. The limit
/// constraint should produce a positive TendonLimitFrc.
fn check_8_limit_activates() -> (u32, u32) {
    let model = load_xml(MODEL_LIMITS).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Drive shoulder to extend the arm and stretch the tendon beyond range
    let mut max_frc = 0.0_f64;
    for step in 0..2000 {
        // Ramp up motor torque to stretch tendon
        data.ctrl[0] = if step < 500 { 0.0 } else { -10.0 };
        data.ctrl[1] = if step < 500 { 0.0 } else { 5.0 };
        step_checked(&model, &mut data).expect("step");
        max_frc = sim_bridge::validation::max_or_nan(max_frc, tendon_limit_force(&data, 0));
    }

    let p = check(
        "Tendon limit activates",
        max_frc.is_finite() && max_frc > 0.0,
        &format!("peak TendonLimitFrc = {max_frc:.6}"),
    );
    (u32::from(p), 1)
}

// ── Check 9: No limit force when interior ──────────────────────────────────

/// At the initial configuration (tendon within range), the limit force must
/// be exactly zero.
fn check_9_no_limit_interior() -> (u32, u32) {
    let model = load_xml(MODEL_LIMITS).expect("parse");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let length = data.ten_length[0];
    let (lo, hi) = (model.tendon_range[0], model.tendon_range[1]);
    let frc = tendon_limit_force(&data, 0);

    let interior = length > lo && length < hi;
    let p = check(
        "No limit force when interior",
        interior && frc == 0.0,
        &format!(
            "L = {length:.4}, range = [{lo:.2}, {hi:.2}], interior = {interior}, frc = {frc:.6}"
        ),
    );
    (u32::from(p), 1)
}

// ── Check 10: Pulley divisor scaling ───────────────────────────────────────

/// Total length = d(s1,s2) + d(s3,s4) / divisor.
fn check_10_pulley_scaling() -> (u32, u32) {
    let model = load_xml(MODEL_PULLEY).expect("parse");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let s1 = site_id(&model, "s1").expect("s1");
    let s2 = site_id(&model, "s2").expect("s2");
    let s3 = site_id(&model, "s3").expect("s3");
    let s4 = site_id(&model, "s4").expect("s4");
    let branch1 = dist(&site_xpos(&data, s1), &site_xpos(&data, s2));
    let branch2 = dist(&site_xpos(&data, s3), &site_xpos(&data, s4));
    let divisor = 2.0;
    let expected = branch1 + branch2 / divisor;
    let actual = data.ten_length[0];
    let err = (actual - expected).abs();

    let p = check(
        "Pulley divisor scaling",
        err < 1e-10,
        &format!(
            "|error| = {err:.2e} (branch1 = {branch1:.4}, branch2/2 = {:.4}, total = {actual:.4})",
            branch2 / divisor
        ),
    );
    (u32::from(p), 1)
}

// ── Check 11: Tendon actuator produces force ───────────────────────────────

/// A tendon-driven actuator with nonzero ctrl should produce nonzero
/// qfrc_actuator on the driven DOFs.
fn check_11_tendon_actuator() -> (u32, u32) {
    let model = load_xml(MODEL_ACTUATOR).expect("parse");
    let mut data = mujoco::make_data(&model);

    data.ctrl[0] = 1.0;
    step_checked(&model, &mut data).expect("step");

    // Check any DOF has nonzero actuator force (tendon may couple to elbow too)
    let mut max_frc = 0.0_f64;
    for d in 0..dim(model.nv) {
        let f = data.qfrc_actuator[d].abs();
        max_frc = sim_bridge::validation::max_or_nan(max_frc, f);
    }

    let p = check(
        "Tendon actuator produces force",
        max_frc.is_finite() && max_frc > 1e-10,
        &format!("max |qfrc_actuator| = {max_frc:.6} (ctrl = 1.0)"),
    );
    (u32::from(p), 1)
}

// ── Check 12: Spring/damper passive force ──────────────────────────────────

/// qfrc_passive = J^T * (-stiffness * (L - L0) - damping * V).
/// With coef=1.0, springlength="0" → L0 = 0, and no joint springs/dampers.
fn check_12_spring_damper() -> (u32, u32) {
    let model = load_xml(MODEL_SPRING).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Set a known configuration
    let jid = joint_id(&model, "j").expect("j");
    let qadr = usize::try_from(model.jnt_qposadr[jid]).unwrap_or(0);
    let dadr = usize::try_from(model.jnt_dofadr[jid]).unwrap_or(0);
    data.qpos[qadr] = 0.5;
    data.qvel[dadr] = 0.2;
    forward_checked(&model, &mut data).expect("forward");

    let length = data.ten_length[0]; // = 1.0 * 0.5 = 0.5
    let velocity = data.ten_velocity[0]; // = 1.0 * 0.2 = 0.2
    let stiffness = 100.0;
    let damping = 5.0;
    let l0 = 0.0; // springlength="0"
    let expected = -stiffness * (length - l0) - damping * velocity;
    let actual = data.qfrc_passive[dadr];
    let err = (actual - expected).abs();

    let p = check(
        "Spring/damper passive force",
        err < 1e-8,
        &format!(
            "|error| = {err:.2e} (L = {length:.4}, V = {velocity:.4}, F = {actual:.4}, expected = {expected:.4})"
        ),
    );
    (u32::from(p), 1)
}

// ── Check 13: Fixed Jacobian is constant ───────────────────────────────────

/// The Jacobian of a fixed tendon depends only on coefficients, not
/// configuration. It must be identical at two different joint positions.
fn check_13_fixed_jacobian_constant() -> (u32, u32) {
    let model = load_xml(MODEL_FIXED).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Config A: initial position (qpos = 0)
    forward_checked(&model, &mut data).expect("forward");
    let j_a = tendon_jacobian_row(&model, &data, 0);

    // Config B: different position
    let ja = joint_id(&model, "j_a").expect("j_a");
    let jb = joint_id(&model, "j_b").expect("j_b");
    data.qpos[usize::try_from(model.jnt_qposadr[ja]).unwrap_or(0)] = 0.8;
    data.qpos[usize::try_from(model.jnt_qposadr[jb]).unwrap_or(0)] = -0.3;
    forward_checked(&model, &mut data).expect("forward");
    let j_b = tendon_jacobian_row(&model, &data, 0);

    let max_diff: f64 = j_a
        .iter()
        .zip(j_b.iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, sim_bridge::validation::max_or_nan);

    let p = check(
        "Fixed Jacobian is constant",
        max_diff == 0.0,
        &format!("max |J_A - J_B| = {max_diff:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Check 14: Spatial Jacobian varies ──────────────────────────────────────

/// The Jacobian of a spatial tendon is configuration-dependent. It must differ
/// between two distinct joint configurations.
fn check_14_spatial_jacobian_varies() -> (u32, u32) {
    let model = load_xml(MODEL_SPATIAL).expect("parse");
    let mut data = mujoco::make_data(&model);

    // Config A: initial
    forward_checked(&model, &mut data).expect("forward");
    let j_a = tendon_jacobian_row(&model, &data, 0);

    // Config B: different
    let sh = joint_id(&model, "shoulder").expect("shoulder");
    let el = joint_id(&model, "elbow").expect("elbow");
    data.qpos[usize::try_from(model.jnt_qposadr[sh]).unwrap_or(0)] = 0.8;
    data.qpos[usize::try_from(model.jnt_qposadr[el]).unwrap_or(0)] = -0.5;
    forward_checked(&model, &mut data).expect("forward");
    let j_b = tendon_jacobian_row(&model, &data, 0);

    let max_diff: f64 = j_a
        .iter()
        .zip(j_b.iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, sim_bridge::validation::max_or_nan);

    let p = check(
        "Spatial Jacobian varies with config",
        max_diff.is_finite() && max_diff > 1e-6,
        &format!("max |J_A - J_B| = {max_diff:.6} > 1e-6"),
    );
    (u32::from(p), 1)
}

// ── Check 15: Multiple tendons compose correctly ───────────────────────────

/// Two fixed tendons on the same joint should each have independent correct
/// lengths: t1 = 2.0 * q, t2 = -3.0 * q.
fn check_15_multi_tendon() -> (u32, u32) {
    let model = load_xml(MODEL_MULTI).expect("parse");
    let mut data = mujoco::make_data(&model);

    for _ in 0..200 {
        step_checked(&model, &mut data).expect("step");
    }
    forward_checked(&model, &mut data).expect("forward");

    let jid = joint_id(&model, "j").expect("j");
    let q = data.qpos[usize::try_from(model.jnt_qposadr[jid]).unwrap_or(0)];

    let t1_id = tendon_id(&model, "t1").expect("t1");
    let t2_id = tendon_id(&model, "t2").expect("t2");
    let err1 = (data.ten_length[t1_id] - 2.0 * q).abs();
    let err2 = (data.ten_length[t2_id] - (-3.0 * q)).abs();

    let p = check(
        "Multiple tendons compose",
        err1 < 1e-12 && err2 < 1e-12,
        &format!(
            "t1 err = {err1:.2e}, t2 err = {err2:.2e} (q = {q:.4}, L1 = {:.4}, L2 = {:.4})",
            data.ten_length[t1_id], data.ten_length[t2_id]
        ),
    );
    (u32::from(p), 1)
}

// ── Check 16: Moment arm varies with configuration ─────────────────────────

/// For a spatial tendon on a hinge, the Jacobian entry (moment arm) must
/// differ between two configurations.
fn check_16_moment_arm_varies() -> (u32, u32) {
    let model = load_xml(MODEL_MOMENT_ARM).expect("parse");
    let mut data = mujoco::make_data(&model);
    let jid = joint_id(&model, "j").expect("j");
    let dof = usize::try_from(model.jnt_dofadr[jid]).unwrap_or(0);

    // Config A: qpos = 0
    forward_checked(&model, &mut data).expect("forward");
    let ma_a = tendon_jacobian_entry(&model, &data, 0, dof);

    // Config B: qpos = 1.0 rad
    data.qpos[usize::try_from(model.jnt_qposadr[jid]).unwrap_or(0)] = 1.0;
    forward_checked(&model, &mut data).expect("forward");
    let ma_b = tendon_jacobian_entry(&model, &data, 0, dof);

    let diff = (ma_a - ma_b).abs();
    let p = check(
        "Moment arm varies with config",
        diff > 1e-6,
        &format!("J[dof] at q=0: {ma_a:.6}, at q=1: {ma_b:.6}, diff = {diff:.6}"),
    );
    (u32::from(p), 1)
}

// ── Main ──────────────────────────────────────────────────────────────────

fn main() {
    println!("=== Tendons — Stress Test ===\n");

    let checks: Vec<(&str, fn() -> (u32, u32))> = vec![
        ("Fixed tendon length", check_1_fixed_length),
        ("Fixed tendon velocity", check_2_fixed_velocity),
        ("TendonPos sensor readback", check_3_sensor_pos),
        ("TendonVel sensor readback", check_4_sensor_vel),
        ("Spatial length (no wrap)", check_5_spatial_length),
        (
            "Sphere wrap non-penetration",
            check_6_sphere_non_penetration,
        ),
        (
            "Cylinder wrap non-penetration",
            check_7_cylinder_non_penetration,
        ),
        ("Tendon limit activates", check_8_limit_activates),
        ("No limit force when interior", check_9_no_limit_interior),
        ("Pulley divisor scaling", check_10_pulley_scaling),
        ("Tendon actuator produces force", check_11_tendon_actuator),
        ("Spring/damper passive force", check_12_spring_damper),
        (
            "Fixed Jacobian is constant",
            check_13_fixed_jacobian_constant,
        ),
        (
            "Spatial Jacobian varies with config",
            check_14_spatial_jacobian_varies,
        ),
        ("Multiple tendons compose", check_15_multi_tendon),
        ("Moment arm varies with config", check_16_moment_arm_varies),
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
