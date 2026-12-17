//! Chapter 1: Rigid Mechanics (1.1 Pendulum & Energy, 1.2 Double Pendulum Chaos, 1.3 Joint Limits).

use mujoco::ConstraintType;
use sim_bridge::validation::max_or_nan;
use sim_bridge::{forward_checked, geom_id, geom_xpos, load_xml};

use super::{
    ChallengeStatus, ParamMap, RigidLevel, RigidTracker, RigidVisualExtras, TelemetryRow,
    all_finite,
};

// ── 1.1 Pendulum & Energy ────────────────────────────────────────────────────

/// Build Level 1.1: rigid hinge pendulum with configurable damping & start angle.
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_pendulum_energy(params: &ParamMap) -> Result<RigidLevel, String> {
    let damping = params.get("damping", 0.35).clamp(0.0, 2.0);
    let start_deg = params.get("start_deg", 35.0).clamp(10.0, 135.0);

    let mjcf = format!(
        r#"
<mujoco model="pendulum-energy">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.002" integrator="RK4">
    <flag energy="enable"/>
  </option>
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <body name="pivot" pos="0 0 0.85">
      <geom name="mount" type="box" size="0.06 0.06 0.03" rgba="0.35 0.38 0.42 1"/>
      <body name="arm" pos="0 0 0">
        <joint name="hinge" type="hinge" axis="0 1 0" damping="{damping:.6}"/>
        <inertial pos="0 0 -0.45" mass="1.0" diaginertia="0.01 0.01 0.005"/>
        <geom name="rod" type="capsule" fromto="0 0 0 0 0 -0.45" size="0.018" rgba="0.65 0.70 0.76 1"/>
        <geom name="bob" type="sphere" pos="0 0 -0.45" size="0.055" rgba="0.22 0.62 0.94 1"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"#
    );

    let model = load_xml(&mjcf).map_err(|e| format!("pendulum MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    if !data.qpos.is_empty() {
        data.qpos[0] = start_deg.to_radians();
    }
    forward_checked(&model, &mut data).map_err(|e| format!("pendulum forward error: {e}"))?;

    let initial_energy = data.energy[0] + data.energy[1];
    let tracker = RigidTracker {
        initial_energy,
        max_energy_drift_pct: 0.0,
        saw_non_finite: !initial_energy.is_finite(),
        ..RigidTracker::default()
    };

    Ok(RigidLevel {
        model,
        data,
        tracker,
        extras: RigidVisualExtras {
            trails: vec![("bob", [0.22, 0.72, 1.0])],
            ..RigidVisualExtras::default()
        },
    })
}

/// Update energy-drift tracker for Level 1.1.
pub fn sample_pendulum_energy(rigid: &mut RigidLevel) {
    let pe = rigid.data.energy[0];
    let ke = rigid.data.energy[1];
    let total = pe + ke;
    let e0 = rigid.tracker.initial_energy;
    if !all_finite(&[pe, ke, total, e0]) {
        rigid.tracker.max_energy_drift_pct = f64::NAN;
        rigid.tracker.saw_non_finite = true;
        return;
    }
    let denom = e0.abs().max(1e-6);
    let drift_pct = ((total - e0).abs() / denom) * 100.0;
    rigid.tracker.max_energy_drift_pct = if drift_pct.is_finite() {
        max_or_nan(rigid.tracker.max_energy_drift_pct, drift_pct)
    } else {
        f64::NAN
    };
}

/// Evaluate telemetry and challenge status for Level 1.1.
#[must_use]
pub fn eval_pendulum_energy(
    rigid: &RigidLevel,
    params: &ParamMap,
) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let pe = rigid.data.energy[0];
    let ke = rigid.data.energy[1];
    let total = pe + ke;
    let e0 = rigid.tracker.initial_energy;
    let drift = rigid.tracker.max_energy_drift_pct;
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let t = rigid.data.time;
    let damping = params.get("damping", 0.35);
    let start_deg = params.get("start_deg", 35.0);

    let rows = vec![
        TelemetryRow::new("Time", format!("{t:.2} s")),
        TelemetryRow::new("Angle", format!("{q_deg:+.1} deg")),
        TelemetryRow::new("KE / PE", format!("{ke:.3} J / {pe:.3} J")),
        TelemetryRow::new("Total E", format!("{total:.4} J (E0 = {e0:.4} J)")),
        TelemetryRow::new("Peak drift", format!("{drift:.4}%")),
    ];

    if !all_finite(&[pe, ke, total, e0, drift, q_deg, t]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite energy reading".to_owned(),
            },
        );
    }

    if damping > 1e-6 {
        return (
            rows,
            ChallengeStatus::progress(
                format!("Reduce damping to 0.0 (currently {damping:.2})"),
                0.15,
            ),
        );
    }
    if start_deg < 45.0 {
        return (
            rows,
            ChallengeStatus::progress(
                format!("Increase release angle >= 45 deg (currently {start_deg:.0} deg)"),
                0.30,
            ),
        );
    }
    if drift >= 0.5 {
        return (
            rows,
            ChallengeStatus::progress(format!("Energy drift {drift:.3}% exceeds 0.5% target"), 0.4),
        );
    }
    if t >= 3.0 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!("Conserved energy over {t:.1} s (max drift {drift:.4}%)"),
            },
        );
    }
    (
        rows,
        ChallengeStatus::progress(
            format!("Holding drift {drift:.4}% < 0.5% ({t:.1} / 3.0 s)"),
            (t / 3.0).clamp(0.0, 0.99),
        ),
    )
}

// ── 1.2 Double Pendulum Chaos ────────────────────────────────────────────────

/// Build Level 1.2: twin double pendulums separated by `offset_mrad`.
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_double_pendulum(params: &ParamMap) -> Result<RigidLevel, String> {
    let use_rk4 = params.get("integrator", 0.0) >= 0.5;
    let integrator = if use_rk4 { "RK4" } else { "Euler" };
    let offset_rad = params.get("offset_mrad", 10.0).clamp(0.5, 50.0) * 1e-3;

    let mjcf = format!(
        r#"
<mujoco model="double-pendulum-chaos">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.002" integrator="{integrator}">
    <flag energy="enable"/>
  </option>
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <body name="mount_a" pos="0 -0.18 1.25">
      <geom type="sphere" size="0.03" rgba="0.4 0.4 0.45 1"/>
      <body name="a1" pos="0 0 0">
        <joint name="a1_j" type="hinge" axis="0 1 0" damping="0"/>
        <inertial pos="0 0 -0.2" mass="0.8" diaginertia="0.01 0.01 0.004"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.016" rgba="0.25 0.65 0.95 1"/>
        <body name="a2" pos="0 0 -0.4">
          <joint name="a2_j" type="hinge" axis="0 1 0" damping="0"/>
          <inertial pos="0 0 -0.2" mass="0.8" diaginertia="0.01 0.01 0.004"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.014" rgba="0.35 0.78 1.0 1"/>
          <geom name="tip_a" type="sphere" pos="0 0 -0.4" size="0.042" rgba="0.18 0.78 1.0 1"/>
        </body>
      </body>
    </body>

    <body name="mount_b" pos="0 0.18 1.25">
      <geom type="sphere" size="0.03" rgba="0.4 0.4 0.45 1"/>
      <body name="b1" pos="0 0 0">
        <joint name="b1_j" type="hinge" axis="0 1 0" damping="0"/>
        <inertial pos="0 0 -0.2" mass="0.8" diaginertia="0.01 0.01 0.004"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.016" rgba="0.96 0.48 0.22 1"/>
        <body name="b2" pos="0 0 -0.4">
          <joint name="b2_j" type="hinge" axis="0 1 0" damping="0"/>
          <inertial pos="0 0 -0.2" mass="0.8" diaginertia="0.01 0.01 0.004"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.014" rgba="1.0 0.62 0.30 1"/>
          <geom name="tip_b" type="sphere" pos="0 0 -0.4" size="0.042" rgba="1.0 0.45 0.18 1"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"#
    );

    let model = load_xml(&mjcf).map_err(|e| format!("double pendulum MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    if data.qpos.len() >= 4 {
        data.qpos[0] = 2.15;
        data.qpos[1] = 0.60;
        data.qpos[2] = 2.15 + offset_rad;
        data.qpos[3] = 0.60;
    }
    forward_checked(&model, &mut data)
        .map_err(|e| format!("double pendulum forward error: {e}"))?;

    let e0 = data.energy[0] + data.energy[1];
    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker {
            initial_energy: e0,
            max_separation: 0.0,
            saw_non_finite: !e0.is_finite(),
            ..RigidTracker::default()
        },
        extras: RigidVisualExtras {
            trails: vec![("tip_a", [0.18, 0.78, 1.0]), ("tip_b", [1.0, 0.48, 0.20])],
            ..RigidVisualExtras::default()
        },
    })
}

/// Sample twin tip divergence in the XZ plane for Level 1.2.
pub fn sample_double_pendulum(rigid: &mut RigidLevel) {
    let Some(ga) = geom_id(&rigid.model, "tip_a") else {
        return;
    };
    let Some(gb) = geom_id(&rigid.model, "tip_b") else {
        return;
    };
    let pa = geom_xpos(&rigid.data, ga);
    let pb = geom_xpos(&rigid.data, gb);
    // Compare in XZ (removing the 0.36 m visual Y offset between mounts).
    let dx = pa.x - pb.x;
    let dz = pa.z - pb.z;
    if !all_finite(&[dx, dz, rigid.data.energy[0], rigid.data.energy[1]]) {
        rigid.tracker.max_separation = f64::NAN;
        rigid.tracker.saw_non_finite = true;
        return;
    }
    let sep = dx.hypot(dz);
    rigid.tracker.max_separation = if sep.is_finite() {
        max_or_nan(rigid.tracker.max_separation, sep)
    } else {
        f64::NAN
    };
}

/// Evaluate telemetry and challenge status for Level 1.2.
#[must_use]
pub fn eval_double_pendulum(
    rigid: &RigidLevel,
    params: &ParamMap,
) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let use_rk4 = params.get("integrator", 0.0) >= 0.5;
    let sep = rigid.tracker.max_separation;
    let energy = rigid.data.energy[0] + rigid.data.energy[1];
    let drift_pct = if rigid.tracker.initial_energy.is_finite() && energy.is_finite() {
        ((energy - rigid.tracker.initial_energy).abs()
            / rigid.tracker.initial_energy.abs().max(1e-6))
            * 100.0
    } else {
        f64::NAN
    };

    let rows = vec![
        TelemetryRow::new("Integrator", if use_rk4 { "RK4" } else { "Euler" }),
        TelemetryRow::new("Time", format!("{:.2} s", rigid.data.time)),
        TelemetryRow::new("Peak tip split", format!("{sep:.3} m")),
        TelemetryRow::new("Total energy", format!("{energy:.3} J")),
        TelemetryRow::new("Energy drift", format!("{drift_pct:.3}%")),
    ];

    if !all_finite(&[sep, energy, drift_pct]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite chaotic trajectory state".to_owned(),
            },
        );
    }

    if !use_rk4 {
        return (
            rows,
            ChallengeStatus::progress("Switch integrator from Euler to RK4", 0.20),
        );
    }
    if sep >= 0.35 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!("RK4 twin tips diverged by {sep:.3} m (drift {drift_pct:.3}%)"),
            },
        );
    }
    (
        rows,
        ChallengeStatus::progress(
            format!("Tip separation {sep:.3} / 0.35 m"),
            (sep / 0.35).clamp(0.0, 0.99),
        ),
    )
}

// ── 1.3 Joint Limits & Elastic Stops ─────────────────────────────────────────

const LIMIT_DEG: f64 = 45.0;

/// Build Level 1.3: motorized hinge arm with configurable limit compliance.
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_joint_limits(params: &ParamMap) -> Result<RigidLevel, String> {
    let tau = params.get("solref_tau", 0.16).clamp(0.005, 0.25);
    let limit_rad = LIMIT_DEG.to_radians();

    let mjcf = format!(
        r#"
<mujoco model="joint-limits-stop">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.002"/>
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <body name="base" pos="0 0 0.65">
      <geom type="box" size="0.07 0.07 0.04" rgba="0.35 0.38 0.42 1"/>
      <geom name="stop_marker_pos" type="sphere" pos="-0.318 0 -0.318" size="0.028" rgba="0.95 0.30 0.25 0.85"/>
      <geom name="stop_marker_neg" type="sphere" pos="0.318 0 -0.318" size="0.028" rgba="0.95 0.30 0.25 0.45"/>
      <body name="arm" pos="0 0 0">
        <joint name="hinge" type="hinge" axis="0 1 0" limited="true"
               range="-{limit_rad:.6} {limit_rad:.6}"
               solreflimit="{tau:.6} 1.0" solimplimit="0.7 0.85 0.001"
               damping="0.4"/>
        <inertial pos="0 0 -0.22" mass="1.2" diaginertia="0.02 0.02 0.005"/>
        <geom name="rod" type="capsule" fromto="0 0 0 0 0 -0.45" size="0.022" rgba="0.58 0.64 0.72 1"/>
        <geom name="tip" type="sphere" pos="0 0 -0.45" size="0.048" rgba="0.95 0.68 0.20 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="drive" joint="hinge" gear="1" ctrlrange="-15 15"/>
  </actuator>
</mujoco>
"#
    );

    let model = load_xml(&mjcf).map_err(|e| format!("joint limits MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("joint limits forward error: {e}"))?;

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras::default(),
    })
}

/// Apply live motor torque for Level 1.3.
pub fn apply_joint_limits_ctrl(rigid: &mut RigidLevel, params: &ParamMap) {
    if !rigid.data.ctrl.is_empty() {
        rigid.data.ctrl[0] = params.get("torque_nm", 4.0).clamp(-15.0, 15.0);
    }
}

/// Sample limit constraint torque, penetration, and steady hold time for Level 1.3 (NaN-safe).
pub fn sample_joint_limits(rigid: &mut RigidLevel, params: &ParamMap) {
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let torque = params.get("torque_nm", 4.0);
    let nefc = usize::try_from(rigid.data.nefc.max(0)).unwrap_or(0);
    let target_type = ConstraintType::LimitJoint as i32;
    let mut limit_torque = 0.0_f64;
    let efc_bound = nefc
        .min(rigid.data.efc_type.len())
        .min(rigid.data.efc_force.len());
    for r in 0..efc_bound {
        if rigid.data.efc_type[r] == target_type {
            let f = rigid.data.efc_force[r];
            if !f.is_finite() {
                limit_torque = f64::NAN;
                break;
            }
            limit_torque += f.abs();
        }
    }

    if !all_finite(&[q_deg, limit_torque, torque]) {
        rigid.tracker.current_limit_torque = f64::NAN;
        rigid.tracker.peak_limit_torque = f64::NAN;
        rigid.tracker.max_penetration_deg = f64::NAN;
        rigid.tracker.hold_seconds = f64::NAN;
        rigid.tracker.saw_non_finite = true;
        return;
    }

    let pen_deg = (q_deg.abs() - LIMIT_DEG).max(0.0);
    rigid.tracker.current_limit_torque = limit_torque;
    rigid.tracker.peak_limit_torque = max_or_nan(rigid.tracker.peak_limit_torque, limit_torque);
    rigid.tracker.max_penetration_deg = max_or_nan(rigid.tracker.max_penetration_deg, pen_deg);
    if torque.abs() >= 8.0 && limit_torque > 5.0 && pen_deg < 3.0 {
        rigid.tracker.hold_seconds += rigid.model.opt.timestep;
    } else {
        rigid.tracker.hold_seconds = 0.0;
    }
}

/// Evaluate telemetry and challenge status for Level 1.3.
#[must_use]
pub fn eval_joint_limits(
    rigid: &RigidLevel,
    params: &ParamMap,
) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let torque = params.get("torque_nm", 4.0);
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let pen_deg = if q_deg.is_finite() {
        (q_deg.abs() - LIMIT_DEG).max(0.0)
    } else {
        f64::NAN
    };
    let cur_tau = rigid.tracker.current_limit_torque;
    let peak_tau = rigid.tracker.peak_limit_torque;
    let max_pen = rigid.tracker.max_penetration_deg;
    let hold = rigid.tracker.hold_seconds;

    let rows = vec![
        TelemetryRow::new("Joint angle", format!("{q_deg:+.2} deg (limit +/-45 deg)")),
        TelemetryRow::new("Current penetration", format!("{pen_deg:.2} deg")),
        TelemetryRow::new("Peak penetration", format!("{max_pen:.2} deg")),
        TelemetryRow::new(
            "Limit torque (cur/pk)",
            format!("{cur_tau:.2} / {peak_tau:.2} N*m"),
        ),
        TelemetryRow::new("Motor torque", format!("{torque:+.1} N*m")),
        TelemetryRow::new("Steady hold", format!("{hold:.2} / 0.80 s")),
    ];

    if !all_finite(&[q_deg, pen_deg, cur_tau, peak_tau, max_pen, torque, hold]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite joint-limit telemetry".to_owned(),
            },
        );
    }

    if torque.abs() < 8.0 {
        return (
            rows,
            ChallengeStatus::progress(
                format!("Increase |motor torque| >= 8.0 N*m (currently {torque:+.1})"),
                (torque.abs() / 8.0).clamp(0.0, 0.45),
            ),
        );
    }
    if cur_tau <= 5.0 {
        return (
            rows,
            ChallengeStatus::progress(
                format!("Loading the 45 deg stop (limit torque {cur_tau:.1} / >5.0 N*m)"),
                0.55,
            ),
        );
    }
    if pen_deg >= 3.0 {
        return (
            rows,
            ChallengeStatus::progress(
                format!(
                    "Penetration {pen_deg:.2} deg >= 3.0 deg — shorten solref timeconst to stiffen stop"
                ),
                0.70,
            ),
        );
    }
    if hold >= 0.80 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!(
                    "Held {torque:+.1} N*m against stop for {hold:.2} s: limit torque {cur_tau:.1} N*m, penetration {pen_deg:.2} deg"
                ),
            },
        );
    }
    (
        rows,
        ChallengeStatus::progress(
            format!("Holding stiff stop ({hold:.2} / 0.80 s)"),
            (0.70 + 0.29 * (hold / 0.80)).clamp(0.0, 0.99),
        ),
    )
}
