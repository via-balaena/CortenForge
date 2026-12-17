//! Chapter 3: Mechanisms, Tendons & Muscles (3.1 Spatial Tendon Wrap, 3.2 PD Servo, 3.3 Antagonist Muscles).

use sim_bevy::model_data::MuscleAttachment;
use sim_bridge::validation::max_or_nan;
use sim_bridge::{forward_checked, load_xml, tendon_id};

use super::{
    ChallengeStatus, ParamMap, RigidLevel, RigidTracker, RigidVisualExtras, TelemetryRow,
    all_finite,
};

// ── 3.1 Spatial Tendon & Cylinder Wrap ───────────────────────────────────────

/// Build Level 3.1: two opposing arms linked by a spatial tendon wrapping a cylinder.
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_spatial_tendon_wrap(_params: &ParamMap) -> Result<RigidLevel, String> {
    let mjcf = r#"
<mujoco model="spatial-tendon-wrap">
  <option gravity="0 0 0" timestep="0.002"/>
  <compiler angle="radian"/>
  <worldbody>
    <body name="cyl_body" pos="0 0 0.6">
      <geom name="wrap_cyl" type="cylinder" size="0.08 0.20"
            rgba="0.22 0.80 0.42 0.35" contype="0" conaffinity="0"/>
      <site name="side" pos="0 0.10 0" size="0.006"/>
    </body>

    <body name="upper" pos="-0.20 0.12 0.75">
      <joint name="j_up" type="hinge" axis="0 1 0" damping="1.0" stiffness="3" springref="0"/>
      <geom name="upper_geom" type="capsule" fromto="0 0 0 0.12 0 0"
            size="0.015" mass="0.5" rgba="0.30 0.56 0.90 1"/>
      <site name="s_up" pos="0.10 0 0" size="0.014" rgba="1 0.92 0.2 1"/>
    </body>

    <body name="lower" pos="0.20 -0.08 0.45">
      <joint name="j_down" type="hinge" axis="0 1 0" damping="1.0" stiffness="3" springref="0"/>
      <geom name="lower_geom" type="capsule" fromto="0 0 0 -0.12 0 0"
            size="0.015" mass="0.5" rgba="0.88 0.30 0.24 1"/>
      <site name="s_down" pos="-0.10 0 0" size="0.014" rgba="1 0.92 0.2 1"/>
    </body>
  </worldbody>

  <tendon>
    <spatial name="cyl_tendon">
      <site site="s_up"/>
      <geom geom="wrap_cyl" sidesite="side"/>
      <site site="s_down"/>
    </spatial>
  </tendon>

  <actuator>
    <motor name="drive" joint="j_up" gear="1" ctrlrange="-4 4"/>
  </actuator>
</mujoco>
"#;

    let model = load_xml(mjcf).map_err(|e| format!("tendon wrap MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("tendon wrap forward error: {e}"))?;

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras {
            wrap_tendon: Some(("cyl_tendon", "wrap_cyl")),
            ..RigidVisualExtras::default()
        },
    })
}

/// Apply live arm drive torque for Level 3.1.
pub fn apply_tendon_wrap_ctrl(rigid: &mut RigidLevel, params: &ParamMap) {
    if !rigid.data.ctrl.is_empty() {
        rigid.data.ctrl[0] = params.get("drive_torque", 0.0).clamp(-4.0, 4.0);
    }
}

/// Sample spatial wrap point count for Level 3.1.
pub fn sample_tendon_wrap(rigid: &mut RigidLevel) {
    if let Some(tid) = tendon_id(&rigid.model, "cyl_tendon") {
        let wrapnum = usize::try_from(rigid.data.ten_wrapnum[tid].max(0)).unwrap_or(0);
        rigid.tracker.max_wrap_points = rigid.tracker.max_wrap_points.max(wrapnum);
    }
}

/// Evaluate telemetry and challenge status for Level 3.1.
#[must_use]
pub fn eval_tendon_wrap(rigid: &RigidLevel) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let (ten_len, wrapnum) = tendon_id(&rigid.model, "cyl_tendon").map_or((f64::NAN, 0), |tid| {
        (
            rigid.data.ten_length[tid],
            usize::try_from(rigid.data.ten_wrapnum[tid].max(0)).unwrap_or(0),
        )
    });

    let rows = vec![
        TelemetryRow::new("Upper arm angle", format!("{q_deg:+.1} deg")),
        TelemetryRow::new("Tendon length", format!("{ten_len:.4} m")),
        TelemetryRow::new("Wrap points", format!("{wrapnum} (cylinder geodesic)")),
    ];

    if !all_finite(&[q_deg, ten_len]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite spatial tendon telemetry".to_owned(),
            },
        );
    }

    if wrapnum >= 4 && q_deg >= 20.0 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!(
                    "Arm deflected {q_deg:+.1} deg with live cylinder geodesic ({wrapnum} points, L = {ten_len:.3} m)"
                ),
            },
        );
    }

    (
        rows,
        ChallengeStatus::progress(
            format!("Upper arm {q_deg:+.1} / +20.0 deg (wrap points: {wrapnum})"),
            (q_deg / 20.0).clamp(0.0, 0.95),
        ),
    )
}

// ── 3.2 PD Servo Target Tracking ─────────────────────────────────────────────

/// Build Level 3.2: 2-DOF planar robot arm driven by a live PD controller.
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_pd_servo(_params: &ParamMap) -> Result<RigidLevel, String> {
    let mjcf = r#"
<mujoco model="pd-servo-arm">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.002"/>
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <body name="pedestal" pos="0 0 0.85">
      <geom type="box" size="0.06 0.06 0.04" rgba="0.35 0.38 0.42 1"/>
      <body name="upper_link" pos="0 0 0">
        <joint name="shoulder" type="hinge" axis="0 1 0" damping="0.15"/>
        <inertial pos="0 0 -0.20" mass="1.2" diaginertia="0.02 0.02 0.004"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.40" size="0.022" rgba="0.28 0.56 0.90 1"/>
        <body name="forearm_link" pos="0 0 -0.40">
          <joint name="elbow" type="hinge" axis="0 1 0" damping="0.10"/>
          <inertial pos="0 0 -0.18" mass="0.8" diaginertia="0.012 0.012 0.003"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.36" size="0.018" rgba="0.92 0.65 0.22 1"/>
          <geom name="ee" type="sphere" pos="0 0 -0.36" size="0.04" rgba="0.22 0.88 0.54 1"/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="m_shoulder" joint="shoulder" gear="1" ctrlrange="-120 120"/>
    <motor name="m_elbow" joint="elbow" gear="1" ctrlrange="-80 80"/>
  </actuator>
</mujoco>
"#;

    let model = load_xml(mjcf).map_err(|e| format!("PD servo MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("PD servo forward error: {e}"))?;

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras {
            trails: vec![("ee", [0.22, 0.88, 0.54])],
            ..RigidVisualExtras::default()
        },
    })
}

/// Apply live PD control torque `tau = kp*(q_des - q) - kd*qvel` for Level 3.2.
pub fn apply_pd_servo_ctrl(rigid: &mut RigidLevel, params: &ParamMap) {
    if rigid.data.ctrl.len() < 2 || rigid.data.qpos.len() < 2 || rigid.data.qvel.len() < 2 {
        return;
    }
    let q_des = [
        params.get("target_sh_deg", 45.0).to_radians(),
        params.get("target_el_deg", -35.0).to_radians(),
    ];
    let kp = params.get("kp", 15.0);
    let kd = params.get("kd", 0.5);

    for (i, &des) in q_des.iter().enumerate() {
        let err = des - rigid.data.qpos[i];
        let tau = kp * err - kd * rigid.data.qvel[i];
        let limit = if i == 0 { 120.0 } else { 80.0 };
        if tau.is_finite() {
            rigid.data.ctrl[i] = tau.clamp(-limit, limit);
        } else {
            rigid.data.ctrl[i] = 0.0;
            rigid.tracker.saw_non_finite = true;
        }
    }
}

/// Accumulate steady-state hold duration near the live target pose for Level 3.2.
pub fn sample_pd_servo(rigid: &mut RigidLevel, params: &ParamMap) {
    if rigid.data.qpos.len() < 2 || rigid.data.qvel.len() < 2 {
        return;
    }
    let sh_deg = rigid.data.qpos[0].to_degrees();
    let el_deg = rigid.data.qpos[1].to_degrees();
    let w0 = rigid.data.qvel[0].abs();
    let w1 = rigid.data.qvel[1].abs();
    let tgt_sh = params.get("target_sh_deg", 45.0);
    let tgt_el = params.get("target_el_deg", -35.0);

    if !all_finite(&[sh_deg, el_deg, w0, w1, tgt_sh, tgt_el]) {
        rigid.tracker.hold_seconds = f64::NAN;
        rigid.tracker.saw_non_finite = true;
        return;
    }

    let lifted_target = tgt_sh.abs() >= 25.0 || tgt_el.abs() >= 25.0;
    let err_sh = (sh_deg - tgt_sh).abs();
    let err_el = (el_deg - tgt_el).abs();
    if lifted_target && err_sh < 4.0 && err_el < 4.0 && w0 < 0.20 && w1 < 0.20 {
        rigid.tracker.hold_seconds += rigid.model.opt.timestep;
    } else {
        rigid.tracker.hold_seconds = 0.0;
    }
}

/// Evaluate telemetry and challenge status for Level 3.2.
#[must_use]
pub fn eval_pd_servo(
    rigid: &RigidLevel,
    params: &ParamMap,
) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let tgt_sh = params.get("target_sh_deg", 45.0);
    let tgt_el = params.get("target_el_deg", -35.0);
    let sh_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let el_deg = rigid.data.qpos.get(1).copied().unwrap_or(0.0).to_degrees();
    let err_sh = (sh_deg - tgt_sh).abs();
    let err_el = (el_deg - tgt_el).abs();
    let max_err = max_or_nan(err_sh, err_el);
    let max_vel = max_or_nan(
        rigid.data.qvel.first().copied().unwrap_or(0.0).abs(),
        rigid.data.qvel.get(1).copied().unwrap_or(0.0).abs(),
    );
    let hold = rigid.tracker.hold_seconds;
    let kp = params.get("kp", 15.0);
    let kd = params.get("kd", 0.5);

    let rows = vec![
        TelemetryRow::new(
            "Shoulder / Elbow",
            format!("{sh_deg:+.1} / {el_deg:+.1} deg"),
        ),
        TelemetryRow::new("Target pose", format!("{tgt_sh:+.1} / {tgt_el:+.1} deg")),
        TelemetryRow::new("Max tracking error", format!("{max_err:.2} deg")),
        TelemetryRow::new("Max |qvel|", format!("{max_vel:.3} rad/s")),
        TelemetryRow::new("Gains (kp / kd)", format!("{kp:.0} / {kd:.1}")),
    ];

    if !all_finite(&[tgt_sh, tgt_el, sh_deg, el_deg, max_err, max_vel, hold]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite servo state".to_owned(),
            },
        );
    }

    if tgt_sh.abs() < 25.0 && tgt_el.abs() < 25.0 {
        return (
            rows,
            ChallengeStatus::progress(
                "Set a lifted target (|shoulder| or |elbow| >= 25 deg)",
                0.15,
            ),
        );
    }

    if hold >= 0.60 && max_err < 4.0 && max_vel < 0.20 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!(
                    "Tracked ({tgt_sh:+.0}, {tgt_el:+.0}) deg within {max_err:.2} deg and held steady (kp={kp:.0}, kd={kd:.1})"
                ),
            },
        );
    }
    let frac = if max_err < 4.0 {
        0.5 + 0.5 * (hold / 0.60)
    } else {
        (1.0 - (max_err / 60.0)).clamp(0.0, 0.5)
    };
    (
        rows,
        ChallengeStatus::progress(
            format!("Error {max_err:.1} deg | steady hold {hold:.2} / 0.60 s"),
            frac,
        ),
    )
}

// ── 3.3 Antagonist Hill Muscle Arm ───────────────────────────────────────────

/// Build Level 3.3: elbow driven by opposing agonist + antagonist Hill muscles.
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_antagonist_muscles(_params: &ParamMap) -> Result<RigidLevel, String> {
    let mjcf = r#"
<mujoco model="antagonist-muscles">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.001" integrator="RK4"/>
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <body name="upper_arm" pos="0 0 0.82">
      <geom name="upper" type="capsule" size="0.026"
            fromto="0 0 0.16 0 0 0" rgba="0.38 0.40 0.44 1"/>
      <body name="forearm" pos="0 0 0">
        <joint name="elbow" type="hinge" axis="0 1 0"
               range="-1.57 1.57" limited="true" damping="0.5"/>
        <inertial pos="0 0 -0.15" mass="1.0" diaginertia="0.015 0.015 0.001"/>
        <geom name="rod" type="capsule" size="0.020"
              fromto="0 0 0 0 0 -0.32" rgba="0.62 0.66 0.72 1"/>
        <geom name="hand" type="sphere" pos="0 0 -0.32" size="0.042" rgba="0.82 0.84 0.88 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <muscle name="biceps" joint="elbow" gear="-1"
            scale="55" range="0.75 1.05" lmin="0.5" lmax="1.6"
            vmax="1.0" fpmax="0.3" fvmax="1.4" timeconst="0.01 0.04"/>
    <muscle name="triceps" joint="elbow" gear="1"
            scale="55" range="0.75 1.05" lmin="0.5" lmax="1.6"
            vmax="1.0" fpmax="0.3" fvmax="1.4" timeconst="0.01 0.04"/>
  </actuator>
</mujoco>
"#;

    let model = load_xml(mjcf).map_err(|e| format!("muscles MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("muscles forward error: {e}"))?;

    let muscles = vec![
        MuscleAttachment::from_actuator(&model, 0, -1.0),
        MuscleAttachment::from_actuator(&model, 1, 1.0),
    ];

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras {
            muscles,
            ..RigidVisualExtras::default()
        },
    })
}

/// Apply live biceps/triceps neural excitations for Level 3.3.
pub fn apply_muscle_ctrl(rigid: &mut RigidLevel, params: &ParamMap) {
    if rigid.data.ctrl.len() >= 2 {
        rigid.data.ctrl[0] = params.get("biceps", 0.0).clamp(0.0, 1.0);
        rigid.data.ctrl[1] = params.get("triceps", 0.0).clamp(0.0, 1.0);
    }
}

/// Track peak elbow flexion and cocontraction state for Level 3.3 (NaN-safe).
pub fn sample_antagonist_muscles(rigid: &mut RigidLevel) {
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let act0 = rigid.data.act.first().copied().unwrap_or(0.0);
    let act1 = rigid.data.act.get(1).copied().unwrap_or(0.0);
    if !all_finite(&[q_deg, act0, act1]) {
        rigid.tracker.peak_flex_deg = f64::NAN;
        rigid.tracker.saw_non_finite = true;
        return;
    }
    rigid.tracker.peak_flex_deg = max_or_nan(rigid.tracker.peak_flex_deg, q_deg);
    if act0 > 0.50 && act1 > 0.50 {
        rigid.tracker.cocontracted = true;
    }
}

/// Evaluate telemetry and challenge status for Level 3.3.
#[must_use]
pub fn eval_antagonist_muscles(rigid: &RigidLevel) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let act0 = rigid.data.act.first().copied().unwrap_or(0.0);
    let act1 = rigid.data.act.get(1).copied().unwrap_or(0.0);
    let frc0 = rigid
        .data
        .actuator_force
        .first()
        .copied()
        .unwrap_or(0.0)
        .abs();
    let frc1 = rigid
        .data
        .actuator_force
        .get(1)
        .copied()
        .unwrap_or(0.0)
        .abs();
    let peak = rigid.tracker.peak_flex_deg;

    let rows = vec![
        TelemetryRow::new(
            "Elbow angle",
            format!("{q_deg:+.1} deg (peak {peak:.1} deg)"),
        ),
        TelemetryRow::new("Biceps act / force", format!("{act0:.2} / {frc0:.1} N")),
        TelemetryRow::new("Triceps act / force", format!("{act1:.2} / {frc1:.1} N")),
    ];

    if !all_finite(&[q_deg, act0, act1, frc0, frc1, peak]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite Hill muscle state".to_owned(),
            },
        );
    }

    if peak >= 35.0 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!("Elbow flexed to {peak:.1} deg via Hill muscle activation"),
            },
        );
    }
    if rigid.tracker.cocontracted {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!("Cocontraction achieved (biceps {act0:.2}, triceps {act1:.2})"),
            },
        );
    }

    (
        rows,
        ChallengeStatus::progress(
            format!("Flexion {peak:.1} / 35.0 deg (or raise both excitations > 0.50)"),
            (peak / 35.0).clamp(0.0, 0.95),
        ),
    )
}
