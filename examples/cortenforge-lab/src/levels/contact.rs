//! Chapter 2: Contact, Friction & SDF Physics (2.1 Friction Slope, 2.2 Bounce Impedance, 2.3 SDF Ball-in-Bowl).

use cf_design::{JointDef, JointKind, Material, Mechanism, Part, Solid};
use nalgebra::{Point3, Vector3};
use sim_bridge::validation::max_or_nan;
use sim_bridge::{body_id, body_xpos, forward_checked, load_xml};

use super::{
    ChallengeStatus, ParamMap, RigidLevel, RigidTracker, RigidVisualExtras, TelemetryRow,
    all_finite,
};

// ── 2.1 Friction Slope Lab ───────────────────────────────────────────────────

/// Build Level 2.1: three boxes on a 20 deg incline (red low-mu, gold hero, blue high-mu).
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_friction_slope(params: &ParamMap) -> Result<RigidLevel, String> {
    let hero_mu = params.get("hero_mu", 0.20).clamp(0.05, 1.0);

    let mjcf = format!(
        r#"
<mujoco model="friction-slope-lab">
  <compiler angle="degree"/>
  <option gravity="0 0 -9.81" timestep="0.002"/>
  <worldbody>
    <geom name="ramp" type="plane" pos="0 0 0" euler="0 20 0" size="4 2 0.1"
          friction="0.05 0.005 0.001" rgba="0.28 0.30 0.34 1"/>

    <body name="low_box" pos="-0.40 -0.50 0.45">
      <freejoint/>
      <geom name="low_geom" type="box" size="0.08 0.08 0.05" mass="1.0"
            friction="0.10 0.005 0.001" rgba="0.88 0.26 0.24 1"/>
    </body>

    <body name="hero_box" pos="-0.40 0.00 0.45">
      <freejoint/>
      <geom name="hero_geom" type="box" size="0.08 0.08 0.05" mass="1.0"
            friction="{hero_mu:.4} 0.005 0.001" rgba="0.95 0.75 0.20 1"/>
    </body>

    <body name="high_box" pos="-0.40 0.50 0.45">
      <freejoint/>
      <geom name="high_geom" type="box" size="0.08 0.08 0.05" mass="1.0"
            friction="0.90 0.005 0.001" rgba="0.24 0.58 0.90 1"/>
    </body>
  </worldbody>
</mujoco>
"#
    );

    let model = load_xml(&mjcf).map_err(|e| format!("friction slope MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("friction slope forward error: {e}"))?;

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras::default(),
    })
}

/// Evaluate telemetry and challenge status for Level 2.1.
#[must_use]
pub fn eval_friction_slope(
    rigid: &RigidLevel,
    params: &ParamMap,
) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let hero_mu = params.get("hero_mu", 0.20);
    let t = rigid.data.time;
    // Free joints: low_box qvel[0..3], hero_box qvel[6..9], high_box qvel[12..15].
    let speed_at = |offset: usize| -> f64 {
        if rigid.data.qvel.len() < offset + 3 {
            return f64::NAN;
        }
        let vx = rigid.data.qvel[offset];
        let vy = rigid.data.qvel[offset + 1];
        let vz = rigid.data.qvel[offset + 2];
        if !all_finite(&[vx, vy, vz]) {
            return f64::NAN;
        }
        (vx * vx + vy * vy + vz * vz).sqrt()
    };

    let low_v = speed_at(0);
    let hero_v = speed_at(6);
    let high_v = speed_at(12);
    let tan_slope = 20.0_f64.to_radians().tan();

    let rows = vec![
        TelemetryRow::new("Time", format!("{t:.2} s")),
        TelemetryRow::new(
            "Hero friction mu",
            format!("{hero_mu:.2} (tan 20 deg = {tan_slope:.3})"),
        ),
        TelemetryRow::new("Red (mu=0.10) |v|", format!("{low_v:.3} m/s")),
        TelemetryRow::new("Gold (hero) |v|", format!("{hero_v:.3} m/s")),
        TelemetryRow::new("Blue (mu=0.90) |v|", format!("{high_v:.3} m/s")),
    ];

    if !all_finite(&[t, hero_mu, low_v, hero_v, high_v]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite block velocity".to_owned(),
            },
        );
    }

    if t < 2.0 {
        let label = if hero_v < 0.08 {
            format!("Hero holding on incline ({t:.2} / 2.00 s)")
        } else {
            format!("Hero sliding ({hero_v:.2} m/s) — raise mu above {tan_slope:.2}")
        };
        return (rows, ChallengeStatus::progress(label, (t / 2.0).min(0.95)));
    }

    if hero_v < 0.05 && low_v > 0.5 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!(
                    "Hero held at |v| = {hero_v:.4} m/s with mu = {hero_mu:.2} (red slid at {low_v:.2} m/s)"
                ),
            },
        );
    }

    (
        rows,
        ChallengeStatus::progress(
            format!("Hero sliding at {hero_v:.2} m/s — raise mu > {tan_slope:.2}"),
            0.35,
        ),
    )
}

// ── 2.2 Bounce & Contact Impedance ───────────────────────────────────────────

/// Build Level 2.2: three spheres dropping from `z = 0.60 m` with different `solref` damping.
///
/// # Errors
/// Returns an error string if the MJCF fails to compile or initialize.
pub fn build_bounce_impedance(params: &ParamMap) -> Result<RigidLevel, String> {
    let damp = params.get("damping_ratio", 0.90).clamp(0.05, 1.2);

    let mjcf = format!(
        r#"
<mujoco model="bounce-impedance">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.0005"/>
  <worldbody>
    <geom name="floor" type="plane" size="4 4 0.1" rgba="0.26 0.28 0.32 1"/>

    <body name="bouncy" pos="-0.45 0 0.60">
      <freejoint/>
      <geom type="sphere" size="0.06" mass="0.5" priority="1"
            solref="0.005 0.08" solimp="0.95 0.99 0.001" rgba="0.22 0.78 0.52 1"/>
    </body>

    <body name="hero_ball" pos="0.0 0 0.60">
      <freejoint/>
      <geom name="hero_ball_geom" type="sphere" size="0.06" mass="0.5" priority="1"
            solref="0.008 {damp:.4}" solimp="0.92 0.97 0.001" rgba="0.96 0.74 0.18 1"/>
    </body>

    <body name="soft_ball" pos="0.45 0 0.60">
      <freejoint/>
      <geom type="sphere" size="0.06" mass="0.5" priority="1"
            solref="0.04 1.0" solimp="0.80 0.90 0.005" rgba="0.45 0.52 0.88 1"/>
    </body>
  </worldbody>
</mujoco>
"#
    );

    let model = load_xml(&mjcf).map_err(|e| format!("bounce MJCF error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("bounce forward error: {e}"))?;

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras {
            trails: vec![("hero_ball_geom", [0.98, 0.78, 0.22])],
            ..RigidVisualExtras::default()
        },
    })
}

/// Track ground impact and post-impact apex for the center sphere (NaN-safe).
pub fn sample_bounce_impedance(rigid: &mut RigidLevel) {
    let Some(bid) = body_id(&rigid.model, "hero_ball") else {
        return;
    };
    let z = body_xpos(&rigid.data, bid).z;
    if !z.is_finite() {
        rigid.tracker.bounce_apex = f64::NAN;
        rigid.tracker.saw_non_finite = true;
        return;
    }
    if z < 0.09 {
        rigid.tracker.bounce_hit_ground = true;
    }
    if rigid.tracker.bounce_hit_ground {
        rigid.tracker.bounce_apex = max_or_nan(rigid.tracker.bounce_apex, z);
    }
}

/// Evaluate telemetry and challenge status for Level 2.2.
#[must_use]
pub fn eval_bounce_impedance(rigid: &RigidLevel) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let Some(bid) = body_id(&rigid.model, "hero_ball") else {
        return (
            Vec::new(),
            ChallengeStatus::Failed {
                reason: "Missing hero_ball body".to_owned(),
            },
        );
    };
    let z = body_xpos(&rigid.data, bid).z;
    let apex = rigid.tracker.bounce_apex;
    let hit = rigid.tracker.bounce_hit_ground;
    let t = rigid.data.time;

    let rows = vec![
        TelemetryRow::new("Time", format!("{t:.2} s")),
        TelemetryRow::new("Hero height z", format!("{z:.3} m")),
        TelemetryRow::new("Post-impact apex", format!("{apex:.3} m")),
        TelemetryRow::new("Target apex band", "[0.22 m, 0.36 m]"),
    ];

    if !all_finite(&[z, apex, t]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite bounce height".to_owned(),
            },
        );
    }

    if !hit {
        return (
            rows,
            ChallengeStatus::progress("Falling to ground...", 0.20),
        );
    }
    if (0.22..=0.36).contains(&apex) && t >= 0.70 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!("Bounce apex {apex:.3} m landed inside [0.22, 0.36] m"),
            },
        );
    }
    if t >= 0.90 {
        let feedback = if apex < 0.22 {
            format!("Apex {apex:.3} m too low — lower solref damping ratio")
        } else {
            format!("Apex {apex:.3} m too high — raise solref damping ratio")
        };
        return (rows, ChallengeStatus::progress(feedback, 0.50));
    }
    (
        rows,
        ChallengeStatus::progress(format!("Tracking bounce apex ({apex:.3} m)..."), 0.65),
    )
}

// ── 2.3 Concave SDF Ball-in-Bowl ─────────────────────────────────────────────

/// Build Level 2.3: `cf-design` concave bowl (`cuboid - sphere`) + free ball.
///
/// # Errors
/// Returns an error string if SDF model compilation or initialization fails.
pub fn build_sdf_ball_in_bowl(params: &ParamMap) -> Result<RigidLevel, String> {
    let ball_x = params.get("release_x_mm", 7.5).clamp(2.0, 8.5);
    let bowl_z = 10.0;
    // Place ball safely inside the R=12 mm cavity centered at (0, 0, 15).
    let cavity_r = 12.0_f64;
    let ball_r = 3.0_f64;
    let max_offset = (cavity_r - ball_r - 0.5).max(1.0);
    let clamped_x = ball_x.min(max_offset);
    let dz = (max_offset * max_offset - clamped_x * clamped_x)
        .max(0.0)
        .sqrt();
    let ball_z = 15.0 - dz * 0.45;

    let bowl_solid = Solid::cuboid(Vector3::new(15.0, 15.0, 10.0))
        .subtract(Solid::sphere(cavity_r).translate(Vector3::new(0.0, 0.0, 5.0)));
    let mut mat_bowl = Material::new("steel", 7800.0);
    mat_bowl.color = Some([0.45, 0.55, 0.72, 0.45]);

    let ball_solid = Solid::sphere(ball_r);
    let mut mat_ball = Material::new("PLA", 1250.0);
    mat_ball.color = Some([0.96, 0.36, 0.28, 1.0]);

    let mechanism = Mechanism::builder("ball_in_bowl")
        .part(Part::new("bowl", bowl_solid, mat_bowl))
        .part(Part::new("ball", ball_solid, mat_ball))
        .joint(JointDef::new(
            "bowl_fixed",
            "world",
            "bowl",
            JointKind::Fixed,
            Point3::new(0.0, 0.0, bowl_z),
            Vector3::z(),
        ))
        .joint(JointDef::new(
            "ball_free",
            "world",
            "ball",
            JointKind::Free,
            Point3::new(clamped_x, 0.0, ball_z),
            Vector3::z(),
        ))
        .build();

    // Coarse-interactive SDF cell size so level switches feel snappy (< 100 ms).
    let mut model = mechanism
        .to_model(1.5, 1.2)
        .map_err(|e| format!("SDF ball-in-bowl model build error: {e}"))?;
    model.opt.timestep = 0.002;
    model.opt.gravity = [0.0, 0.0, -9810.0]; // mm/s^2 matching mm-scale cf-design geometry

    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("SDF bowl forward error: {e}"))?;

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras::default(),
    })
}

/// Evaluate telemetry and challenge status for Level 2.3.
#[must_use]
pub fn eval_sdf_ball_in_bowl(rigid: &RigidLevel) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let Some(ball_bid) = body_id(&rigid.model, "ball") else {
        return (
            Vec::new(),
            ChallengeStatus::Failed {
                reason: "Missing ball body".to_owned(),
            },
        );
    };
    let pos = body_xpos(&rigid.data, ball_bid);
    let speed = if rigid.data.qvel.len() >= 3 {
        let vx = rigid.data.qvel[0];
        let vy = rigid.data.qvel[1];
        let vz = rigid.data.qvel[2];
        if all_finite(&[vx, vy, vz]) {
            (vx * vx + vy * vy + vz * vz).sqrt()
        } else {
            f64::NAN
        }
    } else {
        0.0
    };
    let t = rigid.data.time;
    let radial = pos.x.hypot(pos.y);

    let rows = vec![
        TelemetryRow::new("Time", format!("{t:.2} s")),
        TelemetryRow::new("Ball z", format!("{:.2} mm (floor ~6 mm)", pos.z)),
        TelemetryRow::new("Radial offset", format!("{radial:.2} mm")),
        TelemetryRow::new("Ball speed", format!("{speed:.1} mm/s")),
        TelemetryRow::new("Active contacts", format!("{}", rigid.data.ncon)),
    ];

    if !all_finite(&[pos.x, pos.y, pos.z, speed, t, radial]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite SDF contact state".to_owned(),
            },
        );
    }

    if pos.z < 1.0 {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: format!("Ball tunneled below bowl floor (z = {:.2} mm)", pos.z),
            },
        );
    }

    let in_bowl = pos.z >= 3.0 && pos.z <= 12.5 && radial <= 8.0;
    if t >= 1.2 && in_bowl && speed < 40.0 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!(
                    "Ball contained inside concave SDF cavity at z = {:.2} mm (speed {speed:.1} mm/s)",
                    pos.z
                ),
            },
        );
    }
    (
        rows,
        ChallengeStatus::progress(
            format!("Rolling inside concave SDF cavity ({t:.2} / 1.20 s)"),
            (t / 1.2).clamp(0.0, 0.95),
        ),
    )
}
