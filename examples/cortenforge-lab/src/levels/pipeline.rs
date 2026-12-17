//! Chapter 5: Design -> Simulate -> Print Pipeline (5.1 Bio-Solid Sculptor, 5.2 Tendon Finger, 5.3 Full Pipeline).

use std::sync::Arc;

use cf_design::{
    ActuatorDef, ActuatorKind, JointDef, JointKind, Material, Mechanism, Part, Solid, TendonDef,
    TendonWaypoint,
};
use cf_geometry::IndexedMesh;
use mesh_lattice::{DensityMap, LatticeParams, generate_lattice};
use mesh_measure::dimensions;
use mesh_printability::{PrinterConfig, validate_for_printing};
use mesh_repair::{RepairParams, repair_mesh};
use mesh_shell::ShellBuilder;
use nalgebra::{Point3, UnitQuaternion, Vector3};
use sim_bridge::validation::max_or_nan;
use sim_bridge::{body_xpos, dim, forward_checked, set_body_xfrc, step_checked};

use super::{
    ChallengeStatus, DesignLevel, ParamMap, RigidLevel, RigidTracker, RigidVisualExtras,
    TelemetryRow, all_finite,
};

// ── 5.1 Procedural Bio-Solid Sculptor ────────────────────────────────────────

/// Build Level 5.1: interactive `cf-design::Solid` smooth-blended ergonomic grip + bore.
///
/// # Errors
/// Returns an error string if meshing produces an empty mesh.
pub fn build_bio_solid_sculptor(params: &ParamMap) -> Result<DesignLevel, String> {
    let blend_mm = params.get("blend_mm", 1.0).clamp(0.5, 5.0);
    let bore_mm = params.get("bore_mm", 0.0).clamp(0.0, 4.5);

    let core = Solid::ellipsoid(Vector3::new(7.0, 5.0, 12.0)).round(0.6);
    let knuckle =
        Solid::ellipsoid(Vector3::new(7.5, 6.0, 5.5)).translate(Vector3::new(0.0, 0.0, 11.0));
    let flange = Solid::capsule(3.5, 6.0).translate(Vector3::new(5.5, 0.0, 3.0));

    let blended = core
        .smooth_union(knuckle, blend_mm)
        .smooth_union(flange, blend_mm);
    let final_solid = if bore_mm > 0.25 {
        let bore = Solid::capsule(bore_mm, 14.0);
        blended.subtract(bore)
    } else {
        blended
    };

    let attr_mesh = final_solid.mesh(0.9);
    let mut indexed = attr_mesh.geometry;
    drop(repair_mesh(&mut indexed, &RepairParams::default()));

    if indexed.vertex_count() == 0 {
        return Err("bio-solid meshing produced zero vertices".to_owned());
    }

    let vol_mm3 = indexed.volume();
    let dims = dimensions(&indexed);
    let size = dims.max - dims.min;

    let rows = vec![
        TelemetryRow::new(
            "Smooth blend k",
            format!("{blend_mm:.2} mm (need >= 2.5 mm)"),
        ),
        TelemetryRow::new("Internal bore r", format!("{bore_mm:.2} mm")),
        TelemetryRow::new("Measured volume", format!("{vol_mm3:.0} mm^3")),
        TelemetryRow::new(
            "Bounding box",
            format!("{:.1} x {:.1} x {:.1} mm", size.x, size.y, size.z),
        ),
        TelemetryRow::new(
            "Mesh topology",
            format!(
                "{} verts / {} tris",
                indexed.vertex_count(),
                indexed.face_count()
            ),
        ),
    ];

    let status = if !all_finite(&[blend_mm, bore_mm, vol_mm3, size.x, size.y, size.z]) {
        ChallengeStatus::Failed {
            reason: "Non-finite mesh volume or bounds".to_owned(),
        }
    } else if blend_mm < 2.5 {
        ChallengeStatus::progress(
            format!("Increase smooth-union blend >= 2.5 mm (currently {blend_mm:.2} mm)"),
            (blend_mm / 2.5).clamp(0.0, 0.45),
        )
    } else if bore_mm < 1.0 {
        ChallengeStatus::progress(
            format!("Carve an internal bore >= 1.0 mm (currently {bore_mm:.2} mm)"),
            0.60,
        )
    } else if (1200.0..=3500.0).contains(&vol_mm3) {
        ChallengeStatus::Passed {
            detail: format!(
                "Sculpted organic solid (k = {blend_mm:.1} mm, bore = {bore_mm:.1} mm, V = {vol_mm3:.0} mm^3)"
            ),
        }
    } else {
        ChallengeStatus::progress(
            format!("Volume {vol_mm3:.0} mm^3 outside [1200, 3500] mm^3 — adjust bore radius"),
            0.75,
        )
    };

    Ok(DesignLevel {
        meshes: vec![(indexed, Point3::origin(), [0.32, 0.72, 0.88], false)],
        force_arrows: Vec::new(),
        telemetry: rows,
        status,
    })
}

// ── 5.2 Articulated Tendon Finger ────────────────────────────────────────────

fn proximal_phalange() -> Solid {
    let body = Solid::ellipsoid(Vector3::new(5.0, 3.5, 14.0)).round(0.5);
    let knuckle =
        Solid::ellipsoid(Vector3::new(5.5, 4.0, 4.0)).translate(Vector3::new(0.0, 0.0, 13.0));
    let pin = Solid::capsule(1.5, 5.0)
        .rotate(UnitQuaternion::from_axis_angle(
            &Vector3::z_axis(),
            std::f64::consts::FRAC_PI_2,
        ))
        .translate(Vector3::new(0.0, 0.0, 13.0));
    body.smooth_union(knuckle, 2.5).smooth_union(pin, 1.0)
}

fn distal_phalange() -> Solid {
    let body = Solid::ellipsoid(Vector3::new(4.5, 3.0, 11.0))
        .round(0.5)
        .translate(Vector3::new(0.0, 0.0, 11.0));
    let tip = Solid::ellipsoid(Vector3::new(3.0, 2.5, 4.0)).translate(Vector3::new(0.0, 0.0, 21.0));
    let socket = Solid::ellipsoid(Vector3::new(6.4, 4.9, 4.9));
    let condyle_void = Solid::ellipsoid(Vector3::new(5.8, 4.3, 4.3));
    let pin_bore = Solid::capsule(1.8, 6.0).rotate(UnitQuaternion::from_axis_angle(
        &Vector3::z_axis(),
        std::f64::consts::FRAC_PI_2,
    ));
    body.smooth_union(tip, 3.0)
        .smooth_union(socket, 2.0)
        .smooth_subtract(condyle_void, 0.5)
        .subtract(pin_bore)
}

fn build_finger_mechanism() -> Mechanism {
    let material = Material::new("PLA", 1250.0)
        .with_youngs_modulus(3.5e9)
        .with_color([0.90, 0.85, 0.75, 1.0]);
    let flexor = TendonDef::new(
        "flexor",
        vec![
            TendonWaypoint::new("proximal", Point3::new(0.0, -3.0, 0.0)),
            TendonWaypoint::new("proximal", Point3::new(0.0, -3.0, 12.0)),
            TendonWaypoint::new("distal", Point3::new(0.0, -2.5, 2.0)),
            TendonWaypoint::new("distal", Point3::new(0.0, -2.5, 15.0)),
        ],
        0.8,
    )
    .with_stiffness(4.0)
    .with_damping(1.5);

    let proximal = Part::new("proximal", proximal_phalange(), material.clone())
        .with_tendon_channels(std::slice::from_ref(&flexor));
    let distal = Part::new("distal", distal_phalange(), material)
        .with_joint_origin(Vector3::new(0.0, 0.0, 0.0))
        .with_tendon_channels(std::slice::from_ref(&flexor));

    Mechanism::builder("finger")
        .part(proximal)
        .part(distal)
        .joint(
            JointDef::new(
                "knuckle",
                "proximal",
                "distal",
                JointKind::Revolute,
                Point3::new(0.0, 0.0, 13.0),
                Vector3::x(),
            )
            .with_range(-0.1, 2.0),
        )
        .tendon(flexor)
        .actuator(
            ActuatorDef::new("motor", "flexor", ActuatorKind::Motor, (-250.0, 250.0))
                .with_ctrl_range(-1.0, 1.0),
        )
        .build()
}

/// Build Level 5.2: print-in-place articulated tendon finger compiled into MuJoCo.
///
/// # Errors
/// Returns an error string if model compilation fails.
pub fn build_tendon_finger(params: &ParamMap) -> Result<RigidLevel, String> {
    let show_exploded = params.get("exploded", 1.0) >= 0.5;
    let mechanism = build_finger_mechanism();

    let mut static_design_meshes = Vec::new();
    if show_exploded {
        let colors = [[0.90, 0.85, 0.75], [0.80, 0.75, 0.68]];
        for (i, part) in mechanism.parts().iter().enumerate() {
            let mesh = part.solid().mesh(0.8);
            #[allow(clippy::cast_precision_loss)]
            let z_offset = (i as f64) * 32.0;
            static_design_meshes.push((mesh, Point3::new(-26.0, 0.0, z_offset), colors[i.min(1)]));
        }
    }

    let mut model = mechanism
        .to_model(1.5, 0.7)
        .map_err(|e| format!("finger mechanism build error: {e}"))?;
    // Proximal is mounted to world (exempt from parent-child auto-exclusion);
    // the revolute joint already governs knuckle kinematics and range limits,
    // so disable proximal-distal self-contact to avoid coarse-SDF socket jamming.
    model.geom_contype.fill(0);
    model.geom_conaffinity.fill(0);
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).map_err(|e| format!("finger forward error: {e}"))?;

    Ok(RigidLevel {
        model,
        data,
        tracker: RigidTracker::default(),
        extras: RigidVisualExtras {
            static_design_meshes,
            ..RigidVisualExtras::default()
        },
    })
}

/// Apply live flexor tendon control for Level 5.2 (positive pull shortens flexor -> flexion).
pub fn apply_finger_ctrl(rigid: &mut RigidLevel, params: &ParamMap) {
    if !rigid.data.ctrl.is_empty() {
        rigid.data.ctrl[0] = -params.get("tendon_pull", 0.0).clamp(-1.0, 1.0);
    }
}

/// Track peak knuckle curl angle for Level 5.2 (NaN-safe).
pub fn sample_tendon_finger(rigid: &mut RigidLevel) {
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    if !q_deg.is_finite() {
        rigid.tracker.peak_flex_deg = f64::NAN;
        rigid.tracker.saw_non_finite = true;
        return;
    }
    rigid.tracker.peak_flex_deg = max_or_nan(rigid.tracker.peak_flex_deg, q_deg.abs());
}

/// Evaluate telemetry and challenge status for Level 5.2.
#[must_use]
pub fn eval_tendon_finger(rigid: &RigidLevel) -> (Vec<TelemetryRow>, ChallengeStatus) {
    let q_deg = rigid.data.qpos.first().copied().unwrap_or(0.0).to_degrees();
    let ten_len = rigid.data.ten_length.first().copied().unwrap_or(0.0);
    let peak = rigid.tracker.peak_flex_deg;

    let rows = vec![
        TelemetryRow::new(
            "Knuckle angle",
            format!("{q_deg:+.1} deg (peak {peak:.1} deg)"),
        ),
        TelemetryRow::new("Flexor length", format!("{ten_len:.2} mm")),
        TelemetryRow::new("Time", format!("{:.2} s", rigid.data.time)),
    ];

    if !all_finite(&[q_deg, ten_len, peak]) {
        return (
            rows,
            ChallengeStatus::Failed {
                reason: "Non-finite tendon finger state".to_owned(),
            },
        );
    }

    if peak >= 30.0 {
        return (
            rows,
            ChallengeStatus::Passed {
                detail: format!(
                    "Articulated finger flexed cleanly to {peak:.1} deg via tendon channel"
                ),
            },
        );
    }

    (
        rows,
        ChallengeStatus::progress(
            format!("Knuckle curl {peak:.1} / 30.0 deg — pull flexor tendon slider"),
            (peak / 30.0).clamp(0.0, 0.95),
        ),
    )
}

// ── 5.3 Full Design -> Simulate -> Stress -> Lattice -> Print Pipeline ───────

fn build_gripper_mechanism() -> Mechanism {
    let material = Material::new("PLA", 1250.0)
        .with_youngs_modulus(3.5e9)
        .with_color([0.80, 0.85, 0.92, 1.0]);
    let palm = Part::new(
        "palm",
        Solid::cuboid(Vector3::new(12.0, 8.0, 4.0)).round(1.0),
        material.clone(),
    );
    let finger_l = Part::new("finger_l", Solid::capsule(2.5, 8.0), material.clone());
    let finger_r = Part::new("finger_r", Solid::capsule(2.5, 8.0), material);

    Mechanism::builder("gripper")
        .part(palm)
        .part(finger_l)
        .part(finger_r)
        .joint(
            JointDef::new(
                "hinge_l",
                "palm",
                "finger_l",
                JointKind::Revolute,
                Point3::new(-10.0, 8.0, 0.0),
                Vector3::x(),
            )
            .with_range(-0.2, 1.2),
        )
        .joint(
            JointDef::new(
                "hinge_r",
                "palm",
                "finger_r",
                JointKind::Revolute,
                Point3::new(10.0, 8.0, 0.0),
                Vector3::x(),
            )
            .with_range(-0.2, 1.2),
        )
        .tendon(
            TendonDef::new(
                "flexor_l",
                vec![
                    TendonWaypoint::new("palm", Point3::new(-8.0, -5.0, 0.0)),
                    TendonWaypoint::new("palm", Point3::new(-8.0, 6.0, 0.0)),
                    TendonWaypoint::new("finger_l", Point3::new(0.0, 5.0, 0.0)),
                ],
                0.8,
            )
            .with_stiffness(150.0)
            .with_damping(8.0),
        )
        .tendon(
            TendonDef::new(
                "flexor_r",
                vec![
                    TendonWaypoint::new("palm", Point3::new(8.0, -5.0, 0.0)),
                    TendonWaypoint::new("palm", Point3::new(8.0, 6.0, 0.0)),
                    TendonWaypoint::new("finger_r", Point3::new(0.0, 5.0, 0.0)),
                ],
                0.8,
            )
            .with_stiffness(150.0)
            .with_damping(8.0),
        )
        .actuator(
            ActuatorDef::new("motor_l", "flexor_l", ActuatorKind::Motor, (-30.0, 30.0))
                .with_ctrl_range(-1.0, 1.0),
        )
        .actuator(
            ActuatorDef::new("motor_r", "flexor_r", ActuatorKind::Motor, (-30.0, 30.0))
                .with_ctrl_range(-1.0, 1.0),
        )
        .build()
}

/// Build Level 5.3: interactive 5-stage capstone gripper pipeline.
///
/// # Errors
/// Returns an error string if mechanism, shell, lattice, or printability generation fails.
#[allow(clippy::too_many_lines)]
pub fn build_full_pipeline(params: &ParamMap) -> Result<DesignLevel, String> {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let stage = params.get("stage", 0.0).round().clamp(0.0, 4.0) as usize;
    let wall_mm = params.get("wall_mm", 1.2).clamp(0.6, 2.0);
    let stage_names = [
        "1. Design (CSG solids)",
        "2. Simulate (loaded gripper)",
        "3. Stress field",
        "4. Stress-graded gyroid lattice",
        "5. Printability validation",
    ];

    let mechanism = build_gripper_mechanism();
    let stl_kit = mechanism.to_stl_kit(0.9);
    let mut part_meshes: Vec<(String, IndexedMesh)> = Vec::new();
    for (name, mut mesh) in stl_kit {
        drop(repair_mesh(&mut mesh, &RepairParams::default()));
        part_meshes.push((name, mesh));
    }

    // Run 60-step loaded simulation so stages 2..5 read real MuJoCo forces.
    let model = mechanism
        .to_model(1.5, 1.2)
        .map_err(|e| format!("pipeline sim build error: {e}"))?;
    let mut data = mujoco::make_data(&model);
    let nbody = dim(model.nbody);
    for _ in 0..60 {
        for c in &mut data.ctrl {
            *c = 0.8;
        }
        for bid in 2..nbody {
            set_body_xfrc(
                &mut data,
                bid,
                Vector3::new(0.0, 0.0, -15.0),
                Vector3::new(0.0, 5.0, 0.0),
            );
        }
        step_checked(&model, &mut data).map_err(|e| format!("pipeline sim step error: {e}"))?;
    }
    forward_checked(&model, &mut data).map_err(|e| format!("pipeline forward error: {e}"))?;
    for bid in 1..nbody {
        set_body_xfrc(
            &mut data,
            bid,
            Vector3::new(0.0, 0.0, -15.0),
            Vector3::new(0.0, 5.0, 0.0),
        );
    }
    mujoco::inverse(&model, &mut data);
    mujoco::rne_post_constraint(&model, &mut data);

    if data.qpos.iter().any(|v| !v.is_finite()) || data.cfrc_ext.iter().any(|v| !v.is_finite()) {
        return Err("pipeline inverse dynamics produced non-finite state".to_owned());
    }

    let mut stress_sources: Vec<(Point3<f64>, f64)> = Vec::new();
    let mut force_arrows: Vec<(Point3<f64>, f32)> = Vec::new();
    for bid in 1..nbody {
        let f = &data.cfrc_ext[6 * bid..6 * bid + 6];
        let mag = Vector3::new(f[3], f[4], f[5]).norm();
        if !mag.is_finite() {
            return Err("pipeline external force norm was non-finite".to_owned());
        }
        let pos = body_xpos(&data, bid);
        if !all_finite(&[pos.x, pos.y, pos.z]) {
            return Err("pipeline body position was non-finite".to_owned());
        }
        if mag > 1e-6 {
            let p = Point3::new(pos.x, pos.y, pos.z);
            stress_sources.push((p, mag));
            #[allow(clippy::cast_possible_truncation)]
            force_arrows.push((p, mag as f32));
        }
    }

    // Focus lattice/shell/printability on the palm part so stage transitions stay snappy.
    let palm_part = mechanism
        .parts()
        .iter()
        .find(|p| p.name() == "palm")
        .ok_or_else(|| "missing palm part".to_owned())?;
    let palm_mesh = part_meshes
        .iter()
        .find(|(n, _)| n == "palm")
        .map(|(_, m)| m)
        .ok_or_else(|| "missing palm mesh".to_owned())?;

    let mut display_meshes: Vec<(IndexedMesh, Point3<f64>, [f32; 3], bool)> = Vec::new();
    let mut rows = vec![
        TelemetryRow::new("Active stage", stage_names[stage]),
        TelemetryRow::new("Parts", format!("{} solid parts", part_meshes.len())),
        TelemetryRow::new("Shell wall", format!("{wall_mm:.1} mm")),
    ];

    let status = match stage {
        0 | 1 => {
            let offsets = [
                Point3::origin(),
                Point3::new(-10.0, 12.0, if stage == 1 { 3.0 } else { 0.0 }),
                Point3::new(10.0, 12.0, if stage == 1 { 3.0 } else { 0.0 }),
            ];
            let color = if stage == 0 {
                [0.72, 0.80, 0.90]
            } else {
                [0.34, 0.72, 0.94]
            };
            for (i, (_, m)) in part_meshes.iter().enumerate() {
                display_meshes.push((m.clone(), offsets[i.min(2)], color, false));
            }
            rows.push(TelemetryRow::new(
                "Loaded joints",
                format!(
                    "{:+.1} / {:+.1} deg",
                    data.qpos.first().copied().unwrap_or(0.0).to_degrees(),
                    data.qpos.get(1).copied().unwrap_or(0.0).to_degrees()
                ),
            ));
            #[allow(clippy::cast_precision_loss)]
            let frac = (stage as f64 + 1.0) / 5.0;
            ChallengeStatus::progress("Advance through stages to Stage 5 (Print)", frac)
        }
        2 => {
            let offsets = [
                Point3::origin(),
                Point3::new(-10.0, 12.0, 3.0),
                Point3::new(10.0, 12.0, 3.0),
            ];
            for (i, (_, m)) in part_meshes.iter().enumerate() {
                let c = if i == 0 {
                    [0.95, 0.56, 0.20]
                } else {
                    [0.92, 0.30, 0.25]
                };
                display_meshes.push((m.clone(), offsets[i.min(2)], c, false));
            }
            rows.push(TelemetryRow::new(
                "Stress sources",
                format!("{} loaded body sites", stress_sources.len()),
            ));
            ChallengeStatus::progress("Stress mapped — advance to Stage 4 (Lattice)", 0.60)
        }
        3 | 4 => {
            let sigma = 8.0_f64;
            let inv_2s2 = 1.0 / (2.0 * sigma * sigma);
            let sources = Arc::new(stress_sources);
            let density_map = DensityMap::from_stress_field(
                move |p: Point3<f64>| {
                    sources
                        .iter()
                        .map(|(src, mag)| mag * (-(p - src).norm_squared() * inv_2s2).exp())
                        .sum()
                },
                0.20,
                0.55,
            );
            let solid = palm_part.solid().clone();
            let sdf = Arc::new(move |p: Point3<f64>| solid.evaluate(&p));
            let dims = dimensions(palm_mesh);
            let params_lat = LatticeParams::gyroid(8.0)
                .with_density_map(density_map)
                .with_shape_sdf(sdf);
            let lattice = generate_lattice(&params_lat, (dims.min, dims.max))
                .map_err(|e| format!("gyroid lattice error: {e}"))?;

            let shell = ShellBuilder::new(palm_mesh)
                .wall_thickness(wall_mm)
                .fast()
                .build()
                .map_err(|e| format!("shell build error: {e}"))?;

            rows.push(TelemetryRow::new(
                "Gyroid lattice",
                format!(
                    "{} verts / {} tris",
                    lattice.vertex_count(),
                    lattice.mesh.face_count()
                ),
            ));
            rows.push(TelemetryRow::new(
                "Outer shell",
                format!("{} verts", shell.mesh.vertex_count()),
            ));

            if stage == 3 {
                display_meshes.push((lattice.mesh, Point3::origin(), [0.22, 0.84, 0.56], false));
                display_meshes.push((
                    palm_mesh.clone(),
                    Point3::origin(),
                    [0.75, 0.80, 0.88],
                    true,
                ));
                ChallengeStatus::progress(
                    "Stress-graded gyroid generated — advance to Stage 5 (Print)",
                    0.80,
                )
            } else {
                let report = validate_for_printing(&shell.mesh, &PrinterConfig::fdm_default())
                    .map_err(|e| format!("printability check error: {e}"))?;
                let shell_vol = shell.mesh.volume();
                rows.push(TelemetryRow::new(
                    "Shell volume",
                    format!("{shell_vol:.0} mm^3"),
                ));
                rows.push(TelemetryRow::new("FDM report", report.summary()));
                display_meshes.push((lattice.mesh, Point3::origin(), [0.22, 0.84, 0.56], false));
                display_meshes.push((shell.mesh, Point3::origin(), [0.85, 0.88, 0.94], true));
                if !shell_vol.is_finite() {
                    ChallengeStatus::Failed {
                        reason: "Non-finite shell volume".to_owned(),
                    }
                } else if shell_vol > 0.0 {
                    ChallengeStatus::Passed {
                        detail: format!(
                            "End-to-end Design -> Print complete: {} (V = {shell_vol:.0} mm^3)",
                            report.summary()
                        ),
                    }
                } else {
                    ChallengeStatus::Failed {
                        reason: format!("Non-positive shell volume ({shell_vol:.3} mm^3)"),
                    }
                }
            }
        }
        _ => ChallengeStatus::progress("Unknown stage", 0.0),
    };

    Ok(DesignLevel {
        meshes: display_meshes,
        force_arrows: if stage == 2 { force_arrows } else { Vec::new() },
        telemetry: rows,
        status,
    })
}
