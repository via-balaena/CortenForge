//! Chapter 4: Soft Bodies & Coupled Impact (4.1 Soft Sphere Drop, 4.2 Compressive Block, 4.3 Coupled Impact).

use sim_autograd::Tensor;
use sim_bridge::validation::{max_or_nan, min_or_nan};
use sim_bridge::{body_id, body_xpos, forward_checked, geom_id, geom_xpos, load_xml};
use sim_coupling::StaggeredCoupling;
use sim_soft::{
    CpuNewtonSolver, HandBuiltTetMesh, MaterialField, Mesh, NewtonStep, PenaltyRigidContact,
    PenaltyRigidContactSolver, RigidPlane, SceneInitial, SdfMeshedTetMesh, SoftScene, Solver,
    SolverConfig, Tet4, Vec3, VertexId, pick_vertices_by_predicate, referenced_vertices,
};

use super::{ChallengeStatus, ParamMap, SoftPlates, SoftReplayLevel, TelemetryRow, all_finite};

// ── 4.1 Soft Sphere Drop & Settle ────────────────────────────────────────────

/// Build Level 4.1: Neo-Hookean silicone sphere dropping onto a rigid plane.
///
/// # Errors
/// Returns an error string if meshing or FEM solving fails.
pub fn build_soft_sphere_drop(params: &ParamMap) -> Result<SoftReplayLevel, String> {
    let mu = params.get("mu_kpa", 23.0).clamp(12.0, 90.0) * 1.0e3;
    let lambda = 4.0 * mu; // nu = 0.40 nearly incompressible silicone
    let radius = 0.010_f64;
    let cell_size = 0.0045_f64;
    let release_height = 0.028_f64;
    let dt = 0.002_f64;
    let n_steps = 160_usize;

    let field = MaterialField::uniform(mu, lambda);
    let (mesh, bc, initial, contact) =
        SoftScene::dropping_sphere(radius, cell_size, release_height, field)
            .map_err(|e| format!("soft sphere meshing error: {e:?}"))?;

    let n_tets = mesh.n_tets();
    let n_vertices = mesh.n_vertices();
    let referenced = referenced_vertices(&mesh);
    let rest_positions: Vec<Vec3> = mesh.positions().to_vec();
    let boundary_faces: Vec<[VertexId; 3]> = mesh.boundary_faces().to_vec();
    let n_dof = 3 * n_vertices;

    let mut cfg = SolverConfig::skeleton();
    cfg.dt = dt;
    cfg.gravity_z = -9.81;
    cfg.max_newton_iter = 25;

    let solver: PenaltyRigidContactSolver<SdfMeshedTetMesh> =
        CpuNewtonSolver::new(Tet4, mesh, contact, cfg, bc);

    let SceneInitial { x_prev, v_prev } = initial;
    let mut x_state = x_prev.as_slice().to_vec();
    let mut v_state = v_prev.as_slice().to_vec();
    let theta = Tensor::from_slice(&[], &[0]);

    let initial_com_z = mean_referenced_z(&x_state, &referenced);
    let mut frames = Vec::with_capacity(n_steps + 1);
    frames.push(x_state.clone());
    let mut min_com_z = initial_com_z;
    let mut all_ok = initial_com_z.is_finite();

    for _ in 0..n_steps {
        let x_in = Tensor::from_slice(&x_state, &[n_dof]);
        let v_in = Tensor::from_slice(&v_state, &[n_dof]);
        let step: NewtonStep<_> = solver.replay_step(&x_in, &v_in, &theta, dt);
        if step.x_final.iter().any(|v| !v.is_finite()) {
            all_ok = false;
            break;
        }
        let v_new: Vec<f64> = step
            .x_final
            .iter()
            .zip(x_state.iter())
            .map(|(xf, xp)| (xf - xp) / dt)
            .collect();
        x_state = step.x_final;
        v_state = v_new;
        let com_z = mean_referenced_z(&x_state, &referenced);
        min_com_z = min_or_nan(min_com_z, com_z);
        frames.push(x_state.clone());
    }

    let final_com_z = mean_referenced_z(&x_state, &referenced);
    let descent_mm = (initial_com_z - final_com_z) * 1000.0;
    let rows = vec![
        TelemetryRow::new(
            "Silicone mu / lambda",
            format!("{:.0} / {:.0} kPa", mu * 1e-3, lambda * 1e-3),
        ),
        TelemetryRow::new("Mesh", format!("{n_tets} tets, {n_vertices} verts")),
        TelemetryRow::new("Initial COM z", format!("{:.2} mm", initial_com_z * 1000.0)),
        TelemetryRow::new("Settled COM z", format!("{:.2} mm", final_com_z * 1000.0)),
        TelemetryRow::new("COM descent", format!("{descent_mm:.2} mm")),
    ];

    let status = if !all_ok || !all_finite(&[initial_com_z, final_com_z, min_com_z, descent_mm]) {
        ChallengeStatus::Failed {
            reason: "Non-finite soft-body FEM state".to_owned(),
        }
    } else if final_com_z < initial_com_z - 0.008 && final_com_z > 0.004 && final_com_z < 0.016 {
        ChallengeStatus::Passed {
            detail: format!(
                "Soft sphere settled from {:.1} mm to {:.1} mm COM ({} frames)",
                initial_com_z * 1000.0,
                final_com_z * 1000.0,
                frames.len()
            ),
        }
    } else {
        ChallengeStatus::progress(
            format!("Final COM z = {:.2} mm", final_com_z * 1000.0),
            0.65,
        )
    };

    Ok(SoftReplayLevel {
        rest_positions,
        boundary_faces,
        frames,
        frame_dt: dt * 10.0, // 10x slow-motion for visual clarity
        render_scale: 100.0, // 1 cm radius -> 1 m in Bevy
        striker_frames: None,
        plates: Some(SoftPlates {
            center_xy: [0.0, 0.0],
            bottom_z: 0.0,
            top_z_frames: None,
            half_extent: 0.035,
        }),
        telemetry: rows,
        status,
    })
}

fn mean_referenced_z(x: &[f64], referenced: &[VertexId]) -> f64 {
    if referenced.is_empty() {
        return f64::NAN;
    }
    let mut sum = 0.0_f64;
    for &v in referenced {
        let Some(&z) = x.get(3 * (v as usize) + 2) else {
            return f64::NAN;
        };
        if !z.is_finite() {
            return f64::NAN;
        }
        sum += z;
    }
    #[allow(clippy::cast_precision_loss)]
    let count = referenced.len() as f64;
    sum / count
}

// ── 4.2 Compressive Block & Analytic Bounds ──────────────────────────────────

/// Build Level 4.2: Neo-Hookean silicone cube compressed between rigid plates.
///
/// # Errors
/// Returns an error string if FEM setup fails.
#[allow(clippy::too_many_lines)]
pub fn build_compressive_block(params: &ParamMap) -> Result<SoftReplayLevel, String> {
    let strain_target = params.get("strain_pct", 6.0).clamp(2.0, 16.0) / 100.0;
    let mu = params.get("mu_kpa", 23.0).clamp(15.0, 80.0) * 1.0e3;
    let lambda = 4.0 * mu;

    let edge_len = 0.010_f64;
    let n_per_edge = 4_usize;
    #[allow(clippy::cast_precision_loss)]
    let cell_size = edge_len / (n_per_edge as f64);
    let kappa = 1.0e5_f64;
    let d_hat = 1.0e-4_f64;
    let field = MaterialField::uniform(mu, lambda);

    // Solve across 8 smooth ramp stages so Bevy replays a visible squish.
    let ramp_steps = 8_usize;
    let mut frames: Vec<Vec<f64>> = Vec::with_capacity(ramp_steps + 1);
    let mut top_z_frames: Vec<f64> = Vec::with_capacity(ramp_steps + 1);
    let mut rest_positions = Vec::new();
    let mut boundary_faces = Vec::new();
    let mut final_f_r = f64::NAN;
    let mut final_eps = f64::NAN;
    let mut all_ok = true;

    for s in 0..=ramp_steps {
        #[allow(clippy::cast_precision_loss)]
        let frac = (s as f64) / (ramp_steps as f64);
        let disp = edge_len * strain_target * frac;

        let (mesh, bc, initial, _default_contact) =
            SoftScene::compressive_block_on_plane(edge_len, cell_size, disp, &field);
        if s == 0 {
            rest_positions = mesh.positions().to_vec();
            boundary_faces = mesh.boundary_faces().to_vec();
            frames.push(initial.x_prev.as_slice().to_vec());
            top_z_frames.push(edge_len - disp);
            continue;
        }

        let band_tol = 0.5 * cell_size;
        let top_verts: Vec<VertexId> =
            pick_vertices_by_predicate(&mesh, |p| (p.z - edge_len).abs() < band_tol);

        let plane = RigidPlane::new(Vec3::new(0.0, 0.0, -1.0), disp - edge_len);
        let contact = PenaltyRigidContact::with_params(vec![plane], kappa, d_hat);
        let mut cfg = SolverConfig::skeleton();
        cfg.dt = 1.0e3; // quasi-static
        cfg.max_newton_iter = 30;

        let solver: PenaltyRigidContactSolver<HandBuiltTetMesh> =
            CpuNewtonSolver::new(Tet4, mesh, contact, cfg, bc);
        let empty_theta: [f64; 0] = [];
        let theta = Tensor::from_slice(&empty_theta, &[0]);
        let step: NewtonStep<_> =
            solver.replay_step(&initial.x_prev, &initial.v_prev, &theta, cfg.dt);

        if step.x_final.iter().any(|v| !v.is_finite()) {
            all_ok = false;
            break;
        }

        if s == ramp_steps {
            let mut z_sum = 0.0_f64;
            let mut f_r = 0.0_f64;
            for &v in &top_verts {
                let z = step.x_final[3 * (v as usize) + 2];
                z_sum += z;
                let sd = edge_len - disp - z;
                if sd < d_hat {
                    f_r += kappa * (d_hat - sd);
                }
            }
            #[allow(clippy::cast_precision_loss)]
            let z_mean = z_sum / (top_verts.len().max(1) as f64);
            final_eps = 1.0 - (z_mean / edge_len);
            final_f_r = f_r;
        }
        frames.push(step.x_final);
        top_z_frames.push(edge_len - disp);
    }

    // Linearized uniaxial stress (E) and uniaxial strain (M) analytic bounds.
    let e_young = mu * (3.0 * lambda + 2.0 * mu) / (lambda + mu);
    let m_constrained = lambda + 2.0 * mu;
    let area = edge_len * edge_len;
    let f_low = e_young * area * final_eps;
    let f_high = m_constrained * area * final_eps;

    let rows = vec![
        TelemetryRow::new(
            "Measured strain eps",
            format!(
                "{:.2}% (target {:.1}%)",
                final_eps * 100.0,
                strain_target * 100.0
            ),
        ),
        TelemetryRow::new("FEM reaction F_R", format!("{final_f_r:.3} N")),
        TelemetryRow::new(
            "Uniaxial stress bound",
            format!("{f_low:.3} N (free sides)"),
        ),
        TelemetryRow::new("Uniaxial strain bound", format!("{f_high:.3} N (confined)")),
    ];

    let status = if !all_ok || !all_finite(&[final_eps, final_f_r, f_low, f_high]) {
        ChallengeStatus::Failed {
            reason: "Non-finite compressive-block solve".to_owned(),
        }
    } else if final_eps < 0.10 {
        ChallengeStatus::progress(
            format!(
                "Increase compression until measured strain >= 10% (currently {:.1}%)",
                final_eps * 100.0
            ),
            (final_eps / 0.10).clamp(0.0, 0.85),
        )
    } else if final_f_r >= f_low && final_f_r <= f_high && final_f_r > 0.0 {
        ChallengeStatus::Passed {
            detail: format!(
                "At {:.1}% strain, F_R = {final_f_r:.3} N sits cleanly inside analytic bounds [{f_low:.3}, {f_high:.3}] N",
                final_eps * 100.0
            ),
        }
    } else {
        ChallengeStatus::progress(
            format!("F_R = {final_f_r:.3} N vs bounds [{f_low:.3}, {f_high:.3}] N"),
            0.55,
        )
    };

    Ok(SoftReplayLevel {
        rest_positions,
        boundary_faces,
        frames,
        frame_dt: 0.22,
        render_scale: 100.0, // 1 cm cube -> 1 m in Bevy
        striker_frames: None,
        plates: Some(SoftPlates {
            center_xy: [0.5 * edge_len, 0.5 * edge_len],
            bottom_z: 0.0,
            top_z_frames: Some(top_z_frames),
            half_extent: 0.008,
        }),
        telemetry: rows,
        status,
    })
}

// ── 4.3 Two-Way Coupled Rigid–Soft Impact ────────────────────────────────────

/// Build Level 4.3: dynamic articulated MuJoCo hammer arm rebounding off a soft buffer.
///
/// # Errors
/// Returns an error string if the rigid model fails to load.
#[allow(clippy::too_many_lines)]
pub fn build_coupled_impact(params: &ParamMap) -> Result<SoftReplayLevel, String> {
    let mu = params.get("buffer_mu_kpa", 110.0).clamp(12.0, 140.0) * 1.0e3;
    let init_qvel = params.get("strike_vel", 8.0).clamp(3.0, 10.0);

    let n_per_edge = 4_usize;
    let edge = 0.10_f64;
    let dt = 0.002_f64;
    let kappa = 3.0e4_f64;
    let d_hat = 5.0e-3_f64;
    let fist_r = 0.04_f64;
    let arm_l = 0.15_f64;
    let pivot_x = -0.06_f64;
    let pivot_z = 0.19_f64;
    let n_steps = 110_usize;

    let mjcf = format!(
        r#"<mujoco>
  <option gravity="0 0 -9.81" timestep="{dt}"/>
  <worldbody>
    <body name="arm" pos="{pivot_x} 0.05 {pivot_z}">
      <joint name="shoulder" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 {arm_l} 0 0" size="0.012" mass="0.05"/>
      <geom name="fist" type="sphere" pos="{arm_l} 0 0" size="{fist_r}" mass="0.5"/>
    </body>
  </worldbody>
</mujoco>"#
    );

    let model = load_xml(&mjcf).map_err(|e| format!("coupled striker MJCF error: {e}"))?;
    let arm_bid = body_id(&model, "arm").ok_or_else(|| "missing arm body".to_owned())?;
    let fist_gid = geom_id(&model, "fist").ok_or_else(|| "missing fist geom".to_owned())?;
    let mut data = mujoco::make_data(&model);
    if !data.qvel.is_empty() {
        data.qvel[0] = init_qvel;
    }
    forward_checked(&model, &mut data).map_err(|e| format!("coupled forward error: {e}"))?;

    let mut coupling: StaggeredCoupling = StaggeredCoupling::new(
        model, data, arm_bid, 0.0, n_per_edge, edge, mu, dt, kappa, d_hat, 0.0,
    )
    .with_sphere_collider(fist_r)
    .with_contact_geom(fist_gid);

    let to_vec3 = |flat: &[f64]| -> Vec<Vec3> {
        flat.as_chunks::<3>()
            .0
            .iter()
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect()
    };
    let rest_positions = to_vec3(coupling.soft_positions());
    let boundary_faces = coupling.soft_boundary_faces();

    let pt = |p: Vec3| [p.x, p.y, p.z];
    let mut frames = Vec::with_capacity(n_steps + 1);
    let mut striker_frames = Vec::with_capacity(n_steps + 1);
    frames.push(coupling.soft_positions().to_vec());
    striker_frames.push((
        pt(body_xpos(coupling.data(), arm_bid)),
        pt(geom_xpos(coupling.data(), fist_gid)),
        fist_r,
    ));

    let mut peak_force = 0.0_f64;
    let mut min_qvel = init_qvel;
    let mut max_indent = 0.0_f64;
    let mut all_ok = true;

    for _ in 0..n_steps {
        let step = coupling.step_articulated();
        let fz = step.force_on_soft.z.abs();
        let qv = coupling.data().qvel.first().copied().unwrap_or(f64::NAN);
        let pos_slice = coupling.soft_positions();
        if !all_finite(&[fz, qv]) || pos_slice.iter().any(|v| !v.is_finite()) {
            all_ok = false;
            peak_force = f64::NAN;
            min_qvel = f64::NAN;
            break;
        }
        peak_force = max_or_nan(peak_force, fz);
        min_qvel = min_or_nan(min_qvel, qv);
        let indent = to_vec3(pos_slice)
            .iter()
            .zip(&rest_positions)
            .map(|(p, r)| r.z - p.z)
            .fold(0.0_f64, max_or_nan);
        max_indent = max_or_nan(max_indent, indent);

        frames.push(pos_slice.to_vec());
        striker_frames.push((
            pt(body_xpos(coupling.data(), arm_bid)),
            pt(geom_xpos(coupling.data(), fist_gid)),
            fist_r,
        ));
    }

    let indent_pct = (max_indent / edge) * 100.0;
    let rows = vec![
        TelemetryRow::new("Buffer shear mu", format!("{:.0} kPa", mu * 1e-3)),
        TelemetryRow::new(
            "Initial / min qvel",
            format!("{init_qvel:+.1} / {min_qvel:+.2} rad/s"),
        ),
        TelemetryRow::new(
            "Peak contact force",
            format!("{peak_force:.1} N (limit < 75 N)"),
        ),
        TelemetryRow::new("Max buffer indent", format!("{indent_pct:.1}%")),
    ];

    let status = if !all_ok || !all_finite(&[peak_force, min_qvel, max_indent, indent_pct]) {
        ChallengeStatus::Failed {
            reason: "Non-finite two-way coupled impact state".to_owned(),
        }
    } else if min_qvel < 0.0 && peak_force > 5.0 && peak_force < 75.0 {
        ChallengeStatus::Passed {
            detail: format!(
                "Arm rebounded (min qvel = {min_qvel:+.2} rad/s) with peak force {peak_force:.1} N < 75 N"
            ),
        }
    } else if peak_force >= 75.0 {
        ChallengeStatus::progress(
            format!(
                "Peak force {peak_force:.1} N >= 75 N — soften buffer mu or lower strike speed"
            ),
            (75.0 / peak_force).clamp(0.1, 0.85),
        )
    } else {
        ChallengeStatus::progress(
            format!("Arm has not rebounded yet (min qvel {min_qvel:+.2} rad/s)"),
            0.40,
        )
    };

    Ok(SoftReplayLevel {
        rest_positions,
        boundary_faces,
        frames,
        frame_dt: 0.020, // smooth 10x slow-mo replay
        render_scale: 10.0,
        striker_frames: Some(striker_frames),
        plates: None,
        telemetry: rows,
        status,
    })
}
