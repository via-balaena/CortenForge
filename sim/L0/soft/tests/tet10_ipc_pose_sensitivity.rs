//! Tet10 + `IpcRigidContact` rigid-pose sensitivity gates.
//!
//! On a `Tet10Mesh`, `IpcRigidContact::active_pairs` emits `ContactPair::Face`
//! pairs (the surface-integrated P2 face barrier). Calling
//! `CpuNewtonSolver::equilibrium_pose_sensitivity` or `trajectory_step_vjp_twist`
//! routes through `IpcRigidContact::pose_residual_derivative` on those face pairs.
//!
//! These tests verify both forward (`equilibrium_pose_sensitivity`) and reverse
//! (`trajectory_step_vjp_twist`) pose sensitivities match central finite
//! differences of full nonlinear re-solves for:
//! 1. A Tet10 block pressed into a rigid plane (translation + rotation twist).
//! 2. A Tet10 block pressed into a curved rigid sphere (translation + rotation twist).

#![allow(
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss
)]

use nalgebra::Rotation3;
use sim_autograd::{Tape, Tensor};
use sim_soft::element::Tet10;
use sim_soft::sdf_bridge::{SphereSdf, TranslatedSdf};
use sim_soft::{
    ActivePairsFor, BoundaryConditions, CpuNewtonSolver, HandBuiltTetMesh, IpcRigidContact,
    LoadAxis, MaterialField, Mesh, RigidPlane, RigidTwist, Solver, SolverConfig, Tet10Mesh, Vec3,
    VertexId,
};

const EDGE: f64 = 0.1;
const MU: f64 = 3.0e4;
const LAMBDA: f64 = 1.2e5;
const DT: f64 = 1.0e-2;
const KAPPA: f64 = 5.0e4;
const D_HAT: f64 = 1.5e-2;

fn make_tet10_block() -> (Tet10Mesh, Vec<f64>, BoundaryConditions) {
    let cube = HandBuiltTetMesh::uniform_block(2, EDGE, &MaterialField::uniform(MU, LAMBDA));
    let corners = cube.positions().to_vec();
    let n_corners = corners.len();
    // Pin top face; press bottom face downward into the rigid primitive below z = 0.
    let pinned: Vec<VertexId> = (0..n_corners as VertexId)
        .filter(|&v| (corners[v as usize].z - EDGE).abs() < 1e-9)
        .collect();
    let loaded: Vec<(VertexId, LoadAxis)> = (0..n_corners as VertexId)
        .filter(|&v| corners[v as usize].z.abs() < 1e-9)
        .map(|v| (v, LoadAxis::AxisZ))
        .collect();
    let mesh = Tet10Mesh::from_tet4(&cube);
    let mut x_rest = vec![0.0_f64; 3 * mesh.n_vertices()];
    for (v, pt) in mesh.positions().iter().enumerate() {
        x_rest[3 * v] = pt.x;
        x_rest[3 * v + 1] = pt.y;
        x_rest[3 * v + 2] = pt.z;
    }
    let bc = BoundaryConditions {
        pinned_vertices: pinned,
        roller_vertices: Vec::new(),
        loaded_vertices: loaded,
    };
    (mesh, x_rest, bc)
}

const fn solver_config() -> SolverConfig {
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = DT;
    cfg.tol = 1.0e-10;
    cfg.max_newton_iter = 80;
    cfg.max_line_search_backtracks = 40;
    cfg
}

fn rel_l2(a: &[f64], b: &[f64]) -> f64 {
    let num: f64 = a
        .iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt();
    let den: f64 = b.iter().map(|y| y * y).sum::<f64>().sqrt();
    num / den.max(1e-30)
}

/// Tet10 block pressed into an IPC rigid plane: both translation and rotation twists
/// match re-solve central FD on forward `equilibrium_pose_sensitivity` AND reverse
/// `trajectory_step_vjp_twist`.
#[test]
fn tet10_ipc_plane_pose_sensitivity_matches_fd() {
    let (mesh, x_rest, bc) = make_tet10_block();
    let nd = x_rest.len();
    let zeros = vec![0.0_f64; nd];
    let theta = [-15.0_f64]; // push bottom face gently toward z = -0.005 plane
    let normal0 = Vec3::new(0.0, 0.0, 1.0);
    let offset0 = -0.005;

    let build_plane_solver = |angle: f64, twist: RigidTwist| {
        let r = Rotation3::from_scaled_axis(angle * twist.angular);
        let n = r * normal0;
        let offset = offset0 + n.dot(&(angle * twist.linear));
        let contact = IpcRigidContact::with_params([RigidPlane::new(n, offset)], KAPPA, D_HAT);
        CpuNewtonSolver::new(Tet10, mesh.clone(), contact, solver_config(), bc.clone())
    };

    let solve_at = |angle: f64, twist: RigidTwist| -> Vec<f64> {
        build_plane_solver(angle, twist)
            .replay_step(
                &Tensor::from_slice(&x_rest, &[nd]),
                &Tensor::from_slice(&zeros, &[nd]),
                &Tensor::from_slice(&theta, &[1]),
                DT,
            )
            .x_final
    };

    let twist_lin = RigidTwist::translation(Vec3::new(0.0, 0.0, 1.0));
    let twist_rot = RigidTwist {
        angular: Vec3::new(0.7, -0.5, 0.0),
        linear: Vec3::new(0.0, 0.0, 0.2),
    };
    let solver0 = build_plane_solver(0.0, twist_lin);
    let x_final = solve_at(0.0, twist_lin);

    // Confirm at least one face pair is actually active (non-vacuity).
    let pos_final: Vec<Vec3> = x_final
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| Vec3::new(c[0], c[1], c[2]))
        .collect();
    let contact0 = IpcRigidContact::with_params([RigidPlane::new(normal0, offset0)], KAPPA, D_HAT);
    let active = contact0.active_pairs(&mesh, &pos_final);
    assert!(
        !active.is_empty(),
        "Tet10 IPC plane fixture must have active ContactPair::Face pairs"
    );

    let eps = 1.0e-7;
    for (label, twist) in [("translation", twist_lin), ("twist", twist_rot)] {
        let an = solver0.equilibrium_pose_sensitivity(&x_final, None, DT, twist);
        let xp = solve_at(eps, twist);
        let xm = solve_at(-eps, twist);
        let fd: Vec<f64> = xp
            .iter()
            .zip(&xm)
            .map(|(a, b)| (a - b) / (2.0 * eps))
            .collect();
        assert!(
            an.iter().all(|v| v.is_finite()) && fd.iter().all(|v| v.is_finite()),
            "Tet10 IPC plane {label} pose sensitivity must be finite"
        );
        let mag = fd.iter().map(|y| y * y).sum::<f64>().sqrt();
        let err = rel_l2(&an, &fd);
        assert!(mag > 1e-6, "Tet10 IPC plane {label} FD too small: {mag:e}");
        assert!(
            err < 1e-5,
            "Tet10 IPC plane {label} forward pose sensitivity rel err = {err:e}"
        );
    }

    // Reverse mode (`trajectory_step_vjp_twist`) matches forward sum `Σ ∂x*/∂twist_k`.
    let twists = [twist_lin, twist_rot];
    let vjp = solver0.trajectory_step_vjp_twist(&x_final, DT, 0, &twists);
    let mut tape = Tape::new();
    let xp_v = tape.param_tensor(Tensor::from_slice(&x_rest, &[nd]));
    let vp_v = tape.param_tensor(Tensor::from_slice(&zeros, &[nd]));
    let mu_v = tape.param_tensor(Tensor::from_slice(&[MU], &[1]));
    let pose_v = tape.param_tensor(Tensor::from_slice(&[0.0, 0.0], &[2]));
    let x_var = tape.push_custom(
        &[xp_v, vp_v, mu_v, pose_v],
        Tensor::from_slice(&x_final, &[nd]),
        Box::new(vjp),
    );
    tape.backward(x_var);
    let g_pose = tape.grad_tensor(pose_v).as_slice();
    for (k, &tw) in twists.iter().enumerate() {
        let fwd_sum: f64 = solver0
            .equilibrium_pose_sensitivity(&x_final, None, DT, tw)
            .iter()
            .sum();
        assert!(
            g_pose[k].is_finite() && fwd_sum.is_finite(),
            "reverse/forward pose scalar gradient must be finite"
        );
        let rel = (g_pose[k] - fwd_sum).abs() / fwd_sum.abs().max(1e-30);
        assert!(
            rel < 1e-10,
            "Tet10 IPC reverse twist[{k}] must match forward dual: rev={}, fwd={}, rel={rel:e}",
            g_pose[k],
            fwd_sum
        );
    }
}

/// Tet10 block pressed into a curved IPC sphere: translation and rotation twists
/// match re-solve central FD end-to-end (exercises curved `b'·∇²sd` + `−H·u` on
/// `ContactPair::Face`).
#[test]
fn tet10_ipc_sphere_pose_sensitivity_matches_fd() {
    let (mesh, x_rest, bc) = make_tet10_block();
    let nd = x_rest.len();
    let zeros = vec![0.0_f64; nd];
    let theta = [-15.0_f64];
    let radius = 0.08;
    // Sphere slightly off-center beneath the block so its normal and curvature vary across faces.
    let centre0 = Vec3::new(0.045, 0.055, -radius - 0.004);

    let build_sphere_solver = |centre: Vec3| {
        let sdf = TranslatedSdf {
            inner: SphereSdf { radius },
            offset: centre,
        };
        let contact = IpcRigidContact::with_params([sdf], KAPPA, D_HAT);
        CpuNewtonSolver::new(Tet10, mesh.clone(), contact, solver_config(), bc.clone())
    };
    let solve_at = |centre: Vec3| -> Vec<f64> {
        build_sphere_solver(centre)
            .replay_step(
                &Tensor::from_slice(&x_rest, &[nd]),
                &Tensor::from_slice(&zeros, &[nd]),
                &Tensor::from_slice(&theta, &[1]),
                DT,
            )
            .x_final
    };

    let solver0 = build_sphere_solver(centre0);
    let x_final = solve_at(centre0);
    let twist = RigidTwist {
        angular: Vec3::new(0.5, -0.4, 0.2),
        linear: Vec3::new(-0.15, 0.25, 0.8),
    };
    let an = solver0.equilibrium_pose_sensitivity(&x_final, None, DT, twist);
    let eps = 1.0e-7;
    let rot = |angle: f64| Rotation3::from_scaled_axis(angle * twist.angular);
    let xp = solve_at(rot(eps) * centre0 + eps * twist.linear);
    let xm = solve_at(rot(-eps) * centre0 - eps * twist.linear);
    let fd: Vec<f64> = xp
        .iter()
        .zip(&xm)
        .map(|(a, b)| (a - b) / (2.0 * eps))
        .collect();
    assert!(
        an.iter().all(|v| v.is_finite()) && fd.iter().all(|v| v.is_finite()),
        "Tet10 IPC sphere pose sensitivity must be finite"
    );
    let mag = fd.iter().map(|y| y * y).sum::<f64>().sqrt();
    let err = rel_l2(&an, &fd);
    assert!(mag > 1e-6, "Tet10 IPC sphere FD too small: {mag:e}");
    assert!(
        err < 1e-5,
        "Tet10 IPC sphere pose sensitivity must match FD: rel err = {err:e}"
    );
}
