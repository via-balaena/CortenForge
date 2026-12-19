//! Friction differentiability gates:
//! - `equilibrium_material_sensitivity` (`∂x*/∂μ`) under active friction matches a
//!   re-solve central FD (Woodbury `∂λⁿ/∂x` correction).
//! - `equilibrium_state_sensitivity` (`∂x*/∂x_prev`, `∂x*/∂v_prev`) under active
//!   friction matches a re-solve central FD (Woodbury tangent + `+∇²D·dx_prev` RHS).
//! - `ReducedNewtonSolver::adjoint` (`load_gradient`, `material_gradient`) under active
//!   friction matches a re-solve central FD of `ReducedNewtonSolver::step` (projected
//!   asymmetric tangent `(ΦᵀAΦ)ᵀ` solved via LU).

#![allow(
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss
)]

use sim_autograd::Tensor;
use sim_soft::{
    BoundaryConditions, CpuNewtonSolver, HandBuiltTetMesh, LoadAxis, MaterialField, Mesh,
    PenaltyRigidContact, RigidPlane, Solver, SolverConfig, Tet4, Vec3, pick_vertices_by_predicate,
};

const EDGE: f64 = 0.1;
const DT: f64 = 1.0e-3;
const KAPPA: f64 = 5.0e3;
const GRAV_UP: f64 = 10.0;
const MU0: f64 = 3.0e4; // NeoHookean μ (shear modulus) — NOT the friction coefficient
const LAMBDA0: f64 = 1.2e5;
const FRIC_MU: f64 = 3.0;
const FX_TOTAL: f64 = 40.0;

fn block(mu: f64, lambda: f64) -> HandBuiltTetMesh {
    HandBuiltTetMesh::uniform_block(4, EDGE, &MaterialField::uniform(mu, lambda))
}

fn n() -> usize {
    block(MU0, LAMBDA0).n_vertices()
}

/// Flattened rest positions = the step-start `xᵗ` (= `x_prev`).
fn x_rest() -> Vec<f64> {
    let mesh = block(MU0, LAMBDA0);
    let mut x = vec![0.0_f64; 3 * mesh.n_vertices()];
    for (i, p) in mesh.positions().iter().enumerate() {
        x[3 * i] = p.x;
        x[3 * i + 1] = p.y;
        x[3 * i + 2] = p.z;
    }
    x
}

fn top_vertices() -> Vec<usize> {
    let mesh = block(MU0, LAMBDA0);
    let rest = mesh.positions();
    (0..mesh.n_vertices())
        .filter(|&i| (rest[i].z - EDGE).abs() < 1e-9)
        .collect()
}

fn theta() -> Vec<f64> {
    let top = top_vertices();
    let fx = FX_TOTAL / top.len() as f64;
    let mut th = vec![0.0_f64; 3 * top.len()];
    for k in 0..top.len() {
        th[3 * k] = fx;
    }
    th
}

fn build(mu: f64, lambda: f64) -> CpuNewtonSolver<Tet4, HandBuiltTetMesh, PenaltyRigidContact> {
    let mesh = block(mu, lambda);
    let pinned = pick_vertices_by_predicate(&mesh, |p| p.z.abs() < 1e-9);
    let top = top_vertices();
    let plane = RigidPlane::new(Vec3::new(0.0, 0.0, -1.0), -EDGE);
    let contact = PenaltyRigidContact::with_params([plane], KAPPA, 5.0e-3);
    let loaded: Vec<(u32, LoadAxis)> = top
        .iter()
        .map(|&i| (i as u32, LoadAxis::FullVector))
        .collect();
    let bc = BoundaryConditions::new(pinned, loaded);
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = DT;
    cfg.gravity_z = GRAV_UP;
    cfg.friction_mu = FRIC_MU;
    cfg.friction_eps_v = 0.1;
    cfg.max_newton_iter = 80;
    cfg.max_line_search_backtracks = 60;
    CpuNewtonSolver::new(Tet4, mesh, contact, cfg, bc)
}

/// `x_final` of one forward friction step at material `(mu, lambda)`.
fn solve(mu: f64, lambda: f64) -> Vec<f64> {
    let nd = 3 * n();
    let top = top_vertices();
    build(mu, lambda)
        .replay_step(
            &Tensor::from_slice(&x_rest(), &[nd]),
            &Tensor::from_slice(&vec![0.0_f64; nd], &[nd]),
            &Tensor::from_slice(&theta(), &[3 * top.len()]),
            DT,
        )
        .x_final
}

fn rel(a: &[f64], b: &[f64]) -> f64 {
    let num: f64 = a
        .iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt();
    let den: f64 = b.iter().map(|y| y * y).sum::<f64>().sqrt();
    num / den.max(1e-30)
}

/// `∂x*/∂μ` with friction active is MACHINE-EXACT against a friction re-solve FD — the
/// Woodbury `∂λⁿ/∂x` correction closes the frozen-lag gap S0 measured (~2e-3 → FD floor).
#[test]
fn material_sensitivity_with_friction_matches_resolve_fd() {
    let solver = build(MU0, LAMBDA0);
    let x_final = solve(MU0, LAMBDA0);
    let x_prev = x_rest();

    // Friction-exact forward sensitivity (Some(x_prev) ⇒ the Woodbury adjoint). The
    // frozen-lag-only adjoint (`None` under friction) is the guarded reverse-mode path; S0
    // already pinned it at a systematic ~2e-3, so the gate just asserts machine-exactness.
    let analytic = solver.equilibrium_material_sensitivity(&x_final, Some(&x_prev), DT, 0);

    let de = MU0 * 1.0e-5;
    let fd: Vec<f64> = solve(MU0 + de, LAMBDA0)
        .iter()
        .zip(&solve(MU0 - de, LAMBDA0))
        .map(|(a, b)| (a - b) / (2.0 * de))
        .collect();
    let mag = fd.iter().map(|y| y * y).sum::<f64>().sqrt();

    let rel_exact = rel(&analytic, &fd);
    eprintln!("PR2 friction ∂x*/∂μ: ‖fd‖={mag:.3e}  Woodbury-exact rel={rel_exact:.3e}");
    assert!(mag > 1e-9, "sensitivity implausibly small");
    assert!(
        rel_exact < 1e-6,
        "friction-exact ∂x*/∂μ must match re-solve FD: {rel_exact:e}"
    );
}

/// `equilibrium_state_sensitivity(Some(x_prev))` under active friction includes
/// friction's `x_prev` RHS term (`+∇²D·dx_prev`) and matches a re-solve central FD
/// for both `dx_prev` and `dv_prev`.
#[test]
fn state_sensitivity_with_friction_matches_resolve_fd() {
    let solver = build(MU0, LAMBDA0);
    let nd = 3 * n();
    let top = top_vertices();
    let th = theta();
    let x_prev = x_rest();
    let v_prev = vec![0.0_f64; nd];
    let solve_state = |xp: &[f64], vp: &[f64]| -> Vec<f64> {
        solver
            .replay_step(
                &Tensor::from_slice(xp, &[nd]),
                &Tensor::from_slice(vp, &[nd]),
                &Tensor::from_slice(&th, &[3 * top.len()]),
                DT,
            )
            .x_final
    };
    let x_final = solve_state(&x_prev, &v_prev);

    // Perturb the top (contacting) vertices tangentially in `x_prev` so friction's
    // `∂(∇D)/∂x_prev = −∇²D` term is exercised strongly.
    let mut dx_prev = vec![0.0_f64; nd];
    for (k, &v) in top.iter().enumerate() {
        dx_prev[3 * v] = 1.0 + 0.1 * ((k % 3) as f64);
        dx_prev[3 * v + 1] = -0.3 + 0.05 * ((k % 4) as f64);
    }
    let zeros = vec![0.0_f64; nd];

    let an_x = solver.equilibrium_state_sensitivity(&x_final, Some(&x_prev), DT, &dx_prev, &zeros);
    let eps_x = 1.0e-7;
    let xp_plus: Vec<f64> = x_prev
        .iter()
        .zip(&dx_prev)
        .map(|(a, d)| a + eps_x * d)
        .collect();
    let xp_minus: Vec<f64> = x_prev
        .iter()
        .zip(&dx_prev)
        .map(|(a, d)| a - eps_x * d)
        .collect();
    let fd_x: Vec<f64> = solve_state(&xp_plus, &v_prev)
        .iter()
        .zip(&solve_state(&xp_minus, &v_prev))
        .map(|(a, b)| (a - b) / (2.0 * eps_x))
        .collect();
    assert!(
        an_x.iter().all(|v| v.is_finite()) && fd_x.iter().all(|v| v.is_finite()),
        "state sensitivity dx_prev must be finite"
    );
    let mag_x = fd_x.iter().map(|y| y * y).sum::<f64>().sqrt();
    let rel_x = rel(&an_x, &fd_x);
    assert!(mag_x > 1e-6, "dx_prev sensitivity implausibly small");
    assert!(
        rel_x < 1e-5,
        "friction-exact ∂x*/∂x_prev must match re-solve FD: {rel_x:e}"
    );

    // Non-vacuity: compare against `dv_prev` scaled by `1/dt` — without friction,
    // `∂r/∂x_prev = (1/dt)·∂r/∂v_prev` so `an_x == an_v / dt`; under active friction,
    // `∇²D` breaks that equality, proving the friction RHS term is load-bearing.
    let an_v = solver.equilibrium_state_sensitivity(&x_final, Some(&x_prev), DT, &zeros, &dx_prev);
    let eps_v = 1.0e-5;
    let vp_plus: Vec<f64> = dx_prev.iter().map(|d| eps_v * d).collect();
    let vp_minus: Vec<f64> = dx_prev.iter().map(|d| -eps_v * d).collect();
    let fd_v: Vec<f64> = solve_state(&x_prev, &vp_plus)
        .iter()
        .zip(&solve_state(&x_prev, &vp_minus))
        .map(|(a, b)| (a - b) / (2.0 * eps_v))
        .collect();
    assert!(
        an_v.iter().all(|v| v.is_finite()) && fd_v.iter().all(|v| v.is_finite()),
        "state sensitivity dv_prev must be finite"
    );
    let rel_v = rel(&an_v, &fd_v);
    assert!(
        rel_v < 1e-5,
        "friction-exact ∂x*/∂v_prev must match re-solve FD: {rel_v:e}"
    );
    let inertia_only: Vec<f64> = an_v.iter().map(|v| v / DT).collect();
    let omitted_err = rel(&inertia_only, &fd_x);
    assert!(
        omitted_err > 1e-3,
        "non-vacuity: inertia-only RHS should miss friction FD by >1e-3, got {omitted_err:e}"
    );
}

/// `ReducedNewtonSolver::adjoint` under active friction includes the projected
/// asymmetric `(ΦᵀV)(ΦᵀU)ᵀ` tangent terms and solves via LU, matching central FD
/// of `ReducedNewtonSolver::step` for both `load_gradient` and `material_gradient`.
#[test]
fn reduced_adjoint_with_friction_matches_resolve_fd() {
    use sim_soft::solver::backward_euler::reduced::{
        Inner, PodBasis, ReducedNewtonSolver, SnapshotSet,
    };

    let solver = build(MU0, LAMBDA0);
    let x_prev = x_rest();
    let nd = x_prev.len();
    let top = top_vertices();
    let th = theta();
    let free = solver.free_dof_indices().to_vec();
    let mass = solver.mass_per_free_dof();

    // Build a small 4-mode POD basis from full-order solves under varied loads
    // so the reduced subspace genuinely moves through active friction contact.
    let mut snaps = SnapshotSet::new(free.len());
    for scale in [0.5_f64, 1.0, 1.5, 2.0] {
        let th_s: Vec<f64> = th.iter().map(|v| v * scale).collect();
        let x_s = solver
            .replay_step(
                &Tensor::from_slice(&x_prev, &[nd]),
                &Tensor::from_slice(&vec![0.0_f64; nd], &[nd]),
                &Tensor::from_slice(&th_s, &[th_s.len()]),
                DT,
            )
            .x_final;
        let u = SnapshotSet::free_displacement(&x_s, &x_prev, &free);
        snaps.push(&u);
    }
    let basis = PodBasis::fit(&snaps, Inner::Euclidean, &mass, 1.0, 4).expect("basis fits");
    let r = basis.n_modes();
    assert!(r >= 2, "basis must retain at least 2 modes, got {r}");
    let reduced = ReducedNewtonSolver::new(&solver, &basis, &x_prev);
    let q0 = vec![0.0_f64; r];
    let step = reduced
        .step(&q0, &q0, &Tensor::from_slice(&th, &[th.len()]), DT)
        .expect("reduced friction step converges");
    let x_red = reduced.expand_to_full(&step.q);
    // Confirm active friction at the reduced equilibrium (non-vacuity).
    let fric_forces = solver.friction_forces_on_soft(&x_red, &x_prev, DT);
    assert!(
        fric_forces.iter().any(|(_, f)| f.norm() > 0.0),
        "reduced friction fixture must have active friction forces"
    );

    // Objective `J(x) = wᵀ x` weighting both tangential (x) and normal (z) top DOFs.
    let mut w = vec![0.0_f64; nd];
    for (k, &v) in top.iter().enumerate() {
        w[3 * v] = 1.0 + 0.1 * ((k % 3) as f64);
        w[3 * v + 2] = -0.5;
    }
    let dot_w = |x: &[f64]| -> f64 { x.iter().zip(&w).map(|(a, b)| a * b).sum() };

    let adj = reduced
        .adjoint(&x_red, Some(&x_prev), DT, &w)
        .expect("reduced friction adjoint factors");

    // (1) Material gradient `dJ/dμ` vs central FD of `ReducedNewtonSolver::step`.
    let an_mu = reduced.material_gradient(&adj, 0);
    let de = MU0 * 1.0e-5;
    let solve_red_mu = |mu: f64| -> f64 {
        let s = build(mu, LAMBDA0);
        let red = ReducedNewtonSolver::new(&s, &basis, &x_prev);
        let st = red
            .step(&q0, &q0, &Tensor::from_slice(&th, &[th.len()]), DT)
            .expect("perturbed reduced friction step converges");
        dot_w(&red.expand_to_full(&st.q))
    };
    let fd_mu = (solve_red_mu(MU0 + de) - solve_red_mu(MU0 - de)) / (2.0 * de);
    assert!(
        an_mu.is_finite() && fd_mu.is_finite(),
        "reduced friction material gradient must be finite"
    );
    let rel_mu = (an_mu - fd_mu).abs() / fd_mu.abs().max(1e-30);
    eprintln!("reduced friction dJ/dμ: an={an_mu:.6e} fd={fd_mu:.6e} rel={rel_mu:.3e}");
    assert!(fd_mu.abs() > 1e-12, "dJ/dμ implausibly small");
    assert!(
        rel_mu < 1e-5,
        "reduced friction dJ/dμ must match FD: analytic={an_mu:e}, fd={fd_mu:e}, rel={rel_mu:e}"
    );

    // (2) Load gradient `dJ/dθ` along a direction `dθ` vs central FD of `ReducedNewtonSolver::step`.
    let g_load = reduced.load_gradient(&adj);
    let dth: Vec<f64> = (0..th.len())
        .map(|i| if i % 3 == 0 { 1.0 } else { 0.25 })
        .collect();
    let an_load: f64 = g_load.iter().zip(&dth).map(|(a, b)| a * b).sum();
    let eps_th = 1.0e-5;
    let th_plus: Vec<f64> = th.iter().zip(&dth).map(|(a, d)| a + eps_th * d).collect();
    let th_minus: Vec<f64> = th.iter().zip(&dth).map(|(a, d)| a - eps_th * d).collect();
    let solve_red_th = |t: &[f64]| -> f64 {
        let st = reduced
            .step(&q0, &q0, &Tensor::from_slice(t, &[t.len()]), DT)
            .expect("perturbed reduced load step converges");
        dot_w(&reduced.expand_to_full(&st.q))
    };
    let fd_load = (solve_red_th(&th_plus) - solve_red_th(&th_minus)) / (2.0 * eps_th);
    assert!(
        an_load.is_finite() && fd_load.is_finite(),
        "reduced friction load gradient must be finite"
    );
    let rel_load = (an_load - fd_load).abs() / fd_load.abs().max(1e-30);
    eprintln!("reduced friction dJ/dθ: an={an_load:.6e} fd={fd_load:.6e} rel={rel_load:.3e}");
    assert!(fd_load.abs() > 1e-12, "dJ/dθ implausibly small");
    assert!(
        rel_load < 1e-5,
        "reduced friction dJ/dθ must match FD: analytic={an_load:e}, fd={fd_load:e}, rel={rel_load:e}"
    );
}
