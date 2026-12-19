//! Phase 2 commit 4a.1 — `BoundaryConditions` validation tests
//! plus A2 LU-fallback unit fixtures.
//!
//! `CpuNewtonSolver::new` validates BC against mesh dimensions
//! and the no-overlap-between-pinned-and-loaded contract before
//! the cache build runs. Three `#[should_panic]` cases here cover
//! the three validation branches; happy-path BC is covered by the
//! existing seven integration tests in `tests/`.
//!
//! The A2 fixtures exercise `factor_free_tangent` on
//! hand-constructed 3×3 triplets against a 1-tet `SkeletonSolver`
//! (`n_free = 3`). The SPD case verifies the happy path returns
//! `Llt` and round-trips a solve; the indefinite case verifies the
//! Lu fallback engages on `LltError::Numeric` and the Lu solve
//! still recovers `Ax = b`. The fallback `eprintln!` is a
//! deliberate stderr side-effect — it surfaces the rare event in
//! the test runner output as it would in a live run.

#![allow(
    // Tests are allowed to panic / expect / strict-compare-f64 — these
    // are the inherent vocabulary of "fail loudly with a clear message"
    // assertions. Production code carries per-method allows; the test
    // module hoists them once at the module level.
    clippy::panic,
    clippy::expect_used,
    clippy::float_cmp,
    // `count as VertexId` is the Mesh-trait API tax (usize -> u32 id): the
    // hand-built test meshes hold far fewer than u32::MAX vertices.
    clippy::cast_possible_truncation
)]

use faer::sparse::Triplet;
use nalgebra::SMatrix;

use sim_autograd::Tensor;

use super::helpers::{deformation_gradient, element_node_ids};
use crate::Vec3;
use crate::contact::NullContact;
use crate::element::Element;
use crate::material::{MaterialField, NeoHookean};
use crate::mesh::{HandBuiltTetMesh, Mesh, SingleTetMesh, Tet10Mesh, TetId, VertexId};
use crate::readout::{BoundaryConditions, LoadAxis, pick_vertices_by_predicate};
use crate::solver::SolverFailure;
use crate::solver::lm::LmState;
use crate::solver::{CpuNewtonSolver, InitialGuess, LmConfig, Solver, SolverConfig};
use crate::{
    CpuTet10NHSolver, SkeletonSolver,
    element::{TET10_EDGE_NODES, Tet4, Tet10},
};

fn build(bc: BoundaryConditions) -> SkeletonSolver {
    CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        SolverConfig::skeleton(),
        bc,
    )
}

/// Build a 1-tet skeleton solver with pinned 0/1/2, free vertex 3.
/// `n_free = 3` and the cached symbolic factor covers the dense
/// lower-tri 3×3 pattern (6 entries: every (col, row) with
/// `row ≥ col`).
fn build_3free_solver() -> SkeletonSolver {
    build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: Vec::new(),
        loaded_vertices: vec![(3, LoadAxis::AxisZ)],
    })
}

#[test]
#[should_panic(expected = "pinned_vertices contains vertex ID 99")]
fn pinned_vertex_out_of_range_panics() {
    let bc = BoundaryConditions {
        pinned_vertices: vec![0, 1, 2, 99],
        roller_vertices: Vec::new(),
        loaded_vertices: vec![(3, LoadAxis::AxisZ)],
    };
    let _ = build(bc);
}

#[test]
#[should_panic(expected = "loaded_vertices contains vertex ID 42")]
fn loaded_vertex_out_of_range_panics() {
    let bc = BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: Vec::new(),
        loaded_vertices: vec![(42, LoadAxis::AxisZ)],
    };
    let _ = build(bc);
}

#[test]
#[should_panic(expected = "which is also in pinned_vertices")]
fn loaded_vertex_overlapping_pinned_panics() {
    let bc = BoundaryConditions {
        pinned_vertices: vec![0, 1, 2, 3],
        roller_vertices: Vec::new(),
        loaded_vertices: vec![(3, LoadAxis::AxisZ)],
    };
    let _ = build(bc);
}

// --- M2-S1: roller / per-axis Dirichlet BCs ---

/// A roller frees exactly the unconstrained axes of its vertex while
/// pinning the `true` axes. Pin 0/1 fully, roller vertex 2 on x only
/// (`[true,false,false]`) so its y,z stay free, vertex 3 fully free.
/// Free DOFs (ascending) = {2y, 2z, 3x, 3y, 3z}.
#[test]
fn roller_frees_only_unconstrained_axes() {
    let solver = build(BoundaryConditions {
        pinned_vertices: vec![0, 1],
        roller_vertices: vec![(2, [true, false, false])],
        loaded_vertices: vec![],
    });
    assert_eq!(
        solver.free_dof_indices,
        vec![3 * 2 + 1, 3 * 2 + 2, 3 * 3, 3 * 3 + 1, 3 * 3 + 2],
        "roller on x must free only y,z of v2 plus all DOFs of v3"
    );
    assert_eq!(solver.n_free, 5);
    // The pinned axis maps to None; the free axes map to Some.
    assert!(
        solver.full_to_free_idx[3 * 2].is_none(),
        "v2 x is roller-pinned → not a free DOF"
    );
    assert!(
        solver.full_to_free_idx[3 * 2 + 1].is_some(),
        "v2 y is free → a free DOF"
    );
}

/// No-roller scenes yield a BIT-IDENTICAL free-DOF map to the
/// pre-roller per-vertex construction: pinning 0/1/2 leaves exactly
/// vertex 3's three DOFs free, in order.
#[test]
fn no_rollers_free_dof_map_is_unchanged() {
    let solver = build_3free_solver();
    assert_eq!(solver.free_dof_indices, vec![9, 10, 11]);
}

/// An all-`true` roller is equivalent to a full pin — the two
/// constructions produce identical free-DOF maps. (Full pins still
/// belong in `pinned_vertices`; this pins the equivalence.)
#[test]
fn all_true_roller_equals_full_pin() {
    let via_pin = build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: Vec::new(),
        loaded_vertices: vec![],
    });
    let via_roller = build(BoundaryConditions {
        pinned_vertices: vec![0, 1],
        roller_vertices: vec![(2, [true, true, true])],
        loaded_vertices: vec![],
    });
    assert_eq!(via_pin.free_dof_indices, via_roller.free_dof_indices);
}

/// The ergonomic `BoundaryConditions::new` constructor leaves the
/// roller list empty (the common full-pin case).
#[test]
fn new_constructor_has_no_rollers() {
    let bc = BoundaryConditions::new(vec![0, 1, 2], vec![(3, LoadAxis::AxisZ)]);
    assert!(bc.roller_vertices.is_empty());
}

#[test]
#[should_panic(expected = "roller_vertices contains vertex ID 99")]
fn roller_vertex_out_of_range_panics() {
    let _ = build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: vec![(99, [true, false, false])],
        loaded_vertices: vec![],
    });
}

#[test]
#[should_panic(expected = "all-false mask")]
fn roller_all_false_mask_panics() {
    let _ = build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: vec![(3, [false, false, false])],
        loaded_vertices: vec![],
    });
}

#[test]
#[should_panic(expected = "lists vertex ID 3 twice")]
fn roller_duplicate_vertex_panics() {
    let _ = build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: vec![(3, [true, false, false]), (3, [false, true, false])],
        loaded_vertices: vec![],
    });
}

#[test]
#[should_panic(expected = "in both pinned_vertices and roller_vertices")]
fn roller_overlapping_pinned_panics() {
    let _ = build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: vec![(2, [true, false, false])],
        loaded_vertices: vec![],
    });
}

#[test]
#[should_panic(expected = "also roller-constrained")]
fn loaded_overlapping_roller_panics() {
    let _ = build(BoundaryConditions {
        pinned_vertices: vec![0, 1],
        roller_vertices: vec![(3, [true, false, false])],
        loaded_vertices: vec![(3, LoadAxis::AxisZ)],
    });
}

/// A roller is a Dirichlet constraint held at the vertex's **initial
/// `x_prev`**, not at rest: a roller DOF driven to a nonzero offset must
/// stay exactly there through the solve. Anchors v0/v1/v3 fully pinned
/// (removes all rigid-body modes); v2 is a roller on x only, driven to
/// `rest.x + offset`, with y,z free. This is the displacement-driven
/// roller the M2 free-lateral coupon relies on to drive its `x=L` face.
#[test]
fn driven_roller_holds_dof_at_nonzero_initial_offset() {
    let offset = 0.01_f64;
    let solver = build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 3],
        roller_vertices: vec![(2, [true, false, false])],
        loaded_vertices: vec![],
    });
    // SingleTetMesh rest: v0=(0,0,0), v1=(.1,0,0), v2=(0,.1,0), v3=(0,0,.1).
    let rest = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1];
    let mut x_prev = rest;
    x_prev[3 * 2] = offset; // drive v2.x off rest (rest v2.x = 0)
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e3; // static: large dt makes M/dt² negligible
    let step = solver.replay_step(
        &Tensor::from_slice(&x_prev, &[12]),
        &Tensor::zeros(&[12]),
        &Tensor::zeros(&[0]),
        cfg.dt,
    );
    let xf = step.x_final;
    assert!(
        (xf[3 * 2] - offset).abs() < 1.0e-12,
        "driven roller DOF must stay at its x_prev offset {offset}, got {}",
        xf[3 * 2]
    );
    // The full-pin anchors stay at rest; v2's free y,z are solved (the
    // roller did not pin them — proven by the free-DOF count test above).
    assert!(
        (xf[0]).abs() < 1.0e-12
            && (xf[3] - 0.1).abs() < 1.0e-12
            && (xf[9 + 2] - 0.1).abs() < 1.0e-12,
        "fully-pinned anchors must stay at rest"
    );
}

/// SPD case: `A = [[2, 1, 0], [1, 3, 1], [0, 1, 4]]` (Sylvester:
/// det of every leading minor positive). `factor_free_tangent`
/// must return the `Llt` variant; the in-place solve must recover
/// `x` such that `A · x ≈ b = [1, 1, 1]` to f64 noise.
#[test]
fn factor_free_tangent_llt_path_on_spd_matrix() {
    let solver = build_3free_solver();
    assert_eq!(
        solver.n_free, 3,
        "1-tet skeleton with vertices 0/1/2 pinned must have n_free=3"
    );

    let triplets: Vec<Triplet<usize, usize, f64>> = vec![
        Triplet::new(0, 0, 2.0),
        Triplet::new(1, 0, 1.0),
        Triplet::new(2, 0, 0.0),
        Triplet::new(1, 1, 3.0),
        Triplet::new(2, 1, 1.0),
        Triplet::new(2, 2, 4.0),
    ];

    let mut lm_state = LmState::disabled();
    let factor = solver.factor_free_tangent(&triplets, &mut lm_state, "SPD test fixture");
    assert!(
        factor.is_llt(),
        "SPD case must take the Llt happy path, got Lu fallback"
    );

    let mut rhs = [1.0_f64, 1.0, 1.0];
    factor.solve_base_in_place(&mut rhs);

    // A · x verification — full matrix from the symmetric pattern.
    let ax0 = 2.0_f64.mul_add(rhs[0], rhs[1]);
    let ax1 = 1.0_f64.mul_add(rhs[0], 3.0_f64.mul_add(rhs[1], rhs[2]));
    let ax2 = 1.0_f64.mul_add(rhs[1], 4.0 * rhs[2]);
    let tol = 1e-12;
    assert!((ax0 - 1.0).abs() < tol, "A·x[0] = {ax0}, expected 1.0");
    assert!((ax1 - 1.0).abs() < tol, "A·x[1] = {ax1}, expected 1.0");
    assert!((ax2 - 1.0).abs() < tol, "A·x[2] = {ax2}, expected 1.0");
}

/// Indefinite case: `A = [[1, 2, 0], [2, 1, 0], [0, 0, 1]]` —
/// top-left 2×2 has eigenvalues `{3, -1}` so Llt trips
/// `NonPositivePivot { index: 1 }` (the second-row Cholesky pivot
/// `A[1][1] - L[1][0]^2 = 1 - 4 = -3 < 0`).
/// `factor_free_tangent` must engage the A2 LU fallback (printing
/// a `sim-soft: faer LU fallback ...` line to stderr) and return
/// the `Lu` variant; the in-place solve must still recover `x`
/// with `A · x ≈ b = [1, 1, 1]`.
#[test]
fn factor_free_tangent_falls_through_to_lu_on_non_pd() {
    let solver = build_3free_solver();

    let triplets: Vec<Triplet<usize, usize, f64>> = vec![
        Triplet::new(0, 0, 1.0),
        Triplet::new(1, 0, 2.0),
        Triplet::new(2, 0, 0.0),
        Triplet::new(1, 1, 1.0),
        Triplet::new(2, 1, 0.0),
        Triplet::new(2, 2, 1.0),
    ];

    let mut lm_state = LmState::disabled();
    let factor = solver.factor_free_tangent(&triplets, &mut lm_state, "indefinite test fixture");
    assert!(
        factor.is_lu(),
        "indefinite case must engage the Lu fallback"
    );

    let mut rhs = [1.0_f64, 1.0, 1.0];
    factor.solve_base_in_place(&mut rhs);

    // A = [[1, 2, 0], [2, 1, 0], [0, 0, 1]]; symmetric so the
    // lower-tri-derived "full" pattern matches A exactly.
    let ax0 = 2.0_f64.mul_add(rhs[1], rhs[0]);
    let ax1 = 2.0_f64.mul_add(rhs[0], rhs[1]);
    let ax2 = rhs[2];
    let tol = 1e-12;
    assert!((ax0 - 1.0).abs() < tol, "A·x[0] = {ax0}, expected 1.0");
    assert!((ax1 - 1.0).abs() < tol, "A·x[1] = {ax1}, expected 1.0");
    assert!((ax2 - 1.0).abs() < tol, "A·x[2] = {ax2}, expected 1.0");
}

/// F3.2 LM rescue: same indefinite fixture as
/// `factor_free_tangent_falls_through_to_lu_on_non_pd` but with
/// LM enabled (`fork_b` defaults). The Marquardt retry loop must
/// bump λ until the regularized tangent `A + λI` becomes SPD,
/// returning the `Llt` variant instead of falling through to the
/// LU fallback.
///
/// Eigenvalue arithmetic: `A = [[1, 2, 0], [2, 1, 0], [0, 0, 1]]`
/// has top-left 2×2 eigenvalues `{3, -1}`. To dominate the
/// negative mode requires `λ > 1`. With `max_diag = 1.0`,
/// `seed_relative = 1e-6`, `up_factor = 10.0`,
/// `max_retries_per_iter = 8`: retry 1 seeds at λ = 1e-6, then
/// retries 2..8 multiply by 10 each. Retry 8 reaches λ = 1e-6 ×
/// 10⁷ = 10.0, which dominates the negative mode and rescues to
/// SPD. Headroom is tight (1 retry above design-target — see spec
/// §2.2 numerical-sanity para); a future seed-relative
/// retune would loosen this.
///
/// Also confirms the LM seed log fires on stderr (visible in test
/// runner output) and the success-summary log fires once the
/// retry loop converges.
#[test]
fn factor_free_tangent_lm_bump_rescues_non_pd() {
    let mut cfg = SolverConfig::skeleton();
    cfg.lm_regularization = Some(LmConfig::fork_b());
    let solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    // Same indefinite fixture as the LU-fallback test above; LM
    // must beat it to SPD before saturation.
    let triplets: Vec<Triplet<usize, usize, f64>> = vec![
        Triplet::new(0, 0, 1.0),
        Triplet::new(1, 0, 2.0),
        Triplet::new(2, 0, 0.0),
        Triplet::new(1, 1, 1.0),
        Triplet::new(2, 1, 0.0),
        Triplet::new(2, 2, 1.0),
    ];

    let mut lm_state = LmState::from_config(LmConfig::fork_b());
    let factor = solver.factor_free_tangent(&triplets, &mut lm_state, "LM-rescue test fixture");
    assert!(
        factor.is_llt(),
        "LM bump must rescue the non-PD case to Llt before LU fallback \
         fires (got Lu — LM exhausted retry budget before reaching SPD)"
    );
    // λ exposed post-call is the post-decay value (the
    // `on_llt_success` decay runs before return) — empirically
    // observed at this fixture: faer's Llt accepts at λ = 1.0
    // (the negative-eigenvalue mode reaches a "good enough" pivot
    // threshold), retry count = 7, then decay halves λ to 0.5.
    // Pin retry_count rather than λ directly so the test stays
    // robust to future fork_b tunables that change the seed /
    // up_factor / down_factor — the load-bearing invariant is
    // "LM activated and rescued before saturation," not the exact
    // λ value.
    assert!(
        lm_state.retry_count() > 0,
        "LM must have activated (retry_count > 0), got {}",
        lm_state.retry_count()
    );
    assert!(
        lm_state.retry_count() < LmConfig::fork_b().max_retries_per_iter,
        "LM rescued before saturation: retry_count = {} < {}",
        lm_state.retry_count(),
        LmConfig::fork_b().max_retries_per_iter,
    );
}

// ── F3.3 graceful-failure tests ────────────────────────────────────

/// F3.3 end-to-end `try_step` `NewtonIterCap` dispatch: same
/// iter-cap scene as
/// `try_solve_impl_returns_err_on_newton_iter_cap` but invoked
/// through the public `Solver::try_step` API. Verifies that
/// (a) the trait method is reachable +
/// (b) the `try_solve_impl` → `try_step` Result-bubbling chain
/// works + (c) `NewtonIterCap` returns `Err` regardless of
/// saturation policy per spec §2.5 dispatch table.
///
/// NOTE on `DoublyFailedFactor` end-to-end: constructing a
/// runtime-reachable `DoublyFailedFactor` at this fixture scale
/// is hard because faer's `SymbolicLu` pivot search accepts
/// zero-valued candidates within the structural sparsity pattern
/// (only `SymbolicSingular { index }` fires on pattern-level
/// rank deficiency, unreachable via our cached `symbolic_lu`).
/// `try_factor_free_tangent`'s direct `DoublyFailedFactor` `Err`
/// path is exercised at runtime via contact-induced rank
/// deficiency (e.g., row 21 capsule-cap-apex pre-A2 panics);
/// a permanent regression net for it is the F3.5
/// `contact_stability` augment.
#[test]
fn try_step_returns_err_on_newton_iter_cap() {
    use sim_autograd::Tape;
    let mut cfg = SolverConfig::skeleton();
    cfg.max_newton_iter = 1;
    // LM enabled — NewtonIterCap is an unconditional `Err` on the
    // `try_` path (it was never gated on a stall policy).
    cfg.lm_regularization = Some(LmConfig::fork_b());
    let mut solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    let rest = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1];
    let zero = [0.0_f64; 12];
    let x_prev = sim_autograd::Tensor::from_slice(&rest, &[12]);
    let v_prev = sim_autograd::Tensor::from_slice(&zero, &[12]);
    let mut tape = Tape::new();
    let theta_var = tape.param_tensor(sim_autograd::Tensor::from_slice(&[1.0_f64], &[1]));

    match solver.try_step(&mut tape, &x_prev, &v_prev, theta_var, 1e-2) {
        Err(SolverFailure::NewtonIterCap { max_iter, .. }) => {
            assert_eq!(max_iter, 1);
        }
        Err(other) => panic!("expected NewtonIterCap, got {other:?}"),
        Ok(_) => panic!("expected NewtonIterCap, got Ok"),
    }
}

/// F-bar forward-only contract: the differentiable `step` (which factors the
/// adjoint tangent via `factor_at_position`) fails loudly under `config.fbar`
/// rather than return a silently-wrong gradient — the adjoint RHS still evaluates
/// at unmodified `F` rather than `F*`. The forward-only `replay_step` stays usable.
#[test]
#[should_panic(expected = "F-bar differentiable gradients are not yet supported")]
fn fbar_differentiable_step_panics() {
    use sim_autograd::Tape;
    let mut cfg = SolverConfig::skeleton();
    cfg.fbar = true;
    let mut solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    let rest = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1];
    let zero = [0.0_f64; 12];
    let x_prev = sim_autograd::Tensor::from_slice(&rest, &[12]);
    let v_prev = sim_autograd::Tensor::from_slice(&zero, &[12]);
    let mut tape = Tape::new();
    let theta_var = tape.param_tensor(sim_autograd::Tensor::from_slice(&[1.0_f64], &[1]));

    // Differentiable path → factors the adjoint → guard fires.
    let _ = solver.step(&mut tape, &x_prev, &v_prev, theta_var, 1e-2);
}

/// F3.3 `ArmijoStall` (local): direct call to `armijo_backtrack`
/// with `max_line_search_backtracks = 0` AND a synthetic
/// `r_norm = 0` at `x_curr` AND a non-zero `delta_free`. Any
/// nonzero step produces `trial_norm > 0`, and Armijo requires
/// `trial_norm <= (1 - c1·α) · 0 = 0` — guaranteed to fail. The
/// single-iteration loop (cap = 0 → range `0..=0`) exhausts
/// without an accept → `Err(ArmijoStallInfo)`.
///
/// Synthetic in that `solve_impl` never calls armijo when
/// `r_norm < tol` would return early — but the direct call here
/// pins the local `Err` mechanism, which is what
/// `try_solve_impl`'s `.map_err(|stall| SolverFailure::ArmijoStall
/// { x_partial: stall.x_curr, last_iter: stall.iter, last_r_norm:
/// stall.r_norm })` wraps. The mapping is trivial 3-line shape;
/// the load-bearing test is that `armijo_backtrack` DOES return
/// `Err` when its budget exhausts.
#[test]
fn armijo_backtrack_returns_err_on_budget_exhaustion() {
    let mut cfg = SolverConfig::skeleton();
    cfg.max_line_search_backtracks = 0;
    let solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    // SingleTetMesh rest positions (per `mesh/single_tet.rs::build`):
    // v0=(0,0,0), v1=(0.1,0,0), v2=(0,0.1,0), v3=(0,0,0.1).
    let rest = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1];
    let zero = [0.0_f64; 12];
    let dt = 1e-2;
    // Nonzero delta on v3's 3 free DOFs → trial_x != rest →
    // trial_norm > 0 → fails Armijo against r_norm = 0.
    let delta_free = [0.05_f64, 0.05, 0.05];

    let result = solver.armijo_backtrack(&rest, &rest, &zero, &zero, dt, &delta_free, 0.0, 0);
    let stall = result
        .expect_err("max_backtracks=0 + r_norm=0 + nonzero delta must exhaust the line search");
    assert_eq!(stall.iter, 0);
    assert_eq!(stall.r_norm, 0.0);
    assert_eq!(stall.x_curr, rest.to_vec());
}

/// Build a compressive-block scene that Armijo-stalls through the
/// FULL solve (not the synthetic direct `armijo_backtrack` call
/// above): a 2×2×2 `NeoHookean` cube, bottom face pinned, top face
/// driven by a strong downward `AxisZ` load. With the line-search
/// budget pinned to a single α = 1 trial, the strong load's full
/// Newton step overshoots the nonlinear equilibrium on the first
/// iter → `armijo_backtrack` exhausts → `ArmijoStall` — a real
/// `solve_impl` path, deterministic with a large overshoot margin.
/// Returns the `(rest, v_prev, config, bc)` build inputs so each
/// test constructs a fresh solver (the cache is mutated per solve).
// Test-fixture casts: tiny usize node counts/indices -> u32 VertexId and
// f64 coordinates. Values are small loop bounds, so no precision concern.
#[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
fn compressive_block_stall_scene() -> (Vec<f64>, Vec<f64>, SolverConfig, BoundaryConditions) {
    let n = 2usize;
    let edge = 0.01;
    let dx = edge / n as f64;
    let sy = n + 1;
    let sz = (n + 1) * (n + 1);
    let vid = |i: usize, j: usize, k: usize| (i + j * sy + k * sz) as u32;
    let (mut pinned, mut loaded) = (Vec::new(), Vec::new());
    for i in 0..=n {
        for j in 0..=n {
            pinned.push(vid(i, j, 0));
            loaded.push((vid(i, j, n), LoadAxis::AxisZ));
        }
    }
    let n_dof = (n + 1) * (n + 1) * (n + 1) * 3;
    let mut rest = Vec::with_capacity(n_dof);
    for k in 0..=n {
        for j in 0..=n {
            for i in 0..=n {
                rest.extend_from_slice(&[i as f64 * dx, j as f64 * dx, k as f64 * dx]);
            }
        }
    }
    let mut cfg = SolverConfig::skeleton();
    // One α = 1 trial only: a strong load's full Newton step
    // overshoots → guaranteed stall on the first iter.
    cfg.max_line_search_backtracks = 0;
    let bc = BoundaryConditions {
        pinned_vertices: pinned,
        roller_vertices: Vec::new(),
        loaded_vertices: loaded,
    };
    (rest, vec![0.0; n_dof], cfg, bc)
}

/// Wrapper contract (the graceful API never panics): on a scene that
/// Armijo-stalls through the full solve, `try_step` returns
/// `Err(SolverFailure::ArmijoStall)` — NOT a panic — under the
/// default LM-disabled config (the coupling's config). This is the
/// fix that closed the coupling's last panic-path residual; the
/// sister `step_panics_on_armijo_stall` pins the mirror.
#[test]
fn try_step_returns_err_on_armijo_stall() {
    use crate::mesh::HandBuiltTetMesh;
    use sim_autograd::Tape;
    let (rest, zerov, cfg, bc) = compressive_block_stall_scene();
    let n = 2usize;
    let mut solver = CpuNewtonSolver::new(
        Tet4,
        HandBuiltTetMesh::uniform_block(n, 0.01, &MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        bc,
    );
    assert!(
        cfg.lm_regularization.is_none(),
        "scene must use the LM-disabled default (the coupling's config)"
    );
    let x_prev = Tensor::from_slice(&rest, &[rest.len()]);
    let v_prev = Tensor::from_slice(&zerov, &[zerov.len()]);
    let mut tape = Tape::new();
    let tv = tape.param_tensor(Tensor::from_slice(&[-1.0e3], &[1]));
    match solver.try_step(&mut tape, &x_prev, &v_prev, tv, 1e-3) {
        Ok(_) => panic!("expected Err(ArmijoStall), got Ok"),
        Err(SolverFailure::ArmijoStall { last_iter, .. }) => {
            assert_eq!(
                last_iter, 0,
                "single-α stall fires on the first Newton iter"
            );
        }
        Err(other) => panic!("expected Err(ArmijoStall), got {other:?}"),
    }
}

/// Mirror of `try_step_returns_err_on_armijo_stall`: the SAME
/// stalling scene driven through `Solver::step` STILL panics with
/// the pre-F3 Armijo-stall message — the panic-on-fail-close
/// contract is preserved (only the graceful `try_` API changed).
#[test]
#[should_panic(expected = "Armijo line-search stalled")]
fn step_panics_on_armijo_stall() {
    use crate::mesh::HandBuiltTetMesh;
    use sim_autograd::Tape;
    let (rest, zerov, cfg, bc) = compressive_block_stall_scene();
    let n = 2usize;
    let mut solver = CpuNewtonSolver::new(
        Tet4,
        HandBuiltTetMesh::uniform_block(n, 0.01, &MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        bc,
    );
    let x_prev = Tensor::from_slice(&rest, &[rest.len()]);
    let v_prev = Tensor::from_slice(&zerov, &[zerov.len()]);
    let mut tape = Tape::new();
    let tv = tape.param_tensor(Tensor::from_slice(&[-1.0e3], &[1]));
    let _ = solver.step(&mut tape, &x_prev, &v_prev, tv, 1e-3);
}

/// F3.3 `NewtonIterCap` via `try_solve_impl`: set `max_newton_iter
/// = 1` and a θ that requires more than 1 iter to converge. Iter
/// 0 runs (factor + armijo accept); loop exits via cap; returns
/// `Err(SolverFailure::NewtonIterCap)` with `x_partial`
/// containing the post-armijo iterate.
#[test]
fn try_solve_impl_returns_err_on_newton_iter_cap() {
    let mut cfg = SolverConfig::skeleton();
    cfg.max_newton_iter = 1;
    let solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    let rest = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1];
    let zero = [0.0_f64; 12];
    let x_prev = sim_autograd::Tensor::from_slice(&rest, &[12]);
    let v_prev = sim_autograd::Tensor::from_slice(&zero, &[12]);
    // Non-zero θ → r > 0 at iter 0 → must do real Newton work →
    // iter 1 needed for convergence → cap forces Err.
    let theta = sim_autograd::Tensor::from_slice(&[1.0_f64], &[1]);

    match solver.try_solve_impl(&x_prev, &v_prev, &theta, 1e-2) {
        Err(SolverFailure::NewtonIterCap {
            max_iter,
            last_r_norm,
            x_partial,
        }) => {
            assert_eq!(max_iter, 1, "max_iter field must echo SolverConfig");
            assert!(
                last_r_norm > 0.0,
                "last_r_norm should be the iter-0 starting residual (>0), got {last_r_norm}",
            );
            assert_eq!(
                x_partial.len(),
                12,
                "x_partial must carry the full n_dof iterate"
            );
        }
        Err(other) => panic!("expected NewtonIterCap, got {other:?}"),
        Ok(_) => panic!("expected NewtonIterCap, got Ok"),
    }
}

/// F3.3 panic-translation: same scene as
/// `try_solve_impl_returns_err_on_newton_iter_cap` but called via
/// `Solver::step` — verifies `solve_impl`'s panic-translation arm
/// (per F3.3 spec §2.5: `step` ALWAYS panics on `NewtonIterCap`).
/// Pins the existing panic message text so a regression in
/// `solve_impl`'s `match` arm would surface as test failure not
/// silent message drift.
#[test]
#[should_panic(expected = "Newton failed to converge within 1 iterations")]
fn solver_step_panics_on_newton_iter_cap_via_solve_impl_translation() {
    use sim_autograd::Tape;
    let mut cfg = SolverConfig::skeleton();
    cfg.max_newton_iter = 1;
    let mut solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    let rest = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1];
    let zero = [0.0_f64; 12];
    let x_prev = sim_autograd::Tensor::from_slice(&rest, &[12]);
    let v_prev = sim_autograd::Tensor::from_slice(&zero, &[12]);
    let mut tape = Tape::new();
    let theta_var = tape.param_tensor(sim_autograd::Tensor::from_slice(&[1.0_f64], &[1]));

    // Should panic with the pre-F3 NewtonIterCap message preserved.
    let _ = solver.step(&mut tape, &x_prev, &v_prev, theta_var, 1e-2);
}

// ── F3 recon candidate A (gated LM) tests ─────────────────────────

/// F3 recon A: with LM ENABLED (Fork-B preset), the gated
/// `try_solve_impl` must still converge normally on a happy-path
/// fixture where pre-F3 LU + Armijo succeeds at every iter — no
/// regression from F3.4's always-on LM behavior, no regression
/// from pre-F3.
///
/// The gated mechanism's intent is "LM stays dormant when the
/// first-pass LU + Armijo succeeds." Hard to assert directly
/// without internal introspection, but the observable signature
/// is: a fixture that converges pre-F3 in N iters MUST still
/// converge with gated-LM-enabled in N iters (no extra iter
/// cost, no different `x_final` at the converged tol). This is
/// the LM-enabled half of the §3 bit-equal-when-dormant
/// contract (the LM-disabled half is covered by the existing
/// test suite passing bit-equal).
///
/// Companion: the gated short-circuit branch (`!lm_state.
/// is_active()`) is exercised by every existing LM-disabled
/// test that completes normally; the gated escalation branch
/// is exercised end-to-end by the cf-sim-research insertion
/// suite (integration test).
#[test]
fn gated_lm_enabled_happy_path_converges_same_as_pre_f3() {
    // Baseline: LM-disabled (default skeleton), converges normally.
    let baseline_cfg = SolverConfig::skeleton();
    let baseline_solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        baseline_cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    let rest = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1];
    let zero = [0.0_f64; 12];
    let x_prev = sim_autograd::Tensor::from_slice(&rest, &[12]);
    let v_prev = sim_autograd::Tensor::from_slice(&zero, &[12]);
    let theta = sim_autograd::Tensor::from_slice(&[1.0_f64], &[1]);
    let dt = 1e-2;

    let (baseline_step, _baseline_lambda) = baseline_solver
        .try_solve_impl(&x_prev, &v_prev, &theta, dt)
        .expect("baseline (LM-disabled) must converge on the happy-path fixture");

    // Same scene, but LM enabled with Fork-B preset. Gated A's
    // intent: LM stays dormant because LU + Armijo succeeds at
    // every iter on this fixture. Observable: iter_count +
    // x_final must match baseline bit-equal (no LM activity =
    // no trajectory difference).
    let mut lm_cfg = SolverConfig::skeleton();
    lm_cfg.lm_regularization = Some(LmConfig::fork_b());
    let lm_solver = CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        lm_cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    );

    let (lm_step, lm_lambda) = lm_solver
        .try_solve_impl(&x_prev, &v_prev, &theta, dt)
        .expect("LM-enabled gated A must converge on the happy-path fixture");

    assert_eq!(
        lm_step.iter_count, baseline_step.iter_count,
        "gated LM-enabled must converge in the same iter count as LM-disabled \
         baseline (no escalation should fire on this happy-path fixture)"
    );
    assert_eq!(
        lm_step.x_final, baseline_step.x_final,
        "gated LM-enabled must reach the same x_final as LM-disabled baseline \
         (bit-equal trajectory — proves LM stayed dormant)"
    );
    assert_eq!(
        lm_lambda, 0.0,
        "outer lm_state.lambda must stay 0.0 throughout (no escalation fired \
         on happy-path), got {lm_lambda}"
    );
}

// --- Newton initial guess (`InitialGuess`) ---

/// Rest coordinates of the 1-tet skeleton scene, in the solver's
/// vertex-major xyz-inner DOF layout. Vertices 0–2 are pinned; vertex 3
/// (DOFs 9, 10, 11) is the only free one.
const SKELETON_REST: [f64; 12] = [
    0.0, 0.0, 0.0, //
    0.1, 0.0, 0.0, //
    0.0, 0.1, 0.0, //
    0.0, 0.0, 0.1,
];

/// Gravity for the `InitialGuess` scene. Nonzero on purpose — see
/// [`initial_guess_variants_produce_the_documented_first_iterate`].
const GUESS_GRAVITY: f64 = -9.81;

/// The 1-tet scene the two `InitialGuess` tests share: vertices 0–2 pinned,
/// vertex 3 loaded along `+ẑ` by a single θ scalar.
fn initial_guess_solver(guess: InitialGuess, tol: f64) -> SkeletonSolver {
    let mut cfg = SolverConfig::skeleton();
    cfg.initial_guess = guess;
    cfg.tol = tol;
    // Nonzero so `f_ext` reaches the PINNED DOFs as well as the loaded one —
    // without it, `InertialWithLoad` has nothing to move a constrained DOF
    // with and the constrained-DOF assertion goes vacuous.
    cfg.gravity_z = GUESS_GRAVITY;
    CpuNewtonSolver::new(
        Tet4,
        SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: vec![(3, LoadAxis::AxisZ)],
        },
    )
}

/// Each [`InitialGuess`] variant produces EXACTLY the `x⁰` its docs promise,
/// and none of them moves a constrained DOF.
///
/// The trick that makes this checkable: `tol` is set enormous, so Newton's
/// convergence test fires at iteration 0 and `x_final` **is** the initial
/// iterate. That turns an internal intermediate into an observable and lets
/// the assertions pin the ALGEBRA itself rather than some downstream proxy
/// for it — a wrong sign, a missing `dt²`, or a loop over all DOFs instead of
/// the free ones each fail here, individually and by name.
///
/// ⚠ **Both adversarial inputs here are load-bearing, and the first draft had
/// neither.** `v_prev` is nonzero on the PINNED DOFs and `gravity_z` is nonzero
/// (so `f_ext` is nonzero on the pinned DOFs too). With pinned velocities left
/// at zero — the obvious-looking choice — `x + dt·0 == x` and the
/// "constrained DOFs are untouched" assertion cannot fail: a mutation looping
/// over all `n_dof` instead of `free_dof_indices` passed the first version of
/// this test. Feeding a velocity the solver is contractually obliged to IGNORE
/// is what makes the assertion mean anything.
///
/// `f_ext` is known exactly on this scene: `assemble_external_force`'s stage-1
/// broadcast puts θ on the loaded vertex's `+ẑ` DOF, and the gravity scatter
/// then adds `m_v·g` to every vertex's `+ẑ` DOF — so `f_ext[11] = θ + m₁₁·g`
/// and `f_ext[3v+2] = m·g` elsewhere.
#[test]
fn initial_guess_variants_produce_the_documented_first_iterate() {
    /// Far above any residual this scene can produce, so iteration 0 converges.
    const HUGE_TOL: f64 = 1.0e30;
    const DT: f64 = 1.0e-2;
    const THETA: f64 = 1.0;
    /// Nonzero on EVERY DOF, pinned ones included — see the doc comment.
    const V_ALL: [f64; 12] = [
        0.011, -0.013, 0.017, //
        -0.019, 0.023, -0.029, //
        0.031, -0.037, 0.041, //
        0.030, -0.050, 0.070,
    ];

    let x_prev = Tensor::from_slice(&SKELETON_REST, &[12]);
    let v_prev = Tensor::from_slice(&V_ALL, &[12]);
    let theta = Tensor::from_slice(&[THETA], &[1]);

    // Mass is read off the solver so the expectation tracks the lumped-mass
    // rule rather than restating it.
    let probe = initial_guess_solver(InitialGuess::PreviousState, HUGE_TOL);
    let mass_z = probe.mass_per_dof[11];
    assert!(mass_z > 0.0, "free DOF 11 must carry positive lumped mass");
    // ⚠ Written as mul-then-add, NOT `mul_add`, to mirror
    // `assemble_external_force` exactly (`f_ext[..] = mag;` then
    // `f_ext[..] += mass * gravity_z;` — two roundings, not one fused). The
    // assertion below demands BIT equality, so an expectation with a different
    // rounding structure would agree only by luck and could fail by 1 ULP on
    // any change to the constants, for a reason unrelated to the code.
    let f_ext_11 = THETA + mass_z * GUESS_GRAVITY;

    let mut expected = [
        // PreviousState: x_prev, untouched.
        SKELETON_REST,
        // Inertial: x_prev + dt·v_prev on the free DOFs only.
        SKELETON_REST,
        // InertialWithLoad: additionally dt²·f_ext/m, which is nonzero on
        // DOF 11 alone.
        SKELETON_REST,
    ];
    for k in 9..12 {
        expected[1][k] = DT.mul_add(V_ALL[k], SKELETON_REST[k]);
        expected[2][k] = DT.mul_add(V_ALL[k], SKELETON_REST[k]);
    }
    let dt_sq = DT.powi(2);
    expected[2][11] += dt_sq * (f_ext_11 / mass_z);

    for (variant, want) in [
        InitialGuess::PreviousState,
        InitialGuess::Inertial,
        InitialGuess::InertialWithLoad,
    ]
    .into_iter()
    .zip(expected)
    {
        let solver = initial_guess_solver(variant, HUGE_TOL);
        let (step, _) = solver
            .try_solve_impl(&x_prev, &v_prev, &theta, DT)
            .expect("a tol of 1e30 must converge at iteration 0");
        assert_eq!(
            step.iter_count, 0,
            "{variant:?}: the huge-tol scene must converge at iteration 0 so \
             x_final is the initial iterate; got iter_count {}",
            step.iter_count,
        );
        assert_eq!(
            step.x_final,
            want.to_vec(),
            "{variant:?}: initial iterate does not match the documented formula",
        );
        assert_eq!(
            step.x_final[0..9],
            SKELETON_REST[0..9],
            "{variant:?}: a CONSTRAINED DOF moved — the extrapolation must be \
             restricted to free_dof_indices, or a pinned DOF walks off its \
             prescribed position permanently (Newton never updates it back)",
        );
    }
}

/// The guess changes the PATH Newton walks, never the root it walks to.
///
/// All three variants solve the same `r(x) = 0`, so at a real tolerance they
/// must land on the same state. This is the property the whole knob rests on:
/// if it failed, `InitialGuess` would be a physics knob rather than a cost
/// knob, and no amount of iteration-count saving would be worth having.
#[test]
fn initial_guess_variants_converge_to_the_same_root() {
    const DT: f64 = 1.0e-2;
    const THETA: f64 = 1.0;
    /// Five digits below the `1e-10` residual tolerance's reach on this scene —
    /// loose enough not to pin bits, tight enough that a genuinely different
    /// root could not slip through.
    const SAME_ROOT_REL_TOL: f64 = 1.0e-8;

    let mut v_all = [0.0_f64; 12];
    v_all[9..12].copy_from_slice(&[0.03, -0.05, 0.07]);

    let x_prev = Tensor::from_slice(&SKELETON_REST, &[12]);
    let v_prev = Tensor::from_slice(&v_all, &[12]);
    let theta = Tensor::from_slice(&[THETA], &[1]);

    let solve = |guess: InitialGuess| {
        let solver = initial_guess_solver(guess, SolverConfig::skeleton().tol);
        solver
            .try_solve_impl(&x_prev, &v_prev, &theta, DT)
            .expect("every initial guess must converge on the skeleton scene")
            .0
            .x_final
    };

    let base = solve(InitialGuess::PreviousState);
    let base_norm = base.iter().map(|b| b * b).sum::<f64>().sqrt();
    for variant in [InitialGuess::Inertial, InitialGuess::InertialWithLoad] {
        let got = solve(variant);
        let diff = got
            .iter()
            .zip(base.iter())
            .map(|(a, b)| (a - b) * (a - b))
            .sum::<f64>()
            .sqrt();
        assert!(
            diff / base_norm < SAME_ROOT_REL_TOL,
            "{variant:?} converged to a DIFFERENT root than PreviousState: \
             relative separation {:.3e} exceeds {SAME_ROOT_REL_TOL:.0e}",
            diff / base_norm,
        );
    }
}

/// A MASSLESS model must not produce a non-finite first iterate.
///
/// `config.density = 0.0` zeroes every entry of `mass_per_dof` and collapses the
/// whole `M/Δt²` term, turning each step into a pure static root-find. It is a
/// supported configuration, not a mistake — `slender_bending_matches_analytic`
/// runs its measurements that way (`STATIC_DENSITY`).
///
/// ⚠ This is the case the FIRST version of `InertialWithLoad` got wrong. Its
/// safety argument covered only unreferenced vertices (auto-pinned, so they
/// never reach a free DOF) and missed that `density = 0` zeroes the mass of the
/// whole model at once. `Δt²·f_ext/m` was then `0/0 = NaN` on unloaded DOFs and
/// `±inf` on loaded ones. `‖r‖` is then `NaN`, `NaN < tol` is false so Newton
/// never converges, and the `NaN` reaches the tangent — verified by removing the
/// guard, which panics here in debug (`try_factor_free_tangent`'s
/// `max_diag > 0.0`) and in release loses that assert too. The original guard
/// was itself a `debug_assert!`, so **the fixture most likely to hit this was
/// also the one least able to report it.**
#[test]
fn initial_guess_with_load_degrades_gracefully_on_a_massless_model() {
    const HUGE_TOL: f64 = 1.0e30;
    const DT: f64 = 1.0e-2;
    const THETA: f64 = 1.0;

    let mut v_all = [0.0_f64; 12];
    v_all[9..12].copy_from_slice(&[0.03, -0.05, 0.07]);
    let x_prev = Tensor::from_slice(&SKELETON_REST, &[12]);
    let v_prev = Tensor::from_slice(&v_all, &[12]);
    let theta = Tensor::from_slice(&[THETA], &[1]);

    let massless = |guess: InitialGuess| {
        let mut cfg = SolverConfig::skeleton();
        cfg.initial_guess = guess;
        cfg.tol = HUGE_TOL;
        cfg.density = 0.0;
        let solver: SkeletonSolver = CpuNewtonSolver::new(
            Tet4,
            SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5)),
            NullContact,
            cfg,
            BoundaryConditions {
                pinned_vertices: vec![0, 1, 2],
                roller_vertices: Vec::new(),
                loaded_vertices: vec![(3, LoadAxis::AxisZ)],
            },
        );
        assert_eq!(
            solver.mass_per_dof[11], 0.0,
            "the premise of this test is a zero lumped mass at density = 0",
        );
        let (step, _) = solver
            .try_solve_impl(&x_prev, &v_prev, &theta, DT)
            .expect("a massless static solve at tol 1e30 must converge");
        // Without this the comparison below could pass because both variants
        // converged to the same ROOT after N iterations, rather than because they
        // produced the same `x⁰` — which is the property actually under test.
        assert_eq!(
            step.iter_count, 0,
            "the huge-tol scene must converge at iteration 0 so x_final is x⁰",
        );
        step.x_final
    };

    let with_load = massless(InitialGuess::InertialWithLoad);
    for (i, &x) in with_load.iter().enumerate() {
        assert!(
            x.is_finite(),
            "InertialWithLoad produced a non-finite x⁰[{i}] = {x} on a massless \
             model — the mass guard divided by zero",
        );
    }
    assert_eq!(
        with_load,
        massless(InitialGuess::Inertial),
        "with no mass there is no inertial term to predict against, so \
         InertialWithLoad must degrade to exactly Inertial rather than divide",
    );
}

// --- Rung 6: nodal reaction-force readout (`nodal_reaction_forces`) ---

/// The reaction readout returns correct NEWTONS, validated against the analytic
/// uniaxial solution (an INDEPENDENT oracle, not the FEM assembly).
///
/// Impose the homogeneous uniaxial-tension affine field `diag(λ, λt, λt)` (λt from
/// [`free_transverse_uniaxial`]) as full Dirichlet BCs on every boundary node of a
/// `Tet4` coupon; solve one static step. The reaction summed over the driven `+x`
/// face is the total axial force transmitted, which must equal the analytic
/// `cauchy_stress · deformed_area` (`σ · L² · λt²`), and its transverse components
/// must vanish (the free-transverse condition). This proves the public readout
/// (which the rung-6 soft↔rigid bond consumes) integrates the internal stress into
/// the right force, not just a self-consistent `−f_int`.
#[test]
#[allow(clippy::cast_possible_truncation)] // vertex indices sit far inside u32 range
fn nodal_reaction_matches_analytic_uniaxial_traction() {
    use crate::CpuTet4NHSolver;
    use crate::Vec3;
    use crate::material::{NeoHookean, free_transverse_uniaxial};
    use crate::mesh::{HandBuiltTetMesh, Mesh, VertexId};

    const L: f64 = 0.1;
    const N: usize = 4; // nz must be even
    const MU: f64 = 1.69e4;
    let mat = NeoHookean::from_lame(MU, 4.0 * MU);
    let field = MaterialField::uniform(MU, 4.0 * MU);

    let lam = 1.15_f64;
    let lat = free_transverse_uniaxial(&mat, lam).transverse_stretch;
    let affine = |p: Vec3| Vec3::new(p.x * lam, p.y * lat, p.z * lat);
    let on_boundary = |p: Vec3| {
        let e = 1e-9;
        p.x.abs() < e
            || (p.x - L).abs() < e
            || p.y.abs() < e
            || (p.y - L).abs() < e
            || p.z.abs() < e
            || (p.z - L).abs() < e
    };

    let mesh = HandBuiltTetMesh::uniform_block(N, L, &field);
    let rest: Vec<Vec3> = mesh.positions().to_vec();
    let n = mesh.n_vertices();
    let mut x_prev = vec![0.0_f64; 3 * n];
    let mut pinned = Vec::new();
    let mut plus_x_face = Vec::new();
    for (v, &p) in rest.iter().enumerate() {
        let target = affine(p);
        if on_boundary(p) {
            pinned.push(v as VertexId);
            if (p.x - L).abs() < 1e-9 {
                plus_x_face.push(v);
            }
        }
        x_prev[3 * v] = target.x;
        x_prev[3 * v + 1] = target.y;
        x_prev[3 * v + 2] = target.z;
    }

    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e3; // static (inertia negligible)
    let solver: CpuTet4NHSolver<HandBuiltTetMesh> = CpuNewtonSolver::new(
        Tet4,
        mesh,
        NullContact,
        cfg,
        BoundaryConditions::new(pinned, vec![]),
    );
    let step = solver.replay_step(
        &Tensor::from_slice(&x_prev, &[3 * n]),
        &Tensor::zeros(&[3 * n]),
        &Tensor::zeros(&[0]),
        cfg.dt,
    );
    assert!(
        step.final_residual_norm < cfg.tol,
        "static uniaxial solve must converge, residual {:.2e}",
        step.final_residual_norm
    );

    let react = solver.nodal_reaction_forces(&step.x_final, &x_prev, cfg.dt);
    // Reaction the constraint supplies on the +x face = the transmitted axial force.
    let f_face = plus_x_face.iter().fold(Vec3::zeros(), |acc, &v| {
        acc + Vec3::new(react[3 * v], react[3 * v + 1], react[3 * v + 2])
    });

    // Independent oracle: analytic Cauchy stress on the DEFORMED cross-section
    // (rest area L² scaled by the two transverse stretches λt²).
    let sigma = free_transverse_uniaxial(&mat, lam).cauchy_stress;
    let f_analytic = sigma * L * L * lat * lat;
    assert!(
        (f_face.x.abs() - f_analytic).abs() / f_analytic < 1e-6,
        "axial reaction {:.6} N ≠ analytic uniaxial force {f_analytic:.6} N",
        f_face.x.abs()
    );
    // Free-transverse: the driven face carries no shear/transverse reaction.
    assert!(
        crate::max_or_nan(f_face.y.abs(), f_face.z.abs()) / f_analytic < 1e-6,
        "transverse reaction not free: ({:.3e}, {:.3e}) N",
        f_face.y,
        f_face.z
    );

    // The readout is exactly `−f_int` (the documented contract).
    let mut f_int = vec![0.0; 3 * n];
    solver.assemble_global_int_force(&step.x_final, &x_prev, cfg.dt, &mut f_int);
    for (r, fi) in react.iter().zip(f_int.iter()) {
        assert_eq!(*r, -*fi, "nodal_reaction_forces must return −f_int exactly");
    }
}

// --- Rung 6d: constrained (Dirichlet) reaction sensitivity (lib smoke) ---

/// Lib-level check of the rung-6d building block `internal_force_tangent_matvec`
/// (`K·v = ∂f_int/∂x · v`) against a directional FD of `assemble_global_int_force`, plus
/// a finite/live smoke of `equilibrium_dirichlet_reaction_sensitivity`. The full
/// re-solve FD gate lives in `tests/dirichlet_reaction_sensitivity.rs`; this keeps the
/// new methods in the `--lib` coverage set and validates the matvec primitive in
/// isolation (FD-the-forward-intermediate).
#[test]
// Test-only lints: small usize loop indices/counts cast to f64 (lossless at these sizes)
// and exact-value asserts on analytically-known quantities (`rel`, `live`).
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::float_cmp
)]
fn dirichlet_reaction_matvec_and_sensitivity_lib_smoke() {
    use crate::mesh::{HandBuiltTetMesh, Mesh, VertexId};

    const L: f64 = 0.1;
    const N: usize = 2;
    const MU: f64 = 3.0e4;
    let field = MaterialField::uniform(MU, 4.0 * MU);
    let mesh = HandBuiltTetMesh::uniform_block(N, L, &field);
    let n = mesh.n_vertices();

    // Both z-faces pinned (the two-endplate bond), free interior.
    let pinned: Vec<VertexId> = mesh
        .positions()
        .iter()
        .enumerate()
        .filter(|(_, p)| p.z.abs() < 1e-9 || (p.z - L).abs() < 1e-9)
        .map(|(v, _)| v as VertexId)
        .collect();
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e3;
    cfg.max_newton_iter = 50;
    let solver: crate::CpuTet4NHSolver<HandBuiltTetMesh> = CpuNewtonSolver::new(
        Tet4,
        mesh.clone(),
        NullContact,
        cfg,
        BoundaryConditions::new(pinned, vec![]),
    );

    // Compress the top face 5% and solve to equilibrium (a non-trivial K).
    let mut x_prev = vec![0.0_f64; 3 * n];
    for (v, p) in mesh.positions().iter().enumerate() {
        x_prev[3 * v] = p.x;
        x_prev[3 * v + 1] = p.y;
        x_prev[3 * v + 2] = if (p.z - L).abs() < 1e-9 {
            p.z - 0.05 * L
        } else {
            p.z
        };
    }
    let x_final = solver
        .replay_step(
            &Tensor::from_slice(&x_prev, &[3 * n]),
            &Tensor::zeros(&[3 * n]),
            &Tensor::zeros(&[0]),
            cfg.dt,
        )
        .x_final;

    // (1) K·v vs a directional FD of f_int — the matvec primitive in isolation.
    let mut v = vec![0.0_f64; 3 * n];
    for (k, vi) in v.iter_mut().enumerate() {
        *vi = ((k % 7) as f64 - 3.0) * 0.1;
    }
    let kv = solver.internal_force_tangent_matvec(&x_final, &v);
    let eps = 1e-7;
    let xp: Vec<f64> = x_final.iter().zip(&v).map(|(a, d)| a + eps * d).collect();
    let xm: Vec<f64> = x_final.iter().zip(&v).map(|(a, d)| a - eps * d).collect();
    let (mut fp, mut fm) = (vec![0.0; 3 * n], vec![0.0; 3 * n]);
    solver.assemble_global_int_force(&xp, &x_prev, cfg.dt, &mut fp);
    solver.assemble_global_int_force(&xm, &x_prev, cfg.dt, &mut fm);
    let mut num = 0.0;
    let mut den = 0.0;
    for i in 0..3 * n {
        let fd = (fp[i] - fm[i]) / (2.0 * eps);
        num += (kv[i] - fd).powi(2);
        den += fd * fd;
    }
    let rel = (num / den.max(1e-300)).sqrt();
    assert!(rel < 1e-6, "K·v must match ∂f_int/∂x·v FD; rel = {rel:.3e}");

    // (2) reaction sensitivity: finite, live, and conserved (Σ dR ≈ 0 per axis).
    // Perturb the upper (top-face) pinned targets straight down.
    let mut dir = vec![0.0_f64; 3 * n];
    for (pv, p) in mesh.positions().iter().enumerate() {
        if (p.z - L).abs() < 1e-9 {
            dir[3 * pv + 2] = -1.0;
        }
    }
    let dr = solver.equilibrium_dirichlet_reaction_sensitivity(&x_final, cfg.dt, &dir);
    assert!(dr.iter().all(|x| x.is_finite()), "dR must be finite");
    let live = dr.iter().map(|x| x.abs()).fold(0.0, crate::max_or_nan);
    assert!(live > 1.0, "dR must be live (max |dR| = {live:.3e})");
}

// ── Rung 3b/4: the Tet10 unpin-trio + multi-Gauss-point dynamics gate ───────
//
// {free-DOF unpin + HRZ mass + Hessian-incidence widening} lands atomically:
// the moment a midside DOF is freed, its mass-diagonal `(k, k)` needs both a
// POSITIVE value (else an indefinite tangent) and a symbolic-pattern SLOT
// (else a factor pattern-mismatch). These gates prove all three on a uniform
// Tet10 mesh — midsides FREE, mass diagonal strictly POSITIVE (the HRZ
// landmine: naive row-sum lumping gives NEGATIVE Tet10 corner masses), and the
// free tangent factors PD (Llt, non-singular) at a small DYNAMIC dt. STATIC_DT
// would be mass-blind (`M/Δt² ≈ 0` swamps a bad mass), so the factor gate MUST
// run dynamically. Since rung 4 the freed midsides also carry REAL multi-Gauss-
// point stiffness (not the earlier stiffness-free scaffold); the tangent these
// gates factor is the full 10-node element stiffness + HRZ mass.

/// A small uniform Tet10 solver: enrich a `uniform_block` cube into a
/// [`Tet10Mesh`], pin its bottom face, and free everything above — corners
/// AND the (unpinned) midside nodes. Returns the solver plus the corner count
/// (every midside `VertexId` is `>= n_corners`). `config` lets a caller drive
/// a dynamic solve (e.g. gravity) since the config is fixed at construction.
fn build_tet10_block(config: SolverConfig) -> (CpuTet10NHSolver<Tet10Mesh>, usize) {
    let edge = 0.1;
    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let cube = HandBuiltTetMesh::uniform_block(2, edge, &field);
    let n_corners = cube.n_vertices();
    let positions = cube.positions().to_vec();
    // Pin the bottom layer (z ≈ 0); the rest — corners and midsides — is free.
    let pinned: Vec<VertexId> = (0..n_corners as VertexId)
        .filter(|&v| positions[v as usize].z < 0.25 * edge)
        .collect();
    assert!(!pinned.is_empty(), "fixture must clamp a bottom face");

    let tet10 = Tet10Mesh::from_tet4(&cube);
    let bc = BoundaryConditions {
        pinned_vertices: pinned,
        roller_vertices: Vec::new(),
        loaded_vertices: Vec::new(),
    };
    let solver = CpuNewtonSolver::new(Tet10, tet10, NullContact, config, bc);
    (solver, n_corners)
}

/// Flatten a solver's rest positions into a `3·n_vertices` DOF vector.
fn tet10_rest_dofs(solver: &CpuTet10NHSolver<Tet10Mesh>) -> Vec<f64> {
    let positions = solver.mesh.positions();
    let mut x = vec![0.0_f64; 3 * positions.len()];
    for (v, pos) in positions.iter().enumerate() {
        x[3 * v] = pos.x;
        x[3 * v + 1] = pos.y;
        x[3 * v + 2] = pos.z;
    }
    x
}

/// One Tet10 element with every corner at rest and one midside displaced, plus the
/// rest-position accessor. Shared by the inversion-sweep tests below.
fn single_tet10_all_corners_pinned() -> (CpuTet10NHSolver<Tet10Mesh>, Vec<f64>) {
    let tet4 = SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5));
    let tet10 = Tet10Mesh::from_tet4(&tet4);
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2, 3],
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );
    let rest = tet10_rest_dofs(&solver);
    (solver, rest)
}

/// A corner-inverted Tet10 whose every Gauss point is strongly positive must still
/// be rejected.
///
/// ⚠ This is the state that made moving the inversion slot to the Gauss points a
/// NARROWING as well as a widening. Sweeping the Gauss points is the point of the
/// change; sweeping them INSTEAD of the corner block let this through, and the
/// sibling slot abstains too — singular values are orientation-blind, so a corner
/// block of `diag(1, 1, -1)` reports `max_stretch_deviation = 0` against a bound of
/// `1.0`. A fully corner-inverted element passed the entire validity gate and the
/// solve returned `Ok` with it in the mesh.
///
/// It is also not exotic: the corners below are mirrored through `z = 0` and every
/// midside sits within a few element lengths (measured: max coordinate 2.5 edge
/// lengths, largest displacement from rest 4.1). `min_gauss_det_ratio` on this state
/// is about +170, i.e. the Gauss points are nowhere near the boundary — the corner
/// block alone is inverted.
///
/// ⚠ The gate no longer has a "corner-block half" to revert: it certifies `det J_def`
/// over the whole element, and the four reference corners are among the certificate's
/// coefficients **exactly**, so this class is subsumed rather than separately handled.
/// What this fixture still proves is that the class stays closed — a certificate is a
/// stronger claim than the two-stage check only if it actually rejects what that check
/// rejected.
#[test]
fn corner_inverted_tet10_is_rejected_even_when_every_gauss_point_is_positive() {
    let (solver, _rest) = single_tet10_all_corners_pinned();
    // Corners mirrored through z = 0; midsides displaced but interior.
    let x: Vec<f64> = vec![
        0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, -0.1, 0.25, 0.2, -0.2, 0.1808,
        -0.15, 0.2, 0.0124, 0.2466, 0.1807, -0.2, -0.004, -0.25, 0.25, -0.2, -0.25, -0.1999, -0.15,
        0.1028,
    ];

    // Premise: the Gauss points are all POSITIVE, so only the corner block can
    // reject this. Without this assertion the test would pass for the ordinary
    // reason and stop covering the class it names.
    let ratio = solver.min_gauss_det_ratio(&x);
    assert!(
        ratio > 0.0,
        "fixture no longer exercises the corner-only class: min Gauss det ratio is \
         {ratio}, so a Gauss point is inverted and the old five-point rule would have \
         rejected this state too"
    );

    let (tet_id, message) = validity_message(&solver, &x);
    assert_eq!(tet_id, 0);
    assert!(
        message.contains("inversion = det F ="),
        "expected the inversion slot, got: {message}"
    );
    // The certificate names the parametric point it EVALUATED non-positive. A gate
    // that had fallen back to sampling would have nothing to name here, because the
    // premise above says every sampled point is positive.
    assert!(
        message.contains("at xi = ("),
        "expected a certified refutation carrying its witness point — a sampled verdict \
         cannot produce one on this fixture, since every Gauss point accepts it. \
         Got: {message}"
    );
}

/// The sweep must cover EVERY element, not just the first.
///
/// ⚠ Every other fixture in this file is a single-element mesh, so gating only
/// `tet_id == 0` passed the entire sim-soft suite — 75 targets, zero failures. A
/// per-tet loop that silently stops after the first element is exactly the
/// fail-open shape the `assert_eq!` on the two geometry caches guards against
/// elsewhere in this gate, and nothing was watching the loop itself.
///
/// `two_tet_shared_face` gives tets `[0,1,2,3]` and `[1,2,3,4]`. Vertex 4 belongs
/// to the SECOND tet only, and the face `(1,2,3)` lies on the plane
/// `x + y + z = 0.1`, so moving vertex 4 from `0.24` to `0.03` on that sum pushes
/// it through the face and inverts tet 1 while tet 0 stays exactly at rest.
#[test]
fn the_sweep_covers_every_element_not_just_the_first() {
    let tet4 = HandBuiltTetMesh::two_tet_shared_face(&MaterialField::uniform(1.0e5, 4.0e5));
    let tet10 = Tet10Mesh::from_tet4(&tet4);
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: (0..5).collect(),
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );
    let mut x = tet10_rest_dofs(&solver);
    // Vertex 4 through the shared face: 0.08 -> 0.01 on each axis.
    x[12] = 0.01;
    x[13] = 0.01;
    x[14] = 0.01;

    let (tet_id, message) = validity_message(&solver, &x);
    assert_eq!(
        tet_id, 1,
        "the violator is the SECOND element; reporting tet 0 (or passing) means the \
         sweep is not covering every tet — got: {message}"
    );
    assert!(
        message.contains("inversion = det F"),
        "expected the inversion slot, got: {message}"
    );
}

/// A wholesale inversion must be **refuted**, not merely left uncertifiable.
///
/// ⚠ This replaces a first-violator-wins check on the Gauss index, which the
/// certificate has no analogue for — there is one verdict per element, not `G` of
/// them. The property worth keeping from that fixture is the fixture itself:
/// mirroring the whole element through `z = 0` makes `det J_def` negative at every
/// point, which is the case a bound-only certifier would answer
/// [`RestValidity::Undetermined`] on if its refutation path were broken (the bracket
/// alone proves nothing; only the evaluated corner values refute). Reading
/// `Undetermined` here would still fail the solve — it is fail-closed — so a plain
/// "the gate rejects it" assertion cannot see the difference. This names the verdict.
#[test]
fn a_uniformly_inverted_element_is_refuted_not_merely_uncertifiable() {
    let (solver, rest) = single_tet10_all_corners_pinned();
    // Negate every z: a uniform reflection, det F = -1 at all four Gauss points.
    let x: Vec<f64> = rest
        .iter()
        .enumerate()
        .map(|(i, &v)| if i % 3 == 2 { -v } else { v })
        .collect();

    let (_tet_id, message) = validity_message(&solver, &x);
    assert!(
        message.contains("at xi = ("),
        "a uniform reflection must be REFUTED with an evaluated witness, not reported \
         as uncertifiable — the refutation path is what distinguishes a proof from a \
         bound that happened to fail. Got: {message}"
    );
    // `F = diag(1, 1, -1)` everywhere, so the reported `det F` must be -1 to rounding.
    assert!(
        message.contains("det F = -1.000"),
        "a pure reflection has det F = -1 at every point of the element, so any other \
         value means the reported quantity is not det F. Got: {message}"
    );
}

/// The gate runs on a CURVED Tet10, reading the per-point Jacobian.
///
/// ⚠ Every other Tet10 fixture here is `Tet10Mesh::from_tet4`, i.e. straight-edged,
/// where `element_is_straight` short-circuits to the affine fast path and every
/// Gauss point shares one `|detJ|`. `mod.rs` states that on a curved element the
/// gate reads the genuine per-point `curved_gauss_geometry` Jacobian, and nothing
/// exercised that branch — the claim had zero coverage.
///
/// Scope, stated honestly: this pins that the gate FIRES correctly on a curved
/// element. It does not construct a state that inverts only under the curved
/// Jacobian and not the affine one — that would be the stronger test, and it is
/// not attempted here.
#[test]
fn the_gate_runs_on_a_curved_tet10() {
    let tet4 = SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5));
    let tet10 = Tet10Mesh::from_tet4(&tet4)
        .with_curved_midsides(|p| p + Vec3::new(0.015 * p.y, -0.01 * p.z, 0.012 * p.x));
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2, 3],
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );
    let rest = tet10_rest_dofs(&solver);

    // Premise, asserted rather than assumed: this fixture must actually be on the
    // CURVED path. `element_is_straight` compares midsides bit-for-bit against the
    // edge midpoints, and a displacement too small to change those bits would leave
    // the element classified straight — the test would then silently re-cover the
    // affine path every other fixture already covers. A straight element shares one
    // `|detJ|` across its Gauss points, so distinct weights are the observable.
    let weights: Vec<f64> = solver.gauss_geometries[0]
        .gauss
        .iter()
        .map(|(_, w)| *w)
        .collect();
    assert!(
        weights.iter().all(|w| w.is_finite()) && weights.windows(2).any(|w| w[0] != w[1]),
        "fixture is not on the curved path: all four Gauss weights are {weights:?}, \
         which is the affine fast path — increase the midside displacement"
    );

    // Rest state on a curved element must PASS — a curved rest configuration is
    // valid geometry, not an inversion. If this fails, the curved per-point
    // Jacobian is being built or read wrongly.
    let x_t = Tensor::from_slice(&rest, &[rest.len()]);
    let v_t = Tensor::zeros(&[rest.len()]);
    let theta = Tensor::zeros(&[0]);
    assert!(
        solver.try_replay_step(&x_t, &v_t, &theta, 1e-3).is_ok(),
        "a curved Tet10 at rest must satisfy the validity gate"
    );

    // Now fold it: negate every z, inverting the element under either Jacobian.
    let folded: Vec<f64> = rest
        .iter()
        .enumerate()
        .map(|(i, &v)| if i % 3 == 2 { -v } else { v })
        .collect();
    let (tet_id, message) = validity_message(&solver, &folded);
    assert_eq!(tet_id, 0);
    assert!(
        message.contains("inversion = det F"),
        "expected the inversion slot on a curved element, got: {message}"
    );
}

/// A corner-block inversion that every Gauss point accepts.
///
/// Isolates the corner-block stage: corners mirrored through `z = 0` so the
/// affine corner block reads -1.000, with midsides placed so every Gauss point
/// is strongly positive (+3.008, +31.806, +26.341, +16.035). This is the class
/// `main` gated all along, and which sweeping the Gauss points INSTEAD of the
/// corner block would have silently dropped.
///
/// ⚠ Overlaps `corner_inverted_tet10_...` in class, and is kept for its MARGINS:
/// the Gauss points here read +3.0 rather than +170, so a certificate that had
/// quietly widened its margin — certifying anything not strongly negative —
/// fails this fixture while passing the flagship. That is a different mutant
/// from the one the flagship catches, and it is the reason the redundancy is
/// worth its cost.
#[test]
fn a_corner_block_inversion_is_caught_when_the_gauss_sweep_accepts() {
    let (solver, _rest) = single_tet10_all_corners_pinned();
    let x: Vec<f64> = vec![
        0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, -0.1, 0.022_275, 0.004_123,
        0.062_635, 0.160_664, 0.062_528, 0.060_910, 0.084_516, -0.043_505, -0.137_927, 0.147_670,
        0.121_098, 0.058_131, 0.084_446, -0.081_337, -0.070_843, 0.031_283, -0.080_082, 0.134_754,
    ];

    // Premise: the Gauss points must abstain, or this duplicates the fixtures above.
    let ratio = solver.min_gauss_det_ratio(&x);
    assert!(
        ratio > 0.0,
        "fixture no longer isolates the corner-block stage: min Gauss det ratio \
         is {ratio}"
    );

    let (tet_id, message) = validity_message(&solver, &x);
    assert_eq!(tet_id, 0);
    assert!(
        message.contains("inversion = det F =") && message.contains("at xi = ("),
        "expected a certified refutation on the inversion slot — every Gauss point \
         accepts this fixture, so a sampled verdict could not reject it at all. \
         Got: {message}"
    );
}

/// ★ The REST half of the gate's pair, and the negative control that makes it
/// load-bearing: a solver built on a mesh that is folded **in its own rest
/// configuration** must fail, at rest.
///
/// ⚠ This class was unreachable before, and not because it does not occur — because
/// nothing could see it. `det F = det J_def / det J_rest`, and at rest `x_def == x_rest`
/// so `det F ≡ 1` at every point of every element, however folded the rest mesh is.
/// Every slot of the old gate read `det F`; so does `min_gauss_det_ratio`. The assertion
/// below that the ratio reads exactly `1.0` is not colour — it is the proof that no
/// deformed-configuration check, however exact, could have caught this. That is why the
/// rest certificate is taken separately in `new()` rather than inferred from the
/// deformed one.
///
/// The fold is the same move the deformed fixtures use — a midside reflected through
/// its edge's endpoint corner — applied to the mesh instead of to the state.
#[test]
fn a_rest_folded_mesh_is_rejected_even_though_det_f_is_one_everywhere() {
    let tet4 = SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5));
    // Edge (0, 1) runs (0,0,0) -> (0.1,0,0), so its midside sits at (0.05, 0, 0);
    // reflecting through corner 0 puts it a full edge length the wrong side.
    let straight_midside = Vec3::new(0.05, 0.0, 0.0);
    let tet10 = Tet10Mesh::from_tet4(&tet4).with_curved_midsides(|p| {
        if (p - straight_midside).norm() < 1e-12 {
            -p
        } else {
            p
        }
    });
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2, 3],
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );

    // The state under test is the REST state itself — no deformation at all.
    let rest = tet10_rest_dofs(&solver);
    let ratio = solver.min_gauss_det_ratio(&rest);
    assert!(
        (ratio - 1.0).abs() < 1e-12,
        "the deformed readout must be exactly 1.0 here, or this fixture is not \
         demonstrating the blind spot it claims: got {ratio}"
    );

    let (tet_id, message) = validity_message(&solver, &rest);
    assert_eq!(tet_id, 0, "the single element is the violator");
    assert!(
        message.contains("REST element is not orientation-valid"),
        "expected the rest-configuration verdict, not a deformed one — det F is 1 \
         everywhere here, so a deformed check has nothing to report. Got: {message}"
    );
}

/// ★★ The fixture that makes the rest certificate NECESSARY rather than merely
/// tidy: a rest mesh folded **between its own sample points**, evaluated at a
/// deformed state that is itself provably healthy.
///
/// ⚠ Read `a_rest_folded_mesh_is_rejected_even_though_det_f_is_one_everywhere`
/// first — it shows the rest fold is invisible at rest, but at rest the deformed
/// certificate refutes too, so it does not isolate which half fired. This one does.
/// The state handed to the gate is the STRAIGHT configuration, whose `det J_def` is
/// an affine constant and certifies outright, so the deformed half must pass. The
/// element is nonetheless materially inverted (`det F = det J_def / det J_rest < 0`
/// wherever the rest determinant is), and only the rest half can say so.
///
/// ⚠⚠ The old five-point check passes this state, and both of its halves are pinned
/// rather than argued. Its four Gauss values are `min_gauss_det_ratio`, asserted
/// positive in the search below — the fold sits between them. Its fifth, the affine
/// corner block, is the identity here because only a MIDSIDE moves: the corners of
/// the deformed state are bit-identical to the rest corners, asserted below, so
/// `F_corner = I` and `det = 1`. Deleting the rest certificate does not merely lose
/// an attribution, it returns the gate to `Ok` on a mesh carrying an inverted
/// element.
///
/// The amplitude is SEARCHED rather than hardcoded because the window is narrow —
/// too little and nothing is folded, too much and a Gauss point sees it and the
/// fixture stops isolating. A hardcoded value would silently leave the window under
/// any change to the element or its quadrature.
#[test]
fn a_rest_fold_between_the_sample_points_is_caught_at_a_healthy_deformed_state() {
    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let tet4 = SingleTetMesh::new(&field);
    let straight = Tet10Mesh::from_tet4(&tet4);
    let straight_dofs = {
        let positions = straight.positions();
        let mut x = vec![0.0_f64; 3 * positions.len()];
        for (v, pos) in positions.iter().enumerate() {
            x[3 * v] = pos.x;
            x[3 * v + 1] = pos.y;
            x[3 * v + 2] = pos.z;
        }
        x
    };
    // Edge (0, 1) runs (0,0,0) -> (0.1,0,0); its midside sits at (0.05, 0, 0). Pulling
    // it back along -x curves the map until `det J` dips negative near corner 0, while
    // the Stroud points — all strictly interior — stay positive for a while yet.
    let straight_midside = Vec3::new(0.05, 0.0, 0.0);
    let solver_with_pull = |pull: f64| -> CpuTet10NHSolver<Tet10Mesh> {
        let mesh = Tet10Mesh::from_tet4(&tet4).with_curved_midsides(|p| {
            if (p - straight_midside).norm() < 1e-12 {
                p - Vec3::new(pull, 0.0, 0.0)
            } else {
                p
            }
        });
        CpuNewtonSolver::new(
            Tet10,
            mesh,
            NullContact,
            SolverConfig::skeleton(),
            BoundaryConditions {
                pinned_vertices: vec![0, 1, 2, 3],
                roller_vertices: Vec::new(),
                loaded_vertices: Vec::new(),
            },
        )
    };

    let found = (1..=400u32).find_map(|step| {
        let pull = f64::from(step) * 0.000_25;
        let solver = solver_with_pull(pull);
        // The old check's own reading, at the state under test. `> 0` means every
        // sampled `det F` is positive — the five-point verdict is "healthy".
        let ratio = solver.min_gauss_det_ratio(&straight_dofs);
        if ratio <= 0.0 {
            return None;
        }
        validity_result(&solver, &straight_dofs)
            .err()
            .map(|failure| (pull, ratio, solver, failure))
    });

    let (pull, ratio, solver, failure) = found.expect(
        "no midside pull in the scanned window folds the REST element while leaving \
         every Gauss point positive — the window moved, and this fixture no longer \
         isolates the rest certificate from the deformed one",
    );

    // The fifth of the old check's five values. Only a midside was pulled, so the
    // deformed corners equal the rest corners and the affine corner block is the
    // identity — `det F = 1`, comfortably positive. Asserting the premise rather
    // than the determinant keeps the guard on the thing a future edit would break.
    let rest_positions = solver.mesh.positions();
    for v in 0..4usize {
        for k in 0..3usize {
            assert_eq!(
                straight_dofs[3 * v + k],
                rest_positions[v][k],
                "only a midside may move in this fixture: corner {v} differs from rest, \
                 so the affine corner block is no longer the identity and the old \
                 five-point check might have caught this after all"
            );
        }
    }

    // The deformed state is not merely unsampled-healthy, it is PROVABLY healthy:
    // the straight configuration's map is affine, so its `det J` is one positive
    // constant. Nothing the deformed certificate could say rejects this state.
    let nodes = element_node_ids::<NeoHookean, Tet10Mesh, 10>(&solver.mesh, 0);
    let x_def = SMatrix::<f64, 10, 3>::from_fn(|a, k| straight_dofs[3 * nodes[a] as usize + k]);
    assert!(
        Tet10.certify_orientation(&x_def).is_certified(),
        "the deformed state must certify, or the rest half is not what rejected this"
    );

    let SolverFailure::ValidityViolation { tet_id, message } = failure else {
        panic!("expected a validity violation, got: {failure:?}");
    };
    assert_eq!(tet_id, 0, "the single element is the violator");
    assert!(
        message.contains("REST element is not orientation-valid"),
        "at pull {pull} the five-point readout is {ratio} (healthy) and the deformed \
         state certifies, so ONLY the rest certificate can reject this. Got: {message}"
    );
}

/// ★ EVERY rest defect is recorded, not only the lowest-numbered one.
///
/// ⚠ White-box, and deliberately so. With [`InversionHandling`] carrying a single
/// variant the gate visits every element in ascending order and stops at the first
/// violator, so no *observable* behaviour distinguishes "keep the first defect" from
/// "keep them all" — which is exactly the reasoning an earlier revision of this
/// solver used to keep only the first.
///
/// It becomes observable the moment a material opts out of the orientation check: a
/// lower-numbered element the gate SKIPS would consume the only slot and hide a
/// higher-numbered one the gate does reach, and that element — invalid in its rest
/// configuration — would pass. `det F ≡ 1` at rest, so nothing else would catch it.
/// The invariant is pinned here because the behaviour cannot pin it yet.
#[test]
fn every_rest_defect_is_recorded_not_only_the_first() {
    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let tet4 = HandBuiltTetMesh::two_tet_shared_face(&field);
    let n_tets = tet4.n_tets();
    assert!(n_tets >= 2, "the fixture needs at least two elements");

    // Push every midside away from the origin until BOTH elements are folded in
    // their rest configuration. Scanned rather than hardcoded: the window between
    // "nothing folds" and "the curved Jacobian is singular and `new()` panics" is
    // not wide, and a constant would silently leave it under any fixture change.
    let solver_at = |scale: f64| -> CpuTet10NHSolver<Tet10Mesh> {
        let mesh = Tet10Mesh::from_tet4(&tet4).with_curved_midsides(|p| p * scale);
        CpuNewtonSolver::new(
            Tet10,
            mesh,
            NullContact,
            SolverConfig::skeleton(),
            BoundaryConditions {
                pinned_vertices: (0..tet4.n_vertices() as VertexId).collect(),
                roller_vertices: Vec::new(),
                loaded_vertices: Vec::new(),
            },
        )
    };

    let found = (1..=60u32).find_map(|step| {
        let solver = solver_at(1.0 + f64::from(step) * 0.05);
        (solver.rest_orientation_defects.len() >= 2).then_some(solver)
    });
    let solver = found.expect(
        "no midside scale in the scanned window folds two elements at once — the \
         fixture no longer distinguishes keeping every defect from keeping the first",
    );

    let ids: Vec<usize> = solver
        .rest_orientation_defects
        .iter()
        .map(|(t, _)| *t)
        .collect();
    assert!(
        ids.len() >= 2,
        "expected every folded element to be recorded, got {ids:?}"
    );
    // Ascending is not cosmetic: the gate binary-searches this list.
    assert!(
        ids.windows(2).all(|w| w[0] < w[1]),
        "the defect list must be strictly ascending by tet id for the gate's binary \
         search to find anything: {ids:?}"
    );
    assert!(
        ids.contains(&1),
        "a defect on an element OTHER than the first must survive — keeping only the \
         lowest-numbered one is the regression this pins. Got {ids:?}"
    );
}

/// ★★★ The identity the certified gate RESTS on, pinned against the function the
/// assembly actually uses.
///
/// `check_orientation` certifies `det J_def > 0` and concludes `det F > 0`. The whole
/// step between those is
///
/// ```text
///     det F = det J_def / det J_rest
/// ```
///
/// and until this existed nothing tested it. Every other fixture in this file is
/// sign-consistent under either reading — they feed states where both quantities go
/// negative together — so a `grad_x_n` built from the wrong configuration, or paired
/// with the wrong Gauss point, would leave all of them green while the gate certified
/// a quantity that is not `det F`. Both mutants were run: pairing `d_def[q]` with
/// `d_rest[0]` fails this test at Gauss point 1.
///
/// ⚠ It does NOT catch a transposed `grad_x_n`, and no determinant-based check can:
/// `det(Aᵀ) = det(A)`. That is a blind spot of the method and not of this fixture, and
/// it is harmless HERE for the same reason — the gate consumes nothing but
/// determinants, so a transpose cannot change its verdict either. A convention error
/// that would matter has to change a determinant, and those are what this catches.
///
/// This compares `deformation_gradient(x_def, grad_x_n).determinant()` — the tensor
/// `first_piola` is actually handed — against `Element::rest_jacobian_dets` evaluated
/// at the same Gauss point, on curved elements under asymmetric deformation. Symmetric
/// fixtures would not catch a transpose, so none are used.
#[test]
fn det_f_is_the_ratio_of_the_two_jacobian_determinants() {
    // Deliberately asymmetric in all three axes: a transposed `grad_x_n` gives the
    // same determinant on a symmetric element, so symmetry here would hide the defect
    // this test exists for.
    let base: [[f64; 3]; 4] = [
        [0.0, 0.0, 0.0],
        [1.3, 0.0, 0.0],
        [0.4, 0.9, 0.0],
        [0.2, 0.3, 1.7],
    ];
    // Midside offsets off the straight midpoints — a genuinely CURVED element, where
    // `det J` varies per Gauss point and the identity has something to say.
    let curve: [[f64; 3]; 6] = [
        [0.05, -0.03, 0.02],
        [-0.02, 0.06, 0.01],
        [0.03, 0.04, -0.05],
        [-0.04, 0.02, 0.03],
        [0.01, -0.05, 0.04],
        [0.02, 0.03, 0.06],
    ];

    let mut rest = [[0.0f64; 3]; 10];
    rest[..4].copy_from_slice(&base);
    for (i, &(a, b)) in TET10_EDGE_NODES.iter().enumerate() {
        for k in 0..3 {
            rest[4 + i][k] = 0.5f64.mul_add(base[a][k] + base[b][k], curve[i][k]);
        }
    }
    let x_rest = SMatrix::<f64, 10, 3>::from_fn(|a, k| rest[a][k]);
    assert!(
        Tet10.certify_orientation(&x_rest).is_certified(),
        "the fixture's rest element must be valid, or the ratio's denominator is not \
         the certified-positive quantity the gate relies on"
    );

    // ⚠ Non-vacuity, tracked and asserted below: a curved element (so `det J` varies
    // per Gauss point and the identity has something to say) and a population that
    // reaches BOTH signs of `det F` (so the sign-equivalence is exercised where it
    // matters, not only where everything is comfortably positive).
    let mut saw_negative = false;
    let mut saw_positive = false;

    // Several asymmetric deformations. ⚠ The last MIRRORS through `z = 0`, which is
    // what actually reaches a negative `det F` — an earlier revision instead scaled a
    // shear up and called the largest case "folding", and the `saw_negative` assertion
    // below caught that it never folded at all. Growing a smooth deformation does not
    // reliably invert an element; reflecting it does, by construction.
    for (label, scale, twist, mirror_z) in [
        ("mild", 0.05_f64, 0.02_f64, 1.0_f64),
        ("large", 0.30, 0.15, 1.0),
        ("mirrored through z = 0", 0.10, 0.05, -1.0),
    ] {
        let x_def = SMatrix::<f64, 10, 3>::from_fn(|a, k| {
            // Node index (0..10) and axis index (0..3) — both exact in f64; the lint
            // is about `usize` values that could exceed the mantissa, which these
            // cannot.
            #[allow(clippy::cast_precision_loss)]
            let (a_f, k_f) = (a as f64, k as f64);
            let shear = twist * a_f * (k_f + 1.0) * 0.031;
            let v = rest[a][k] + scale * (0.7 * rest[a][(k + 1) % 3] - 0.3 * rest[a][k]) + shear;
            if k == 2 { v * mirror_z } else { v }
        });

        let d_def = Tet10.rest_jacobian_dets(&x_def);
        let d_rest = Tet10.rest_jacobian_dets(&x_rest);
        assert!(
            d_rest.iter().any(|d| (d - d_rest[0]).abs() > 1e-9),
            "the rest element must be genuinely CURVED — a straight one has the same \
             det J at every Gauss point, and the identity is trivial there"
        );
        for (q, (xi, _w)) in Tet10.gauss_points().into_iter().enumerate() {
            let grad_xi = Tet10.shape_gradients(xi);
            // `J_rest(xi) = x_restT * grad_xi`, and `grad_x_n = grad_xi * J_rest^-1` —
            // the same composition `construct::curved_gauss_geometry` caches.
            let j_rest = x_rest.transpose() * grad_xi;
            let grad_x_n = grad_xi
                * j_rest
                    .try_inverse()
                    .expect("the certified rest element has a non-singular Jacobian");
            let det_f = deformation_gradient(&x_def, &grad_x_n).determinant();
            let ratio = d_def[q] / d_rest[q];
            assert!(
                (det_f - ratio).abs() <= 1e-9 * ratio.abs().max(1.0),
                "{label}, Gauss point {q}: det F = {det_f} but det J_def / det J_rest = \
                 {ratio}. The gate certifies the RATIO's numerator and concludes about \
                 det F; if these differ, it is certifying the wrong quantity"
            );
            // And the conclusion the gate actually draws, stated as a sign equivalence.
            assert_eq!(
                det_f > 0.0,
                d_def[q] > 0.0,
                "{label}, Gauss point {q}: with det J_rest = {} > 0 certified, the sign \
                 of det F must BE the sign of det J_def — that equivalence is what lets \
                 the gate bound one and conclude about the other",
                d_rest[q]
            );
            saw_negative |= det_f < 0.0;
            saw_positive |= det_f > 0.0;
        }
    }
    assert!(
        saw_negative && saw_positive,
        "the fixture must reach both signs of det F, or the sign equivalence is only \
         checked where it is easy: saw_negative = {saw_negative}, \
         saw_positive = {saw_positive}"
    );
}

/// A `Tet10` whose certificate can be switched to [`RestValidity::Undetermined`] after
/// the solver holding it has been constructed.
///
/// ⚠ A stub, and the only way to reach that arm of the gate. `Undetermined` means an
/// element grazes `det J = 0` too closely for the bracket to separate within the
/// subdivision budget, and it does not occur in geometry a solve produces: a search
/// over **200 000 random curved elements at curvatures from 0.20 to 0.60 returned
/// zero**. So the arm cannot be reached by any fixture — only injected.
///
/// The flag is shared rather than owned so the test can arm it *after* `new()` has
/// taken its rest certificate. Disarmed it delegates to `Tet10` exactly, which is what
/// lets construction succeed normally and isolates the deformed arm from the rest one.
#[derive(Clone)]
struct Tet10UndeterminedWhenArmed(std::sync::Arc<std::sync::atomic::AtomicBool>);

impl Element<10, 4> for Tet10UndeterminedWhenArmed {
    fn shape_functions(&self, xi: Vec3) -> nalgebra::SVector<f64, 10> {
        Tet10.shape_functions(xi)
    }
    fn shape_gradients(&self, xi: Vec3) -> SMatrix<f64, 10, 3> {
        Tet10.shape_gradients(xi)
    }
    fn gauss_points(&self) -> [(Vec3, f64); 4] {
        Tet10.gauss_points()
    }
    fn certify_orientation(&self, x: &SMatrix<f64, 10, 3>) -> crate::element::RestValidity {
        if self.0.load(std::sync::atomic::Ordering::Relaxed) {
            crate::element::RestValidity::Undetermined
        } else {
            Tet10.certify_orientation(x)
        }
    }
}

/// ★ `Undetermined` is read as a VIOLATION — absence of a proof is not a proof.
///
/// ⚠ The one arm of the gate no fixture can reach (see
/// [`Tet10UndeterminedWhenArmed`]), and therefore the one a mutation sweep found
/// unguarded: flipping it to `Ok(())` passed the entire suite. That is the fail-OPEN
/// direction on a state the gate's own docs call "not one to integrate over", so it is
/// pinned by injection rather than left to the argument that it cannot happen.
#[test]
fn an_uncertifiable_element_is_read_as_a_violation() {
    let armed = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let tet4 = SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5));
    let solver: CpuNewtonSolver<
        Tet10UndeterminedWhenArmed,
        Tet10Mesh,
        NullContact,
        NeoHookean,
        10,
        4,
    > = CpuNewtonSolver::new(
        Tet10UndeterminedWhenArmed(std::sync::Arc::clone(&armed)),
        Tet10Mesh::from_tet4(&tet4),
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: vec![0, 1, 2, 3],
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );

    // Disarmed through construction, so the REST certificate succeeded and the rest
    // arm of the gate is silent — whatever fires below is the deformed arm.
    let rest = {
        let positions = solver.mesh.positions();
        let mut x = vec![0.0_f64; 3 * positions.len()];
        for (v, pos) in positions.iter().enumerate() {
            x[3 * v] = pos.x;
            x[3 * v + 1] = pos.y;
            x[3 * v + 2] = pos.z;
        }
        x
    };
    assert!(
        solver.check_validity_at_step_start(&rest).is_ok(),
        "disarmed, the rest state must pass — otherwise this test is measuring the rest \
         arm and not the one it names"
    );

    armed.store(true, std::sync::atomic::Ordering::Relaxed);
    let Err(SolverFailure::ValidityViolation { tet_id, message }) =
        solver.check_validity_at_step_start(&rest)
    else {
        panic!("an uncertifiable element must fail the gate, not pass it");
    };
    assert_eq!(tet_id, 0, "the single element is the violator");
    assert!(
        message.contains("could not be certified either way"),
        "expected the uncertifiable verdict on the inversion slot, got: {message}"
    );
}

/// The four reference corners in parametric coordinates, in this crate's corner
/// convention (local node 0 is the `1 - xi - eta - zeta` complement). Mirrors
/// `element::validity`'s private `REFERENCE_SIMPLEX`; kept local rather than made
/// public, because a test asserting on a witness point should state the convention
/// it expects rather than import agreement with the thing under test.
const REFERENCE_SIMPLEX_VERTICES: [Vec3; 4] = [
    Vec3::new(0.0, 0.0, 0.0),
    Vec3::new(1.0, 0.0, 0.0),
    Vec3::new(0.0, 1.0, 0.0),
    Vec3::new(0.0, 0.0, 1.0),
];

/// The step-start gate's verdict on `x`, asked directly.
///
/// [`validity_message`] drives a whole `try_replay_step`, which is right for fixtures
/// asserting the failure reaches a caller. This one asks the gate, so a fixture that
/// scans many candidate meshes does not pay a Newton loop per candidate.
fn validity_result(solver: &CpuTet10NHSolver<Tet10Mesh>, x: &[f64]) -> Result<(), SolverFailure> {
    solver.check_validity_at_step_start(x)
}

/// Run the step-start gate on `x` and return the `ValidityViolation` message, or panic
/// with what came back instead.
///
/// The failure arm formats the whole `SolverFailure` (it derives `Debug`) so a regression
/// reports `x_partial` and `last_iter` too. The `Ok` type `NewtonStep<Tape>` is not
/// `Debug`, which is why the match cannot collapse to `expect_err`.
fn validity_message(solver: &CpuTet10NHSolver<Tet10Mesh>, x: &[f64]) -> (usize, String) {
    let x_t = Tensor::from_slice(x, &[x.len()]);
    let v_t = Tensor::zeros(&[x.len()]);
    let theta = Tensor::zeros(&[0]);
    match solver.try_replay_step(&x_t, &v_t, &theta, 1e-3) {
        Err(SolverFailure::ValidityViolation { tet_id, message }) => (tet_id, message),
        Err(other) => panic!(
            "expected ValidityViolation, got {other:?} — an inverted or non-finite Gauss \
             point surfacing as anything else (an ArmijoStall blaming the tangent, most \
             of all) is exactly the misattribution this gate closes"
        ),
        Ok(_) => panic!("an inverted Gauss point must not solve"),
    }
}

/// A Tet10 inversion that the corner block **structurally cannot see** must be gated —
/// at *every* Gauss point, not just the first one visited.
///
/// Construction makes the blindness structural rather than incidental: all four corners
/// are left at their rest coordinates, and the corner-block `F` is a function of those
/// four nodes alone, so no midside move can perturb it. It therefore reads the rest
/// configuration (the identity, up to the floating-point of `j_0.try_inverse()`) — far
/// from both corner-block slots' thresholds — while the quadratic map folds through
/// itself at an interior Gauss point.
///
/// **Every corner is covered, and that is the point.** Reflecting the midside of an edge
/// through one of its endpoints folds the element at that corner, so the table walks all
/// four and asserts the WITNESS POINT reported each time. A certifier that named a fixed
/// point, or the wrong corner, passes any single row and fails the table.
///
/// ⚠ This used to walk the four Stroud points and assert the reported Gauss INDEX, against
/// a mutant that inspected only `gauss[0]`. The gate no longer has indices to report — it
/// returns one verdict per element — so the mutant is gone and the property that replaced
/// it is a stronger one: the witness is a point the determinant was *evaluated*
/// non-positive at, and the four reference corners are coefficients of the certificate
/// exactly, so each row's fold has a predictable, distinct witness.
///
/// `min_gauss_det_ratio` pins the premise. It is a genuinely different code path (it
/// evaluates `Element::rest_jacobian_dets` on raw node coordinates and never reads
/// `gauss_geometries` or the cached `j_0_inv`), so it catches a wiring or caching error in
/// the gate — but it shares `Tet10::shape_gradients` and `Tet10::gauss_points`, so it is
/// *not* independent evidence against a common-mode error in those. Its own closed-form
/// validation sits in the test below.
///
/// Pre-sweep, this state reached `first_piola`, which takes `ln(det F)` of a negative
/// determinant and returns `NaN`. Measured against `origin/main` at `7dc94aad`, the 30-DOF
/// fixture reproduces the anatomical failure signature: in `--release`, `sim-soft: faer LU
/// fallback fired ... (free residual norm NaN)` followed by an `ArmijoStall` carrying
/// `last_iter: 0, last_r_norm: NaN` (plus its `x_partial`); in the debug/test profile it
/// trips `try_factor_free_tangent`'s `max diagonal entry must be positive (got 0)` first,
/// because folding an all-NaN diagonal with `f64::max` yields `0`. Both blame the linear
/// algebra for an inverted element.
#[test]
fn tet10_midside_inversion_is_gated_at_every_corner() {
    // (edge index, endpoint corner to reflect that edge's midside through). Reflecting
    // through `corner` folds the element at that corner, so this covers all four.
    for (edge, corner) in [(0_usize, 0_usize), (1, 1), (5, 2), (3, 3)] {
        let (solver, rest) = single_tet10_all_corners_pinned();
        let mut x = rest.clone();

        let (a, b) = TET10_EDGE_NODES[edge];
        assert!(
            corner == a || corner == b,
            "edge {edge} = ({a}, {b}) does not touch corner {corner}; the reflection below \
             is only a full-edge-length move when the corner is an endpoint"
        );
        let node = 4 + edge;
        for k in 0..3 {
            let v_corner = x[3 * corner + k];
            // Reflect through the corner: one full edge length past it.
            x[3 * node + k] = 2.0f64.mul_add(v_corner, -x[3 * node + k]);
        }

        assert_eq!(
            &x[..12],
            &rest[..12],
            "guard for future edits to this fixture: only a MIDSIDE may move. The corner \
             block reads corners alone, so moving one would destroy the blindness the \
             test is built on"
        );
        let ratio = solver.min_gauss_det_ratio(&x);
        assert!(
            ratio < 0.0,
            "fixture premise (edge {edge}, corner {corner}): the reflected midside must \
             invert a Gauss point, got ratio {ratio}"
        );

        let (tet_id, message) = validity_message(&solver, &x);
        assert_eq!(tet_id, 0, "the single element is the violator");
        assert!(
            message.contains("inversion = det F"),
            "must fail on the inversion slot, got: {message}"
        );
        // The mutant-killer: pins WHICH point reported. The four reference corners are
        // coefficients of the certificate exactly, so reflecting a midside through
        // `corner` must be refuted AT that corner's parametric vertex — a certifier
        // that reported a fixed point, or the wrong corner, cannot pass the whole table.
        let vertex = REFERENCE_SIMPLEX_VERTICES[corner];
        let expected = format!(
            "at xi = ({:.4}, {:.4}, {:.4})",
            vertex.x, vertex.y, vertex.z
        );
        assert!(
            message.contains(&expected),
            "expected the violation to name corner {corner}'s parametric vertex \
             (\"{expected}\"), got: {message}"
        );
    }
}

/// A non-finite state must fail closed on the inversion slot, not slip through it —
/// **on both element types**.
///
/// `det F` of a `NaN` configuration is `NaN`, and every float comparison against `NaN` is
/// false, so the pre-sweep `det_f <= 0.0` predicate passed it straight through to
/// `first_piola`. This is the one inversion-slot verdict that changed for **Tet4** as well
/// as Tet10 — everything else about the Tet4 path is bit-identical — so both are pinned
/// here rather than leaving the linear element's behaviour to the argument that its `F` is
/// the same tensor.
///
/// What the un-gated state does next depends on the profile, which is why this test
/// asserts the gate rather than the downstream symptom: in `--release` it reaches the
/// backtrack budget and reports an `ArmijoStall` blaming the tangent; under the debug/test
/// profile `try_factor_free_tangent`'s `max diagonal entry must be positive (got 0)`
/// debug-assert fires first. Both misattribute a bad state to the linear algebra.
#[test]
fn non_finite_state_is_rejected_by_the_inversion_gate() {
    let (solver, rest) = single_tet10_all_corners_pinned();
    let mut x = rest;
    x[12] = f64::NAN;

    let (tet_id, message) = validity_message(&solver, &x);
    assert_eq!(tet_id, 0, "Tet10: the single element is the violator");
    assert!(
        message.contains("inversion = det F"),
        "Tet10: a non-finite det F must be reported on the inversion slot, got: {message}"
    );

    // Tet4: same predicate, same slot. `build` yields a one-element linear solver over
    // `SingleTetMesh`; corner 3's z-coordinate is `x[11]`.
    let tet4 = build(BoundaryConditions {
        pinned_vertices: vec![0, 1, 2],
        roller_vertices: Vec::new(),
        loaded_vertices: Vec::new(),
    });
    let mut x4 = vec![0.0_f64; 12];
    x4[3] = 0.1;
    x4[7] = 0.1;
    x4[11] = f64::NAN;
    let x_t = Tensor::from_slice(&x4, &[x4.len()]);
    let v_t = Tensor::zeros(&[x4.len()]);
    let theta = Tensor::zeros(&[0]);
    match tet4.try_replay_step(&x_t, &v_t, &theta, 1e-3) {
        Err(SolverFailure::ValidityViolation { tet_id, message }) => {
            assert_eq!(tet_id, 0, "Tet4: the single element is the violator");
            assert!(
                message.contains("inversion = det F"),
                "Tet4: a non-finite det F must be reported on the inversion slot, got: \
                 {message}"
            );
        }
        Err(other) => panic!("Tet4: expected ValidityViolation on a NaN state, got {other:?}"),
        Ok(_) => panic!("Tet4: a non-finite det F must not solve"),
    }
}

/// The one class of state that goes from **`Ok` to `Err`**, rather than being
/// re-attributed: an inverted element none of whose DOFs are free.
///
/// Everything else this gate newly rejects was already failing — noisily, with the wrong
/// diagnosis. This case genuinely *converged* before. `free_residual_norm` sums only
/// `free_dof_indices`, and a fully-pinned element scatters its `NaN` internal force
/// exclusively to pinned entries, so the residual never sees it: `r_norm` stays finite,
/// `r_norm < tol` succeeds at iteration 0, and the solve returns `Ok` with a folded
/// element inside it. The element is also absent from the tangent (`assemble_free_hessian_triplets`
/// drops entries with no free index), so nothing else notices either.
///
/// Pinning all ten nodes is what makes it fully pinned — `construct` deliberately leaves
/// midsides free for `N > 4`, so pinning only the four corners would leave six free
/// NODES, i.e. **18** free DOFs, and put the `NaN` back into the residual.
///
/// ⚠ The `n_free == 0` premise is asserted below, not assumed. Without that line,
/// changing the pinned set to the four corners leaves this test passing as a silent
/// duplicate of the Gauss-sweep test — still green, no longer covering the
/// `Ok` → `Err` class it is named for.
#[test]
fn fully_pinned_inverted_element_no_longer_converges() {
    let tet4 = SingleTetMesh::new(&MaterialField::uniform(1.0e5, 4.0e5));
    let tet10 = Tet10Mesh::from_tet4(&tet4);
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: (0..10).collect(),
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );

    // The premise, asserted rather than assumed: this test covers the `Ok` -> `Err`
    // class ONLY while the element has no free DOFs. Pin the four corners instead of
    // all ten and `n_free` becomes 18, at which point this silently degenerates into
    // a duplicate of the Gauss-sweep test — passing, and covering nothing new.
    assert_eq!(
        solver.n_free, 0,
        "fixture no longer fully pinned: n_free = {}, so the NaN reaches the residual \
         and this stops testing the Ok -> Err class",
        solver.n_free
    );

    let rest = tet10_rest_dofs(&solver);
    let mut x = rest;
    // Same reflection `tet10_midside_inversion_is_gated_at_every_corner` uses: midside 4
    // through corner 0, inverting the
    // Gauss point nearest it.
    x[12] = -0.05;
    assert!(
        solver.min_gauss_det_ratio(&x) < 0.0,
        "fixture premise: the state must be inverted at a Gauss point"
    );

    let (tet_id, message) = validity_message(&solver, &x);
    assert_eq!(tet_id, 0, "the single element is the violator");
    assert!(
        message.contains("inversion = det F"),
        "must fail on the inversion slot, got: {message}"
    );
}

/// The gate must leave **Tet4** verdicts exactly where they were.
///
/// This is the back-compat half, and until it was written nothing exercised it: every other
/// validity test in the crate trips `max_stretch_deviation`, so no test fired the inversion
/// branch on a linear element at all.
///
/// ⚠ The reason it holds has been REPLACED, not merely reworded. It used to be that the
/// swept `F` was bit-identical to the corner block (`Tet4::shape_gradients` discards its
/// `xi`, `G == 1`, both gradients post-multiplied by the same `j_0_inv`). The gate no
/// longer builds `F` from a cached gradient at all. It now holds because
/// `det F = det J_def / det J_rest`, both are single constants for an affine map, and the
/// rest determinant is certified strictly positive — so the sign of the certified quantity
/// is the sign of `det F`, exactly as before.
///
/// Both signs of the boundary are covered deliberately. Corner 3 pushed *through* the
/// opposite face gives `det F < 0`; corner 3 laid *onto* that face gives `det F == 0`,
/// which pins the `<=` in the predicate — under a `< 0.0` mutant the degenerate state
/// would instead reach `invert_transpose` and panic as a singular `F`.
#[test]
fn tet4_rejects_negative_and_zero_det_f_on_the_inversion_slot() {
    for (label, z3, expect_sign) in [
        ("mirrored through the opposite face", -0.1_f64, "negative"),
        ("collapsed onto the opposite face", 0.0_f64, "zero"),
        // ⚠ This third case is what makes the test sensitive to gate ORDER.
        // At z3 = -0.1 the corner block is `diag(1, 1, -1)`, whose singular
        // values are all 1, so `max_stretch_deviation = 0` and the stretch slot
        // ABSTAINS — the inversion slot wins whatever order the two run in, and
        // moving the sweep after the stretch check passed the entire suite. At
        // z3 = -0.3 the stretch slot would also fire (σ = [3, 1, 1], deviation
        // 2.0 against a bound of 1.0), so which slot NAMES the violation is
        // decided purely by the documented order.
        (
            "mirrored far enough that the stretch slot would also fire",
            -0.3_f64,
            "negative",
        ),
    ] {
        let solver = build(BoundaryConditions {
            pinned_vertices: vec![0, 1, 2],
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        });
        // SingleTetMesh corners: v0 origin, v1..v3 at 0.1 along x/y/z. The face
        // (v0, v1, v2) is the plane z = 0, so corner 3's z alone sets the orientation.
        let mut x = vec![0.0_f64; 12];
        x[3] = 0.1;
        x[7] = 0.1;
        x[11] = z3;

        let x_t = Tensor::from_slice(&x, &[x.len()]);
        let v_t = Tensor::zeros(&[x.len()]);
        let theta = Tensor::zeros(&[0]);
        match solver.try_replay_step(&x_t, &v_t, &theta, 1e-3) {
            Err(SolverFailure::ValidityViolation { tet_id, message }) => {
                assert_eq!(tet_id, 0, "{label}: the single element is the violator");
                assert!(
                    message.contains("inversion = det F"),
                    "{label}: a {expect_sign} det F must be reported on the inversion \
                     slot, got: {message}"
                );
            }
            Err(SolverFailure::ArmijoStall { .. }) => panic!(
                "{label}: a {expect_sign} det F surfaced as ArmijoStall, not \
                 ValidityViolation — a Tet4 verdict changed"
            ),
            Err(SolverFailure::NewtonIterCap { .. }) => panic!(
                "{label}: a {expect_sign} det F surfaced as NewtonIterCap — a Tet4 \
                 verdict changed"
            ),
            Err(SolverFailure::DoublyFailedFactor { .. }) => panic!(
                "{label}: a {expect_sign} det F surfaced as DoublyFailedFactor — a Tet4 \
                 verdict changed"
            ),
            Ok(_) => panic!("{label}: a {expect_sign} det F must not solve"),
        }
    }
}

/// `min_gauss_det_ratio` validated against configurations whose answer is known in closed
/// form, before it is trusted on a deformed anatomical mesh.
///
/// Three cases, each pinning a different property:
/// - the **rest** configuration is exactly `1.0` (the ratio is against rest, so this is the
///   only value it can take — a scale-invariance check on the whole formulation);
/// - a **uniform dilation** by `s` gives exactly `s³`, because the Jacobian determinant is a
///   volume ratio — this is what proves the readout tracks deformation rather than reporting
///   a constant;
/// - a **mirror** gives a negative ratio, which is the inversion case the gate exists to catch.
#[test]
fn min_gauss_det_ratio_is_one_at_rest_and_cubes_a_uniform_dilation() {
    let (solver, _) = build_tet10_block(SolverConfig::skeleton());
    let rest = tet10_rest_dofs(&solver);
    let at_rest = solver.min_gauss_det_ratio(&rest);
    assert!(
        (at_rest - 1.0).abs() < 1e-12,
        "the rest configuration must give exactly 1.0, got {at_rest}"
    );

    for s in [0.5_f64, 1.5] {
        let scaled: Vec<f64> = rest.iter().map(|v| v * s).collect();
        let got = solver.min_gauss_det_ratio(&scaled);
        assert!(
            (got - s.powi(3)).abs() < 1e-9,
            "a uniform dilation by {s} must give s³ = {}, got {got}",
            s.powi(3)
        );
    }

    // Mirror through the x = 0 plane: every element turns inside out.
    let mirrored: Vec<f64> = rest
        .iter()
        .enumerate()
        .map(|(i, v)| if i % 3 == 0 { -v } else { *v })
        .collect();
    let got = solver.min_gauss_det_ratio(&mirrored);
    assert!(
        got < 0.0,
        "a mirrored configuration must report an inverted element (negative ratio), got {got}"
    );

    // A single NaN vertex coordinate must propagate NaN rather than being dropped by f64::min.
    let mut with_nan = rest;
    with_nan[0] = f64::NAN;
    assert!(
        solver.min_gauss_det_ratio(&with_nan).is_nan(),
        "a NaN coordinate must produce NaN min_gauss_det_ratio"
    );
}

/// The unpin: a Tet10 solve must FREE the midside DOFs (rung 3a auto-pinned
/// them). At least one free DOF must belong to a midside vertex, and every
/// free DOF must round-trip through `full_to_free_idx`.
#[test]
fn tet10_midside_dofs_are_freed() {
    let (solver, n_corners) = build_tet10_block(SolverConfig::skeleton());
    let free_midside_dofs = solver
        .free_dof_indices
        .iter()
        .filter(|&&d| d / 3 >= n_corners)
        .count();
    assert!(
        free_midside_dofs > 0,
        "rung 3b must FREE the midside DOFs, but none appear in free_dof_indices \
         (n_corners = {n_corners}, n_free = {})",
        solver.n_free,
    );
    for &d in &solver.free_dof_indices {
        assert!(
            solver.full_to_free_idx[d].is_some(),
            "free DOF {d} must round-trip through full_to_free_idx",
        );
    }
}

/// The HRZ landmine: naive Tet10 row-sum lumping gives NEGATIVE corner masses
/// → indefinite tangent → Cholesky failure. This uniform block has no orphan
/// vertices, so every DOF's lumped mass must be strictly positive.
#[test]
fn tet10_mass_diagonal_is_strictly_positive() {
    let (solver, _) = build_tet10_block(SolverConfig::skeleton());
    for (i, &m) in solver.mass_per_dof.iter().enumerate() {
        assert!(
            m > 0.0,
            "mass_per_dof[{i}] = {m} is not strictly positive — HRZ lumping must \
             keep every Tet10 nodal mass positive (naive row-sum goes negative on \
             corners)",
        );
    }
}

/// The construct + FACTOR gate: the Tet10 free-DOF tangent (the multi-Gauss-
/// point element stiffness over all 10 nodes — rung 4 — plus HRZ mass) must
/// factor PD — the `Llt` happy path, NOT the `Lu` rescue — at a small DYNAMIC
/// dt. It guards two failure modes: (1) a symbolic/numeric sparsity-pattern
/// disagreement (a symbolic entry the numeric never fills corrupts faer's read
/// → spurious non-PD → Lu fallback — the rung-3b `is_llt` landmine, now that
/// rung 4 fills the corner↔midside blocks the symbolic must match); and (2) a
/// non-positive HRZ mass diagonal — the small dt keeps `M/Δt²` significant so a
/// negative nodal mass surfaces as non-PD even where the real stiffness would
/// otherwise dominate (at `STATIC_DT` the mass term ≈ 0 and this would be
/// mass-blind). Stiffness *correctness* (vs a stiffness-free element) is the
/// separate job of `tet10_multigp_tangent_matches_bt_d_b_reference`.
#[test]
fn tet10_free_tangent_factors_pd_at_dynamic_dt() {
    // Small + dynamic: `M/Δt²` is significant (STATIC_DT ≈ 1.0 would swamp it).
    let dt = 1.0e-3;
    let (solver, _) = build_tet10_block(SolverConfig::skeleton());
    let x_rest = tet10_rest_dofs(&solver);

    let triplets = solver.assemble_free_hessian_triplets(&x_rest, None, dt);
    let mut lm_state = LmState::disabled();
    let factor = solver.factor_free_tangent(&triplets, &mut lm_state, "rung 3b/4 dynamics gate");
    assert!(
        factor.is_llt(),
        "the Tet10 free tangent must factor PD (Llt) at a small dynamic dt — an Lu \
         fallback means the HRZ mass diagonal is non-positive, or the symbolic incidence \
         and the numeric multi-Gauss-point stiffness assembly disagree on the sparsity \
         pattern (a superset symbolic entry corrupts faer's numeric read)",
    );
}

/// End-to-end forward path: a dynamic `replay_step` under gravity must
/// converge (non-singular through every Newton factor) on the Tet10 mesh, with
/// the freed midsides carried by the real multi-Gauss-point element stiffness
/// (rung 4) plus their HRZ mass. A singular midside would trip the
/// LU-doubly-failed panic instead.
#[test]
fn tet10_dynamic_replay_step_converges() {
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e-3; // small dynamic dt (mass-significant)
    cfg.gravity_z = -9.81; // non-zero residual at rest → the solve actually factors
    let (solver, _) = build_tet10_block(cfg);

    let rest = tet10_rest_dofs(&solver);
    let n_dof = rest.len();
    let x_prev = Tensor::from_slice(&rest, &[n_dof]);
    let v_prev = Tensor::zeros(&[n_dof]);
    let theta = Tensor::zeros(&[0]);

    // Forward-only: `replay_step` never touches the differentiable adjoint.
    let step = solver.replay_step(&x_prev, &v_prev, &theta, cfg.dt);
    assert_eq!(step.x_final.len(), n_dof);
    assert!(
        step.x_final.iter().all(|x| x.is_finite()),
        "Tet10 dynamic solve must produce a finite converged state",
    );
}

// ── Rung 4: multi-Gauss-point stiffness CORRECTNESS ────────────────────────
//
// The rung-3b gates prove the freed Tet10 tangent FACTORS (non-singular) — but a
// stiffness-free element factors too, because its `M/Δt²` mass diagonal alone is
// PD. The rung-4 gate proves the assembled Tet10 stiffness is the CORRECT element
// stiffness. A single Tet10 element's production elastic tangent at rest (F = I)
// must equal an independent Bᵀ·D·B reference (the rung-1 `element_stiffness`
// convention), because NeoHookean's ∂P/∂F at F = I is exactly the linear isotropic
// elasticity tensor `λ δ_iJ δ_kL + μ(δ_ik δ_JL + δ_iL δ_Jk)`. This reconciles the
// production 9×9-material-tangent / BF-5-flattening assembler against the Voigt
// `[xx, yy, zz, xy, yz, zx]` convention (rung-1 carry-forward — the strain
// convention cannot drift) and, being a full magnitude match over all 10 nodes and
// 4 Gauss points, would catch a stiffness-free element, a wrong assembly-level Gauss
// weight, or a mis-integrated corner↔midside block. It does NOT catch a bug INSIDE
// the shared element primitives (`gauss_points` / `shape_gradients` — those are the
// rung-1 element tests' job) nor a consistent node PERMUTATION (a similarity
// transform `PKPᵀ` is invisible to this magnitude match — that is the rung-5b
// asymmetric-patch gate's job).

const RECON_E: f64 = 1.0;
const RECON_NU: f64 = 0.3;

/// Isotropic linear-elastic 6×6 Voigt `[xx, yy, zz, xy, yz, zx]` (engineering
/// shear) constitutive matrix — the same convention `element/tet10.rs`'s rung-1
/// `element_stiffness` uses.
fn voigt_elasticity(e: f64, nu: f64) -> nalgebra::SMatrix<f64, 6, 6> {
    let lambda = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let mu = e / (2.0 * (1.0 + nu));
    let mut d = nalgebra::SMatrix::<f64, 6, 6>::zeros();
    for a in 0..3 {
        for b in 0..3 {
            d[(a, b)] = lambda;
        }
        d[(a, a)] += 2.0 * mu;
        d[(3 + a, 3 + a)] = mu;
    }
    d
}

/// Independent 30×30 `Bᵀ·D·B` reference stiffness for one straight-edged Tet10
/// (affine map ⇒ `K^e` exact at the 4 Stroud points), mirroring the rung-1
/// `element_stiffness` helper's convention.
fn reference_tet10_stiffness(coords: &[Vec3; 10]) -> nalgebra::DMatrix<f64> {
    let d_mat = voigt_elasticity(RECON_E, RECON_NU);
    let node_x = nalgebra::SMatrix::<f64, 10, 3>::from_fn(|i, j| coords[i][j]);
    let mut k = nalgebra::DMatrix::<f64>::zeros(30, 30);
    for (xi, weight) in Tet10.gauss_points() {
        let grad_xi = Tet10.shape_gradients(xi);
        let jac = node_x.transpose() * grad_xi;
        let jac_inv = jac.try_inverse().expect("non-degenerate element");
        let det = jac.determinant();
        let grad_x = grad_xi * jac_inv;
        let mut b = nalgebra::SMatrix::<f64, 6, 30>::zeros();
        for node in 0..10 {
            let (nx, ny, nz) = (grad_x[(node, 0)], grad_x[(node, 1)], grad_x[(node, 2)]);
            let c = 3 * node;
            b[(0, c)] = nx;
            b[(1, c + 1)] = ny;
            b[(2, c + 2)] = nz;
            b[(3, c)] = ny;
            b[(3, c + 1)] = nx;
            b[(4, c + 1)] = nz;
            b[(4, c + 2)] = ny;
            b[(5, c)] = nz;
            b[(5, c + 2)] = nx;
        }
        let contrib = b.transpose() * d_mat * b * (weight * det.abs());
        k += nalgebra::DMatrix::from_fn(30, 30, |i, j| contrib[(i, j)]);
    }
    k
}

#[test]
fn tet10_multigp_tangent_matches_bt_d_b_reference() {
    // Single Tet10 element with a NeoHookean matched to E = 1, ν = 0.3, so its
    // ∂P/∂F(I) is the linear isotropic elasticity tensor the reference `D` encodes.
    let mu = RECON_E / (2.0 * (1.0 + RECON_NU));
    let lambda = RECON_E * RECON_NU / ((1.0 + RECON_NU) * (1.0 - 2.0 * RECON_NU));
    let tet4 = SingleTetMesh::new(&MaterialField::uniform(mu, lambda));
    let tet10 = Tet10Mesh::from_tet4(&tet4);

    // The 10 node coords (corners 0..4, midsides 4..10 in canonical edge order)
    // read straight off the mesh, so the reference integrates the SAME geometry.
    let pos = tet10.positions();
    assert_eq!(pos.len(), 10, "a single Tet10 element has 10 nodes");
    let mut coords = [Vec3::zeros(); 10];
    coords.copy_from_slice(&pos[..10]);

    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: Vec::new(),
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );

    // Production elastic tangent (no mass diagonal, no free/pinned filter) at rest,
    // assembled column-by-column: K_prod[:, j] = ∂f_int/∂x · e_j.
    let x_rest = tet10_rest_dofs(&solver);
    let mut k_prod = nalgebra::DMatrix::<f64>::zeros(30, 30);
    for j in 0..30 {
        let mut e_j = vec![0.0; 30];
        e_j[j] = 1.0;
        let col = solver.internal_force_tangent_matvec(&x_rest, &e_j);
        for i in 0..30 {
            k_prod[(i, j)] = col[i];
        }
    }

    // Finiteness FIRST — a NaN in k_prod (e.g. a node-ordering drift warping the
    // rest-state F below det 0 → `ln(det F)` in the tangent) would be swallowed
    // by `f64::max(m, NaN) == m` in the reduction below, silently passing. Guard
    // it explicitly (rung-5 gates carry the same guard).
    assert!(
        k_prod.iter().all(|v| v.is_finite()),
        "production tangent has a non-finite entry — a degenerate/inverted element",
    );
    let k_ref = reference_tet10_stiffness(&coords);
    let scale = k_ref.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));
    assert!(scale > 0.0, "reference stiffness must be non-trivial");
    let max_diff = (&k_prod - &k_ref)
        .iter()
        .fold(0.0_f64, |m, &v| m.max(v.abs()));
    assert!(
        max_diff <= 1.0e-9 * scale,
        "Tet10 production tangent deviates from the Bᵀ·D·B reference: max |Δ| = \
         {max_diff:e} (spectral scale {scale:e}). A stiffness-free element, a wrong \
         assembly-level Gauss weight, a drifted Voigt convention, or a mis-integrated \
         corner↔midside block would surface here.",
    );
}

// ── Rung 5: Tet10 element-correctness gates (production node mapping) ────────
//
// Rung 4's reconciliation (`tet10_multigp_tangent_matches_bt_d_b_reference`)
// matched the assembled tangent at F = I — but F = I is both permutation-blind
// (a node relabel is a similarity transform) and rotation-blind (it only fixes
// the translation null-space). These two gates close both holes THROUGH the
// production assembler on a real distorted Tet10 mesh:
//
//   (a) a finite rigid rotation `x = c + Q·X` must give zero internal force
//       (the rotation null-space rung 4 never exercised); and
//   (b) an asymmetric quadratic displacement field must reproduce the analytic
//       internal force — THE midside-ordering detector, since only a genuinely
//       quadratic field survives the `A·X` self-cancellation a constant strain
//       hides behind (see `element::tet10`'s companion patch tests).
//
// Both run on `two_tet_shared_face` enriched to Tet10: the two tets share a
// face, so their nine deduped midsides carry DIFFERENT global vertex ids per
// tet — which is what makes a per-element slot permutation keyed on the
// `(min, max)` global-vertex id (rung 2's warned bug) visible, where a single
// tet could only expose a global permutation.

/// A distorted two-tet Tet10 solver for the rung-5 gates: enrich
/// [`HandBuiltTetMesh::two_tet_shared_face`] (asymmetric apex, deliberately off
/// the mirror axis) into a [`Tet10Mesh`]. No boundary conditions — these gates
/// read the raw assembled internal force at an imposed configuration, they
/// never solve, so no constraints are needed to remove rigid-body modes.
fn build_tet10_two_tet_solver() -> CpuTet10NHSolver<Tet10Mesh> {
    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let tet4 = HandBuiltTetMesh::two_tet_shared_face(&field);
    let tet10 = Tet10Mesh::from_tet4(&tet4);
    CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: Vec::new(),
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    )
}

/// Rung 5(a) — finite-rotation rigid-body gate. A proper rotation `x = c + Q·X`
/// makes every element's deformation gradient exactly `Q`, and `NeoHookean`
/// `P = μ(F − F⁻ᵀ) + λ ln(det F) F⁻ᵀ` vanishes for orthogonal `F` (`Q⁻ᵀ = Q`,
/// det Q = 1), so the assembled internal force must be ~0. This is strictly
/// stronger than rung 4's F = I reconciliation, which only covered the
/// translation null-space. The zero is asserted RELATIVE to the force under a
/// real 2% stretch, so the tolerance is physically scaled rather than an
/// arbitrary absolute.
// Index loops walk DOFs/nodes by position (`x_rot[3 * v + k]`) — the assembler's
// own idiom; an iterator adaptor would obscure the xyz stride.
#[allow(clippy::needless_range_loop)]
#[test]
fn tet10_rigid_rotation_yields_zero_internal_force() {
    let solver = build_tet10_two_tet_solver();
    let rest = tet10_rest_dofs(&solver);
    let n = rest.len() / 3;

    // Proper rotation about generic (non-axis-aligned) angles, plus translation.
    let q = *nalgebra::Rotation3::from_euler_angles(0.4, -0.7, 1.1).matrix();
    let c = Vec3::new(0.3, -0.2, 0.5);
    let mut x_rot = vec![0.0_f64; rest.len()];
    for v in 0..n {
        let big_x = Vec3::new(rest[3 * v], rest[3 * v + 1], rest[3 * v + 2]);
        let x = c + q * big_x;
        x_rot[3 * v] = x.x;
        x_rot[3 * v + 1] = x.y;
        x_rot[3 * v + 2] = x.z;
    }
    let mut f_rot = vec![0.0_f64; rest.len()];
    solver.assemble_global_int_force(&x_rot, &x_rot, 1.0, &mut f_rot);
    let f_rot_max = f_rot.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));

    // Physical scale: internal force under a real 2% uniaxial (x) stretch.
    let mut x_stretch = rest.clone();
    for v in 0..n {
        x_stretch[3 * v] = 1.02 * rest[3 * v];
    }
    let mut f_stretch = vec![0.0_f64; rest.len()];
    solver.assemble_global_int_force(&x_stretch, &x_stretch, 1.0, &mut f_stretch);
    let f_stretch_max = f_stretch.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));

    // Finiteness FIRST so a non-finite force can't be masked by
    // `f64::max(m, NaN) == m` in the reductions above.
    assert!(
        f_rot.iter().chain(&f_stretch).all(|v| v.is_finite()),
        "internal force has a non-finite entry — a degenerate/inverted element",
    );
    assert!(
        f_stretch_max > 0.0,
        "the 2% stretch must produce a live force scale"
    );
    assert!(
        f_rot_max < 1e-8 * f_stretch_max,
        "rigid rotation must yield ~zero internal force: |f_rot|_max = {f_rot_max:e} \
         vs the 2%-stretch scale {f_stretch_max:e}",
    );
}

/// Rung 5(b) — asymmetric quadratic-field patch test: THE midside-ordering
/// detector, exercised through the production node mapping (`element_node_ids`
/// → `extract_element_dof_values` → the assembler over a real distorted
/// [`Tet10Mesh`]).
///
/// Impose a genuinely quadratic displacement `x = X + u(X)`,
/// `u = (a Y², b Z, c X Y)`, on EVERY node. Because it is in the Tet10
/// approximation space, the production assembler must reproduce the analytic
/// internal force exactly. The reference is INDEPENDENT: it maps each element's
/// slot → node by **physical midpoint lookup** (never reading
/// `tet_midside_nodes`) and reconstructs `F_q = I + ∇u(X_q)` analytically. So a
/// drift between `enrich_tet4_to_tet10`'s slot assignment and the element's
/// `shape_gradients` edge order makes production (i) scatter to a different node
/// AND (ii) integrate a corrupted geometry — `f_prod ≠ f_ref`. A constant-strain
/// field could not catch this (the `A·X` map self-cancels any consistent
/// permutation — see `element::tet10::constant_strain_patch_reproduces_linear_field`).
// Short index names (i, j = tensor axes; k, s = element node slots) and
// by-position index loops match the assembler's own convention — same rationale
// as `assembly.rs`'s allow.
#[allow(clippy::needless_range_loop, clippy::many_single_char_names)]
#[test]
fn tet10_quadratic_field_internal_force_matches_analytic() {
    use crate::material::Material; // first_piola

    let solver = build_tet10_two_tet_solver();
    let pos = solver.mesh.positions().to_vec();
    let n = pos.len();

    // Asymmetric quadratic field. On this decimeter-scale mesh (coords ≤ 0.1 m)
    // the induced ∇u keeps every Gauss-point det F > 0 (the finiteness assert
    // below fails loudly otherwise). The shear term c·X·Y is what a midside
    // permutation cannot survive.
    let (a, b, c) = (1.5, 2.0, 1.0);
    let u = |p: Vec3| Vec3::new(a * p.y * p.y, b * p.z, c * p.x * p.y);
    // ∇u rows = (u_x, u_y, u_z), cols = ∂/∂(X, Y, Z).
    let grad_u = |p: Vec3| {
        nalgebra::Matrix3::new(0.0, 2.0 * a * p.y, 0.0, 0.0, 0.0, b, c * p.y, c * p.x, 0.0)
    };

    // Impose x = X + u(X) on every node; production assembles f_int from it.
    let mut x = vec![0.0_f64; 3 * n];
    for v in 0..n {
        let xd = pos[v] + u(pos[v]);
        x[3 * v] = xd.x;
        x[3 * v + 1] = xd.y;
        x[3 * v + 2] = xd.z;
    }
    let mut f_prod = vec![0.0_f64; 3 * n];
    solver.assemble_global_int_force(&x, &x, 1.0, &mut f_prod);

    // Independent reference: per element, map slot → node by PHYSICAL midpoint
    // lookup, reconstruct F_q from the ANALYTIC field, scatter the `NeoHookean`
    // force. Never reads the production midside channel, so an ordering drift
    // diverges here.
    let find_midpoint = |target: Vec3| -> usize {
        pos.iter()
            .position(|&p| (p - target).norm() < 1e-12)
            .expect("every straight edge midpoint is a mesh node")
    };
    let materials = solver.mesh.materials();
    let mut f_ref = vec![0.0_f64; 3 * n];
    for tet in 0..solver.mesh.n_tets() {
        let corners = solver.mesh.tet_vertices(tet as TetId);
        // Canonical slot → global node id, plus its rest position.
        let mut node_id = [0usize; 10];
        for k in 0..4 {
            node_id[k] = corners[k] as usize;
        }
        for (i, &(ca, cb)) in TET10_EDGE_NODES.iter().enumerate() {
            let mid = (pos[corners[ca] as usize] + pos[corners[cb] as usize]) * 0.5;
            node_id[4 + i] = find_midpoint(mid);
        }
        let node_x = nalgebra::SMatrix::<f64, 10, 3>::from_fn(|slot, k| pos[node_id[slot]][k]);

        let mat = &materials[tet];
        for (xi, w) in Tet10.gauss_points() {
            let grad_xi = Tet10.shape_gradients(xi);
            let jac = node_x.transpose() * grad_xi;
            let jac_inv = jac.try_inverse().expect("non-degenerate element");
            let det = jac.determinant();
            let grad_x = grad_xi * jac_inv;

            // Physical Gauss point X_q and the analytic deformation gradient there.
            let nvals = Tet10.shape_functions(xi);
            let x_q = (0..10).fold(Vec3::zeros(), |acc, s| {
                acc + nvals[s] * Vec3::new(node_x[(s, 0)], node_x[(s, 1)], node_x[(s, 2)])
            });
            let f_q = nalgebra::Matrix3::identity() + grad_u(x_q);
            let piola = mat.first_piola(&f_q);

            for slot in 0..10 {
                let v = node_id[slot];
                for i in 0..3 {
                    let mut sum = 0.0;
                    for j in 0..3 {
                        sum += piola[(i, j)] * grad_x[(slot, j)];
                    }
                    f_ref[3 * v + i] += w * det.abs() * sum;
                }
            }
        }
    }

    // Finiteness FIRST — a NaN/inf in f_prod (e.g. an ordering drift inverting
    // an element → NeoHookean ln(det F) = NaN) must fail loudly, not be masked
    // by `f64::max(m, NaN) == m` in the reduction below.
    assert!(
        f_prod.iter().all(|v| v.is_finite()),
        "production internal force has a non-finite entry — an ordering drift or \
         degenerate element geometry inverted F (det ≤ 0)",
    );
    let scale = f_ref.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));
    assert!(scale > 0.0, "the analytic reference force must be live");
    let max_diff = f_prod
        .iter()
        .zip(&f_ref)
        .fold(0.0_f64, |m, (&p, &r)| m.max((p - r).abs()));
    assert!(
        max_diff <= 1e-8 * scale,
        "Tet10 production internal force deviates from the analytic quadratic-field \
         reference: max |Δ| = {max_diff:e} (scale {scale:e}). A midside-ordering drift \
         between enrich_tet4_to_tet10 and the element shape-gradient edge order, a wrong \
         Gauss weight, or a corrupted element geometry would surface here.",
    );
}

// ── Curved (isoparametric) soft-surface: production-path gates ──────────────
//
// The rung that lets a Tet10 honor a CURVED soft surface. `construct` detects an
// element whose midsides sit OFF the straight edge midpoints and switches it to
// the genuine per-Gauss-point Jacobian `J(ξ) = Σ Xₐ ⊗ ∇_ξNₐ` (detJ per point);
// every straight-edged / un-projected element keeps the affine fast path,
// bit-identical to the pre-curved cache. These gates exercise that selection and
// the curved forward path THROUGH the production assembler. (The per-GP Jacobian
// math itself is FD-verified at the element level in `element::tet10`.) This
// rung is FORWARD-CHANGING: on a curved mesh the midside positions now enter the
// element's stiffness GEOMETRY (the affine path built `grad_x_n` from the corners
// alone; it never carried a consistent per-GP curved Jacobian).

/// A gently-curved variant of a straight Tet10 block: every midside is pushed a
/// small amount off its edge midpoint (a valid, non-inverting perturbation).
/// `amp = 0` (identity) leaves it straight-edged.
fn curved_tet10_block(config: SolverConfig, amp: f64) -> CpuTet10NHSolver<Tet10Mesh> {
    let edge = 0.1;
    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let cube = HandBuiltTetMesh::uniform_block(2, edge, &field);
    let n_corners = cube.n_vertices();
    let positions = cube.positions().to_vec();
    let pinned: Vec<VertexId> = (0..n_corners as VertexId)
        .filter(|&v| positions[v as usize].z < 0.25 * edge)
        .collect();
    // Smooth position-dependent midside displacement (bounded by `amp·edge`),
    // small enough to keep every element non-inverted.
    let tet10 = Tet10Mesh::from_tet4(&cube).with_curved_midsides(|p| {
        p + Vec3::new(
            amp * edge * (p.y / edge - 0.5),
            amp * edge * (p.z / edge - 0.5),
            amp * edge * (p.x / edge - 0.5),
        )
    });
    let bc = BoundaryConditions {
        pinned_vertices: pinned,
        roller_vertices: Vec::new(),
        loaded_vertices: Vec::new(),
    };
    CpuNewtonSolver::new(Tet10, tet10, NullContact, config, bc)
}

/// Byte-golden for the STRAIGHT Tet10 ELEMENT forward path — the missing
/// regression net the byte-identity review flagged. The affine fast path is
/// textually unchanged from the pre-curved-rung code, but nothing else pins the
/// straight *Tet10-element* bits: the passthrough goldens run the Tet4 element on
/// a Tet10 mesh (never reach the `N > 4` branch), and every other Tet10 gate is
/// tolerance-based. A future edit to the affine `else` branch in `construct`, to
/// `element_is_straight`, or to `enrich`'s midpoint arithmetic that shifted a
/// straight-Tet10 bit would slip through CI without this. The fingerprint was
/// measured on this rung; the byte-identity review independently confirmed the
/// same straight-Tet10 solve is bit-identical on the parent commit (05b2b28c).
#[test]
fn tet10_straight_element_byte_golden() {
    // Frozen XOR-rotate fingerprint of a straight Tet10 gravity replay_step,
    // measured on this rung AND re-measured bit-identical on parent 05b2b28c.
    const FINGERPRINT: u64 = 0x8e8a_c298_17ed_5137;
    const N_DOF: usize = 375;

    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e-3;
    cfg.gravity_z = -9.81;
    let (solver, _) = build_tet10_block(cfg);
    let rest = tet10_rest_dofs(&solver);
    let n_dof = rest.len();
    let step = solver.replay_step(
        &Tensor::from_slice(&rest, &[n_dof]),
        &Tensor::zeros(&[n_dof]),
        &Tensor::zeros(&[0]),
        cfg.dt,
    );
    let fp = step
        .x_final
        .as_slice()
        .iter()
        .fold(0_u64, |acc, &v| acc.rotate_left(1) ^ v.to_bits());
    assert_eq!(n_dof, N_DOF, "straight Tet10 block DOF count changed");
    assert_eq!(
        fp, FINGERPRINT,
        "straight Tet10 element bits drifted from the frozen golden — the affine \
         fast path is no longer bit-identical to the pre-curved-rung code",
    );
}

/// Curved-path SELECTION (with teeth) + forward-change, through the production
/// assembler.
///
/// (1) **Stress-free rest = the path-selection gate.** A curved mesh's rest
/// state must produce ~zero internal force: the isoparametric per-GP geometry
/// makes `F = I` at rest, so `P(I) = 0`. If `construct` wrongly took the AFFINE
/// path for a curved element, its corner-only `grad_x_n` disagrees with the
/// moved midside rest positions (`Xᵀ·grad_x ≠ I`) → spurious rest strain → a
/// LARGE rest force well above the machine-zero this asserts. So this arm FAILS
/// if path selection breaks — a mutation forcing `element_is_straight = true`
/// trips it. NOTE: the moved midsides are NOT "inert" on the affine path — they
/// leak into the affine `grad_x_n` contraction as that spurious strain, which is
/// exactly why a curved element MUST take the curved path.
///
/// (2) **Forward-change.** A genuinely curved solve differs from the straight
/// solve by a finite margin — midside geometry now sets the stiffness. (This arm
/// alone does not isolate path selection — the affine-with-moved-midsides state
/// also differs — which is why (1) carries the teeth. Byte-identity of the
/// straight path is frozen separately in `tet10_straight_element_byte_golden`.)
// Index loops walk DOF/node strides by position — the assembler's idiom.
#[allow(clippy::needless_range_loop)]
#[test]
fn tet10_curved_midsides_change_the_forward_solve() {
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e-3;
    cfg.gravity_z = -9.81;

    // (1) Stress-free rest on the curved mesh — the teeth on path selection.
    let curved_solver = curved_tet10_block(cfg, 0.03);
    let rest = tet10_rest_dofs(&curved_solver);
    let n = rest.len() / 3;
    let mut f_rest = vec![0.0_f64; rest.len()];
    curved_solver.assemble_global_int_force(&rest, &rest, 1.0, &mut f_rest);
    let f_rest_max = f_rest
        .iter()
        .fold(0.0_f64, |m, &v| crate::max_or_nan(m, v.abs()));
    // Physical scale: internal force under a real 2% x-stretch of the curved mesh.
    let mut x_stretch = rest.clone();
    for v in 0..n {
        x_stretch[3 * v] *= 1.02;
    }
    let mut f_stretch = vec![0.0_f64; rest.len()];
    curved_solver.assemble_global_int_force(&x_stretch, &x_stretch, 1.0, &mut f_stretch);
    let f_stretch_max = f_stretch
        .iter()
        .fold(0.0_f64, |m, &v| crate::max_or_nan(m, v.abs()));
    assert!(
        f_rest.iter().chain(&f_stretch).all(|v| v.is_finite()),
        "curved internal force has a non-finite entry",
    );
    assert!(
        f_stretch_max > 0.0,
        "the 2% stretch must produce a live scale"
    );
    assert!(
        f_rest_max < 1e-8 * f_stretch_max,
        "curved mesh must be stress-free at rest (isoparametric geometry consistent with the \
         moved midsides); a large rest force means `construct` took the AFFINE path for a curved \
         element: |f_rest| = {f_rest_max:e} vs 2%-stretch scale {f_stretch_max:e}",
    );

    // (2) Forward-change: the curved converged state differs from the straight one.
    let solve = |amp: f64| {
        let solver = curved_tet10_block(cfg, amp);
        let rest = tet10_rest_dofs(&solver);
        let n_dof = rest.len();
        solver
            .replay_step(
                &Tensor::from_slice(&rest, &[n_dof]),
                &Tensor::zeros(&[n_dof]),
                &Tensor::zeros(&[0]),
                cfg.dt,
            )
            .x_final
            .as_slice()
            .to_vec()
    };
    let straight = solve(0.0);
    let curved = solve(0.03);
    assert!(
        straight.iter().chain(&curved).all(|x| x.is_finite()),
        "both solves must converge to a finite state",
    );
    let max_delta = straight
        .iter()
        .zip(&curved)
        .fold(0.0_f64, |m, (&s, &c)| crate::max_or_nan(m, (s - c).abs()));
    let scale = straight
        .iter()
        .fold(0.0_f64, |m, &s| crate::max_or_nan(m, s.abs()));
    assert!(
        max_delta > 1e-6 * scale,
        "curving the midsides must change the converged state (forward-changing \
         rung): max|Δ| = {max_delta:e} vs scale {scale:e}",
    );
}

/// Curved forward path is the exact gradient of the curved elastic energy. On a
/// curved two-tet mesh, the production internal force `assemble_global_int_force`
/// must equal a central-FD of the elastic energy `E = Σ_e Σ_q w_q·|detJ(ξ_q)|·
/// Ψ(F_q)` computed from an INDEPENDENT recomputation of the per-GP curved
/// geometry — so a wrong per-GP weight, `J⁻¹`, or `detJ` in the production
/// `curved_gauss_geometry` diverges here. The FD (energy → force) touches none
/// of the assembler's analytic Piola path.
// Index loops walk DOF/node/tensor strides by position — the assembler's idiom.
#[allow(
    clippy::needless_range_loop,
    clippy::many_single_char_names,
    clippy::similar_names
)]
#[test]
fn tet10_curved_internal_force_is_energy_gradient() {
    use crate::material::Material; // energy()

    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let tet4 = HandBuiltTetMesh::two_tet_shared_face(&field);
    // Curve the midsides (small ⟂-ish smooth push, non-inverting).
    let tet10 = Tet10Mesh::from_tet4(&tet4)
        .with_curved_midsides(|p| p + Vec3::new(0.015 * p.y, -0.01 * p.z, 0.012 * p.x));
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: Vec::new(),
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );

    let rest = tet10_rest_dofs(&solver);
    let n = rest.len() / 3;
    // A moderate nonlinear deformation (small enough to keep det F > 0).
    let pos = solver.mesh.positions().to_vec();
    let disp = |p: Vec3| Vec3::new(0.05 * (p.y + 0.2 * p.x), -0.04 * p.z, 0.03 * p.x);
    let mut x = rest;
    for v in 0..n {
        let d = disp(pos[v]);
        x[3 * v] += d.x;
        x[3 * v + 1] += d.y;
        x[3 * v + 2] += d.z;
    }

    // Production internal force at x.
    let mut f_prod = vec![0.0_f64; 3 * n];
    solver.assemble_global_int_force(&x, &x, 1.0, &mut f_prod);

    // Independent curved elastic energy E(x) = Σ_e Σ_q w_q·|detJ|·Ψ(F_q).
    let materials = solver.mesh.materials();
    let energy = |x_flat: &[f64]| -> f64 {
        let mut e = 0.0;
        for tet in 0..solver.mesh.n_tets() {
            let corners = solver.mesh.tet_vertices(tet as TetId);
            let mids = solver
                .mesh
                .tet_midside_nodes(tet as TetId)
                .expect("Tet10 mesh surfaces midsides");
            let mut node = [0usize; 10];
            for k in 0..4 {
                node[k] = corners[k] as usize;
            }
            for k in 0..6 {
                node[4 + k] = mids[k] as usize;
            }
            let x_ref = nalgebra::SMatrix::<f64, 10, 3>::from_fn(|a, j| pos[node[a]][j]);
            let x_def = nalgebra::SMatrix::<f64, 10, 3>::from_fn(|a, j| x_flat[3 * node[a] + j]);
            let mat = &materials[tet];
            for (xi, w_ref) in Tet10.gauss_points() {
                let grad_xi = Tet10.shape_gradients(xi);
                let jac = x_ref.transpose() * grad_xi; // Σ-form curved J(ξ_q)
                let jac_inv = jac.try_inverse().expect("non-degenerate curved element");
                let grad_x = grad_xi * jac_inv;
                let f_q = x_def.transpose() * grad_x;
                e += w_ref * jac.determinant().abs() * mat.energy(&f_q);
            }
        }
        e
    };

    // Central FD of E → reference internal force.
    let h = 1e-7;
    let mut f_fd = vec![0.0_f64; 3 * n];
    for d in 0..3 * n {
        let mut xp = x.clone();
        let mut xm = x.clone();
        xp[d] += h;
        xm[d] -= h;
        f_fd[d] = (energy(&xp) - energy(&xm)) / (2.0 * h);
    }

    assert!(
        f_prod.iter().all(|v| v.is_finite()),
        "curved production force has a non-finite entry",
    );
    let scale = f_fd.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));
    assert!(scale > 0.0, "the FD reference force must be live");
    let max_diff = f_prod
        .iter()
        .zip(&f_fd)
        .fold(0.0_f64, |m, (&p, &r)| m.max((p - r).abs()));
    assert!(
        max_diff <= 1e-6 * scale,
        "curved production internal force deviates from the FD of the curved elastic \
         energy: max |Δ| = {max_diff:e} (scale {scale:e}). A wrong per-GP weight, detJ, \
         or J⁻¹ in curved_gauss_geometry would surface here.",
    );
}

// ── Rung 7: independent HRZ mass gates ──────────────────────────────────────
//
// The static Lamé/#676 oracles are `STATIC_DT` and mass-blind, and the dynamic
// state-sensitivity FD gate (`tests/tet10_state_sensitivity.rs`) shares
// `mass_per_dof` between its forward re-solve and its analytic adjoint — so a
// consistently-wrong Tet10 mass would pass BOTH sides of that FD (wrong-but-
// matching). These two gates pin the mass INDEPENDENTLY: the total (against the
// trusted Tet4 lump + the analytic `ρ·V`) and the per-node HRZ distribution.

/// Total-mass conservation: the HRZ lump must sum to `ρ·V_total`, matching the
/// byte-golden'd Tet4 `ρV_e/4` lump on the same cube (the "free-fall total-mass"
/// check — free-fall momentum measures exactly this total, since `M` cancels
/// from the per-node displacement). `V = 0.1³ m³`, `ρ = 1030` → `1.03 kg`.
#[test]
fn tet10_hrz_mass_conserves_total() {
    let edge = 0.1;
    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let cube = HandBuiltTetMesh::uniform_block(2, edge, &field);
    let pos = cube.positions().to_vec();
    let n_corners = cube.n_vertices();
    let pinned: Vec<VertexId> = (0..n_corners as VertexId)
        .filter(|&v| pos[v as usize].z < 0.25 * edge)
        .collect();

    // Tet10 total (each vertex's 3 DOFs carry equal mass, so /3).
    let (s10, _) = build_tet10_block(SolverConfig::skeleton());
    let total10: f64 = s10.mass_per_dof.iter().sum::<f64>() / 3.0;

    // Tet4 total on the same cube (the trusted, byte-golden'd lumping).
    let bc = BoundaryConditions {
        pinned_vertices: pinned,
        roller_vertices: Vec::new(),
        loaded_vertices: Vec::new(),
    };
    let s4 = CpuNewtonSolver::new(Tet4, cube, NullContact, SolverConfig::skeleton(), bc);
    let total4: f64 = s4.mass_per_dof.iter().sum::<f64>() / 3.0;

    let expected = SolverConfig::skeleton().density * edge.powi(3); // ρ·V_total
    assert!(
        (total10 - total4).abs() / total4 < 1e-12,
        "Tet10 HRZ total mass {total10} != Tet4 lump {total4} — the HRZ scaling or          accumulation is wrong (naive row-sum would also go negative on corners)",
    );
    assert!(
        (total10 - expected).abs() / expected < 1e-12,
        "Tet10 HRZ total mass {total10} != analytic ρ·V {expected}",
    );
}

/// HRZ distribution: the per-node weights `∫N_i² / Σ∫N_k²` (evaluated at the 4
/// Stroud points) must be the correct quadratic-tet lump — symmetric (4 equal
/// corners, 6 equal midsides), strictly positive, midsides heavier than corners
/// (the HRZ landmine that a naive row-sum inverts into negative corners), and
/// summing to 1. The exact values are pinned as a golden because `hrz_mass_weights`
/// is otherwise only exercised through the positive/PD gates, which a wrong-but-
/// still-positive distribution would pass. (The state-sensitivity FD is
/// distribution-blind for the same wrong-but-matching reason as the total.)
#[test]
fn tet10_hrz_mass_distribution() {
    const CORNER_W: f64 = 2.690_545_489_632_625_5e-2;
    const MID_W: f64 = 1.487_296_967_357_824_6e-1;
    let w = super::construct::hrz_mass_weights::<_, 10, 4>(&Tet10);

    let sum: f64 = w.iter().sum();
    assert!(
        (sum - 1.0).abs() < 1e-12,
        "HRZ weights must sum to 1, got {sum}"
    );
    for (i, &wi) in w.iter().enumerate() {
        assert!(
            wi > 0.0,
            "HRZ weight w[{i}] = {wi} must be strictly positive"
        );
        let target = if i < 4 { CORNER_W } else { MID_W };
        assert!(
            (wi - target).abs() < 1e-13,
            "HRZ weight w[{i}] = {wi:.17e} != golden {target:.17e} (corners i<4, midsides i>=4)",
        );
    }
    // The golden pins themselves encode the physics that guards the naive-row-sum
    // landmine: MID_W (0.1487) strictly exceeds CORNER_W (0.0269) — a row-sum lump
    // would instead drive the corner masses NEGATIVE.
}

/// Fail-loud guard: a Tet10 FRICTION adjoint must PANIC (not silently run an
/// unverified gradient). The frictionless Tet10 adjoint is validated, but the
/// friction Woodbury path has no Tet10 FD coverage yet, so `assert_adjoint_supported`
/// carries a dedicated `mu == 0 || N == 4` assert that every adjoint call routes through.
#[test]
#[should_panic(expected = "Tet10 friction-exact gradients are not yet supported")]
fn tet10_friction_adjoint_is_fail_loud() {
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e-2;
    cfg.friction_mu = 0.5;
    let (solver, _) = build_tet10_block(cfg);
    let x = tet10_rest_dofs(&solver);
    let zeros = vec![0.0; x.len()];
    // Routes through factor_at_position → the mu==0||N==4 guard (panics before return).
    let _sensitivity = solver.equilibrium_state_sensitivity(&x, None, cfg.dt, &zeros, &zeros);
}

/// One ordering's symbolic + numeric cost on a given pattern.
#[cfg(test)]
struct OrderingProbe {
    /// `nnz(L)` — the fill the ordering admits.
    nnz_l: usize,
    /// Time to produce the permutation AND the symbolic factor, seconds.
    ///
    /// Counted because it is paid at solver construction, once per solver. A
    /// numeric speedup bought with a construction-time regression is not a
    /// speedup, and the numeric column alone cannot see that.
    symbolic_seconds: f64,
    /// Best-of-3 numeric factorization time, seconds. Paid per Newton
    /// iteration, so this is the column that dominates a real solve.
    factor_seconds: f64,
    /// Whether faer chose its supernodal (rather than simplicial) path.
    supernodal: bool,
}

/// Build a Tet10 cube's free-DOF tangent pattern and measure BOTH orderings on
/// it: faer's built-in AMD, and the nested dissection the solver now uses.
///
/// Measuring both in one process on one pattern is what makes the comparison
/// admissible — a recorded number from a previous session is a record, not a
/// forecast, and the two orderings' costs are only meaningful against each
/// other on identical input.
///
/// Returns `(n_free, amd, nested_dissection)`.
#[cfg(test)]
fn factorization_regime_probe(cells: usize) -> (usize, usize, OrderingProbe, OrderingProbe) {
    use faer::Side;
    use faer::reborrow::Reborrow;
    use faer::sparse::linalg::cholesky::SymbolicCholeskyRaw;
    use faer::sparse::{SparseColMat, Triplet};

    use super::ordering::{
        FillReducingPermutation, OrderedLlt, compute_nested_dissection_permutation,
        symbolic_cholesky,
    };

    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let cube = HandBuiltTetMesh::uniform_block(cells, 0.1, &field);
    let n_corners = cube.n_vertices();
    let positions = cube.positions().to_vec();
    let pinned: Vec<VertexId> = (0..n_corners as VertexId)
        .filter(|&v| positions[v as usize].z < 0.01)
        .collect();
    let tet10 = Tet10Mesh::from_tet4(&cube);
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        SolverConfig::skeleton(),
        BoundaryConditions {
            pinned_vertices: pinned,
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );
    let rest = tet10_rest_dofs(&solver);
    let n_free = solver.n_free;
    let triplets = solver.assemble_free_hessian_triplets(&rest, None, 1.0e-3);
    let pairs: Vec<Triplet<usize, usize, f64>> = triplets
        .iter()
        .map(|t| Triplet::new(t.row, t.col, t.val))
        .collect();
    let a: SparseColMat<usize, f64> =
        SparseColMat::try_new_from_triplets(n_free, n_free, &pairs).expect("pattern");

    // Lower-triangle `(col, row)` keys — the shape `nested_dissection_
    // permutation` consumes, reconstructed from the assembled tangent.
    let lower: std::collections::BTreeSet<(usize, usize)> = triplets
        .iter()
        .filter(|t| t.row >= t.col)
        .map(|t| (t.col, t.row))
        .collect();

    // `order` produces the permutation, so its cost lands in the symbolic
    // column where it is actually paid — AMD's inside faer, ND's in ours.
    let measure = |order: &dyn Fn() -> Option<FillReducingPermutation>| {
        let t = std::time::Instant::now();
        let permutation = order();
        let symbolic = symbolic_cholesky(a.symbolic(), permutation.as_ref()).expect("symbolic");
        let symbolic_seconds = t.elapsed().as_secs_f64();

        let mut best = f64::MAX;
        for _ in 0..3 {
            let t = std::time::Instant::now();
            let _factor = OrderedLlt::try_new_with_symbolic(symbolic.clone(), a.rb(), Side::Lower)
                .expect("numeric");
            best = best.min(t.elapsed().as_secs_f64());
        }
        OrderingProbe {
            nnz_l: symbolic.len_val(),
            symbolic_seconds,
            factor_seconds: best,
            supernodal: matches!(symbolic.raw(), SymbolicCholeskyRaw::Supernodal(_)),
        }
    };

    // Production's OWN symbolic factor, built by `CpuNewtonSolver::new` through
    // `build_symbolic_factors` under the real size policy. Everything below
    // this line measures replicas assembled here; without carrying production's
    // figure out too, the gate cannot tell whether the solver actually uses the
    // ordering it is measuring.
    let production_nnz_l = solver.symbolic.len_val();

    let amd = measure(&|| None);
    // The policy-free entry point: this sweep exists to measure where the
    // size policy's crossover is, so it must order sizes the policy declines.
    let nested_dissection = measure(&|| {
        Some(compute_nested_dissection_permutation(&lower, n_free).expect("nested dissection"))
    });

    (n_free, production_nnz_l, amd, nested_dissection)
}

/// The numeric factorization must stay on faer's **supernodal** path, under an
/// ordering that is actually reducing fill.
///
/// This is the cheapest catastrophic-regression tripwire available, and it
/// guards the two ways the factorization can silently get much slower while
/// every other test in the suite stays green.
///
/// **The regime.** Numeric factorization is ~78 % of a solve (measured by
/// profiling `run_indentation`), and faer picks simplicial vs supernodal
/// automatically from `flops/nnz(L) > threshold × 40`. If a mesh, an element
/// change or a faer upgrade ever moves us onto the simplicial path, the *only*
/// symptom is that everything gets 4-6× slower — CHOLMOD's own Table I measures
/// simplicial at 0.20-0.41 GFlop/s against supernodal's 1.34-3.93.
///
/// **The ordering.** Every other gate on the nested-dissection path would pass
/// if `metis_order` degenerated to the identity permutation: the solve would
/// still be correct, the convention tests would still hold, and the factor
/// would still be supernodal — it would just be slow again, which is precisely
/// the failure this whole module exists to prevent. So this asserts the
/// structural consequence of a working ordering: **ND admits strictly less fill
/// than AMD** on a production-shaped pattern. `nnz(L)` is an integer count from
/// the symbolic phase, not a timing, so the assertion is deterministic and
/// machine-independent — it cannot flake on a busy laptop the way a speedup
/// ratio would.
#[test]
fn factorization_stays_on_the_supernodal_path() {
    let (n_free, production_nnz_l, amd, nd) = factorization_regime_probe(6);

    // FIRST: is production even using the ordering this gate goes on to
    // measure? `factorization_regime_probe` builds a real solver and then
    // assembles its own replica; every other assertion here reads the replica.
    // Without this line, deleting the `nested_dissection_permutation` call in
    // `construct.rs` reverts every production solve to AMD, evaporates the
    // measured 369.2 s -> 288.4 s, and leaves the whole suite green.
    assert_eq!(
        production_nnz_l, nd.nnz_l,
        "the solver's own symbolic factor admits {production_nnz_l} non-zeros but a \
         nested-dissection factor of the same pattern admits {} — production is NOT \
         using the ordering. Check `build_symbolic_factors` in construct.rs, and \
         that n_free = {n_free} is at or above NESTED_DISSECTION_MIN_FREE_DOF.",
        nd.nnz_l
    );

    // `len_val()` is supernode-padded storage on the supernodal path and true
    // nnz(L) on the simplicial one, so the fill comparison below is only
    // apples-to-apples while BOTH sides are in the same regime.
    assert!(
        amd.supernodal,
        "AMD dropped to the SIMPLICIAL path at n_free = {n_free}; its len_val is no \
         longer comparable with the supernodal ND factor, so the fill assertion \
         below would fail for the wrong reason"
    );
    assert!(
        nd.supernodal,
        "faer chose the SIMPLICIAL path at n_free = {n_free} (nnz(L) = {}) — that is a \
         4-6× factorization slowdown with no other symptom. Check the element/mesh change, \
         the nested-dissection ordering, or faer's supernodal_flop_ratio_threshold.",
        nd.nnz_l
    );
    assert!(
        nd.nnz_l < amd.nnz_l,
        "nested dissection admitted {} non-zeros against AMD's {} at n_free = {n_free} — \
         the ordering has stopped reducing fill. A degenerate (e.g. identity) permutation \
         passes every other gate in this crate and costs ~2× on every large solve.",
        nd.nnz_l,
        amd.nnz_l
    );
}

/// The factorization must run in PARALLEL.
///
/// Sibling tripwire to `factorization_stays_on_the_supernodal_path`, guarding
/// the third way this factorization silently gets much slower while the suite
/// stays green. `sim-soft` enables faer's `rayon` feature; without it,
/// `get_global_parallelism` is structurally incapable of returning anything but
/// `Par::Seq` (the `Par::rayon` arm is `#[cfg(feature = "rayon")]`), and every
/// solve quietly drops to one core. Measured cost of that regression on the
/// `bonded_layer_indentation` gate: 288.4 s → 369.2 s.
///
/// Deliberately asserts the REGIME, not the numbers. It does not pin
/// bit-reproducibility even though the factorization was measured to be
/// bit-reproducible under `Rayon(12)`: the locked A.4 §4 decision is
/// "algorithm-output, not bit-exact" and explicitly accepts float
/// non-associativity on parallel paths. Pinning the observed stability here
/// would quietly promote it to a contract the project has declined to make.
///
/// Native-only: wasm32 deliberately builds without faer's `rayon` feature,
/// because it pulls `spindle` -> `atomic-wait`, which does not compile for
/// that target. wasm running the solver sequentially is the intended
/// configuration there, not a regression.
///
/// ⚠ **What this does NOT catch**, stated because an earlier version claimed
/// otherwise. It reads the same process-wide global the factorization reads, so
/// it detects the FEATURE being dropped — the regression that actually happened
/// here, and that is one `Cargo.toml` edit away — but NOT a call site in
/// `ordering` being hand-edited to pass `Par::Seq`. Forcing `Par::Seq` into the
/// numeric factorization leaves this test green — verified by mutation, both
/// before and after this note was written. The complementary direction was
/// verified the same way: dropping faer's `rayon` feature does make it fail.
///
/// That gap is accepted rather than closed. Closing it means storing the `Par`
/// on `OrderedLlt` instead of reading the global per call, which would diverge
/// from faer's own `Llt` — the wrapper `OrderedLlt` exists to mirror exactly,
/// differing only in the ordering — to catch an edit that has no refactor
/// pressure behind it and that reads as a literal `Par::Seq` in review.
#[test]
#[cfg(not(target_arch = "wasm32"))]
fn factorization_runs_in_parallel() {
    // The same global `OrderedLlt`'s factor and solve both read.
    let parallelism = faer::get_global_parallelism();
    assert!(
        !matches!(parallelism, faer::Par::Seq),
        "faer global parallelism is {parallelism:?} — the sparse Cholesky is running on ONE \
         core. Check that sim-soft's faer dependency still enables the `rayon` feature; \
         without it every solve is ~1.28x slower with no other symptom."
    );
}

/// Build a Tet10 block solver at `cells` resolution and run `steps` gravity
/// steps, carrying state forward. Returns `(n_free, factorizations)`.
///
/// The shared body of the ordering's break-even producer and its gate.
#[cfg(test)]
fn factorization_count_over_a_ramp(cells: usize, steps: usize) -> (usize, usize) {
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0e-3;
    cfg.gravity_z = -9.81;

    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let cube = HandBuiltTetMesh::uniform_block(cells, 0.1, &field);
    let n_corners = cube.n_vertices();
    let positions = cube.positions().to_vec();
    let pinned: Vec<VertexId> = (0..n_corners as VertexId)
        .filter(|&v| positions[v as usize].z < 0.01)
        .collect();
    let tet10 = Tet10Mesh::from_tet4(&cube);
    let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
        Tet10,
        tet10,
        NullContact,
        cfg,
        BoundaryConditions {
            pinned_vertices: pinned,
            roller_vertices: Vec::new(),
            loaded_vertices: Vec::new(),
        },
    );
    let rest = tet10_rest_dofs(&solver);
    let n_dof = rest.len();
    let n_free = solver.n_free;

    let before = solver.factorization_count();
    let mut x = Tensor::from_slice(&rest, &[n_dof]);
    let mut v = Tensor::zeros(&[n_dof]);
    for _ in 0..steps {
        let out = solver.replay_step(&x, &v, &Tensor::zeros(&[0]), cfg.dt);
        let next: Vec<f64> = out.x_final.clone();
        let vel: Vec<f64> = next
            .iter()
            .zip(x.as_slice().iter())
            .map(|(xf, x0)| (xf - x0) / cfg.dt)
            .collect();
        v = Tensor::from_slice(&vel, &[n_dof]);
        x = Tensor::from_slice(&next, &[n_dof]);
    }
    (n_free, solver.factorization_count() - before)
}

/// Producer for the factorization rate the ordering threshold is derived from.
///
/// `cargo test -p cortenforge-sim-soft --release --lib factorization_rate_per_step -- --ignored --nocapture`
///
/// The nested-dissection ordering costs a one-off symbolic charge per solver
/// CONSTRUCTION and repays a little on every numeric FACTORIZATION, so its
/// break-even is denominated in factorizations. Converting that into a
/// threshold on `n_free` needs the rate at which a real solver actually
/// performs them — which is what this prints, and what
/// `NESTED_DISSECTION_MIN_FREE_DOF` cites.
///
/// It exists because the threshold was once derived from a number measured
/// with throwaway instrumentation and then deleted. A constant justified by a
/// measurement nobody can reproduce is worse than one that is simply wrong:
/// the wrong one can be caught.
#[test]
#[ignore = "diagnostic — reports the factorization rate, asserts nothing"]
fn factorization_rate_per_step() {
    const STEPS: usize = 10;
    println!(
        "{:>8}  {:>14}  {:>9}",
        "n_free", "factorizations", "per step"
    );
    for cells in [2usize, 4, 6, 8] {
        let (n_free, factorizations) = factorization_count_over_a_ramp(cells, STEPS);
        // precision_loss: a printed diagnostic average over ten steps.
        #[allow(clippy::cast_precision_loss)]
        let per_step = factorizations as f64 / STEPS as f64;
        println!("{n_free:>8}  {factorizations:>14}  {per_step:>9.1}");
    }
}

/// The ordering's break-even must be reachable by real use at the threshold.
///
/// `NESTED_DISSECTION_MIN_FREE_DOF` is set where the ordering's one-off
/// symbolic cost is repaid by the numeric saving. At that size the measured
/// break-even is **10.7 factorizations** (`factorization_fill_growth`), so the
/// threshold is only honest if a solver of that size actually performs more
/// than 10.7 before it is dropped.
///
/// This gate closes that loop: it runs a short gravity ramp at the threshold
/// size and asserts the count clears break-even. Nothing else does — the fill
/// sweep measures cost per factorization and is `#[ignore]`d, and the rate
/// producer above asserts nothing. Without this, the entire derivation of the
/// constant rests on prose.
///
/// The margin is 2× by construction (~22 factorizations against a break-even
/// of 11), which is the point: a regression halving the Newton iteration count
/// — a tighter tolerance, a better initial guess — would halve the
/// factorization rate and quietly invalidate the threshold, and this fails
/// before that becomes silent. A tighter margin would flake instead.
#[test]
fn factorizations_clear_the_ordering_break_even() {
    /// Measured break-even at the threshold size, in factorizations
    /// (`factorization_fill_growth`, rayon enabled): +51.2 ms symbolic against
    /// 4.8 ms saved per factorization.
    const BREAK_EVEN_AT_THRESHOLD: usize = 11;
    /// Ten steps yields ~22 factorizations against a break-even of 11 — a 2x
    /// margin, so an ordinary run-to-run wobble cannot flip the gate while a
    /// halving of the Newton iteration count still trips it.
    const STEPS: usize = 10;

    let (n_free, factorizations) = factorization_count_over_a_ramp(6, STEPS);
    assert!(
        n_free >= super::ordering::NESTED_DISSECTION_MIN_FREE_DOF,
        "this gate must run AT or ABOVE the ordering threshold to say anything \
         about it — got n_free = {n_free}, threshold {}",
        super::ordering::NESTED_DISSECTION_MIN_FREE_DOF
    );
    assert!(
        factorizations > BREAK_EVEN_AT_THRESHOLD,
        "a {STEPS}-step ramp at n_free = {n_free} performed only {factorizations} \
         factorizations, which does not clear the measured break-even of \
         {BREAK_EVEN_AT_THRESHOLD}. The nested-dissection ordering costs more \
         than it saves at this size — re-derive NESTED_DISSECTION_MIN_FREE_DOF \
         against a fresh `factorization_fill_growth` run."
    );
}

/// Fill growth, AMD against nested dissection — the diagnostic behind the
/// ordering choice, and the instrument for revisiting it.
///
/// `cargo test -p cortenforge-sim-soft --release --lib factorization_fill_growth -- --ignored --nocapture`
///
/// Both columns come from the same process on the same pattern, so the ratio
/// is the number to read. **No table is reproduced here**: this diagnostic
/// prints one, and a copy pinned in a doc comment goes stale the moment the
/// mesh, the element, faer or the host changes. Run it.
///
/// The figures the ordering decision was made on are in
/// [`NESTED_DISSECTION_MIN_FREE_DOF`](super::ordering) — they are quoted there
/// because a threshold has to be justified where it is defined, and they carry
/// the date and host they were taken on.
///
/// **What it is for.** Under AMD, fill per row more than doubled across the
/// measured DOF range and factorization time grew superlinearly — the
/// signature of minimum-degree ordering losing in 3D. Nested dissection is the
/// answer to that, and this sweep is how the claim stays checkable: if a faer
/// upgrade ever ships its own ND, or the crossover moves, this is the run that
/// says so.
///
/// Deliberately asserts nothing — timings are machine- and load-dependent, and
/// a gate that fails on a busy laptop teaches people to ignore it. The
/// assertion that DOES hold is `factorization_stays_on_the_supernodal_path`.
#[test]
#[ignore = "diagnostic — reports fill growth, asserts nothing timing-dependent"]
fn factorization_fill_growth() {
    println!(
        "{:>8}  {:>11}  {:>10} {:>7}  {:>10} {:>7}  {:>8} {:>8}  {:>9} {:>9}  {:>7}",
        "n_free",
        "regime",
        "AMD nnz(L)",
        "fill",
        "ND nnz(L)",
        "fill",
        "AMDsym ms",
        "NDsym ms",
        "AMD ms",
        "ND ms",
        "speedup"
    );
    // `uniform_block` requires an even cell count (the bilayer interface must
    // land on a mesh plane), so the sweep steps by two.
    for cells in [2usize, 4, 6, 8, 10] {
        let (n_free, _production_nnz_l, amd, nd) = factorization_regime_probe(cells);
        // precision_loss: printed diagnostic ratios. Any mesh that fits in
        // memory has nnz(L) far below 2^52, so the cast cannot lose a digit
        // that matters here.
        #[allow(clippy::cast_precision_loss)]
        let (amd_fill, nd_fill) = (
            amd.nnz_l as f64 / n_free as f64,
            nd.nnz_l as f64 / n_free as f64,
        );
        // Regime is reported, not asserted: faer legitimately picks simplicial
        // for the small end of this sweep, where flops/nnz(L) is low. The
        // production-size assertion lives in
        // `factorization_stays_on_the_supernodal_path`.
        let regime = match (amd.supernodal, nd.supernodal) {
            (true, true) => "supernodal",
            (false, false) => "simplicial",
            (true, false) => "AMD-super",
            (false, true) => "ND-super",
        };
        println!(
            "{n_free:>8}  {regime:>11}  {:>10} {amd_fill:>7.1}  {:>10} {nd_fill:>7.1}  \
             {:>8.1} {:>8.1}  {:>9.1} {:>9.1}  {:>6.2}×",
            amd.nnz_l,
            nd.nnz_l,
            amd.symbolic_seconds * 1e3,
            nd.symbolic_seconds * 1e3,
            amd.factor_seconds * 1e3,
            nd.factor_seconds * 1e3,
            amd.factor_seconds / nd.factor_seconds,
        );
    }
}

// ─────────────────────────────────────────────────────────────────────────
// The step-boundary validity sweep, parallelised — recon §2i follow-up
//
// §2i measured the sweep at 9.3 % of a REDUCED frame, which is what puts R3's
// Amdahl ceiling at `8.3×` against a `13.5–15.8×` requirement. The sweep is a
// per-tet loop with no cross-element coupling, so the constant-factor answer
// (run it on every core) is available without any of the soundness argument a
// `ReducedValidityDomain` would need. These two tests are the pair that answer
// "is it still the same gate?" and "was it worth it?".
// ─────────────────────────────────────────────────────────────────────────

/// Beam dimensions for the sweep fixtures — the `reduced_phase_shares.rs`
/// geometry, so the timing test below measures the same elements §2i's share
/// was measured on.
const SWEEP_LX: f64 = 0.020;
const SWEEP_LY: f64 = 0.020;
const SWEEP_H: f64 = 0.006;

/// A cantilever whose REST state is inside every element's validity domain,
/// returned with that rest state.
fn validity_sweep_rig(
    n_lat: usize,
    nz: usize,
) -> (crate::CpuTet4NHSolver<HandBuiltTetMesh>, Vec<f64>) {
    let field = MaterialField::uniform(1.0e5, 4.0e5);
    let mesh = HandBuiltTetMesh::cantilever_bilayer_beam(
        n_lat, n_lat, nz, SWEEP_LX, SWEEP_LY, SWEEP_H, &field,
    );
    let mut x_rest = vec![0.0; 3 * mesh.n_vertices()];
    for (c, p) in x_rest
        .as_chunks_mut::<3>()
        .0
        .iter_mut()
        .zip(mesh.positions())
    {
        c[0] = p.x;
        c[1] = p.y;
        c[2] = p.z;
    }
    let pinned_vertices = pick_vertices_by_predicate(&mesh, |p: &Vec3| p.z.abs() < 1e-12);
    let bc = BoundaryConditions {
        pinned_vertices,
        roller_vertices: Vec::new(),
        loaded_vertices: Vec::new(),
    };
    let mut cfg = SolverConfig::skeleton();
    cfg.dt = 1.0 / 60.0;
    cfg.density = 1030.0;
    (
        CpuNewtonSolver::new(Tet4, mesh, NullContact, cfg, bc),
        x_rest,
    )
}

/// **The per-element predicate did not change; the REDUCTION did.** This test
/// points at the reduction.
///
/// `sweep_validity_parallel` cannot return "the first violator reached", because
/// under work-stealing that is not a defined element. It collects every violator
/// with its id and takes the minimum. The failure mode being guarded is a
/// reduction that returns an arbitrary violator (or the largest), which would
/// make `SolverFailure::ValidityViolation::tet_id` — pinned by that variant's
/// docs and by IV-7's `#[should_panic]` slot-substring contracts —
/// nondeterministic across runs.
///
/// ★ Two controls, because a fixture where every element violates would pass
/// this test under an arbitrary-violator reduction one time in `n_tets`:
///
/// 1. **`>= 2` violators**, so there is something for the reduction to choose
///    between at all.
/// 2. **the minimum violator id is not `0`**, so `min` is distinguishable from
///    `max` and from "whatever the iterator yielded first".
///
/// The parallel arm is run repeatedly because a work-stealing schedule varies
/// run to run; one agreeing sample would not be evidence.
#[test]
fn validity_sweep_parallel_agrees_with_sequential() {
    // 432 tets and 1200 tets: below and above `PARALLEL_SWEEP_MIN_TETS`, so
    // `sweep_validity` resolves each way and BOTH resolutions are checked to give
    // the gate's verdict.
    //
    // ⚠ What this does NOT check is that the dispatch points the right way. It
    // cannot: the two arms are verdict-identical by design, so an inverted size
    // test is invisible to every correctness test and shows up only as lost speed.
    // `validity_sweep_parallel_speedup` is the instrument for that, and a `const`
    // assertion beside `PARALLEL_SWEEP_MIN_TETS` guards the constant itself.
    assert_sweeps_agree(6, 2);
    assert_sweeps_agree(10, 2);
}

/// The same ladder on **Tet10**, whose per-element certificate is far more expensive
/// than Tet4's — so break-even should move DOWN, leaving the Tet4-derived threshold
/// conservative rather than wrong.
///
/// Stated as the expectation and then measured, because "a more expensive element can
/// only help" is exactly the kind of inference that put a regression in this file in
/// the first place.
///
/// ```text
/// cargo test --release -p cortenforge-sim-soft --lib -- --ignored --nocapture \
///   validity_sweep_parallel_speedup_tet10
/// ```
#[test]
#[ignore = "measurement, not a gate — see the doc comment for the command"]
fn validity_sweep_parallel_speedup_tet10() {
    const WARMUP: usize = 3;
    const ROUNDS: usize = 15;
    const SIZES: [(usize, usize); 5] = [(1, 2), (4, 2), (6, 2), (8, 2), (10, 2)];

    let p50 = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };

    println!("\nVALSWEEP10\tthreads={}", rayon::current_num_threads());
    for (n_lat, nz) in SIZES {
        let field = MaterialField::uniform(1.0e5, 4.0e5);
        let tet4 = HandBuiltTetMesh::cantilever_bilayer_beam(
            n_lat, n_lat, nz, SWEEP_LX, SWEEP_LY, SWEEP_H, &field,
        );
        let mesh = Tet10Mesh::from_tet4(&tet4);
        let mut x_rest = vec![0.0; 3 * mesh.n_vertices()];
        for (c, p) in x_rest
            .as_chunks_mut::<3>()
            .0
            .iter_mut()
            .zip(mesh.positions())
        {
            c[0] = p.x;
            c[1] = p.y;
            c[2] = p.z;
        }
        let pinned_vertices = pick_vertices_by_predicate(&mesh, |p: &Vec3| p.z.abs() < 1e-12);
        let mut cfg = SolverConfig::skeleton();
        cfg.dt = 1.0 / 60.0;
        cfg.density = 1030.0;
        let solver: CpuTet10NHSolver<Tet10Mesh> = CpuNewtonSolver::new(
            Tet10,
            mesh,
            NullContact,
            cfg,
            BoundaryConditions {
                pinned_vertices,
                roller_vertices: Vec::new(),
                loaded_vertices: Vec::new(),
            },
        );
        let materials = solver.mesh.materials();

        let mut x_shear = x_rest.clone();
        for c in x_shear.as_chunks_mut::<3>().0.iter_mut() {
            c[0] += 0.15 * c[2];
        }

        let time_it = |f: &dyn Fn() -> Result<(), SolverFailure>| -> f64 {
            let t0 = std::time::Instant::now();
            let out = f();
            let ms = t0.elapsed().as_secs_f64() * 1e3;
            assert!(
                out.is_ok(),
                "control failed — an arm exited early on a violation"
            );
            ms
        };

        for (label, x) in [("rest", &x_rest), ("sheared", &x_shear)] {
            for _ in 0..WARMUP {
                time_it(&|| solver.sweep_validity_sequential(x, materials));
                time_it(&|| solver.sweep_validity_parallel(x, materials));
            }
            let mut seq = Vec::with_capacity(ROUNDS);
            let mut par = Vec::with_capacity(ROUNDS);
            for _ in 0..ROUNDS {
                seq.push(time_it(&|| solver.sweep_validity_sequential(x, materials)));
                par.push(time_it(&|| solver.sweep_validity_parallel(x, materials)));
            }
            let (sq, pl) = (p50(&mut seq), p50(&mut par));
            println!(
                "VALSWEEP10\ttets={:<6}\t{label:<8}\tseq_p50_ms={sq:>8.4}\tpar_p50_ms={pl:>8.4}\tspeedup={:.2}x",
                solver.mesh.n_tets(),
                sq / pl
            );
        }
    }
}

/// One mesh size's worth of [`validity_sweep_parallel_agrees_with_sequential`].
fn assert_sweeps_agree(n_lat: usize, nz: usize) {
    const REPEATS: usize = 32;

    let (solver, x_rest) = validity_sweep_rig(n_lat, nz);
    let materials = solver.mesh.materials();
    let n_tets = solver.mesh.n_tets();

    // The passing path: a valid state must be `Ok` on every arm, or the checks
    // below would be comparing two different kinds of failure.
    for (arm, got) in [
        (
            "sequential",
            solver.sweep_validity_sequential(&x_rest, materials),
        ),
        (
            "parallel",
            solver.sweep_validity_parallel(&x_rest, materials),
        ),
        ("dispatch", solver.sweep_validity(&x_rest, materials)),
    ] {
        assert!(
            got.is_ok(),
            "{n_tets} tets: rest state must be inside the validity domain ({arm} arm)"
        );
    }

    // One interior vertex dragged far out of the mesh: the tets incident to it
    // are wrecked, every other tet is untouched. That gives a violator SET with
    // a nonzero minimum, which is what makes the reduction observable.
    let mut x_bad = x_rest;
    let v = solver.mesh.n_vertices() / 2;
    x_bad[3 * v] += 10.0 * SWEEP_LX;

    let violators: Vec<usize> = (0..n_tets)
        .filter(|&t| {
            solver
                .check_element_validity(&x_bad, t, &solver.element_geometries[t], materials)
                .is_err()
        })
        .collect();

    assert!(
        violators.len() >= 2,
        "{n_tets} tets: control failed — the fixture must produce more than one \
         violator for the reduction to be exercised at all, got {violators:?}"
    );
    assert!(
        violators[0] > 0,
        "{n_tets} tets: control failed — the lowest violator is tet 0, so `min` is \
         indistinguishable from `max` or from an arbitrary pick"
    );

    let expected = violators[0];
    let seq = solver
        .sweep_validity_sequential(&x_bad, materials)
        .expect_err("the wrecked state must violate");
    let SolverFailure::ValidityViolation {
        tet_id: seq_tet,
        message: seq_msg,
    } = &seq
    else {
        panic!("{n_tets} tets: sequential sweep reported {seq:?}, not a validity violation");
    };
    assert_eq!(
        *seq_tet, expected,
        "{n_tets} tets: sequential sweep is first-violator-wins by construction"
    );

    // The parallel arm repeatedly, because a work-stealing schedule varies run to
    // run and one agreeing sample would not be evidence. The dispatcher is checked
    // alongside it: at this size it must resolve to one of the two, and either way
    // the verdict is the same one.
    for rep in 0..REPEATS {
        for (arm, got) in [
            (
                "parallel",
                solver.sweep_validity_parallel(&x_bad, materials),
            ),
            ("dispatch", solver.sweep_validity(&x_bad, materials)),
        ] {
            let err = got.expect_err("the wrecked state must violate");
            let SolverFailure::ValidityViolation {
                tet_id: par_tet,
                message: par_msg,
            } = &err
            else {
                panic!("{n_tets} tets: {arm} sweep reported {err:?}, not a validity violation");
            };
            assert_eq!(
                *par_tet, expected,
                "{n_tets} tets, run {rep}, {arm} arm: must report the LOWEST violating \
                 tet (violators: {violators:?})"
            );
            assert_eq!(
                par_msg, seq_msg,
                "{n_tets} tets, run {rep}, {arm} arm: must produce the identical \
                 message, not just the same tet id"
            );
        }
    }
}

/// Was it worth it? Interleaved `seq, par, seq, par, …` on §2i's own mesh.
///
/// ⚠ Interleaved, not block-ordered: a `AAA…BBB` layout confounds the change
/// with thermal drift and with whatever else the box picked up mid-run.
///
/// Measurement, not a gate — no threshold is asserted here, because the number
/// that matters is what it does to §2i's `9.3 %` share, and that is read off
/// `tests/reduced_phase_shares.rs`, not off this ratio. It also does NOT run
/// behind `tests/refbox`'s contention gate (that module is an integration-test
/// fixture and this is a unit test), so its absolute times are corroborating,
/// not gate-bearing. The one assertion is a control: both arms must return
/// `Ok`, or one of them is being timed on an early exit.
///
/// ⚠ **Two states, because the rest state is not representative.** At rest
/// `F = I` exactly and the Jacobi SVD converges in fewer sweeps than on a
/// deformed `F`, so a rest-only measurement understates the sweep.
///
/// ⚠ Neither state reproduces a solve's ABSOLUTE cost: a `γ = 0.15` shear is
/// milder than the states a solve visits, and both arms read about `1.6×` cheaper
/// here than the profile's per-sweep figures (`3.342` / `0.615 ms`). What transfers
/// is the RATIO — `5.37×` here against `5.43×` in-solve. Equal offsets on both arms
/// are a state-dependence; an offset on one arm would mean the timers.
///
/// ```text
/// cargo test --release -p cortenforge-sim-soft --lib -- --ignored --nocapture \
///   validity_sweep_parallel_speedup
/// ```
#[test]
#[ignore = "measurement, not a gate — see the doc comment for the command"]
fn validity_sweep_parallel_speedup() {
    const WARMUP: usize = 3;
    const ROUNDS: usize = 15;
    /// `(n_lat, nz)` — `nz` must be even. Smallest is 12 tets, which is the
    /// regime where rayon's per-call overhead could exceed the work.
    /// `(n_lat, nz)` — `nz` must be even. Spans the regime where rayon's per-call
    /// overhead exceeds the work (12 tets) through the published fixture (9 216),
    /// so the break-even that sets `PARALLEL_SWEEP_MIN_TETS` is visible in one run.
    const SIZES: [(usize, usize); 7] = [(1, 2), (4, 2), (6, 2), (8, 2), (10, 2), (8, 4), (16, 6)];

    let p50 = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };

    println!("\nVALSWEEP\tthreads={}", rayon::current_num_threads());
    for (n_lat, nz) in SIZES {
        let (solver, x_rest) = validity_sweep_rig(n_lat, nz);
        let materials = solver.mesh.materials();

        // A smooth shear, `u_x = 0.15 · z`: every element sees `F ≠ I` while the
        // principal stretches stay far inside NeoHookean's `max_stretch_deviation`
        // of 1.0, so the sweep does its full work and still returns `Ok`.
        let mut x_shear = x_rest.clone();
        for c in x_shear.as_chunks_mut::<3>().0.iter_mut() {
            c[0] += 0.15 * c[2];
        }

        let time_it = |f: &dyn Fn() -> Result<(), SolverFailure>| -> f64 {
            let t0 = std::time::Instant::now();
            let out = f();
            let ms = t0.elapsed().as_secs_f64() * 1e3;
            assert!(
                out.is_ok(),
                "control failed — an arm exited early on a violation"
            );
            ms
        };

        for (label, x) in [("rest", &x_rest), ("sheared", &x_shear)] {
            for _ in 0..WARMUP {
                time_it(&|| solver.sweep_validity_sequential(x, materials));
                time_it(&|| solver.sweep_validity_parallel(x, materials));
            }

            let mut seq = Vec::with_capacity(ROUNDS);
            let mut par = Vec::with_capacity(ROUNDS);
            for _ in 0..ROUNDS {
                seq.push(time_it(&|| solver.sweep_validity_sequential(x, materials)));
                par.push(time_it(&|| solver.sweep_validity_parallel(x, materials)));
            }

            let (sq, pl) = (p50(&mut seq), p50(&mut par));
            println!(
                "VALSWEEP\ttets={:<6}\t{label:<8}\tseq_p50_ms={sq:>8.4}\tpar_p50_ms={pl:>8.4}\tspeedup={:.2}x",
                solver.mesh.n_tets(),
                sq / pl
            );
        }
    }
}
