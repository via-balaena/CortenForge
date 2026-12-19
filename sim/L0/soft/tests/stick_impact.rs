//! **A puck strike is a step load, and a step load is the one thing this stick
//! does not survive. Is that the physics, or the way the load was posed?**
//!
//! `stick_flex.rs` answered the sizing question — 360 free DOF of Tet10 is a
//! convincing stick at `1.14 ms/frame`, no reduction needed — and then turned up
//! something sharper on the way past:
//!
//! > A step load's residual pins at a fixed ~25 % of the load and the solve
//! > caps out — for either element, at any `dt`, under either predictor — and
//! > **even 2 % of a slapshot needs 279 iterations**.
//!
//! ⚠ Quoted carefully, because an earlier version of this file did not. It read
//! that as "a step load does not converge above ~2 % of a slapshot", which is a
//! different and stronger claim: at 2 % it *does* converge, expensively. On this
//! rig the held-force wall sits between **5 % and 10 %** of the slapshot load —
//! `a_held_force_strike_fails_above_the_wall_and_completes_below_it` hard-codes
//! `0.05` as its must-complete arm, so the gate and the misquote contradicted
//! each other.
//!
//! A puck strike *is* an abrupt load, so on its face that reads as "VR hockey is
//! not reachable", and it reads that way on the side of the budget no rung of
//! the reduced-order ladder can move: **reduction cuts `ms/iteration`, never
//! iteration count.**
//!
//! # ★ The knob the discriminator held fixed
//!
//! `stick_flex.rs::where_the_dynamic_rig_loses_convergence` swept 24 cells over
//! **density × timestep × predictor × element**. All 24 pose the load the same
//! way: a **tip force**, applied instantaneously and held. That is one posing of
//! a strike, and it is not the posing a game uses.
//!
//! A puck does not apply a held force to a blade. It transfers **momentum** over
//! a contact of `~1 ms` and leaves. The distinction is not cosmetic here,
//! because of what the predictor does with it:
//!
//! ```text
//!   force step      θ jumps;  v is unchanged  ->  x + dt·v is the OLD state,
//!                                                 so Newton starts a full
//!                                                 impact away from the answer
//!   momentum impulse   θ = 0;  v jumps        ->  x + dt·v already carries the
//!                                                 strike, so Newton starts
//!                                                 NEXT TO the answer
//! ```
//!
//! `InitialGuess::Inertial` is exactly `x + dt·v`. So the same physical strike,
//! posed the way a game poses it, hands Newton a *qualitatively different*
//! starting point. Whether that is enough to clear the wall is the question this
//! file exists to answer, and it is not answerable from the 24 cells already
//! run. → `stick_flex.rs`.
//!
//! # The three arms, and why the comparison is made at MEASURED deflection
//!
//! | arm | what it does | why it is here |
//! |---|---|---|
//! | `ForceHeld` | tip force applied at the strike frame and **held** | the discriminator's posing — the **positive control** that this rig can still see the known wall |
//! | `ForcePulse` | the same force, for **one frame**, then released | separates "abrupt" from "sustained": it is a momentum transfer, but delivered as a force |
//! | `VelocityImpulse` | **no external force at all**; a velocity jump on the blade band | what a puck actually does |
//!
//! ⚠⚠ **`ForceHeld`'s `p99` is not comparable to the other two arms', by
//! construction.** Because the force is already standing when the second strike
//! frame arrives, strikes 2–10 are no-ops: the run contains **one** impact event,
//! not ten, so its impact frames are `0.3 %` of the sample and the `99th`
//! percentile falls outside them. Its `max` shows what its `p99` hides: the
//! producer reads `p99 = 8.5-9.3 ms` against `max = 365-395 ms` on the same row
//! — a `~43×` gap between two statistics of one sample, because only one frame
//! of the three hundred is an impact. (Quoted as ranges over six quiet reps: the
//! single-run values this replaced were below every subsequent sample, which is
//! what a figure frozen at run 1 does.) Only `ForceHeld`'s **convergence verdict** and its
//! **`max`** are quotable; nothing in this file asserts on its `p99`.
//!
//! ⚠⚠ **The arms are not momentum-matched analytically, and that is deliberate.**
//! Matching `F·dt` against `m·Δv` needs the lumped mass of the loaded band,
//! which is a property of the mass matrix, not of the fixture. Asserting a match
//! that the rig cannot verify is how a comparison becomes unfalsifiable. So each
//! arm sweeps its own magnitude, and every cell **reports the peak tip
//! deflection it actually reached**. The comparison is then made at matched
//! *achieved* `δ/L` — a measured quantity — not at matched drive.
//!
//! ★ **This is also the trap the sweep has to avoid.** If the impulse arm only
//! ever reaches `δ/L = 1e-4`, then "the impulse arm converges" is a tautology:
//! it converges because it barely moved the stick, not because the posing
//! helped. A claim from this file counts **only** at an achieved deflection that
//! reaches the regime where `ForceHeld` fails. That is why the magnitude grid is
//! piloted rather than guessed.
//!
//! # Why the strike REPEATS, and why that is a `p99` requirement
//!
//! VR punishes a dropped frame with nausea, so the requirement is `p99`, not
//! `p50`. A `p99` reads the impact regime only if impacts are a large enough
//! share of the sample — so the stick is struck every [`STRIKE_PERIOD`] frames
//! across [`RUN_FRAMES`]: `10` strikes, `3` per second of sim time. That is at
//! the aggressive end of a real possession (a game's stick-puck contacts run
//! nearer `1–2 Hz`), which is the conservative direction for a claim that
//! something **fits** a budget.
//!
//! ⚠ **What that buys is measured, not argued** —
//! [`striking_once_leaves_the_p99_blind_to_the_impact`]. An earlier draft of
//! these docs claimed a single strike would make the `p99` "meaningless"; it does
//! not. Backward Euler at `dt = 1/90` is strongly dissipative on a `13.7 Hz`
//! first mode (`~6.6 steps per period`), but the ring-down still leaves several
//! elevated frames, so a one-strike `p99` lands **on the ring-down**, at `38 %`
//! of the impact's iteration count — it understates by `2.6×` rather than
//! reporting nothing. The wall-time dilution is `2.7×`. Ten strikes put the
//! `p99` exactly on the worst frame (`37` of `37` iterations).
//!
//! ⚠⚠ Those figures read `43 %` / `2.3×` until 2026-08-25, and the story of how
//! is worth more than the numbers. They were measured when `stickrig::percentile`
//! used `⌊q·n⌋`; changing it to the standard `⌈q·n⌉` moved the `n = 300,
//! q = 0.99` order statistic by exactly ONE rank, which on a run with a single
//! elevated event is the difference between `16` iterations and `14`. Nothing
//! re-derived them. A later pass then "corrected" `2.4×` to `2.3×` by taking the
//! reciprocal of the stale `43 %` — **a correction computed on top of an
//! un-re-derived number.** ⇒ Changing a summary statistic's definition
//! invalidates every figure ever measured with it, including the ones in prose.
//!
//! ⚠⚠ **And `max` is not usable as a statistic here.** A `max` over 300 frames is
//! a single sample, and on this box the worst frame read `39.92 ms` on one run
//! and `58.29 ms` on the next — a `1.46×` swing from one OS hiccup. Newton
//! iteration counts are deterministic for a given trajectory and do not move at
//! all, so every claim in this file is asserted on **iterations**, with wall
//! times printed beside them and gated only behind `refbox::require_quiet_box()`.
//! ★ That is a finding in its own right: **VR cares about the worst frame, and
//! the worst frame is the quantity this box measures least reliably.**
//!
//! ⚠ This paragraph used to end "gated only where the threshold is an order of
//! magnitude clear", which is not true of the `p50` arm of
//! `a_game_strike_busts_the_pcvr_budget_on_both_p50_and_p99`: it sits `13–14 %`
//! over its threshold, the thinnest margin on the file, and is flagged as such
//! where it is asserted. ⚠ Nor is the `p99` arm of that same gate an order of
//! magnitude clear: it is piloted at `38–43 ms` against a `15 ms` threshold, so
//! `2.5–2.9×`. Every other threshold in the file sits on a deterministic
//! iteration count, a convergence outcome, or a deflection.
//!
//! # The budget this is scored against
//!
//! The target is **PCVR** (stated 2026-08-25), i.e. `90 Hz = 11.1 ms` per frame
//! with render, AI, audio and gameplay taking their share. Physics gets
//! `~2 ms`.
//!
//! ⚠ **The struck stick busts that on BOTH statistics** — `p50 ~1.1×`,
//! `p99 ~20×`. An earlier draft said the stick "sits at `0.57×` on a `p50`",
//! which is `stick_flex.rs`'s **60 Hz smooth-ramp** figure (`1.14 ms` against
//! `2 ms`): a different regime, at a different `dt`, from a different fixture.
//! Struck at 90 Hz this file measures `~2.2 ms`. The finding is that `p50` was
//! never the *binding* number, not that it fits.
//!
//! # ⛔ Deliberately not measured here
//!
//! - **Hand-tracking jitter on the clamped band** — the other half of the VR
//!   robustness question, and a separate rung.
//! - **Sub-frame substepping through the contact** — a fourth posing, worth
//!   measuring only if these three leave a gap.
//! - **Tet4.** `stick_flex.rs` established that the held-force wall holds for
//!   *both* elements, and this file does not re-check it. The scope cut is
//!   principled rather than defensive: Tet4 **locks at this stick's `41:1`
//!   slenderness** and cannot reach the accuracy bar at any swept size, so a Tet4
//!   convergence result — whichever way it came out — cannot change what ships.
//!   ⚠ It would still be *informative*: "posing matters" is claimed here on one
//!   element only, and that is a narrower claim than the wall it is attacking.
//! - **Whether the impulse arm's cost is monotone in drive.** It is not, and
//!   [`whether_the_impulse_arm_costs_more_as_the_strike_grows`] prints the shape
//!   without explaining it. An unexplained non-monotonicity is reported as open,
//!   not smoothed over — the `8×` row is quotable as a measurement and not yet as
//!   an understanding.

// Loaded-vertex counts and frame indices cast to `f64` for load splits and
// percentile arithmetic — the idiom shared with `stick_flex.rs`, not a
// precision-sensitive path.
#![allow(clippy::cast_precision_loss)]
// `expect` on a value this file has just established to be present. In a test, a
// violated invariant should abort loudly rather than be threaded through a
// `Result` no caller can act on — the convention across this crate's tests.
#![allow(clippy::expect_used)]

mod common;

use common::{max_or_nan, min_or_nan};
use sim_autograd::Tensor;
use sim_soft::element::Tet10;
use sim_soft::mesh::HandBuiltTetMesh;
use sim_soft::solver::CpuNewtonSolver;
use sim_soft::solver::backward_euler::reduced::{Inner, PodBasis, SnapshotSet};
use sim_soft::{
    CpuTet10NHSolver, InitialGuess, LoadAxis, MaterialField, Mesh, NullContact, Solver, Tet10Mesh,
    VertexId,
};

mod refbox;
mod stickrig;

use stickrig::{
    DEPTH, EI_TARGET, FAIL_VALIDITY, MASS_PER_LENGTH, RAMP_FRAMES, SLAPSHOT_DEFLECTION, SPAN,
    TOL_REL, WIDTH, describe_failure, e_eff_for, f1_analytic, is_convergence_failure, lame_for,
    one_frame, outcome_of, percentile, rho_eff, rig, slapshot_load, tip_of,
};

// ---------------------------------------------------------------------------
// The regime.
// ---------------------------------------------------------------------------

/// VR frame period (s). `90 Hz`, not the `60 Hz` every cost figure in
/// `stick_flex.rs` is measured at.
const VR_DT: f64 = 1.0 / 90.0;

/// Frames per run.
///
/// ★ Set by the `p99` it has to support, not by taste: a `p99` over
/// `stick_flex.rs`'s 20 samples is the 20th-of-20 order statistic, i.e. the
/// maximum wearing a percentile's name. `300` puts the `99th` percentile at
/// index `296` under [`percentile`]'s `⌈q·n⌉ − 1` rule, three samples deep, and
/// spans `3.33 s` of sim time — about `46` periods of the `13.7 Hz` first mode.
const RUN_FRAMES: usize = 300;

/// Frames between strikes. See the module docs: this is a `p99` **requirement**,
/// not a scenario preference. At `30` the stick is struck `10` times per run and
/// impact frames are ~`3 %` of the sample, so the `99th` percentile lands inside
/// the impacts rather than in the quiet ring-down between them.
const STRIKE_PERIOD: usize = 30;

/// The grid that carries `360` free Tet10 DOF — the stick `stick_flex.rs` says
/// is a `5 %`-flex-error stick, and the one a PCVR budget affords.
const GRID: (usize, usize, usize) = (4, 1, 2);

/// Tip stiffness (N/m) of the fixture, `k = 3EI/L³`.
fn tip_stiffness(ei: f64) -> f64 {
    3.0 * ei / (SPAN * SPAN * SPAN)
}

/// Effective tip mass (kg) of the cantilever's first bending mode,
/// `0.2427·m′·L` — the standard Rayleigh lumping for a clamped-free beam.
///
/// Used only to set the *scale* of the velocity sweep. It is not used to match
/// the arms against each other; see the module docs for why that matching is
/// refused.
fn effective_tip_mass() -> f64 {
    0.242_7 * MASS_PER_LENGTH * SPAN
}

/// Tip velocity (m/s) whose kinetic energy equals the strain energy of a
/// slapshot-scale deflection: `½m_eff·v² = ½k·δ²`, so `v = δ·√(k/m_eff)`.
///
/// Lands at `~8.6 m/s`. ★ Worth reading against a real puck: the momentum that
/// carries is `m_eff·v ≈ 0.63 N·s`, which a `170 g` puck delivers by losing
/// `~3.7 m/s`. That is a firm pass, not a slapshot — so the sweep must reach
/// **above** `1.0×` before it can claim to have covered game loads.
fn slapshot_equivalent_tip_velocity() -> f64 {
    SLAPSHOT_DEFLECTION * (tip_stiffness(EI_TARGET) / effective_tip_mass()).sqrt()
}

/// Tip displacement (m) a suddenly-applied tip load `f` produces in ONE backward
/// -Euler frame from rest.
///
/// From `M(x − x₀)/dt² + K x = f` with `v₀ = 0`, lumping the beam onto its first
/// mode: `x = f / (m_eff/dt² + k)`. At `dt = 1/90` the two terms are comparable
/// (`590` against `538 N/m`), so inertia carries about half the load — which is
/// why the answer for a force step is *small*, and why failing to find it is
/// surprising.
fn one_frame_response(f: f64) -> f64 {
    f / (effective_tip_mass() / (VR_DT * VR_DT) + tip_stiffness(EI_TARGET))
}

// ---------------------------------------------------------------------------
// The arms.
// ---------------------------------------------------------------------------

/// How a strike is delivered to the blade band.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Strike {
    /// Tip force applied at the strike frame and held for the rest of the run.
    /// The 24-cell discriminator's posing, and this file's positive control.
    ForceHeld,
    /// The same tip force, applied for exactly one frame and then released.
    ForcePulse,
    /// No external force at all: a velocity jump on the blade band, which is
    /// what a momentum transfer is.
    VelocityImpulse,
}

impl Strike {
    const fn label(self) -> &'static str {
        match self {
            Self::ForceHeld => "force-held",
            Self::ForcePulse => "force-pulse",
            Self::VelocityImpulse => "impulse",
        }
    }
}

/// What one `(strike, magnitude)` cell produced.
struct Run {
    free_dof: usize,
    /// Per-frame Newton iteration counts, in frame order.
    iters: Vec<usize>,
    /// Per-frame wall time (ms), in frame order.
    ms: Vec<f64>,
    /// ★ Peak tip deflection reached over the run, as a fraction of span. **The
    /// axis the arms are compared on**, because it is measured rather than
    /// assumed — see the module docs.
    peak_ratio: f64,
    /// `Some(reason)` if the run ended before [`RUN_FRAMES`].
    ended_early: Option<String>,
}

impl Run {
    /// Whether the run completed. ⚠ Every summary below is meaningless on a
    /// truncated sample, so callers gate on this rather than reading a `p99`
    /// over however many frames happened before the solver gave up.
    const fn completed(&self) -> bool {
        self.ended_early.is_none()
    }

    /// Frames whose Newton iteration count lies in `band`, as
    /// `(iterations, ms per iteration)` pairs.
    ///
    /// ⚠⚠ The ratio is `ms/iters` **per frame**, not `median(ms)/median(iters)`.
    /// The two diverge as soon as iteration counts spread — which is exactly the
    /// regime this file measures, `1` iteration in the quiet frames against `37`
    /// in the impact frames — and the second form silently divides two order
    /// statistics that need not come from the same frame at all.
    /// `stick_flex.rs`'s `Cost::ms_per_iter` carries the same warning; here it
    /// would be live.
    ///
    /// ★★ **The iteration count is returned alongside the cost, from this one
    /// filter, deliberately.** A caller that wants to check its two bands really
    /// are far apart must read that from the *same* rows it took the costs from.
    /// Computing it from a second, parallel filter is how a guard ends up unable
    /// to see the band it is guarding — which is what mutation testing found
    /// here, in the version that did exactly that.
    fn frames_in(&self, band: std::ops::RangeInclusive<usize>) -> Vec<(usize, f64)> {
        self.iters
            .iter()
            .zip(&self.ms)
            // ⚠ No `&& it > 0` here. It was redundant against every caller's
            // band, and it silently REPAIRED a mutated lower bound of `0` — so
            // the one mutation able to catch a bad band was swallowed.
            .filter(|&(&it, _)| band.contains(&it))
            .map(|(&it, &ms)| (it, ms / it as f64))
            .collect()
    }
}

// ---------------------------------------------------------------------------
// The runner.
// ---------------------------------------------------------------------------

/// Run one `(strike, magnitude)` cell: [`RUN_FRAMES`] frames at [`VR_DT`], struck
/// every [`STRIKE_PERIOD`] frames.
///
/// `magnitude` is a fraction of the arm's own reference drive — of
/// [`slapshot_load`] for the two force arms, of
/// [`slapshot_equivalent_tip_velocity`] for the impulse arm. The arms are
/// **not** comparable at equal `magnitude`; they are compared at equal
/// [`Run::peak_ratio`], which this returns.
///
/// ★★ **Every arm is held to the same absolute Newton tolerance**, taken from
/// the slapshot load regardless of which arm is running. Letting each arm scale
/// its own tolerance by its own drive would mean the impulse arm could "clear
/// the wall" by being asked for less, which is the failure mode this whole file
/// is built to avoid. → `stickrig::rig`, which derives `tol` from the load it is
/// handed.
fn run_cell(strike: Strike, magnitude: f64, grid: (usize, usize, usize)) -> Run {
    run_cell_every(strike, magnitude, grid, STRIKE_PERIOD)
}

/// [`run_cell`], with the strike interval exposed.
///
/// ★ Exposed because [`STRIKE_PERIOD`] is a load-bearing design choice and this
/// file asserts what it buys rather than arguing for it in prose —
/// see [`striking_once_leaves_the_p99_blind_to_the_impact`].
fn run_cell_every(
    strike: Strike,
    magnitude: f64,
    grid: (usize, usize, usize),
    strike_period: usize,
) -> Run {
    let (nx, ny, nz) = grid;
    let (mu, lambda) = lame_for(e_eff_for(EI_TARGET));
    let field = MaterialField::uniform(mu, lambda);
    let tet4 = HandBuiltTetMesh::cantilever_bilayer_beam(nx, ny, nz, SPAN, WIDTH, DEPTH, &field);
    let mesh = Tet10Mesh::from_tet4(&tet4);
    let n_dof = 3 * mesh.n_vertices();

    // ★ The tolerance reference is the slapshot load for EVERY arm — see the
    // doc comment. `rig`'s other uses of `load` are confined to that.
    let tol_reference = slapshot_load(EI_TARGET);
    let (x_flat, rest_z, bc, mut cfg) = rig(&mesh, tol_reference, rho_eff(), false, TOL_REL);
    cfg.dt = VR_DT;
    cfg.initial_guess = InitialGuess::Inertial;

    let free_dof = n_dof - 3 * bc.pinned_vertices.len();
    let loaded = bc.loaded_vertices.clone();
    let n_loaded = loaded.len();
    let solver: CpuTet10NHSolver<Tet10Mesh> =
        CpuNewtonSolver::new(Tet10, mesh, NullContact, cfg, bc);

    let force_per_vertex = slapshot_load(EI_TARGET) * magnitude / n_loaded as f64;
    let strike_velocity = slapshot_equivalent_tip_velocity() * magnitude;

    let (mut x, mut v) = (x_flat, vec![0.0; n_dof]);
    let mut iters = Vec::with_capacity(RUN_FRAMES);
    let mut ms = Vec::with_capacity(RUN_FRAMES);
    let mut peak_ratio = 0.0f64;
    let mut ended_early = None;
    // Held only by `ForceHeld`; the other two arms drive through `v` or through
    // a single frame's `theta` and leave this at zero.
    let mut standing_force = 0.0f64;

    for k in 0..RUN_FRAMES {
        let striking = k % strike_period == 0;
        let theta_value = match strike {
            Strike::ForceHeld => {
                if striking {
                    standing_force = force_per_vertex;
                }
                standing_force
            }
            Strike::ForcePulse if striking => force_per_vertex,
            Strike::ForcePulse | Strike::VelocityImpulse => 0.0,
        };
        if strike == Strike::VelocityImpulse && striking {
            // A momentum transfer, not a force: the blade band gains velocity
            // along the flex axis and nothing else changes. `Inertial` reads
            // this straight into `x + dt·v`, which is the whole hypothesis.
            for &(vertex, _) in &loaded {
                v[3 * vertex as usize + 2] += strike_velocity;
            }
        }

        let theta = Tensor::from_slice(&[theta_value], &[1]);
        match one_frame(&solver, &mut x, &mut v, &theta, VR_DT) {
            Ok((it, t)) => {
                iters.push(it);
                ms.push(t);
                peak_ratio = max_or_nan(peak_ratio, tip_of(&x, &loaded, &rest_z) / SPAN);
            }
            Err(why) => {
                ended_early = Some(format!("frame {k}: {why}"));
                break;
            }
        }
    }

    Run {
        free_dof,
        iters,
        ms,
        peak_ratio,
        ended_early,
    }
}

/// One row of the report, or the reason there is no row.
fn report_row(strike: Strike, magnitude: f64, run: &Run) {
    let verdict = run.ended_early.as_deref().unwrap_or("ok");
    if run.completed() {
        let ms_f: Vec<f64> = run.ms.clone();
        let it_f: Vec<f64> = run.iters.iter().map(|&i| i as f64).collect();
        // A run whose predictor already meets tol takes ZERO iterations, so
        // there is no per-iteration cost to report. Printing the `inf` that
        // division gives reads as a defect; `n/a` reads as what it is.
        let it99 = percentile(&it_f, 0.99);
        let per_frame: Vec<f64> = run
            .frames_in(1..=usize::MAX)
            .into_iter()
            .map(|(_, r)| r)
            .collect();
        let per_iter = if per_frame.is_empty() {
            "n/a".to_owned()
        } else {
            format!("{:.3}", percentile(&per_frame, 0.5))
        };
        println!(
            "{:>13} {magnitude:>7.3} {:>7} {:>10.2e} {:>8.2} {:>8.2} {:>8.2} {:>7.1} {:>7.1} \
             {:>7} {:>8} {:>9}",
            strike.label(),
            run.free_dof,
            run.peak_ratio,
            percentile(&ms_f, 0.5),
            percentile(&ms_f, 0.99),
            ms_f.iter().copied().fold(0.0f64, f64::max),
            percentile(&it_f, 0.5),
            it99,
            run.iters.iter().copied().max().unwrap_or(0),
            per_iter,
            verdict,
        );
    } else {
        // ⚠ No summary at all on a truncated run. A `p99` over the handful of
        // frames that happened before the solver gave up is not a `p99` of
        // anything, and printing one beside the completed rows invites it to be
        // read as if it were.
        println!(
            "{:>13} {magnitude:>7.3} {:>7} {:>10.2e} {:>8} {:>8} {:>8} {:>7} {:>7} {:>7} \
             {:>8} {:>9}",
            strike.label(),
            run.free_dof,
            run.peak_ratio,
            "-",
            "-",
            "-",
            "-",
            "-",
            "-",
            "-",
            verdict,
        );
    }
}

/// Column header for [`report_row`].
fn report_header() {
    println!(
        "{:>13} {:>7} {:>7} {:>10} {:>8} {:>8} {:>8} {:>7} {:>7} {:>7} {:>8} {:>9}",
        "arm",
        "mag",
        "DOF",
        "peak d/L",
        "p50 ms",
        "p99 ms",
        "max ms",
        "p50 it",
        "p99 it",
        "max it",
        "ms/it",
        "outcome"
    );
}

// ---------------------------------------------------------------------------
// Producer. Run this before touching a gate number — the grid below is piloted.
// ---------------------------------------------------------------------------

/// Magnitudes swept, as a fraction of each arm's reference drive.
///
/// Brackets the held-force wall — measured on this rig between `5 %` and `10 %`
/// of the slapshot load — by an order of magnitude below and nearly two above,
/// and **reaches `8.0×`** because the impulse arm's reference velocity
/// corresponds to only a firm pass, not a slapshot — see
/// [`slapshot_equivalent_tip_velocity`].
const MAGNITUDES: [f64; 10] = [0.01, 0.02, 0.05, 0.10, 0.25, 0.50, 1.00, 2.00, 4.00, 8.00];

/// **The producer: three postings of the same strike, swept.**
///
/// Read `peak d/L` first and the outcome second. A row that converged at a
/// deflection three decades below the row it is being compared with has not
/// cleared any wall; it has avoided one.
#[test]
#[ignore = "producer — reference box only, run explicitly"]
fn how_a_strike_is_posed_against_whether_it_converges() {
    println!(
        "\n=== strike posing ladder — Tet10 {GRID:?}, dt = 1/90, {RUN_FRAMES} frames, \
         struck every {STRIKE_PERIOD} ==="
    );
    println!(
        "  reference force {:.1} N (slapshot), reference tip velocity {:.2} m/s",
        slapshot_load(EI_TARGET),
        slapshot_equivalent_tip_velocity()
    );
    report_header();

    for strike in [
        Strike::ForceHeld,
        Strike::ForcePulse,
        Strike::VelocityImpulse,
    ] {
        for magnitude in MAGNITUDES {
            let run = run_cell(strike, magnitude, GRID);
            report_row(strike, magnitude, &run);
        }
    }
}

/// Magnitudes for the impulse arm's own ladder, refining the range where the
/// producer's iteration count stops being monotone.
const IMPULSE_FINE: [f64; 7] = [2.00, 3.00, 4.00, 5.00, 6.00, 7.00, 8.00];

/// **Diagnostic: the impulse arm's cost is NOT monotone in strike magnitude.**
///
/// The producer reads `136 → 190 → 75` iterations at `2× → 4× → 8×`. A cost that
/// falls as the drive rises is either real Newton-basin geometry or a rig
/// artefact, and quoting the `8×` figure without saying which would be quoting a
/// number nobody has looked at. This prints the shape at `1×` steps so the
/// non-monotonicity can be seen rather than inferred from three points.
///
/// ⚠ It resolves nothing on its own; it is the instrument that says what to
/// attack next. Peak deflection is printed beside cost because if `δ/L` is
/// **linear** in magnitude across the whole range — as the producer's
/// `1.08e-2 / 2.16e-2 / 4.31e-2 / 8.57e-2` suggests — then the response is
/// essentially linear there and a *non-monotone iteration count over a linear
/// response* is the part that wants explaining.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn whether_the_impulse_arm_costs_more_as_the_strike_grows() {
    println!("\n=== impulse arm, fine ladder — is cost monotone in drive? ===");
    report_header();
    let mut prev: Option<(f64, f64)> = None;
    let mut inversions = 0usize;
    for magnitude in IMPULSE_FINE {
        let run = run_cell(Strike::VelocityImpulse, magnitude, GRID);
        report_row(Strike::VelocityImpulse, magnitude, &run);
        if run.completed() {
            let it99 = percentile(
                &run.iters.iter().map(|&i| i as f64).collect::<Vec<_>>(),
                0.99,
            );
            if let Some((_, prev_it)) = prev
                && it99 < prev_it
            {
                inversions += 1;
            }
            prev = Some((run.peak_ratio, it99));
        }
    }
    println!(
        "  {inversions} magnitude step(s) COST LESS than the step below them, over \
         {} rungs",
        IMPULSE_FINE.len()
    );
    // ⚠ Deliberately not a pass/fail threshold. This is a producer whose job is
    // to make the shape visible; asserting a monotonicity nobody has explained
    // would turn an open question into a gate that fails for a reason its
    // message cannot name.
    assert!(
        prev.is_some(),
        "no rung of the fine ladder completed, so it shows nothing — the rig is \
         wrong, not the ladder"
    );
}

// ---------------------------------------------------------------------------
// Gates.
// ---------------------------------------------------------------------------

/// PCVR physics budget (ms) inside a `90 Hz / 11.1 ms` frame.
///
/// ⚠ **An estimate, not a figure the user stated.** Render (stereo), AI, audio,
/// broadphase and gameplay take the rest. It is quoted here so the verdict below
/// is legible, and the verdict does not turn on it: the measured `p99` is more
/// than an order of magnitude over this, so it also busts `4 ms`, `6 ms`, and
/// the entire `11.1 ms` frame.
const PCVR_PHYSICS_BUDGET_MS: f64 = 2.0;

/// **Positive control: this rig still sees the wall `stick_flex.rs` found.**
///
/// Two-sided, and it has to be. A rig where everything converges would report
/// "momentum posing clears the wall" without there being a wall, and a rig where
/// nothing converges would report it just as loudly. So both arms of the
/// discriminator are asserted: below the wall the held force completes, above it
/// the solve caps out.
#[test]
#[cfg_attr(debug_assertions, ignore = "release-only measurement")]
fn a_held_force_strike_fails_above_the_wall_and_completes_below_it() {
    let below = run_cell(Strike::ForceHeld, 0.05, GRID);
    let above = run_cell(Strike::ForceHeld, 0.25, GRID);
    report_header();
    report_row(Strike::ForceHeld, 0.05, &below);
    report_row(Strike::ForceHeld, 0.25, &above);

    assert!(
        below.completed(),
        "a held force at 5 % of a slapshot did NOT complete ({:?}) — the wall has \
         moved DOWN, and every comparison in this file is scored against where it is",
        below.ended_early
    );
    assert!(
        !above.completed(),
        "a held force at 25 % of a slapshot COMPLETED, reaching d/L = {:.3e}. The \
         wall this file exists to attack is gone, so the momentum comparison below \
         no longer demonstrates anything and its verdict must be re-derived",
        above.peak_ratio
    );
    // ★★ ...and it must fail for the reason this gate NAMES. `completed()` is
    // false for an inverted element or a failed factorisation too, so without
    // this the gate reports "the convergence wall is intact" when the cell died
    // of something else entirely — a different defect demanding the opposite fix.
    let why = above.ended_early.as_deref().unwrap_or_default();
    assert!(
        is_convergence_failure(why),
        "the above-wall cell did fail, but NOT by failing to converge: {why:?}. \
         This gate certifies a Newton convergence wall; anything else here is a \
         separate defect wearing its clothes"
    );
}

/// ★★★ **The headline: posing a strike as momentum clears the wall that posing
/// it as force hits — and it clears it at a DEEPER deflection, not a shallower
/// one.**
///
/// The guard is the whole gate. "The impulse arm converged" is worth nothing on
/// its own, because an arm that barely moves the stick converges trivially. So
/// the deepest deflection *any* force arm reached while completing is measured
/// here rather than hard-coded, and the impulse arm has to beat it.
#[test]
#[cfg_attr(debug_assertions, ignore = "release-only measurement")]
fn a_momentum_strike_converges_deeper_than_any_force_strike_that_converged() {
    report_header();
    let mut deepest_force = 0.0f64;
    let mut any_force_failed = false;
    for strike in [Strike::ForceHeld, Strike::ForcePulse] {
        for magnitude in [0.05, 0.10, 0.25] {
            let run = run_cell(strike, magnitude, GRID);
            report_row(strike, magnitude, &run);
            if run.completed() {
                deepest_force = max_or_nan(deepest_force, run.peak_ratio);
            } else {
                let why = run.ended_early.as_deref().unwrap_or_default();
                assert!(
                    is_convergence_failure(why),
                    "{} at {magnitude}x failed, but not by failing to converge: \
                     {why:?}. This file's central claim rests on the force posing \
                     hitting a CONVERGENCE wall, not on it dying some other way",
                    strike.label()
                );
                any_force_failed = true;
            }
        }
    }
    let impulse = run_cell(Strike::VelocityImpulse, 8.0, GRID);
    report_row(Strike::VelocityImpulse, 8.0, &impulse);

    assert!(
        any_force_failed,
        "no force-posed cell failed, so there is no wall here to clear and this \
         gate is vacuous"
    );
    // ⚠⚠ A floor, not `> 0.0`. The bar is the deepest deflection a force arm
    // reached WHILE CONVERGING, so it moves DOWN as the wall gets stronger: if a
    // change left only the shallowest cells converging, `deepest_force` would
    // collapse, `any_force_failed` would still hold, and the impulse arm would
    // clear a tiny bar — the gate passing LOUDER on weaker evidence. In the limit
    // `> 0.0` accepts a bar of `1e-30`.
    //
    // ⚠ `1e-3` sits BETWEEN two adjacent rungs of the sweep, not comfortably
    // above one: `0.05` reaches `4.96e-3` and the next magnitude down (`0.01`)
    // reaches `9.92e-4`, just under. That is the useful placement — it
    // discriminates one rung from the next — but it is not the "~5x margin" an
    // earlier comment claimed. ⚠⚠ And within the magnitudes this gate actually
    // sweeps, the floor is equivalent to the `> 0.0` arm below: the reachable
    // values are `{0, r(0.05), r(0.10), r(0.25)}`, so it only becomes
    // independent if the deflection RESPONSE shrinks ~5x.
    // ⚠ Two different defects, so two different messages. The `> 0.0` form this
    // replaced said "the rig is broken, not the finding" — right for the
    // nothing-completed case and wrong for a merely shallow bar. Collapsing them
    // into one threshold lost that, and a diagnosis is most of what an assert is
    // worth when it fires.
    assert!(
        deepest_force > 0.0,
        "NO force-posed cell completed, so there is nothing to compare the impulse \
         arm against. The rig is broken, not the finding"
    );
    assert!(
        deepest_force > 1e-3,
        "the deepest CONVERGING force cell reached only d/L = {deepest_force:.3e}. \
         That is not a deflection worth beating, so the impulse arm clearing it \
         demonstrates nothing about posing"
    );
    assert!(
        impulse.completed(),
        "the momentum-posed strike did NOT complete ({:?}) — the file's central \
         claim is false as measured",
        impulse.ended_early
    );
    assert!(
        impulse.peak_ratio > deepest_force,
        "the impulse arm converged at d/L = {:.3e}, which is NOT deeper than the \
         {:.3e} the force arms reached while converging. It therefore converged by \
         moving the stick LESS, and this gate must not be read as evidence that \
         posing matters",
        impulse.peak_ratio,
        deepest_force
    );
}

/// **The `p99` Newton iteration count spans the magnitude sweep — the one half of
/// the cost story that is deterministic enough for CI.**
///
/// Asserts exactly one thing: `p99` iterations differ by more than `4×` between
/// the shallowest and deepest strike. That is a *precondition* for attributing
/// frame cost to iteration count — if iterations did not vary, there would be
/// nothing to attribute to — and it is not the attribution.
///
/// ⚠⚠ **This gate has been renamed TWICE for over-claiming, so read what it
/// asserts, not what it is called.** It reads only `run.iters` and never touches
/// `run.ms`. It was `..._is_iteration_count_not_cost_per_iteration` while
/// enforcing nothing about cost per iteration, then
/// `the_frame_cost_spike_tracks_iteration_count` while establishing no frame-cost
/// spike at all — mutation proved that one by pinning every frame's cost to a
/// constant `1.00 ms`, which leaves no spike anywhere and still passes.
///
/// ⇒ **The attribution lives in
/// [`the_cost_per_iteration_is_flat_across_the_spike`], is reference-box gated,
/// and is NOT a CI guarantee.** Keeping a clock off CI's path cost that, and the
/// cost is real rather than a naming detail.
///
/// ⚠ Splitting them is not cosmetic. `quality-gate.yml` runs eleven binaries in
/// one `cargo test --release` with no `--test-threads=1`, so every release-only
/// gate here executes concurrently, each driving a rayon-parallel solver. A `ms`
/// threshold under that contention fails for a reason its message cannot name,
/// on PRs that changed nothing — and `stick_flex.rs` already keeps all three of
/// its timing instruments behind `refbox::require_quiet_box()` for exactly this.
#[test]
#[cfg_attr(debug_assertions, ignore = "release-only measurement")]
fn the_p99_iteration_count_spans_the_magnitude_sweep() {
    report_header();
    let mut it99 = Vec::new();
    for magnitude in [0.05, 0.50, 2.00] {
        let run = run_cell(Strike::VelocityImpulse, magnitude, GRID);
        report_row(Strike::VelocityImpulse, magnitude, &run);
        assert!(
            run.completed(),
            "impulse at {magnitude}x did not complete ({:?}), so this gate has no \
             sample to attribute",
            run.ended_early
        );
        it99.push(percentile(
            &run.iters.iter().map(|&i| i as f64).collect::<Vec<_>>(),
            0.99,
        ));
    }
    let (lo, hi) = (
        it99.iter().copied().fold(f64::MAX, f64::min),
        it99.iter().copied().fold(0.0f64, f64::max),
    );
    println!(
        "  p99 Newton iterations span {:.1}x ({lo:.0}-{hi:.0})",
        hi / lo
    );
    assert!(
        hi / lo > 4.0,
        "p99 iteration count only spanned {:.1}x ({lo:.0}-{hi:.0}) across these \
         magnitudes, so there is no spike here to attribute to anything",
        hi / lo
    );
}

/// **The wall-time half: cost per Newton iteration is flat across the spike.**
///
/// Two POPULATIONS of frames, not two order statistics — cheap frames (1-2
/// iterations, the stick coasting) against costly ones (10+, the stick being
/// struck), each frame's own `ms/iters`. If cost were linear in iterations those
/// populations agree; if a fixed per-frame overhead or a super-linear term drove
/// the spike, they do not.
///
/// ★ It doubles as the control on this file's own instrument: the solver prints
/// to stdout whenever the `faer` LU fallback fires, and that printing happens
/// INSIDE the timed region, on impact frames only. If it were inflating them,
/// the costly population would show a higher cost per iteration. It does not.
///
/// ⛔ `#[ignore]`d and quiet-box gated, because it is the only claim in this file
/// that irreducibly needs a clock. → `stick_flex.rs`, same treatment.
#[test]
#[ignore = "timing instrument — reference box only, run explicitly"]
fn the_cost_per_iteration_is_flat_across_the_spike() {
    refbox::require_quiet_box();
    report_header();
    let mut cheap: Vec<(usize, f64)> = Vec::new();
    let mut costly: Vec<(usize, f64)> = Vec::new();
    for magnitude in [0.05, 0.50, 2.00] {
        let run = run_cell(Strike::VelocityImpulse, magnitude, GRID);
        report_row(Strike::VelocityImpulse, magnitude, &run);
        assert!(run.completed(), "impulse at {magnitude}x did not complete");
        cheap.extend(run.frames_in(1..=2));
        costly.extend(run.frames_in(10..=usize::MAX));
    }
    // ⚠⚠ A population FLOOR, not `!is_empty()`. The two bands are disjoint
    // literals (`1..=2` against `10..`), so any assertion that they are far apart
    // in iteration count is a tautology — it holds for every possible sample. What
    // genuinely needs asserting is that each population is big enough for a median
    // to be a rate rather than noise: `!is_empty()` accepted `n = 1`, letting a
    // `1.00x` agreement be read off one frame against 290. Piloted at 440 and 80.
    assert!(
        cheap.len() >= 100 && costly.len() >= 20,
        "the sample holds {} frames at 1-2 Newton iterations and {} at 10+. A median \
         over a handful of frames is not a rate, so the flatness below would be read \
         off noise",
        cheap.len(),
        costly.len()
    );
    let mean = |rows: &[(usize, f64)]| {
        rows.iter().map(|&(it, _)| it).sum::<usize>() as f64 / rows.len() as f64
    };
    let (cheap_mean, costly_mean) = (mean(&cheap), mean(&costly));
    let cheap_rate = percentile(&cheap.iter().map(|&(_, r)| r).collect::<Vec<_>>(), 0.5);
    let costly_rate = percentile(&costly.iter().map(|&(_, r)| r).collect::<Vec<_>>(), 0.5);
    let drift = max_or_nan(costly_rate / cheap_rate, cheap_rate / costly_rate);
    println!(
        "  {cheap_rate:.3} ms/iter on {} frames averaging {cheap_mean:.1} iterations, \
         {costly_rate:.3} on {} averaging {costly_mean:.1} — {drift:.2}x apart",
        cheap.len(),
        costly.len(),
    );
    assert!(
        drift < 1.5,
        "cost per Newton iteration differs {drift:.2}x between frames taking 1-2 \
         iterations ({cheap_rate:.3} ms) and frames taking 10+ ({costly_rate:.3} ms). \
         The spike is then NOT purely iteration count, and the claim that reduction \
         cannot touch it does not follow"
    );
}

/// ★★★ **The verdict: a game strike busts the PCVR physics budget on BOTH
/// statistics — marginally on `p50`, catastrophically on `p99`.**
///
/// Every cost figure this stick had been scored on was a `p50` in a smooth ramp,
/// where `stick_flex.rs` reads `1.14 ms/frame` at 60 Hz — `0.57×` a ~2 ms budget.
/// Struck at 90 Hz the same stick at the same DOF on the same box reads `~2.2 ms`
/// (`~1.1×`, over) and a `p99` above `40 ms` (`~20×`, far over).
///
/// ⚠⚠ **This test used to be called `..._fits_the_pcvr_budget_on_p50_...` and
/// asserted `p50 < 2 × budget`.** It printed `p50 2.22 ms = 1.11x budget` — its
/// own refutation — and passed, because the threshold was set at twice the number
/// the name claimed. The `p50` does not fit and never did; the honest contrast is
/// `1.1×` against `20×`, not "fits" against "busts". ★ The `0.57×` figure the old
/// doc leant on is `stick_flex.rs`'s **60 Hz smooth-ramp** number — a different
/// regime at a different `dt` — so the comparison was also across two fixtures.
///
/// ⛔ `#[ignore]`d and quiet-box gated. This claim is irreducibly about
/// milliseconds, and `quality-gate.yml` runs eleven binaries in one
/// `cargo test --release` with no `--test-threads=1`. Under that contention a
/// `ms` threshold fails for a reason its message cannot name, on PRs that changed
/// nothing. `stick_flex.rs` ships only accuracy gates to CI for the same reason.
#[test]
#[ignore = "timing instrument — reference box only, run explicitly"]
fn a_game_strike_busts_the_pcvr_budget_on_both_p50_and_p99() {
    refbox::require_quiet_box();
    let run = run_cell(Strike::VelocityImpulse, 1.0, GRID);
    report_header();
    report_row(Strike::VelocityImpulse, 1.0, &run);
    assert!(
        run.completed(),
        "the strike did not complete ({:?}), so there is no cost distribution to \
         judge",
        run.ended_early
    );

    let p50 = percentile(&run.ms, 0.5);
    let p99 = percentile(&run.ms, 0.99);
    println!(
        "  p50 {p50:.2} ms = {:.2}x budget; p99 {p99:.2} ms = {:.1}x budget; \
         p99/p50 = {:.1}x",
        p50 / PCVR_PHYSICS_BUDGET_MS,
        p99 / PCVR_PHYSICS_BUDGET_MS,
        p99 / p50,
    );
    // ★ Both arms now assert what the name says: over the budget, on both
    // statistics. Piloted at 2.20-2.35 ms and 38-43 ms across runs.
    //
    // ⚠⚠ The `p50` arm is the THINNEST margin on this branch — 13-14 % over its
    // threshold, on a quantity this file's own docs put at ~5 % run-to-run drift.
    //
    // ⚠⚠⚠ And `require_quiet_box()` above is NOT a guarantee that this reading is
    // clean. Measured: a `stick_flex` timing instrument read `3.150 ms/frame`
    // against a true `1.14` — 2.8x wrong — on a run where the quiet-box probe
    // PASSED (`p50 22.76 ms, burst 1.02x`), because the contending work started
    // after the probe sampled. An interleaved A/B then showed no regression at
    // all. ⇒ The gate catches a box that is busy WHEN PROBED; it cannot catch one
    // that gets busy afterwards. Never quote a single reading from behind it.
    // Every other threshold here has >=3x margin or sits on deterministic
    // iteration counts. It is tolerable only because this test is `#[ignore]`d
    // and quiet-box gated, so a flake costs a re-run rather than a red CI check.
    // If it ever fires, re-measure before believing it.
    assert!(
        p50 > PCVR_PHYSICS_BUDGET_MS,
        "p50 was {p50:.2} ms, INSIDE the {PCVR_PHYSICS_BUDGET_MS} ms budget. The \
         smooth-regime cost has improved past what this file reports, so the \
         verdict needs re-deriving rather than silently passing"
    );
    assert!(
        p99 > 7.5 * PCVR_PHYSICS_BUDGET_MS,
        "p99 was {p99:.2} ms, inside 7.5x the physics budget. The impact spike has \
         been fixed or the strike is no longer reaching the stick; either way this \
         file's verdict needs re-deriving"
    );
}

/// **Negative control, with the companion positive arm that makes it mean
/// something — both on Newton ITERATIONS.**
///
/// An unstruck run must be flat: the `Inertial` guess already meets tol, so
/// every frame returns `iter_count = 0`. That alone is worth little, so the
/// struck run's iteration `p99` is asserted beside it.
///
/// ⚠⚠ **This used to compare wall time, and could not fail for its stated
/// reason.** The quiet arm never enters the solver at all — 300 frames of
/// `iter_count = 0`, ~0.07 ms of predictor return — so `struck99 > 5 × quiet99`
/// was a real solve measured against a no-op, cleared by ~600× by any frame
/// taking a single iteration. Mutation confirmed it: scaling the strike to
/// `0.1 %` (880× shallower, no impact regime, at most 2 iterations) left this
/// gate green while every other gate in the file failed. Both arms below now
/// catch it — though the deflection arm fires FIRST, at `d/L = 1.23e-5`, so the
/// iteration arm is never evaluated on that particular mutation. Each is
/// independently reachable; neither is load-bearing alone.
///
/// ★ It also takes wall time off CI's path. `quality-gate.yml` runs eleven
/// binaries in one `cargo test --release` with no `--test-threads=1`, so these
/// gates execute concurrently, each driving a rayon-parallel solver — and
/// `stick_flex.rs` keeps every timing instrument behind `require_quiet_box()`
/// for exactly that reason.
#[test]
#[cfg_attr(debug_assertions, ignore = "release-only measurement")]
fn an_unstruck_run_is_flat_and_a_struck_one_is_not() {
    let quiet = run_cell(Strike::VelocityImpulse, 0.0, GRID);
    let struck = run_cell(Strike::VelocityImpulse, 1.0, GRID);
    report_header();
    report_row(Strike::VelocityImpulse, 0.0, &quiet);
    report_row(Strike::VelocityImpulse, 1.0, &struck);

    assert!(
        quiet.completed() && struck.completed(),
        "both runs must complete: {:?} / {:?}",
        quiet.ended_early,
        struck.ended_early
    );
    assert!(
        quiet.peak_ratio < 1e-12,
        "the unstruck run deflected to d/L = {:.3e} — it is being driven by \
         something this file does not model, so it is not a control",
        quiet.peak_ratio
    );
    // ★ The companion arm the negative control needs: the strike must actually
    // bend the stick. Without it, a strike applied to the wrong axis still costs
    // iterations and still passes everything below.
    assert!(
        struck.peak_ratio > 1e-3,
        "the struck run only reached d/L = {:.3e}. There is no impact regime here, \
         so nothing below certifies that this file's p99 reads an impact",
        struck.peak_ratio
    );

    let quiet_max = quiet.iters.iter().copied().max().unwrap_or(0);
    let struck_it99 = percentile(
        &struck.iters.iter().map(|&i| i as f64).collect::<Vec<_>>(),
        0.99,
    );
    println!("  quiet max {quiet_max} iters vs struck p99 {struck_it99:.0} iters");
    assert!(
        quiet_max <= 1,
        "the unstruck run took up to {quiet_max} Newton iterations in a frame, so \
         \"flat\" is not what this control is measuring"
    );
    // Piloted at 37. `30` leaves room for the impact frame to get cheaper without
    // letting the strike vanish: the mutation that scaled it to 0.1 % read 2.
    assert!(
        struck_it99 >= 30.0,
        "a struck run's iteration p99 is {struck_it99:.0}, not the tens an impact \
         costs. The p99 this file reports is then not reading an impact"
    );
}

/// **What repeated striking actually buys — measured, because the first version
/// of this file only asserted it.**
///
/// Mutation testing set [`STRIKE_PERIOD`] past [`RUN_FRAMES`] — one strike per
/// run instead of ten — and every other gate in this file kept passing. So the
/// design choice was undefended, and the prose defending it was untested.
///
/// What the interval changes is **which frame the `p99` lands on**:
///
/// ```text
///   10 strikes   p99 = 37 iters, worst = 37 iters   ratio 1.00  <- p99 IS an impact frame
///    1 strike    p99 = 14 iters, worst = 37 iters   ratio 0.38  <- p99 is a RING-DOWN frame
/// ```
///
/// ★★ **The worst frame is the same in both runs, which is the control that
/// makes the rest readable** — the strike is identical and only the sampling of
/// it differs. Without it, a higher `p99` under repeated striking could equally
/// mean the stick was being driven harder.
///
/// ⚠⚠ **Everything here is asserted on Newton ITERATIONS, not milliseconds, and
/// that is not a stylistic choice.** The first version of this gate controlled
/// on `max` wall time and failed on its own control: the worst frame read
/// `39.92 ms` on one run and `58.29 ms` on the next — a `1.46x` swing, because a
/// `max` over 300 frames is a **single sample** and one OS hiccup owns it.
/// Iteration counts are deterministic for a given trajectory, so they carry the
/// claim; the wall times are printed beside them as the human-facing number and
/// asserted on nowhere.
///
/// ★ That is worth carrying out of this file: **VR cares about the worst frame,
/// and the worst frame is the statistic this box measures least reliably.** A
/// `p99` over a sample designed to contain impacts is the strongest honest
/// upper statistic available here.
///
/// ⚠ The `p50` also roughly doubles (`~1.15 -> ~2.27 ms` across quiet reps), a
/// real and separate
/// effect: struck three times a second the stick is never fully quiet, so the
/// median frame is doing work too. That is duty cycle, not tail sampling, and it
/// is reported rather than folded into the claim.
#[test]
#[cfg_attr(debug_assertions, ignore = "release-only measurement")]
fn striking_once_leaves_the_p99_blind_to_the_impact() {
    let many = run_cell_every(Strike::VelocityImpulse, 1.0, GRID, STRIKE_PERIOD);
    let once = run_cell_every(Strike::VelocityImpulse, 1.0, GRID, RUN_FRAMES * 2);
    report_header();
    report_row(Strike::VelocityImpulse, 1.0, &many);
    report_row(Strike::VelocityImpulse, 1.0, &once);
    assert!(
        many.completed() && once.completed(),
        "both runs must complete: {:?} / {:?}",
        many.ended_early,
        once.ended_early
    );

    let it99 = |r: &Run| percentile(&r.iters.iter().map(|&i| i as f64).collect::<Vec<_>>(), 0.99);
    let worst = |r: &Run| r.iters.iter().copied().max().unwrap_or(0) as f64;
    let (many99, once99) = (it99(&many), it99(&once));
    let (many_worst, once_worst) = (worst(&many), worst(&once));
    println!(
        "  {} strikes: p99 {many99:.0} of {many_worst:.0} iters = {:.2} | 1 strike: \
         p99 {once99:.0} of {once_worst:.0} = {:.2}. Wall time p50 {:.2} -> {:.2} ms \
         (duty cycle), p99 {:.2} -> {:.2} ms",
        RUN_FRAMES / STRIKE_PERIOD,
        many99 / many_worst,
        once99 / once_worst,
        percentile(&once.ms, 0.5),
        percentile(&many.ms, 0.5),
        percentile(&once.ms, 0.99),
        percentile(&many.ms, 0.99),
    );

    // ★ The control first: same strike, so the worst frame must take the same
    // number of iterations. If it does not, the two runs are different
    // experiments and nothing below compares.
    assert!(
        (many_worst - once_worst).abs() < 1.0,
        "the worst frame took {many_worst:.0} Newton iterations under repeated \
         striking and {once_worst:.0} under one. The two runs are not delivering \
         the same strike, so the p99 comparison below is confounded"
    );
    assert!(
        many99 > 0.9 * many_worst,
        "with {} strikes the p99 ({many99:.0} iterations) is not within 10 % of the \
         worst frame ({many_worst:.0}), so it is not reading the impact regime and \
         STRIKE_PERIOD is not doing the job this file claims for it",
        RUN_FRAMES / STRIKE_PERIOD
    );
    assert!(
        once99 < 0.6 * once_worst,
        "with ONE strike the p99 ({once99:.0} iterations) already reaches {:.0} % of \
         the worst frame ({once_worst:.0}). Repeated striking then buys nothing, and \
         the module docs — and STRIKE_PERIOD itself — should say so",
        100.0 * once99 / once_worst
    );
}

// ---------------------------------------------------------------------------
// Probe 1 — the load path, or the starting point?
// One BE step at a time, so nothing accumulates across frames.
// ---------------------------------------------------------------------------

/// One backward-Euler step from rest, with the blade band's velocity seeded.
struct StepProbe {
    /// Where `x + dt·v` puts the tip, in metres.
    guess_tip: f64,
    converged: bool,
    iters: usize,
    r_norm: f64,
    /// Tip displacement of the state the solve actually reached.
    final_tip: f64,
    /// `‖x_guess − x_final‖ / ‖x_final − x₀‖` — how far the initial guess sits
    /// from the answer, as a fraction of how far the answer sits from rest.
    /// `0` is a perfect guess, `1` is starting at rest.
    guess_err: f64,
}

/// Take exactly one BE step from rest under `load`, starting from `x + dt·v`
/// with `v` seeded on the blade band.
///
/// ⚠ Deliberately a **single step**, not a 300-frame run. The question here is
/// about one solve's basin, and a multi-frame run re-seeds at every strike and
/// carries state between them, so its "peak deflection" is a trajectory
/// property rather than this equation's answer.
fn probe_step(load: f64, seed_tip_m: f64, guess_mode: InitialGuess) -> StepProbe {
    let (mu, lambda) = lame_for(e_eff_for(EI_TARGET));
    let field = MaterialField::uniform(mu, lambda);
    let (nx, ny, nz) = GRID;
    let tet4 = HandBuiltTetMesh::cantilever_bilayer_beam(nx, ny, nz, SPAN, WIDTH, DEPTH, &field);
    let mesh = Tet10Mesh::from_tet4(&tet4);
    let n_dof = 3 * mesh.n_vertices();

    let (x0, rest_z, bc, mut cfg) = rig(&mesh, slapshot_load(EI_TARGET), rho_eff(), false, TOL_REL);
    cfg.dt = VR_DT;
    cfg.initial_guess = guess_mode;
    let tol = cfg.tol;
    let loaded = bc.loaded_vertices.clone();
    let n_loaded = loaded.len();
    let solver: CpuTet10NHSolver<Tet10Mesh> =
        CpuNewtonSolver::new(Tet10, mesh, NullContact, cfg, bc);

    let mut v = vec![0.0; n_dof];
    for &(vertex, _) in &loaded {
        v[3 * vertex as usize + 2] += seed_tip_m / VR_DT;
    }
    let theta = Tensor::from_slice(&[load / n_loaded as f64], &[1]);
    let step = solver.try_replay_step(
        &Tensor::from_slice(&x0, &[n_dof]),
        &Tensor::from_slice(&v, &[n_dof]),
        &theta,
        VR_DT,
    );
    let r_norm = step.as_ref().map_or(f64::NAN, |s| s.final_residual_norm);
    let (x_final, iters, failure) = outcome_of(step, tol, &x0);

    // The guess Newton actually starts from, which is what `guess_mode` selects.
    let guess: Vec<f64> = match guess_mode {
        InitialGuess::Inertial => x0
            .iter()
            .zip(&v)
            .map(|(&xi, &vi)| vi.mul_add(VR_DT, xi))
            .collect(),
        // `InitialGuess` is `#[non_exhaustive]`; anything added later starts
        // somewhere this probe does not model, so it must not be reported as if
        // it did.
        InitialGuess::PreviousState => x0.clone(),
        // Same convention as this file's `expect_used` allowance: in a test, a
        // case the probe cannot model must abort loudly rather than be reported
        // as if it had been handled.
        #[allow(clippy::panic)]
        _ => panic!("probe_step models PreviousState and Inertial only, got {guess_mode:?}"),
    };
    let norm = |a: &[f64], b: &[f64]| {
        a.iter()
            .zip(b)
            .map(|(p, q)| (p - q) * (p - q))
            .sum::<f64>()
            .sqrt()
    };
    let travel = norm(&x_final, &x0);
    StepProbe {
        guess_tip: seed_tip_m,
        converged: failure.is_none(),
        iters,
        r_norm: failure.map_or(r_norm, |(_, r, _, _)| r),
        final_tip: tip_of(&x_final, &loaded, &rest_z),
        guess_err: if travel > 0.0 {
            norm(&guess, &x_final) / travel
        } else {
            f64::NAN
        },
    }
}

/// ★★★ **Seeding velocity does NOT hold the problem fixed — it changes the
/// equation. So the previous diagnostic could not have shown what it claimed.**
///
/// A backward-Euler step solves
///
/// ```text
///   M (x − x₀ − dt·v₀) / dt²  +  f_int(x)  =  F
/// ```
///
/// and **`v₀` is in it**. Seeding the blade band's velocity therefore adds
/// momentum to the *problem*, not just to the starting point — so a seed sweep
/// cannot be described as "the load held fixed, only the guess moved". An
/// earlier producer in this file did exactly that and has been deleted; this
/// ladder is what falsified it. The answer moves with the seed, which
/// this ladder shows directly: at `5.4 N` the converged tip runs `4.90 → 6.07 mm`
/// **monotonically** across the swept seeds, `0.2 → 2.0`. (An earlier draft said
/// `4.84` at `seed 0.1` — a value from a finer grid this loop no longer walks;
/// it was also inconsistent with the `+23.8 %` the same code prints.)
///
/// ⇒ What that experiment really established is narrower and still useful: **a
/// BE step from REST under a suddenly applied load is the hard case, and any
/// initial momentum makes it tractable.** Whether the help comes from the easier
/// equation or from the better starting point, it could not separate — because
/// `InitialGuess::Inertial` ties them together.
///
/// [`whether_the_starting_point_or_the_momentum_does_the_work`] separates them.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn seeding_velocity_moves_the_answer_not_just_the_guess() {
    for magnitude in [0.10, 1.00] {
        let load = slapshot_load(EI_TARGET) * magnitude;
        let unit = one_frame_response(load);
        println!("\n=== ONE BE step from rest, load {load:.1} N. Does the ANSWER move? ===");
        println!(
            "{:>6} {:>11} {:>11} {:>10} {:>7} {:>11} {:>9}",
            "seed", "guess (mm)", "answer (mm)", "guess err", "iters", "r_norm", "outcome"
        );
        let mut answers: Vec<f64> = Vec::new();
        for i in 0..=10 {
            let seed = f64::from(i) * 0.2;
            let p = probe_step(load, seed * unit, InitialGuess::Inertial);
            println!(
                "{seed:>6.2} {:>11.2} {:>11.2} {:>10.3} {:>7} {:>11.3e} {:>9}",
                1e3 * p.guess_tip,
                1e3 * p.final_tip,
                p.guess_err,
                p.iters,
                p.r_norm,
                if p.converged { "ok" } else { "FAILED" },
            );
            if p.converged {
                answers.push(p.final_tip);
            }
        }
        assert!(
            answers.len() >= 3,
            "only {} seeds converged at {load:.1} N — too few to say the answer moves",
            answers.len()
        );
        // ★ The claim is that the answer moves WITH the seed, monotonically. A
        // rise that is not monotone would mean something other than the added
        // momentum is driving it.
        let rises = answers.windows(2).filter(|w| w[1] > w[0]).count();
        let spread = (answers[answers.len() - 1] - answers[0]) / answers[0];
        println!(
            "  answer rose on {rises} of {} steps, total {:.1} % — the seed is in the \
             EQUATION, not only in the guess",
            answers.len() - 1,
            100.0 * spread
        );
        assert!(
            rises == answers.len() - 1 && spread > 0.05,
            "the converged answer did not rise monotonically with the seed ({rises} of \
             {} steps, {:.1} % total). Seeding would then NOT be changing the \
             equation, and the previous diagnostic's framing would have been right \
             after all",
            answers.len() - 1,
            100.0 * spread
        );
    }
}

/// ★★★ **The separator: same equation, two starting points.**
///
/// `InitialGuess::PreviousState` starts Newton at `x₀`; `Inertial` starts it at
/// `x₀ + dt·v₀`. Run both at the **same `v₀`** and the equation is identical —
/// only the starting point differs. That is the comparison
/// [`seeding_velocity_moves_the_answer_not_just_the_guess`] shows the seed sweep
/// could not make.
///
/// - If both converge to the same answer and `Inertial` merely takes fewer
///   iterations, the starting point is a **speed** lever, and what rescues the
///   force wall is the added momentum.
/// - If `Inertial` converges where `PreviousState` does not, the starting point
///   is a **correctness** lever and the original framing was right.
///
/// ★★ The control is that both reach the **same answer** — they are solving one
/// equation, so a disagreement means Newton's landing spot depends on where it
/// set off, and no deflection in this file would mean anything.
///
/// ⚠ At `seed = 0` the two modes give *identical* guesses (`x₀ + dt·0 = x₀`), so
/// that row is a built-in sanity check: it must read the same on both sides.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn whether_the_starting_point_or_the_momentum_does_the_work() {
    for magnitude in [0.10, 1.00] {
        let load = slapshot_load(EI_TARGET) * magnitude;
        let unit = one_frame_response(load);
        println!(
            "\n=== ONE BE step, load {load:.1} N, SAME v0 both sides — only the \
             starting point differs ==="
        );
        println!(
            "{:>6} {:>26} {:>26} {:>12}",
            "seed", "PreviousState (x0)", "Inertial (x0 + dt*v0)", "answers"
        );
        println!(
            "{:>6} {:>9} {:>7} {:>9} {:>9} {:>7} {:>9} {:>12}",
            "", "answer", "iters", "outcome", "answer", "iters", "outcome", "agree?"
        );
        let mut both = 0usize;
        for i in 0..=10 {
            let seed = f64::from(i) * 0.2;
            let prev = probe_step(load, seed * unit, InitialGuess::PreviousState);
            let iner = probe_step(load, seed * unit, InitialGuess::Inertial);
            let agree = if prev.converged && iner.converged {
                format!(
                    "{:.2e}",
                    (prev.final_tip - iner.final_tip).abs() / iner.final_tip
                )
            } else {
                "-".to_owned()
            };
            println!(
                "{seed:>6.2} {:>9.2} {:>7} {:>9} {:>9.2} {:>7} {:>9} {agree:>12}",
                1e3 * prev.final_tip,
                prev.iters,
                if prev.converged { "ok" } else { "FAILED" },
                1e3 * iner.final_tip,
                iner.iters,
                if iner.converged { "ok" } else { "FAILED" },
            );
            if prev.converged && iner.converged {
                both += 1;
                let rel = (prev.final_tip - iner.final_tip).abs() / iner.final_tip;
                assert!(
                    rel < 1e-3,
                    "at seed {seed:.2} the two starting points converged to DIFFERENT \
                     answers ({:.4} vs {:.4} mm, {rel:.2e} apart) while solving the \
                     same equation. Newton's landing spot then depends on where it \
                     set off, and no deflection in this file means anything",
                    1e3 * prev.final_tip,
                    1e3 * iner.final_tip
                );
            }
        }
        // ⚠ Say so when the agreement control never ran. It is conditional on
        // both sides converging, and if `PreviousState` fails everywhere the
        // control is vacuous — which is a result, not a pass.
        println!(
            "  both sides converged on {both} of 11 rows{}",
            if both == 0 {
                " — the same-answer control did NOT run"
            } else {
                ""
            }
        );
    }
}

// ---------------------------------------------------------------------------
// Probe 2 — same distance from the answer, different direction.
// Holds `p` fixed so the equation cannot move while the start does.
// ---------------------------------------------------------------------------

/// The axial profile a guess-error is given, as a function of rest `x/L`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Shape {
    /// Non-zero on the blade band only — the field a velocity seed imposes, and
    /// a discontinuous one.
    Band,
    /// Linear in `x`: a rigid rotation about the clamp. Smooth, and wrong in
    /// curvature everywhere.
    Rotation,
    /// `3(x/L)² − (x/L)³`, the static deflection curve of a tip-loaded
    /// cantilever — **the shape the answer itself has**.
    TipLoadCurve,
    /// The first free-vibration mode of a clamped-free beam. Smooth, and the
    /// shape a struck stick actually rings in.
    FirstMode,
}

impl Shape {
    const fn label(self) -> &'static str {
        match self {
            Self::Band => "band",
            Self::Rotation => "rotation",
            Self::TipLoadCurve => "tip-load",
            Self::FirstMode => "mode-1",
        }
    }

    /// Profile value at rest coordinate `s = x/L`, unnormalised.
    fn at(self, s: f64) -> f64 {
        match self {
            Self::Band => f64::from(s > 1.0 - 1e-9),
            Self::Rotation => s,
            Self::TipLoadCurve => 3.0 * s * s - s * s * s,
            Self::FirstMode => {
                // Clamped-free mode 1: cosh−cos − σ(sinh−sin), βL = 1.8751,
                // σ = 0.734_096. Standard Euler–Bernoulli eigenfunction.
                let b = 1.875_104_068_711_961 * s;
                (b.cosh() - b.cos()) - 0.734_096 * (b.sinh() - b.sin())
            }
        }
    }
}

/// The fixed-equation rig the shape probe runs on: one `p`, one answer, and a
/// solver that starts Newton wherever it is handed.
struct ShapeRig {
    n_dof: usize,
    /// Rest `x/L` per vertex, for evaluating a [`Shape`] profile.
    axial: Vec<f64>,
    x_rest: Vec<f64>,
    /// The answer this equation has, found by starting at `p`.
    x_star: Vec<f64>,
    /// `p = x₀ + dt·v₀`. The equation depends on **only** this.
    p: Vec<f64>,
    theta_value: f64,
    tol: f64,
    solver: CpuTet10NHSolver<Tet10Mesh>,
    star_iters: usize,
    /// `‖x* − x_rest‖`, the yardstick every error is scaled against.
    travel: f64,
}

/// Euclidean distance between two DOF vectors.
fn dof_distance(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(u, w)| (u - w) * (u - w))
        .sum::<f64>()
        .sqrt()
}

impl ShapeRig {
    fn build() -> Self {
        let (mu, lambda) = lame_for(e_eff_for(EI_TARGET));
        let field = MaterialField::uniform(mu, lambda);
        let (nx, ny, nz) = GRID;
        let tet4 =
            HandBuiltTetMesh::cantilever_bilayer_beam(nx, ny, nz, SPAN, WIDTH, DEPTH, &field);
        let mesh = Tet10Mesh::from_tet4(&tet4);
        let n_dof = 3 * mesh.n_vertices();
        let axial: Vec<f64> = mesh.positions().iter().map(|q| q.x / SPAN).collect();

        let load = slapshot_load(EI_TARGET);
        let (x_rest, _rest_z, bc, mut cfg) = rig(&mesh, load, rho_eff(), false, TOL_REL);
        cfg.dt = VR_DT;
        let loaded = bc.loaded_vertices.clone();
        let theta_value = load / loaded.len() as f64;

        // `p` for a strike known to converge, so there is an answer to aim at.
        let seed_tip = 0.2 * one_frame_response(load);
        let mut p = x_rest.clone();
        for &(vertex, _) in &loaded {
            p[3 * vertex as usize + 2] += seed_tip;
        }

        let mut cfg_a = cfg;
        cfg_a.initial_guess = InitialGuess::Inertial;
        // ⚠⚠ Enriched ONCE and cloned. Every `VertexId` in the boundary
        // conditions and every index in `axial` is derived from this instance, so
        // handing the solvers separately-enriched meshes would apply those
        // indices to different objects. It is correct today only because
        // `from_tet4` numbers midside nodes deterministically — asserted nowhere,
        // and `Tet10Mesh` carries curvature/projection constructors whose future
        // use would break it. If the numbering ever diverged, the clamp and the
        // load would land on the wrong nodes and every reported deflection would
        // be wrong while every gate stayed green.
        let solver_a: CpuTet10NHSolver<Tet10Mesh> =
            CpuNewtonSolver::new(Tet10, mesh.clone(), NullContact, cfg_a, bc.clone());
        let v_star: Vec<f64> = p
            .iter()
            .zip(&x_rest)
            .map(|(pi, xi)| (pi - xi) / VR_DT)
            .collect();
        let star = solver_a
            .try_replay_step(
                &Tensor::from_slice(&x_rest, &[n_dof]),
                &Tensor::from_slice(&v_star, &[n_dof]),
                &Tensor::from_slice(&[theta_value], &[1]),
                VR_DT,
            )
            .expect("the reference solve must converge or there is no answer to aim at");

        let mut cfg_b = cfg;
        cfg_b.initial_guess = InitialGuess::PreviousState;
        let solver: CpuTet10NHSolver<Tet10Mesh> =
            CpuNewtonSolver::new(Tet10, mesh, NullContact, cfg_b, bc);

        let travel = dof_distance(&star.x_final, &x_rest);
        Self {
            n_dof,
            axial,
            x_rest,
            x_star: star.x_final,
            p,
            theta_value,
            tol: cfg_b.tol,
            solver,
            star_iters: star.iter_count,
            travel,
        }
    }

    /// Solve the fixed equation starting from `start`.
    ///
    /// ★ `v_prev` is chosen as `(p − start)/dt` so that `x_prev + dt·v_prev = p`
    /// no matter where `start` is — the equation is untouched, only Newton's
    /// starting point moves.
    /// ⚠ Returns the failure KIND, not a bool, for the same reason
    /// [`ImpactFrame::run`] does: on a validity violation `stickrig::outcome_of`
    /// SYNTHESISES the iteration count (`0`) and the final position (`x_rest`),
    /// so a caller must not print either as a measurement. Every row on this
    /// fixture converges today, which is exactly the state Probe 3 was in at
    /// three of its four magnitudes before the fourth one exposed it.
    fn run_from(&self, start: &[f64]) -> (Option<&'static str>, usize, Vec<f64>) {
        let v: Vec<f64> = self
            .p
            .iter()
            .zip(start)
            .map(|(pi, si)| (pi - si) / VR_DT)
            .collect();
        let step = self.solver.try_replay_step(
            &Tensor::from_slice(start, &[self.n_dof]),
            &Tensor::from_slice(&v, &[self.n_dof]),
            &Tensor::from_slice(&[self.theta_value], &[1]),
            VR_DT,
        );
        let (x_final, iters, failure) = outcome_of(step, self.tol, &self.x_rest);
        (failure.map(|f| f.0), iters, x_final)
    }

    /// A start displaced from `x*` by `err_frac · travel`, along `shape`.
    ///
    /// Returns the start and the cosine between the error and the answer's own
    /// displacement from rest — "how much does this error look like the thing
    /// Newton is trying to find", with magnitude divided out.
    fn start_along(&self, shape: Shape, err_frac: f64) -> (Vec<f64>, f64) {
        let mut dir = vec![0.0; self.n_dof];
        for (v, &s) in self.axial.iter().enumerate() {
            dir[3 * v + 2] = shape.at(s);
        }
        let mag = dir.iter().map(|d| d * d).sum::<f64>().sqrt();
        let scale = err_frac * self.travel / mag;
        let start: Vec<f64> = self
            .x_star
            .iter()
            .zip(&dir)
            .map(|(xs, d)| d.mul_add(scale, *xs))
            .collect();
        let (mut dot, mut na, mut nb) = (0.0, 0.0, 0.0);
        for ((si, xs), xr) in start.iter().zip(&self.x_star).zip(&self.x_rest) {
            let (a, b) = (si - xs, xs - xr);
            dot += a * b;
            na += a * a;
            nb += b * b;
        }
        (start, dot / (na.sqrt() * nb.sqrt()))
    }
}

/// Guess-error magnitudes swept, as a fraction of `‖x* − x_rest‖`.
const ERR_FRACTIONS: [f64; 4] = [0.25, 0.50, 1.00, 2.00];

/// The rung the published shape ratio is quoted at — the smallest, where the
/// band/smooth gap is widest and least confounded by the error's own amplitude.
const RATIO_ERR_FRAC: f64 = ERR_FRACTIONS[0];

/// ★★★ **Same distance from the answer, different DIRECTION. Does the shape of
/// the error set the iteration count?**
///
/// The previous diagnostic left a sharp anomaly: a guess sitting at `19 %` of the
/// answer converged in `6` iterations while one at `88 %` took `51`, and the
/// full-vector distance agreed the second was *closer*. So distance is not what
/// Newton is paying for. The hypothesis is **shape** — a velocity seed puts its
/// error on the blade band alone, a discontinuous field, so a larger seed buys a
/// righter tip on a more wrongly-shaped guess.
///
/// ★★ **The design this rests on.** A backward-Euler step solves
/// `M(x − p)/dt² + f_int(x) = F` with `p = x₀ + dt·v₀`, so the equation — and
/// therefore the answer — **depends only on `p`**. Fixing `p` and choosing `x₀'`
/// freely with `v₀' = (p − x₀')/dt` puts Newton's starting point anywhere while
/// leaving the problem untouched. `InitialGuess::Inertial` cannot do this: it
/// always starts *at* `p`, the very point that defines the equation, so under
/// `Inertial` the guess and the problem are one knob. That is why the earlier
/// seed sweep could not separate them.
///
/// Two controls make the reading safe:
///
/// - **`err = 0` must converge immediately.** Needing real iterations from `x*`
///   would mean `x*` is not the answer and every distance is measured from the
///   wrong point.
/// - **every start must land on the same `x*`.** They share one equation; a
///   disagreement means `x_prev` does more than feed the inertia term and the
///   whole construction is invalid.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn whether_the_shape_of_the_guess_error_sets_the_iteration_count() {
    let r = ShapeRig::build();
    println!(
        "\n=== SAME equation (p fixed), SAME |error|, different error SHAPE ===\n  \
         load {:.1} N, answer reached from p in {} iters, |x* − x_rest| = {:.3} mm",
        slapshot_load(EI_TARGET),
        r.star_iters,
        1e3 * r.travel
    );

    let (fail0, iters0, _) = r.run_from(&r.x_star);
    println!(
        "  control: starting AT x* -> {iters0} iters, {}",
        fail0.unwrap_or("ok")
    );
    assert!(
        fail0.is_none() && iters0 <= 1,
        "starting at x* took {iters0} iterations, so x* is not the answer and every \
         distance below is measured from the wrong point"
    );

    println!(
        "{:>10} {:>8} {:>9} {:>8} {:>10} {:>18}",
        "shape", "|err|", "cos", "iters", "answer err", "outcome"
    );
    let mut converged_shapes: std::collections::BTreeSet<&'static str> =
        std::collections::BTreeSet::new();
    let (mut band_iters, mut smooth_iters): (Option<usize>, Option<usize>) = (None, None);
    for err_frac in ERR_FRACTIONS {
        for shape in [
            Shape::Band,
            Shape::Rotation,
            Shape::TipLoadCurve,
            Shape::FirstMode,
        ] {
            let (start, cos) = r.start_along(shape, err_frac);
            let (failure, iters, x_final) = r.run_from(&start);
            let ok = failure.is_none();
            let answer_err = dof_distance(&x_final, &r.x_star) / r.travel;
            let tripped = failure == Some(FAIL_VALIDITY);
            let it_col = if tripped {
                "--".to_owned()
            } else {
                iters.to_string()
            };
            let err_col = if tripped {
                "--".to_owned()
            } else {
                format!("{answer_err:.2e}")
            };
            println!(
                "{:>10} {err_frac:>8.2} {cos:>9.3} {it_col:>8} {err_col:>10} {:>18}",
                shape.label(),
                failure.unwrap_or("ok")
            );
            if ok {
                converged_shapes.insert(shape.label());
                if (err_frac - RATIO_ERR_FRAC).abs() < 1e-12 {
                    if shape == Shape::Band {
                        band_iters = Some(iters);
                    } else {
                        smooth_iters = Some(smooth_iters.map_or(iters, |b: usize| b.min(iters)));
                    }
                }
                assert!(
                    answer_err < 1e-3,
                    "{} at |err| {err_frac} converged to a DIFFERENT answer \
                     ({answer_err:.2e} away). `x_prev` does more than feed the inertia \
                     term, so holding `p` fixed does not hold the equation fixed and \
                     this construction is invalid",
                    shape.label()
                );
            }
        }
    }
    // ⚠ Counts distinct SHAPES, not rows. `converged >= 4` counted rows, and 4 is
    // exactly what ONE shape contributes when it converges at all four `err_frac`
    // values and the other three fail everywhere — so the guard passed on a table
    // with no cross-shape comparison left in it, which is the only thing this
    // diagnostic exists to provide.
    assert!(
        converged_shapes.len() >= 2,
        "only {} distinct shape(s) converged ({converged_shapes:?}) — a comparison \
         BETWEEN shapes needs at least two, and this table is the sole backing for \
         the 46.8x figure quoted elsewhere",
        converged_shapes.len()
    );

    // ★★★ **The `46.8x` this file's headline rests on, COMPUTED and gated.**
    //
    // It used to be read off the printed table by eye, with nothing asserting it
    // — and the iterations column cannot be read safely by eye either, because a
    // row that hits `max_newton_iter` reports the CAP as its iteration count and
    // prints indistinguishably from a converged one. `run_from` returns whether
    // the row converged, and both rows feeding the ratio are required to have.
    let (band, smooth) = (
        band_iters.expect("the Band row at the ratio's err_frac must converge"),
        smooth_iters.expect("at least one smooth row at the ratio's err_frac must converge"),
    );
    let ratio = band as f64 / smooth as f64;
    println!(
        "  at |err| {RATIO_ERR_FRAC}: band {band} iterations against {smooth} for the \
         best smooth shape — {ratio:.1}x"
    );
    // Piloted at 234/5 = 46.8x. `10x` keeps a wide margin while refusing to let
    // the headline survive a collapse of the effect it names.
    assert!(
        ratio > 10.0,
        "a band-localised guess error cost {ratio:.1}x a smooth one at matched \
         distance ({band} against {smooth} iterations), not the order of magnitude \
         this file and `InitialGuess`'s docs claim. The shape finding does not hold \
         as measured"
    );
}

// ---------------------------------------------------------------------------
// Probe 3 — a real impact frame, and the same intervention end to end.
// Mid-trajectory rather than from rest; this is the claim that ships.
// ---------------------------------------------------------------------------

/// Where Newton is started on a real impact frame.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Start {
    /// `x₀ + dt·v₀` — exactly what `InitialGuess::Inertial` does today, and
    /// band-shaped whenever the strike is.
    AtP,
    /// `x₀` — what `InitialGuess::PreviousState` does. The control.
    AtPrevious,
    /// The predicted tip displacement, redistributed along the beam on a smooth
    /// profile instead of dumped on the blade band.
    Smoothed(Shape),
    /// A modal arm. `x₀ + Φ_S Φ_Sᵀ M (p − x₀)` for [`Band::Low`] and
    /// [`Band::Random`] — the predicted increment with everything outside a
    /// subspace removed.
    ///
    /// ⚠ That formula is NOT what the other five bands compute: four rescale by
    /// `β` and zero or replace components, and [`Band::ScaledLikeLow`] is not a
    /// projection at all. See [`Band`] for what each one does.
    ///
    /// ⚠ Only [`ImpactFrame`] can step this. `trajectory_with` and
    /// `divergence_trace` pass `None` for the basis, so a `Modal` arm reaching
    /// either panics — the modal arms have no end-to-end or lockstep
    /// counterpart, and the type does not say so.
    Modal(ModalArm),
}

impl Start {
    fn label(self) -> String {
        match self {
            Self::AtP => "p (Inertial)".to_owned(),
            Self::AtPrevious => "x0 (Previous)".to_owned(),
            Self::Smoothed(s) => format!("smooth:{}", s.label()),
            Self::Modal(a) => format!("modal:{} r={}", a.band.label(), a.rank),
        }
    }
}

/// ★★★ **On a REAL impact frame, does a smoothed start cut the iteration count?**
///
/// [`whether_the_shape_of_the_guess_error_sets_the_iteration_count`] showed a
/// band-localised error costs `46.8×` a smooth one at matched distance, on a
/// *synthetic* error. This is the claim that matters: the same intervention on an
/// impact frame the game would actually produce.
///
/// The stick is advanced through a full strike and its ring-down under the normal
/// `Inertial` path, and then — at the next strike — `p = x₀ + dt·v₀` is held
/// **exactly** and only Newton's starting point is varied. The physics is
/// untouched: same load, same momentum, same answer. Only the guess moves.
///
/// ★★ The control is that every start reaches the **same** `x_final`. They share
/// one equation. A disagreement means this is changing the simulation rather
/// than the way it is solved, and any speedup would be worthless.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn whether_a_smoothed_start_cuts_iterations_on_a_real_impact_frame() {
    // ★ Same requirement Probe 4 carries: the neutrality cross-check is
    // skippable at any magnitude where `p` is inverted, and a table whose
    // construction was never shown to be equation-preserving is not evidence.
    let mut cross_check_ran = false;
    for magnitude in [0.25, 1.00, 2.00, 8.00] {
        let probe = ImpactFrame::at_strike(magnitude, STRIKE_PERIOD);
        println!(
            "\n=== REAL impact frame: impulse {magnitude:.2}x, struck at frame {}, \
             after one prior strike ===\n  p is {:.1} mm from x0 at the tip; the \
             answer is {:.1} mm from x0. **Inertial baseline: {} iters**",
            STRIKE_PERIOD,
            1e3 * probe.p_tip,
            1e3 * probe.answer_tip,
            probe.star_iters,
        );
        println!(
            "{:>15} {:>8} {:>11} {:>10} {:>18}",
            "start", "iters", "start->x*", "answer err", "outcome"
        );
        // ★ The baseline is the REAL `Inertial` path, not the `AtP` row. `AtP`
        // reproduces it exactly whenever `p` is a valid configuration — and when
        // it is not, `AtP` dies on a validity check that `Inertial` never
        // performs, because `Inertial` keeps `x_prev = x0`.
        let baseline = probe.star_iters;
        let mut at_p: Option<usize> = None;
        let mut at_p_kind: Option<&'static str> = None;
        let mut best = usize::MAX;
        for start in [
            Start::AtP,
            Start::AtPrevious,
            Start::Smoothed(Shape::TipLoadCurve),
            Start::Smoothed(Shape::FirstMode),
            Start::Smoothed(Shape::Rotation),
        ] {
            let (failure, iters, dist, answer_err) = probe.run(start, None);
            let ok = failure.is_none();
            // ⚠ Same blanking as Probe 4's table, and it belongs here too: on a
            // validity trip `stickrig::outcome_of` synthesises `iters = 0` and
            // `x_final = x₀`, which makes `answer_err` exactly `1.00e0`. Both are
            // constants, not observations. The fix landed only in Probe 4 first
            // — a partial application of a fix whose commit message claimed it
            // whole.
            let tripped = failure == Some(FAIL_VALIDITY);
            let it_col = if tripped {
                "--".to_owned()
            } else {
                iters.to_string()
            };
            let err_col = if tripped {
                "--".to_owned()
            } else {
                format!("{answer_err:.2e}")
            };
            println!(
                "{:>15} {it_col:>8} {dist:>11.3} {err_col:>10} {:>18}",
                start.label(),
                failure.unwrap_or("ok")
            );
            if ok {
                // Piloted on this probe's own readings: the largest answer error
                // over all 20 cells it runs — 4 magnitudes × 5 starts, including
                // `Shape::Rotation`, which only this probe carries — is `2.6e-8`,
                // so `1e-5` clears it by `385×`. ⚠ Measured over every row, not
                // read off the one cell a doc comment happens to quote; doing the
                // latter is how Probe 4's pilot first cited its second-largest.
                assert!(
                    answer_err < 1e-5,
                    "{} reached a DIFFERENT answer ({answer_err:.2e} away) on the same \
                     equation — this is changing the simulation, not the way it is \
                     solved",
                    start.label()
                );
                if start == Start::AtP {
                    at_p = Some(iters);
                } else if !matches!(start, Start::AtPrevious) {
                    best = best.min(iters);
                }
            } else if start == Start::AtP {
                at_p_kind = failure;
            }
        }
        // Cross-check: where `p` is valid, the fixed-`p` construction must
        // reproduce the real path exactly. If it ever disagrees while both
        // converge, the construction is not neutral and every row is suspect.
        match at_p {
            Some(i) => {
                cross_check_ran = true;
                assert!(
                    i == baseline,
                    "the fixed-p construction took {i} iterations from `p` where the \
                     real Inertial path took {baseline}. Holding `p` fixed is then NOT \
                     equivalent to what the solver does, and this whole table is invalid"
                );
            }
            // ⚠ The KIND, read rather than assumed. This branch used to say
            // "failed a validity check — `p` is an inverted configuration" for
            // ANY failure, including an iteration cap, which the table beside it
            // would simultaneously print as `iter-cap` with a real count. The
            // same fix landed in Probe 4 one commit earlier and not here.
            None => println!(
                "  note: starting AT p ended in `{}` — the real Inertial path never has \
                 to hold `p` as `x_prev`, so the baseline stays its {baseline} iters \
                 and the neutrality cross-check could not run at this magnitude.",
                at_p_kind.unwrap_or("an unnamed failure")
            ),
        }
        if best == usize::MAX {
            println!("  no smoothed start converged — smoothing does NOT transfer here");
        } else {
            println!(
                "  best smoothed start: {best} iters against {baseline} for Inertial \
                 — {:.2}x",
                baseline as f64 / best as f64
            );
        }
    }
    assert!(
        cross_check_ran,
        "the neutrality cross-check did not run at ANY magnitude, so nothing in this \
         probe is backed by evidence that the fixed-p construction is equation-preserving"
    );
}

/// A real impact frame, captured mid-trajectory: the state just after the strike
/// velocity lands, with `p` pinned so only the starting point can vary.
struct ImpactFrame {
    n_dof: usize,
    axial: Vec<f64>,
    x0: Vec<f64>,
    /// `x₀ + dt·v₀`. Fixed — it defines the equation.
    p: Vec<f64>,
    /// Tip displacement of `p` relative to `x₀`.
    p_tip: f64,
    /// Tip displacement of the answer relative to `x₀`.
    answer_tip: f64,
    x_star: Vec<f64>,
    /// Iterations the REAL `Inertial` path took on this frame — `x_prev = x₀`,
    /// `v_prev = v₀`, guess at `p`. ★ This is the baseline, not the `AtP` row:
    /// `AtP` hands the solver `x_prev = p`, and when `p` is an inverted
    /// configuration that trips a validity check the real path never sees.
    star_iters: usize,
    /// `‖x* − x₀‖`, the yardstick distances are reported against.
    travel: f64,
    theta_value: f64,
    tol: f64,
    solver: CpuTet10NHSolver<Tet10Mesh>,
    loaded: Vec<(VertexId, LoadAxis)>,
}

impl ImpactFrame {
    /// Advance the impulse arm through `warmup` frames under the normal
    /// `Inertial` path, then land the next strike and freeze the frame.
    fn at_strike(magnitude: f64, warmup: usize) -> Self {
        let (mu, lambda) = lame_for(e_eff_for(EI_TARGET));
        let field = MaterialField::uniform(mu, lambda);
        let (nx, ny, nz) = GRID;
        let tet4 =
            HandBuiltTetMesh::cantilever_bilayer_beam(nx, ny, nz, SPAN, WIDTH, DEPTH, &field);
        let mesh = Tet10Mesh::from_tet4(&tet4);
        let n_dof = 3 * mesh.n_vertices();
        let axial: Vec<f64> = mesh.positions().iter().map(|q| q.x / SPAN).collect();

        let (x_rest, rest_z, bc, mut cfg) =
            rig(&mesh, slapshot_load(EI_TARGET), rho_eff(), false, TOL_REL);
        cfg.dt = VR_DT;
        let loaded = bc.loaded_vertices.clone();

        let mut cfg_a = cfg;
        cfg_a.initial_guess = InitialGuess::Inertial;
        // ⚠⚠ Enriched ONCE and cloned. Every `VertexId` in the boundary
        // conditions and every index in `axial` is derived from this instance, so
        // handing the solvers separately-enriched meshes would apply those
        // indices to different objects. It is correct today only because
        // `from_tet4` numbers midside nodes deterministically — asserted nowhere,
        // and `Tet10Mesh` carries curvature/projection constructors whose future
        // use would break it. If the numbering ever diverged, the clamp and the
        // load would land on the wrong nodes and every reported deflection would
        // be wrong while every gate stayed green.
        let advancer: CpuTet10NHSolver<Tet10Mesh> =
            CpuNewtonSolver::new(Tet10, mesh.clone(), NullContact, cfg_a, bc.clone());
        let mut cfg_b = cfg;
        cfg_b.initial_guess = InitialGuess::PreviousState;
        let solver: CpuTet10NHSolver<Tet10Mesh> =
            CpuNewtonSolver::new(Tet10, mesh, NullContact, cfg_b, bc);

        // The impulse arm carries no external load at all.
        let theta = Tensor::from_slice(&[0.0], &[1]);
        let strike_velocity = slapshot_equivalent_tip_velocity() * magnitude;
        let (mut x, mut v) = (x_rest, vec![0.0; n_dof]);
        for k in 0..warmup {
            if k % STRIKE_PERIOD == 0 {
                for &(vertex, _) in &loaded {
                    v[3 * vertex as usize + 2] += strike_velocity;
                }
            }
            one_frame(&advancer, &mut x, &mut v, &theta, VR_DT)
                .expect("the warm-up trajectory must complete or there is no impact frame");
        }
        // The strike under test.
        for &(vertex, _) in &loaded {
            v[3 * vertex as usize + 2] += strike_velocity;
        }
        let x0 = x.clone();
        let p: Vec<f64> = x0
            .iter()
            .zip(&v)
            .map(|(xi, vi)| vi.mul_add(VR_DT, *xi))
            .collect();

        let star = advancer
            .try_replay_step(
                &Tensor::from_slice(&x0, &[n_dof]),
                &Tensor::from_slice(&v, &[n_dof]),
                &theta,
                VR_DT,
            )
            .expect("the Inertial baseline must converge or there is nothing to improve");
        let x_star = star.x_final;
        let tip_of_rel = |a: &[f64]| tip_of(a, &loaded, &rest_z) - tip_of(&x0, &loaded, &rest_z);
        Self {
            n_dof,
            axial,
            p_tip: tip_of_rel(&p),
            answer_tip: tip_of_rel(&x_star),
            star_iters: star.iter_count,
            travel: dof_distance(&x_star, &x0),
            x0,
            p,
            x_star,
            theta_value: 0.0,
            tol: cfg_b.tol,
            solver,
            loaded,
        }
    }

    /// The starting point a [`Start`] selects, at this frame.
    fn start_point(&self, start: Start, modal: Option<&ModalRig>) -> Vec<f64> {
        smoothed_start(start, &self.x0, &self.p, &self.axial, &self.loaded, modal)
    }

    /// Solve the frozen frame from `start`. Returns
    /// `(failure kind or None, iterations, ‖start − x*‖/travel,
    /// ‖x_final − x*‖/travel)`.
    ///
    /// ⚠⚠ **The kind is returned rather than collapsed to a bool, because the
    /// kinds are not interchangeable in this rig.** The construction hands the
    /// start point in as `x_prev`, and the solver validity-checks `x_prev`
    /// BEFORE the Newton loop while deliberately NOT checking the initial
    /// iterate (`newton.rs`, `check_validity_at_step_start`). So a start that
    /// folds an element is a hard failure HERE and a non-event for a real
    /// predictor, whose first iterate is never checked and which would simply
    /// iterate away from it. Printing that beside a genuine iteration cap as a
    /// single `FAILED` invites reading a harness gate as a physical result —
    /// which an earlier version of this file did for every arm except `AtP`.
    ///
    /// ⚠ On a validity violation the iteration count and final position are
    /// SYNTHESISED by `stickrig::outcome_of` — `0` and `x₀` — so a caller must
    /// not print them as measurements. They are not observations of anything.
    fn run(
        &self,
        start: Start,
        modal: Option<&ModalRig>,
    ) -> (Option<&'static str>, usize, f64, f64) {
        let s = self.start_point(start, modal);
        // ★ `v_prev` is chosen so `x_prev + dt·v_prev = p` regardless of `start`,
        // which is what keeps the equation — and the answer — fixed.
        let v: Vec<f64> = self
            .p
            .iter()
            .zip(&s)
            .map(|(pi, si)| (pi - si) / VR_DT)
            .collect();
        let step = self.solver.try_replay_step(
            &Tensor::from_slice(&s, &[self.n_dof]),
            &Tensor::from_slice(&v, &[self.n_dof]),
            &Tensor::from_slice(&[self.theta_value], &[1]),
            VR_DT,
        );
        let (x_final, iters, failure) = outcome_of(step, self.tol, &self.x0);
        (
            failure.map(|f| f.0),
            iters,
            dof_distance(&s, &self.x_star) / self.travel,
            dof_distance(&x_final, &self.x_star) / self.travel,
        )
    }
}

/// One frame stepped from an arbitrary starting point, holding the physics fixed.
///
/// ⚠⚠ **The velocity update uses the TRUE previous position, not the start.**
/// `x_prev` is being used here as a lever on where Newton begins, not as a claim
/// about where the stick was; updating `v` from it would make the trajectory
/// diverge from the one this is supposed to reproduce exactly.
fn one_frame_from<S: Solver>(
    solver: &S,
    x: &mut Vec<f64>,
    v: &mut [f64],
    theta: &Tensor<f64>,
    start: &[f64],
) -> Result<(usize, f64), String> {
    let n_dof = x.len();
    // `p` is what the physics depends on, and it is computed from the true state.
    let p: Vec<f64> = x
        .iter()
        .zip(&*v)
        .map(|(xi, vi)| vi.mul_add(VR_DT, *xi))
        .collect();
    let v_eff: Vec<f64> = p
        .iter()
        .zip(start)
        .map(|(pi, si)| (pi - si) / VR_DT)
        .collect();
    // ⚠⚠ Built BEFORE the clock starts, exactly as `stickrig::one_frame` does.
    // `Tensor::from_slice` is two `to_vec`s, so leaving these inside the timed
    // region charged this path ~4 allocations and ~6.5 KB of memcpy per frame
    // that the shipped path is not charged — a systematic bias, and one pointing
    // the WRONG way, since it inflated the arm being compared against.
    let x_in = Tensor::from_slice(start, &[n_dof]);
    let v_in = Tensor::from_slice(&v_eff, &[n_dof]);
    let t0 = std::time::Instant::now();
    let step = solver
        .try_replay_step(&x_in, &v_in, theta, VR_DT)
        .map_err(|e| describe_failure(&e))?;
    let ms = t0.elapsed().as_secs_f64() * 1e3;
    if !step.x_final.iter().all(|f| f.is_finite()) {
        return Err("non-finite x_final".to_owned());
    }
    for (vi, (xf, xp)) in v.iter_mut().zip(step.x_final.iter().zip(x.iter())) {
        *vi = (xf - xp) / VR_DT;
    }
    x.clone_from(&step.x_final);
    Ok((step.iter_count, ms))
}

/// ★★★ **End to end: does a smoothed start move the `p99` the whole arc is
/// about — without moving the simulation?**
///
/// Per-frame the intervention is worth `1.4–6.3×`
/// ([`whether_a_smoothed_start_cuts_iterations_on_a_real_impact_frame`]). This
/// runs the full `300`-frame trajectory under each strategy and reads the
/// distribution, which is the quantity a VR budget is actually judged on.
///
/// ⚠⚠ **The trajectories DO move, and an earlier version of this file was wrong
/// to say otherwise.** Stepped in lockstep against the baseline, a smoothed run
/// reads:
///
/// ```text
///   frame   1     ~7e-9      solver tolerance — the same equation, the same answer
///   frame  10     ~5e-8
///   frame 300      5.6e-1    56 % apart
/// ```
///
/// So the *equation* is identical — frame 1 is measured before anything can
/// accumulate — but this fixture amplifies a `1e-8` difference to `O(1)` over
/// 300 frames, about `6 %` growth per frame, which is ordinary for a nonlinear
/// oscillator struck ten times. The claim "the trajectory is unchanged to
/// `1.8e-9`" came from comparing `peak_ratio`, a scalar extremum reached right
/// after the FIRST strike, before divergence sets in. It certified nothing — the
/// trace above is what the code actually produces, and `5.6e-1` is the figure to
/// quote.
///
/// ⇒ **The accumulation-free evidence is
/// [`whether_a_smoothed_start_cuts_iterations_on_a_real_impact_frame`]**, which
/// compares ONE frame with `p` pinned and reads `25 → 4` iterations with the
/// answers `2.6e-8` apart. This producer corroborates over a trajectory; it is
/// not the primary evidence, and its two runs are not the same trajectory by the
/// end.
#[test]
#[ignore = "producer — reference box only, run explicitly"]
fn whether_a_smoothed_start_moves_the_p99_end_to_end() {
    let magnitude = 1.0;
    println!(
        "\n=== 300 frames, impulse {magnitude:.2}x, struck every {STRIKE_PERIOD} — \
         SAME physics, different Newton start ==="
    );
    println!(
        "{:>15} {:>8} {:>8} {:>8} {:>7} {:>7} {:>11} {:>9}",
        "start", "p50 ms", "p99 ms", "max ms", "p50 it", "p99 it", "peak d/L", "outcome"
    );
    let report = |label: &str, run: &Run| {
        let it: Vec<f64> = run.iters.iter().map(|&i| i as f64).collect();
        let ok = run.completed();
        println!(
            "{label:>15} {:>8.2} {:>8.2} {:>8.2} {:>7.1} {:>7.1} {:>11.4e} {:>9}",
            if ok {
                percentile(&run.ms, 0.5)
            } else {
                f64::NAN
            },
            if ok {
                percentile(&run.ms, 0.99)
            } else {
                f64::NAN
            },
            run.ms.iter().copied().fold(0.0f64, f64::max),
            if ok { percentile(&it, 0.5) } else { f64::NAN },
            if ok { percentile(&it, 0.99) } else { f64::NAN },
            run.peak_ratio,
            if ok { "ok" } else { "FAILED" },
        );
        if !ok {
            println!("      ended early: {:?}", run.ended_early);
        }
    };

    // ★ The baseline is `AtP` EXPLICITLY, run outside the loop and required to
    // complete. Anchoring it to "the first strategy that completes" let a
    // smoothed run silently become the baseline whenever `AtP` failed — and this
    // file documents `AtP` failing as reachable (it hands the solver
    // `x_prev = p`, which trips a validity check on an inverted `p` that the
    // shipped `Inertial` path never performs). Every ratio below would then have
    // been smoothed-against-smoothed, under a closing assert saying otherwise.
    let base = trajectory_with(Start::AtP, magnitude);
    report(&Start::AtP.label(), &base);
    assert!(
        base.completed(),
        "the AtP baseline did not complete ({:?}). There is nothing to measure a \
         speedup against, and no other strategy may silently become the reference",
        base.ended_early
    );
    let base99 = percentile(&base.ms, 0.99);

    for start in [
        Start::Smoothed(Shape::TipLoadCurve),
        Start::Smoothed(Shape::FirstMode),
        Start::Smoothed(Shape::Rotation),
    ] {
        let run = trajectory_with(start, magnitude);
        report(&start.label(), &run);
        assert!(
            run.completed(),
            "{} did not complete ({:?}) — it steps the same `p` every frame as the \
             baseline, so a failure here is a defect in the start, not a result",
            start.label(),
            run.ended_early
        );
        // ★★★ The control, run in LOCKSTEP rather than on end states. Both
        // strategies step the same `p` every frame, so at frame 1 — before
        // anything can accumulate — they must agree to solver tolerance. Later
        // frames are allowed to drift: this is a nonlinear oscillator struck ten
        // times, and tolerance-level differences amplify in one.
        //
        // ⚠⚠ The end-state comparison this replaced could not tell those apart,
        // and neither could the `peak_ratio` scalar before it — which reported
        // near-perfect agreement on runs this trace ends `5.6e-1` apart.
        let trace = divergence_trace(Start::AtP, start, magnitude);
        assert!(
            trace.len() == RUN_FRAMES,
            "{} diverged into a failed frame at {} of {RUN_FRAMES}",
            start.label(),
            trace.len()
        );
        let (first, last) = (trace[0], trace[trace.len() - 1]);
        println!(
            "      lockstep vs baseline: frame 1 {first:.2e}, frame 10 {:.2e}, \
             frame {RUN_FRAMES} {last:.2e}",
            trace[9],
        );
        assert!(
            first < 1e-6,
            "{} differs from the baseline by {first:.2e} at FRAME 1, before anything \
             can accumulate. It is solving a different equation, so its speedup is \
             bought on a different simulation",
            start.label()
        );
        assert!(
            last > first,
            "{} shows divergence {last:.2e} at frame {RUN_FRAMES} against {first:.2e} \
             at frame 1 — it did not grow. Then the frame-1 agreement is not \
             evidence of anything, because this comparison is not sensitive enough \
             to see a difference at all",
            start.label()
        );
        let p99 = percentile(&run.ms, 0.99);
        println!(
            "      p99 {base99:.2} -> {p99:.2} ms = {:.2}x",
            base99 / p99
        );
    }
}

/// Run the full trajectory with Newton started per `start` each frame.
fn trajectory_with(start: Start, magnitude: f64) -> Run {
    let (mu, lambda) = lame_for(e_eff_for(EI_TARGET));
    let field = MaterialField::uniform(mu, lambda);
    let (nx, ny, nz) = GRID;
    let tet4 = HandBuiltTetMesh::cantilever_bilayer_beam(nx, ny, nz, SPAN, WIDTH, DEPTH, &field);
    let mesh = Tet10Mesh::from_tet4(&tet4);
    let n_dof = 3 * mesh.n_vertices();
    let axial: Vec<f64> = mesh.positions().iter().map(|q| q.x / SPAN).collect();

    let (x_rest, rest_z, bc, mut cfg) =
        rig(&mesh, slapshot_load(EI_TARGET), rho_eff(), false, TOL_REL);
    cfg.dt = VR_DT;
    cfg.initial_guess = InitialGuess::PreviousState;
    let free_dof = n_dof - 3 * bc.pinned_vertices.len();
    let loaded = bc.loaded_vertices.clone();
    let solver: CpuTet10NHSolver<Tet10Mesh> =
        CpuNewtonSolver::new(Tet10, mesh, NullContact, cfg, bc);

    let theta = Tensor::from_slice(&[0.0], &[1]);
    let strike_velocity = slapshot_equivalent_tip_velocity() * magnitude;
    let (mut pos, mut vel) = (x_rest, vec![0.0; n_dof]);
    let (mut iters, mut ms) = (Vec::new(), Vec::new());
    let mut peak_ratio = 0.0f64;
    let mut ended_early = None;

    for k in 0..RUN_FRAMES {
        if k % STRIKE_PERIOD == 0 {
            for &(vertex, _) in &loaded {
                vel[3 * vertex as usize + 2] += strike_velocity;
            }
        }
        let p: Vec<f64> = pos
            .iter()
            .zip(&vel)
            .map(|(xi, vi)| vi.mul_add(VR_DT, *xi))
            .collect();
        let s = smoothed_start(start, &pos, &p, &axial, &loaded, None);
        match one_frame_from(&solver, &mut pos, &mut vel, &theta, &s) {
            Ok((it, t)) => {
                iters.push(it);
                ms.push(t);
                peak_ratio = max_or_nan(peak_ratio, tip_of(&pos, &loaded, &rest_z) / SPAN);
            }
            Err(why) => {
                ended_early = Some(format!("frame {k}: {why}"));
                break;
            }
        }
    }
    Run {
        free_dof,
        iters,
        ms,
        peak_ratio,
        ended_early,
    }
}

/// The point Newton is started from, for a given [`Start`].
///
/// ★ One definition, used by the per-frame probe, the end-to-end producer and
/// the lockstep trace. It was duplicated across two of them, which would have
/// let the per-frame and end-to-end headlines silently measure *different*
/// interventions while both kept passing.
fn smoothed_start(
    start: Start,
    x0: &[f64],
    p: &[f64],
    axial: &[f64],
    loaded: &[(VertexId, LoadAxis)],
    modal: Option<&ModalRig>,
) -> Vec<f64> {
    match start {
        Start::AtP => p.to_vec(),
        Start::AtPrevious => x0.to_vec(),
        Start::Modal(arm) => {
            modal_start(
                modal.expect("a Start::Modal arm needs the basis it projects onto"),
                arm,
                x0,
                p,
                axial,
                loaded,
            )
            .0
        }
        Start::Smoothed(shape) => {
            // Keep the tip where the impulse puts it; spread the rest of the
            // displacement along a smooth profile instead of the blade band.
            let predicted: Vec<f64> = p.iter().zip(x0).map(|(a, b)| a - b).collect();
            let tip = tip_displacement(&predicted, loaded);
            let unit = shape.at(1.0);
            let mut out = x0.to_vec();
            for (v, &s) in axial.iter().enumerate() {
                out[3 * v + 2] += tip * shape.at(s) / unit;
            }
            out
        }
    }
}

/// Step two starting strategies in **lockstep** from the same initial state,
/// returning their per-frame relative state divergence.
///
/// ★★★ This is what separates the two readings of an end-to-end difference.
/// Both strategies step the same `p` every frame, so if they are solving the
/// same equation they must agree at frame 1 to solver tolerance, and any larger
/// end-state gap is **accumulation** — tolerance-level differences amplified by
/// a nonlinear oscillator over hundreds of frames. If instead they disagree at
/// frame 1, the start is changing the problem and every speedup is bought on a
/// different simulation.
///
/// Comparing only the final states cannot tell those apart, which is how the
/// `peak_ratio` control this replaced reported near-perfect agreement on runs
/// this trace ends `5.6e-1` apart.
fn divergence_trace(a: Start, b: Start, magnitude: f64) -> Vec<f64> {
    let (mu, lambda) = lame_for(e_eff_for(EI_TARGET));
    let field = MaterialField::uniform(mu, lambda);
    let (nx, ny, nz) = GRID;
    let tet4 = HandBuiltTetMesh::cantilever_bilayer_beam(nx, ny, nz, SPAN, WIDTH, DEPTH, &field);
    let mesh = Tet10Mesh::from_tet4(&tet4);
    let n_dof = 3 * mesh.n_vertices();
    let axial: Vec<f64> = mesh.positions().iter().map(|q| q.x / SPAN).collect();
    let (x_rest, _rest_z, bc, mut cfg) =
        rig(&mesh, slapshot_load(EI_TARGET), rho_eff(), false, TOL_REL);
    cfg.dt = VR_DT;
    cfg.initial_guess = InitialGuess::PreviousState;
    let loaded = bc.loaded_vertices.clone();
    let solver: CpuTet10NHSolver<Tet10Mesh> =
        CpuNewtonSolver::new(Tet10, mesh, NullContact, cfg, bc);

    let theta = Tensor::from_slice(&[0.0], &[1]);
    let strike_velocity = slapshot_equivalent_tip_velocity() * magnitude;
    let mut state = [
        (x_rest.clone(), vec![0.0; n_dof]),
        (x_rest.clone(), vec![0.0; n_dof]),
    ];
    let mut trace = Vec::with_capacity(RUN_FRAMES);

    for k in 0..RUN_FRAMES {
        for (which, start) in [a, b].into_iter().enumerate() {
            let (pos, vel) = &mut state[which];
            if k % STRIKE_PERIOD == 0 {
                for &(vertex, _) in &loaded {
                    vel[3 * vertex as usize + 2] += strike_velocity;
                }
            }
            let p: Vec<f64> = pos
                .iter()
                .zip(&*vel)
                .map(|(xi, vi)| vi.mul_add(VR_DT, *xi))
                .collect();
            let s = smoothed_start(start, pos, &p, &axial, &loaded, None);
            if one_frame_from(&solver, pos, vel, &theta, &s).is_err() {
                return trace;
            }
        }
        let scale = dof_distance(&state[0].0, &x_rest).max(f64::MIN_POSITIVE);
        trace.push(dof_distance(&state[0].0, &state[1].0) / scale);
    }
    trace
}

// ---------------------------------------------------------------------------
// Probe 4 — the modal predictor. Is a low-strain shape obtainable from the
// structure itself rather than written down for a cantilever?
//
// ⚠ "Mesh-general" is an argument about what an arm CONSUMES, never a
// measurement, and nothing here measures it: one mesh, one section, one clamp,
// one load location, one material. Read every use of the word in this section
// as "does not read an analytic beam profile" — and see `ModalRig`, which
// records the three ways this basis reads the beam anyway.
// ---------------------------------------------------------------------------

// ★ `Shape::TipLoadCurve` and `Shape::FirstMode` win Probe 3 by imposing a
// low-strain GLOBAL shape, and both of them know they are describing a
// cantilever — the profile is written down analytically. Modal projection is
// the same idea without the analytic beam: keep the part of `dt·v₀` that lies
// in the span of the structure's own low modes, and discard the part that does
// not.
//
//     x⁰ = x₀ + Φ_S Φ_Sᵀ M (p − x₀)          on the free DOFs
//
// ⚠ **At rank 0 the projector is the zero map, so every arm built on one is
// `InitialGuess::PreviousState` exactly** — asserted across all six projecting
// bands by `assert_rank_zero_is_previous_state`. `Band::RampPlusModalXy` is the
// exception, because it substitutes rather than projects; that is asserted too.
//
// ⚠ Rank 0 is a PROPERTY of the family, not the bottom of the sweep: the sweep
// runs `1..=sound_rank()` and never evaluates it. And the other endpoint is not
// reachable at all — `ΦΦᵀM = I` needs `r = n_free = 360`, while this ring-down
// supplies a single-digit number of sound modes — so `AtP` stays a separate row
// rather than the top.
//
// ★★ Why this is worth measuring even though R1 does not generalise across
// contact positions: **a predictor cannot change the ROOT — but it can stop the
// solve reaching it.** The residual depends on the guess through nothing but
// `x̂ = x_prev + Δt·v_prev`, so a basis that fails to span the deformation moves
// no answer. The generalisation failure that disqualifies the reduced *solve*
// is therefore not disqualifying for a reduced *predictor*, and that asymmetry
// is the whole reason this candidate outlived `SmoothedInertial`.
//
// ⚠⚠ **An earlier version of this said "a predictor cannot be wrong, only
// expensive", full stop, and that is false.** Newton returns `NewtonIterCap`
// and `ArmijoStall` as ERRORS, not as larger iteration counts; a start outside
// the basin can stall the line search; the converged state is validity-checked
// again on the way out; and `helpers.rs` records, as measured, `InertialWithLoad`
// on a gravity-loaded IPC scene stalling at iteration 0 with `r_norm = NaN`
// because the predicted drop inverted elements. In a frame budget a failed solve
// is worse than a slow one. The correct claim is the narrow one above.

/// Modes the first, diagnostic fit is allowed to return.
///
/// A cap on what gets *looked at*, not on what gets used: the arms run against
/// the leading [`ModalRig::sound_rank`] modes, which is a much smaller number
/// and is derived from the spectrum rather than chosen.
const MODAL_MAX_MODES: usize = 32;

/// Periods of the first bending mode the ring-down is sampled over.
///
/// Backward Euler is numerically dissipative at `ω·Δt ≈ 0.96 rad/frame`, so the
/// tail of a long ring-down carries almost no amplitude and contributes almost
/// no content. Eight periods is long enough that the low modes are resolved
/// many times over and short enough that the samples are not all noise.
const RINGDOWN_PERIODS: f64 = 8.0;

/// How far from `ΦᵀMΦ = I` the retained modes are allowed to sit.
///
/// ★★★ **This number chooses the rank — the rank does not choose it.** A POD
/// fitted through the Gram matrix `G = UᵀU` squares the spectrum, so mode `k`
/// carries a relative eigenvalue `(σ_k/σ_max)²` and an f64 eigensolve resolves
/// it to about
///
/// ```text
///     mode error  ≈  ε · (σ_max/σ_k)²
/// ```
///
/// which inverts to a floor on the spectrum: a mode is worth keeping only while
/// `σ_k/σ_max ≥ √(ε/target)`. At `1e-8` that is `σ_k/σ_max ≥ 1.5e-4`.
///
/// ⚠ **The crate's own `SIGMA_FLOOR_REL = 1e-8` is a different threshold and
/// does not serve this purpose.** It marks where a mode becomes
/// *distinguishable from* round-off, not where it becomes *accurate*, and the
/// gap between the two is a square root. Fitted with `max_modes = 32` this
/// ring-down clears that floor with 9 modes, of which the last few are noise:
/// the pilot read `ΦᵀMΦ − I` at `1.8e-3` on the diagonal and `6.3e-4` off it —
/// `5.3` orders above the `1e-8` asked for here, and `7.4` orders above what the
/// four sound modes deliver (`6.6e-11`). That is what
/// [`whether_the_band_projector_is_a_projector`] failed on before this constant
/// existed, and it is not a defect in `PodBasis`: it is `SIGMA_FLOOR_REL` being
/// asked a question it does not answer.
///
/// ⚠ **The model is a rule of thumb, not a theorem, and it is optimistic in one
/// case.** Eigenvector accuracy from a symmetric eigensolve is governed by the
/// eigenvalue GAP, not by `λ_k/λ_max` alone: two nearly-degenerate modes are
/// each poorly resolved while both clear this floor comfortably. A ring-down of
/// a beam with symmetric bending pairs is exactly where that could bite. What
/// justifies the constant here is not the model but the measured curve
/// [`whether_the_band_projector_is_a_projector`] prints — the model chose where
/// to look, and the curve is what says `4`.
const MODAL_ORTHONORMALITY_TARGET: f64 = 1.0e-8;

/// Relative singular-value floor implied by [`MODAL_ORTHONORMALITY_TARGET`].
fn modal_sigma_floor() -> f64 {
    (f64::EPSILON / MODAL_ORTHONORMALITY_TARGET).sqrt()
}

/// Frames of free vibration to snapshot, derived from `f1_analytic` rather than
/// hard-coded, so it cannot rot if the section or `EI` moves.
///
/// ⚠ `f1_analytic` is the CLOSED-FORM clamped-free frequency, not a measured
/// one. Sizing the training window from beam theory is one of the three ways
/// this basis reads the beam — see [`ModalRig`].
fn ringdown_frames() -> usize {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = (RINGDOWN_PERIODS / (f1_analytic(EI_TARGET) * VR_DT)).ceil() as usize;
    n
}

/// `Φ_S Φ_Sᵀ M u` for an M-orthonormal column set `modes`.
///
/// Free rather than a method because the two subspaces under test come from
/// different places — the POD fit and a deterministic random draw — and
/// projecting them with the same code is what makes the control comparable.
fn project_onto(modes: &[Vec<f64>], mass: &[f64], u: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; u.len()];
    for phi in modes {
        let q: f64 = phi
            .iter()
            .zip(u)
            .zip(mass)
            .map(|((a, b), m)| a * b * m)
            .sum();
        for (o, p) in out.iter_mut().zip(phi) {
            *o += q * p;
        }
    }
    out
}

/// Worst `|ΦᵀMΦ − I|` over a column set, as `(diagonal, off-diagonal)`.
///
/// The instrument [`MODAL_ORTHONORMALITY_TARGET`] is read against, and the one
/// the random control is held to as well — a control compared against an
/// orthogonal projector has to be one.
fn gram_error(modes: &[Vec<f64>], mass: &[f64]) -> (f64, f64) {
    let (mut diag, mut off) = (0.0f64, 0.0f64);
    for (j, a) in modes.iter().enumerate() {
        for (k, b) in modes.iter().enumerate() {
            let g: f64 = a.iter().zip(b).zip(mass).map(|((x, y), m)| x * y * m).sum();
            if j == k {
                diag = max_or_nan(diag, (g - 1.0).abs());
            } else {
                off = max_or_nan(off, g.abs());
            }
        }
    }
    (diag, off)
}

/// Largest signed `z` displacement over the driven band — what both the ramp
/// and every tip-matched modal arm mean by "the tip".
///
/// ★ ONE definition, shared by [`smoothed_start`] and [`modal_start`]. The 2×2
/// in this section compares their rows directly; if the two folded the band
/// differently they would be reading different tips and every row would still
/// print.
fn tip_displacement(disp: &[f64], loaded: &[(VertexId, LoadAxis)]) -> f64 {
    loaded
        .iter()
        .map(|&(vtx, _)| disp[3 * vtx as usize + 2])
        .fold(0.0f64, |a, b| if b.abs() > a.abs() { b } else { a })
}

/// `‖u‖_M = √(uᵀMu)` — the norm the basis is orthonormal in, and the one
/// [`Band::ScaledLikeLow`] matches against.
fn m_norm(mass: &[f64], u: &[f64]) -> f64 {
    u.iter()
        .zip(mass)
        .map(|(a, m)| a * a * m)
        .sum::<f64>()
        .sqrt()
}

/// `count` M-orthonormal directions drawn from a fixed seed.
///
/// ★ Deterministic on purpose. A control that redraws every run cannot be
/// re-read, and a row that moves between runs is indistinguishable from a row
/// that responds to the change under test.
fn random_orthonormal(n: usize, count: usize, mass: &[f64]) -> Vec<Vec<f64>> {
    let mut seed: u64 = 0x2545_f491_4f6c_dd1d;
    let mut next = || {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64).mul_add(2.0, -1.0)
    };
    let mut out: Vec<Vec<f64>> = Vec::with_capacity(count);
    for _ in 0..count {
        let mut v: Vec<f64> = (0..n).map(|_| next()).collect();
        let raw = m_norm(mass, &v);
        // Modified Gram–Schmidt in the mass product, twice: one pass loses
        // orthogonality to the earlier columns at the level of the condition
        // number, and this control is compared against a basis held to 1e-8.
        for _ in 0..2 {
            for q in &out {
                let d: f64 = q
                    .iter()
                    .zip(&v)
                    .zip(mass)
                    .map(|((a, b), m)| a * b * m)
                    .sum();
                for (vi, qi) in v.iter_mut().zip(q) {
                    *vi -= d * qi;
                }
            }
        }
        // ⚠ RELATIVE to the pre-orthogonalisation norm. `nrm > 0.0` cannot catch
        // the failure it is named for: a draw that collapses into the existing
        // span leaves `nrm` tiny-but-positive, and normalising by it returns
        // amplified round-off that is no longer M-orthogonal to anything. The
        // control would then be a rank-`k` label on a subspace that is not one.
        let nrm = m_norm(mass, &v);
        assert!(
            nrm > 1e-6 * raw,
            "a random draw collapsed onto the span of the earlier controls \
             (‖v‖_M fell from {raw:.2e} to {nrm:.2e}), so this is not a \
             rank-matched subspace"
        );
        for vi in &mut v {
            *vi /= nrm;
        }
        out.push(v);
    }
    out
}

/// A basis of the stick's own low-strain shapes, plus the metric it is
/// orthonormal in, the DOF map it is written in, and the rank-matched random
/// subspace it is judged against.
///
/// Fitted on a ring-down: the stick is bent by the static tip load, the load is
/// released, and the free vibration is snapshotted.
///
/// ⚠⚠ **An earlier version of this doc said "fitted on a ring-down, NEVER on a
/// strike — nothing in the training data is impulsive or band-shaped", and that
/// was false.** Review found three leaks, and they are load-bearing enough that
/// the basis cannot be called structure-blind:
///
/// - **The release IS a band-localised step load.** `from_ringdown` ramps the
///   full `slapshot_load` onto the tip band over `RAMP_FRAMES` and then sets
///   `theta = 0.0` in a single frame. That is an instantaneous removal of the
///   whole tip-band force — the exact posing this file's own module docs
///   identify as the hard one — and the first snapshot is taken one frame after
///   it.
/// - **The bend IS the analytic tip-load profile.** The training excitation is
///   `slapshot_load` at the tip band along `AxisZ`, which is the same
///   generalised force `Shape::TipLoadCurve` encodes in closed form, on the same
///   axis the strike uses.
///   [`whether_a_pod_mode_is_a_function_of_the_axial_coordinate`] confirms the
///   consequence: mode 0 sits `0.018` from `TipLoadCurve` and `0.012` from
///   `FirstMode`. **`Low r=1` is not a structure-blind alternative to the
///   analytic ramp — it is a numerically fitted copy of it, produced by loading
///   the beam the way the ramp describes.**
/// - **The fit window is sized by beam theory.** [`ringdown_frames`] divides by
///   `f1_analytic`, the closed-form clamped-free frequency. A probe whose
///   premise is "the same idea without the analytic beam" sizes its training set
///   from the analytic beam.
///
/// ⚠ The location caveat stands on top of those: `stickrig::rig` loads the stick
/// at the tip band and that is also where the puck lands, because this fixture
/// has no second place to push. A claim that modal projection transfers across
/// contact positions cannot be made from this rig at all — the same axis R1
/// failed on.
struct ModalRig {
    basis: PodBasis,
    /// The solver's free-DOF map. Full-DOF index per free unknown.
    free: Vec<usize>,
    /// Lumped mass per free DOF, in `free` order — the metric `Inner::Mass`
    /// makes the basis orthonormal in.
    mass: Vec<f64>,
    /// Leading modes that clear [`modal_sigma_floor`]. The arms use these; the
    /// rest are kept only so the spectrum can be printed.
    sound: usize,
    /// `sound` M-orthonormal random directions — the rank-matched control.
    random: Vec<Vec<f64>>,
    /// Rest `x/L` per VERTEX — the coordinate a [`Shape`] profile is a function
    /// of, kept so a mode can be asked whether it is one too.
    axial: Vec<f64>,
}

impl ModalRig {
    /// Bend the stick with the static tip load, release it, and fit a POD basis
    /// to the free vibration that follows.
    fn from_ringdown() -> Self {
        let (mu, lambda) = lame_for(e_eff_for(EI_TARGET));
        let field = MaterialField::uniform(mu, lambda);
        let (nx, ny, nz) = GRID;
        let tet4 =
            HandBuiltTetMesh::cantilever_bilayer_beam(nx, ny, nz, SPAN, WIDTH, DEPTH, &field);
        let mesh = Tet10Mesh::from_tet4(&tet4);
        let n_dof = 3 * mesh.n_vertices();
        let axial: Vec<f64> = mesh.positions().iter().map(|q| q.x / SPAN).collect();
        let (x_rest, _rest_z, bc, mut cfg) =
            rig(&mesh, slapshot_load(EI_TARGET), rho_eff(), false, TOL_REL);
        cfg.dt = VR_DT;
        cfg.initial_guess = InitialGuess::Inertial;
        let n_loaded = bc.loaded_vertices.len();
        let solver: CpuTet10NHSolver<Tet10Mesh> =
            CpuNewtonSolver::new(Tet10, mesh, NullContact, cfg, bc);

        let free: Vec<usize> = solver.free_dof_indices().to_vec();
        let mass = solver.mass_per_free_dof();

        let (mut x, mut v) = (x_rest.clone(), vec![0.0; n_dof]);
        // Bend. The same continuous ramp `stick_flex.rs` loads this stick with;
        // `theta` is the PER-VERTEX force, not a 0..1 scale.
        let load = slapshot_load(EI_TARGET);
        for k in 0..RAMP_FRAMES {
            let frac = (k + 1) as f64 / RAMP_FRAMES as f64;
            let theta = Tensor::from_slice(&[load * frac / n_loaded as f64], &[1]);
            one_frame(&solver, &mut x, &mut v, &theta, VR_DT)
                .expect("the bend must complete or there is no ring-down to fit");
        }
        // Release, and snapshot the free vibration.
        let theta = Tensor::from_slice(&[0.0], &[1]);
        let mut snaps = SnapshotSet::new(free.len());
        for _ in 0..ringdown_frames() {
            one_frame(&solver, &mut x, &mut v, &theta, VR_DT)
                .expect("the ring-down must complete or the basis is fitted on a stub");
            snaps.push(&SnapshotSet::free_displacement(&x, &x_rest, &free));
        }
        // `energy_fraction = 1.0`: the size is controlled by `max_modes` alone,
        // as `PodBasis::fit`'s docs require — retained energy is measured to
        // mislead about held-out error.
        let basis = PodBasis::fit(&snaps, Inner::Mass, &mass, 1.0, MODAL_MAX_MODES)
            .expect("the ring-down must carry resolvable content");

        let sv = basis.singular_values();
        let floor = modal_sigma_floor() * sv.first().copied().unwrap_or(0.0);
        let sound = sv
            .iter()
            .take(basis.modes().len())
            .take_while(|s| **s >= floor)
            .count();
        // ⚠ `sound > 0` would be a gate that cannot fail: `floor` is
        // `1.5e-4·sv[0]` and `sv[0] ≥ floor` always holds, so `take_while` yields
        // at least one whenever `fit` returned `Ok`. The property that CAN fail
        // is the one the branch's headline claims — that the SPECTRUM chose the
        // rank. If every retained mode were sound, `MODAL_MAX_MODES` would be
        // the binding constraint and "chosen by the spectrum, not by me" would
        // be false with nothing saying so.
        // ⚠ `PodBasis::fit` stops on EITHER `max_modes` OR its own
        // `SIGMA_FLOOR_REL`, so "all retained modes are sound" has two possible
        // causes and only one of them is `MODAL_MAX_MODES`. On this fixture the
        // crate's floor binds first (9 retained against a cap of 32), which is
        // why the remedy has to be conditional: raising the cap cannot move a
        // `kept` that `SIGMA_FLOOR_REL` pinned.
        assert!(
            sound < basis.modes().len(),
            "all {kept} retained modes clear the {floor:.1e} spectrum floor, so the \
             rank was not chosen by the spectrum. {}",
            if basis.modes().len() < MODAL_MAX_MODES {
                "PodBasis's own SIGMA_FLOOR_REL is what stopped the fit, so raising \
                 MODAL_MAX_MODES will not help — RAISE this file's floor (that means \
                 lowering MODAL_ORTHONORMALITY_TARGET, since floor = sqrt(eps/target)), \
                 or fit more snapshots"
            } else {
                "MODAL_MAX_MODES is what stopped the fit — raise it until a mode \
                 falls below the floor"
            },
            kept = basis.modes().len(),
            floor = modal_sigma_floor(),
        );
        let random = random_orthonormal(free.len(), sound, &mass);
        Self {
            basis,
            free,
            mass,
            sound,
            random,
            axial,
        }
    }

    /// Modes the fit returned, sound or not.
    fn retained(&self) -> usize {
        self.basis.modes().len()
    }

    /// Modes the arms are allowed to use — see [`MODAL_ORTHONORMALITY_TARGET`].
    const fn sound_rank(&self) -> usize {
        self.sound
    }
}

/// Which subspace a [`Start::Modal`] arm keeps — and the two controls that
/// decide whether keeping the stick's own LOW modes is what does the work.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Band {
    /// The leading `rank` POD modes of the ring-down. The low-strain subspace
    /// under test.
    Low,
    /// `rank` deterministic M-orthonormal RANDOM directions.
    ///
    /// ★★ Rank-matched and structure-blind: the same number of directions, drawn
    /// with no knowledge of the stick.
    ///
    /// ⚠ **It does NOT separate "the structure's own low modes" from "any
    /// `rank`-dimensional subspace", which is what this doc used to claim.** A
    /// random nodal field in 360 dimensions is essentially all high-strain, so
    /// beating it separates SMOOTH from ROUGH — a factor
    /// [`whether_the_shape_of_the_guess_error_sets_the_iteration_count`] already
    /// puts at `46.8×` on this fixture. It is also not amplitude-matched: it
    /// captures `~0.04` travel against `Low`'s `1.942`. The control that would
    /// isolate modality is a SMOOTH, element-conforming, non-modal subspace at
    /// matched amplitude, and it is not built.
    Random,
    /// The leading `rank` modes, then RESCALED so the driven nodes land where
    /// `p` puts them.
    ///
    /// ★★★ The one difference between `Low` and the ramp that wins Probe 3.
    /// `Shape::TipLoadCurve` keeps the full predicted tip displacement and only
    /// redistributes it — it starts `7.541` travel from `x₀`, further out than
    /// `p` — whereas `Low` fixes the shape and throws the amplitude away with
    /// it: mode 0 — the leading mode, and the bending one — carries about
    /// `50 %` of the increment in the MASS norm the
    /// projection is taken in, and `40 %` in the unweighted Euclidean norm the
    /// distance columns report — so `Low r=1` moves `1.942` where `p` moves
    /// `4.851`. ⚠ The two metrics are named because an earlier version of this
    /// sentence quoted the Euclidean figure as the mass-weighted one. This arm
    /// separates the two: same low-strain direction, full amplitude.
    ///
    /// ⚠ It needs the driven set, which is a real dependency and not a free
    /// one — but it is the SAME information a contact solve already has, not
    /// the analytic beam profile `Shape` needs, so an arm that wins here is
    /// still mesh-general.
    TipMatched,
    /// [`Self::TipMatched`] with its `x` and `y` components zeroed — the
    /// tip-matched POD `z` profile alone.
    ///
    /// ★★★ Cell (POD-z, no in-plane) of the 2×2 that splits the `36×`. If this
    /// reads like `smooth:mode-1`, the in-plane components carry the whole cost
    /// and a mesh-general predictor can be built from transverse fields.
    TipMatchedZOnly,
    /// [`Self::TipMatched`] with the transverse part scaled by `β` and the
    /// in-plane part by `β²`.
    ///
    /// ⛔ **Built as the falsifiable prediction of an axial-strain mechanism,
    /// and it falsified it.** The idea was that a mode's in-plane field cancels
    /// `½(∂w/∂x)²` at its fitted amplitude, so rescaling `w` by `β` leaves a
    /// mismatch that `β²` on the in-plane part would cancel. It does not: `β²`
    /// costs `4.2×` `β` at ranks 2–3 of `1.00x`, `8.3×` at rank 4, and produces
    /// an inverted start at every rank of `8.00x`. The mechanism is struck; see
    /// [`whether_a_modal_start_cuts_iterations_on_a_real_impact_frame`].
    ///
    /// ⚠ Kept as a measured arm, not as a hypothesis. It is the only evidence
    /// in the tree that the in-plane damage is NOT a scalar mis-scaling — which
    /// is the one thing the surviving description rests on.
    QuadraticInPlane,
    /// The analytic first-mode `z` profile plus [`Self::TipMatched`]'s `x`/`y`.
    ///
    /// ★★★ Cell (analytic-z, POD in-plane). The other half of the crossover,
    /// and the two decompose exactly: `TipMatched` is this arm's in-plane field
    /// plus `TipMatchedZOnly`'s `z` field, because zeroing `x`/`y` cannot change
    /// a fold that reads only `z`, so both inherit the SAME `β`.
    RampPlusModalXy,
    /// **Not a projection.** `x₀ + α(p − x₀)` with `α = ‖P_low u‖_M / ‖u‖_M`.
    ///
    /// ★★★ The load-bearing control. Projection can only SHRINK the increment
    /// in the mass norm, so every `Low` arm sits somewhere between `AtPrevious`
    /// and `AtP` in magnitude. If moving toward `x₀` is worth iterations by
    /// itself, `Low` wins for a reason that has nothing to do with modes. This
    /// arm travels the same mass-norm distance along the RAW direction, so a
    /// `Low` that beats it is winning on SHAPE — the same question
    /// [`whether_the_shape_of_the_guess_error_sets_the_iteration_count`] asks
    /// of a synthetic error, asked of the real intervention.
    ScaledLikeLow,
}

impl Band {
    const fn label(self) -> &'static str {
        match self {
            Self::Low => "low",
            Self::Random => "rand",
            Self::TipMatched => "tipmatch",
            Self::TipMatchedZOnly => "tip-z",
            Self::QuadraticInPlane => "tip-b2",
            Self::RampPlusModalXy => "ramp+xy",
            Self::ScaledLikeLow => "scaled",
        }
    }
}

/// One modal arm: how many directions, and which ones.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct ModalArm {
    rank: usize,
    band: Band,
}

/// The starting point a modal arm selects, and the number of directions it
/// really used.
///
/// ★ The width is returned rather than clipped silently: an arm asking for rank
/// 8 against a basis with 4 sound modes is projecting onto a narrower subspace
/// than its label claims, and a caller that cannot tell reports a rank it never
/// ran.
fn modal_start(
    rig: &ModalRig,
    arm: ModalArm,
    x0: &[f64],
    p: &[f64],
    axial: &[f64],
    loaded: &[(VertexId, LoadAxis)],
) -> (Vec<f64>, usize) {
    let u: Vec<f64> = rig.free.iter().map(|&i| p[i] - x0[i]).collect();
    let low = arm.rank.min(rig.sound_rank());
    let (d, width) = match arm.band {
        Band::Random => {
            let k = arm.rank.min(rig.random.len());
            (project_onto(&rig.random[..k], &rig.mass, &u), k)
        }
        Band::ScaledLikeLow => {
            let proj = project_onto(&rig.basis.modes()[..low], &rig.mass, &u);
            let den = m_norm(&rig.mass, &u);
            let alpha = if den > 0.0 {
                m_norm(&rig.mass, &proj) / den
            } else {
                0.0
            };
            (u.iter().map(|ui| alpha * ui).collect(), low)
        }
        Band::Low
        | Band::TipMatched
        | Band::TipMatchedZOnly
        | Band::QuadraticInPlane
        | Band::RampPlusModalXy => (project_onto(&rig.basis.modes()[..low], &rig.mass, &u), low),
    };
    // ⚠ Only the FREE DOFs enter the field. A constrained DOF keeps `x₀`,
    // matching what `Start::AtPrevious` and every `Start::Smoothed` profile
    // already do (their profiles vanish at the clamp), and matching
    // `InitialGuess`'s own note that a constrained row enters neither the
    // residual norm nor the solve.
    let mut field = vec![0.0; x0.len()];
    for (&i, di) in rig.free.iter().zip(&d) {
        field[i] = *di;
    }
    let predicted: Vec<f64> = p.iter().zip(x0).map(|(a, b)| a - b).collect();
    let want = tip_displacement(&predicted, loaded);
    // `β` rescales a projection so the driven band lands where `p` puts it. It
    // is read off the UNSCALED field, and it is the SAME number for every
    // tip-matched arm below — zeroing, replacing or separately scaling the
    // in-plane components cannot move a fold that reads only `z`. That is what
    // makes the 2×2 a decomposition rather than four unrelated rows.
    //
    // A projection with no amplitude at the driven band cannot be rescaled to
    // have some; `β = 1` leaves it as the plain projection, which shows up as a
    // `Low`-sized row rather than hiding behind a division.
    let have = tip_displacement(&field, loaded);
    // ⚠ A RELATIVE floor, not `have == 0.0`. An exact-zero guard is unsafe long
    // before zero: a `have` of `1e-18` against a `want` of `1e-2` yields
    // `β = 1e16`, scales the field by it, and the start dies on a validity check
    // that prints as an ordinary failed row — an arm never evaluated, reported
    // as an arm that lost. `β = 1` degrades the arm to the plain projection,
    // which is visible in the table as a `Low`-sized `x0->start`.
    // ⚠ This NARROWS the hole rather than closing it: `β` up to `1e9` still gets
    // through, and real arms run `β ≈ 3.9`. It is left wide because a tighter
    // bound would need a pilot this fixture cannot supply — every tip-matched arm
    // here reads the same `β` to three digits. ⚠ `want == 0` degenerates the test
    // to `have != 0` and yields `β = 0`, which zeroes the field; such an arm
    // prints under its own label with `x0->start = 0.000`, which is the only
    // signal that it degraded.
    let beta = if have.abs() > 1e-9 * want.abs() {
        want / have
    } else {
        1.0
    };
    match arm.band {
        // A projection, used as one. At `β = 1` there is no amplitude mismatch
        // to create — which is why these are the arms that do well.
        Band::Low | Band::Random | Band::ScaledLikeLow => {}
        Band::TipMatched => {
            for f in &mut field {
                *f *= beta;
            }
        }
        Band::TipMatchedZOnly => {
            for (i, f) in field.iter_mut().enumerate() {
                *f = if i % 3 == 2 { *f * beta } else { 0.0 };
            }
        }
        Band::QuadraticInPlane => {
            for (i, f) in field.iter_mut().enumerate() {
                *f *= if i % 3 == 2 { beta } else { beta * beta };
            }
        }
        Band::RampPlusModalXy => {
            for (i, f) in field.iter_mut().enumerate() {
                if i % 3 != 2 {
                    *f *= beta;
                }
            }
            // Overwrite `z` with the analytic profile, keeping the projection's
            // in-plane field. Written at EVERY vertex, exactly as
            // `smoothed_start` writes it, and it vanishes at the clamp because
            // the profile does.
            let unit = Shape::FirstMode.at(1.0);
            for (v, &s) in axial.iter().enumerate() {
                field[3 * v + 2] = want * Shape::FirstMode.at(s) / unit;
            }
        }
    }
    let out: Vec<f64> = x0.iter().zip(&field).map(|(a, b)| a + b).collect();
    (out, width)
}

/// ★★ **Is the projector actually a projector, and how many modes is that true
/// of?**
///
/// Six checks, and every modal row is meaningless without them:
///
/// 1. `ΦᵀMΦ = I` on the SOUND modes, to [`MODAL_ORTHONORMALITY_TARGET`].
///    Without it `Φ_SΦ_SᵀM` is not an orthogonal projection, `‖Pu‖_M ≤ ‖u‖_M`
///    need not hold, and [`Band::ScaledLikeLow`]'s `α` matches against nothing.
/// 2. The same, for the random control — which is compared against the basis
///    and so has to be held to the same standard.
/// 3. The full retained band agrees with the crate's own
///    `reconstruct(project(u))`. ⚠ A WEAK oracle, and the body says so where it
///    runs: the two paths share the metric, the mode set and the formula, and
///    only the loop nesting differs, so a wrong `mass` passes both. It also
///    cannot exercise a SLICED band, which is what every arm uses.
/// 4. The arms stay inside the band they are labelled with, and the sliced
///    projector is idempotent — the two properties (3) cannot reach.
/// 5. Rank 0 reproduces `Start::AtPrevious` bit for bit across all six
///    PROJECTING bands. `Band::RampPlusModalXy` substitutes rather than
///    projects, so it does not, and that exception is asserted too.
/// 6. The fit returned at least two sound modes, without which (1)'s
///    off-diagonal half is vacuous.
///
/// ⚠ It also PRINTS the orthonormality error against retained rank, because
/// that curve is where [`MODAL_ORTHONORMALITY_TARGET`] gets its floor. Read it
/// before changing the constant.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn whether_the_band_projector_is_a_projector() {
    let rig = ModalRig::from_ringdown();
    println!(
        "\n=== ring-down basis: {} snapshots over {} periods of f1={:.2} Hz ===\n  \
         {} modes cleared PodBasis's own SIGMA_FLOOR_REL (cap {MODAL_MAX_MODES}); \
         {} clear this file's {:.1e} spectrum floor and are used",
        ringdown_frames(),
        RINGDOWN_PERIODS,
        f1_analytic(EI_TARGET),
        rig.retained(),
        rig.sound_rank(),
        modal_sigma_floor(),
    );
    let sv = rig.basis.singular_values();
    let s0 = sv[0];
    print!("  sigma/sigma_0:");
    for s in sv.iter().take(12) {
        print!(" {:.2e}", s / s0);
    }
    println!("{}", if sv.len() > 12 { " ..." } else { "" });

    // The curve the floor is read off.
    println!(
        "  {:>5} {:>11} {:>11} {:>7}",
        "rank", "|diag−1|", "|off|", "sound"
    );
    for r in 1..=rig.retained() {
        let (diag, off) = gram_error(&rig.basis.modes()[..r], &rig.mass);
        println!(
            "  {r:>5} {diag:>11.2e} {off:>11.2e} {:>7}",
            if r <= rig.sound_rank() { "yes" } else { "no" }
        );
    }

    // 1 — mass-orthonormality of the sound modes.
    //
    // ⚠ `gram_error` only ever assigns `off` inside its `j != k` branch, so at
    // `sound_rank() == 1` the off-diagonal half of this check is vacuously true
    // against its `0.0` seed and the "orthogonal projection" property collapses
    // to normalisation. `sound` is data-dependent, so that is reachable — and it
    // would leave `ScaledLikeLow`'s `α` matching against an unchecked norm.
    assert!(
        rig.sound_rank() >= 2,
        "only {} sound mode: the off-diagonal half of the orthonormality check \
         cannot run, so this test would certify a projector property it never \
         measured",
        rig.sound_rank()
    );
    let (diag, off) = gram_error(&rig.basis.modes()[..rig.sound_rank()], &rig.mass);
    assert!(
        diag < MODAL_ORTHONORMALITY_TARGET && off < MODAL_ORTHONORMALITY_TARGET,
        "the {} sound modes are not M-orthonormal (diag {diag:.2e}, off {off:.2e}) \
         against a target of {MODAL_ORTHONORMALITY_TARGET:.1e}, so Φ_SΦ_SᵀM is not an \
         orthogonal projection and the ScaledLikeLow control is matching against a \
         norm that does not mean what it says",
        rig.sound_rank(),
    );

    // 2 — and of the random control it is judged against.
    //
    // ⚠ Weaker than it looks, and deliberately kept anyway. `random_orthonormal`
    // orthonormalises in the mass product and `gram_error` re-measures in the
    // same hand-rolled product with the same `mass`, so this is close to a
    // tautology on freshly-orthonormalised vectors and cannot detect a wrong
    // `mass` at all. What it does catch is the collapse case the relative guard
    // inside `random_orthonormal` is there to prevent, from the outside.
    let (rdiag, roff) = gram_error(&rig.random, &rig.mass);
    println!("  random control: |diag−1| {rdiag:.2e}, |off| {roff:.2e}");
    assert!(
        rdiag < MODAL_ORTHONORMALITY_TARGET && roff < MODAL_ORTHONORMALITY_TARGET,
        "the random control is not M-orthonormal (diag {rdiag:.2e}, off {roff:.2e}), so \
         it is not a rank-matched projection and cannot be compared to one"
    );

    // 3 — the full band must agree with the shipped projection path.
    //
    // ⚠ A weaker oracle than an earlier version of this comment claimed. The two
    // paths share the metric, the mode set and the formula; only the loop
    // nesting differs. A wrong `mass` passes both. And `PodBasis::project` has
    // no sliced counterpart, so this can only ever exercise the FULL retained
    // band, while every arm calls `project_onto(&modes[..low], …)` — an
    // off-by-one in `low` is invisible to it. The two checks below cover the
    // slicing it cannot see, using properties rather than a second
    // implementation: a projector composes over disjoint bands, and it is
    // idempotent.
    let u: Vec<f64> = (0..rig.free.len())
        .map(|i| ((i % 17) as f64 - 8.0) * 1e-3)
        .collect();
    assert_arms_stay_in_their_band(&rig);
    let mine = project_onto(rig.basis.modes(), &rig.mass, &u);
    let theirs = rig.basis.reconstruct(&rig.basis.project(&u));
    let gap = mine
        .iter()
        .zip(&theirs)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0f64, max_or_nan);
    let scale = mine.iter().fold(0.0f64, |m, a| max_or_nan(m, a.abs()));
    println!("  full band vs PodBasis::reconstruct(project(u)): {gap:.2e} on a {scale:.2e} field");
    assert!(
        gap <= 1e-12 * max_or_nan(scale, 1e-12),
        "the hand-rolled projector disagrees with the crate's own projection by \
         {gap:.2e} on a {scale:.2e} field — every modal row is computed by code that \
         does not do what PodBasis does"
    );

    // 4 — rank 0, across every band.
    assert_rank_zero_is_previous_state(&rig);
}

/// A `Low` arm's displacement lies inside the band its label names, and the
/// sliced projector is idempotent.
///
/// ★ The first of these is the check the `PodBasis::reconstruct(project(u))`
/// oracle CANNOT make. That oracle only exercises the full retained band,
/// because the crate has no sliced counterpart — while every arm slices. This
/// one calls `modal_start` itself and asks whether the field it produced has any
/// component on the modes the arm claims to have discarded.
///
/// ⚠ **One-sided.** It catches modes wrongly INCLUDED — an over-slice — and not
/// an arm projecting onto FEWER modes than its label, which leaves the field
/// inside the claimed span and the leak at zero. Narrowing is covered only by
/// `width == rank`, which is tautological here. ⚠ And the leak's magnitude floor
/// is the orthonormality error, since `leak = Σ_{i<r} G_ji q_i`; its threshold
/// is tied to `MODAL_ORTHONORMALITY_TARGET` for that reason.
///
/// ⚠ **An earlier version of this helper checked `compose` — that projecting
/// onto `0..s` and `s..r` separately sums to `0..r` — and claimed the same
/// coverage. It could not fail.** `project_onto` is `Σ_φ q_φ·φ` with every `q_φ`
/// computed independently, so splitting the mode list is the same terms in a
/// different order: a linearity-of-summation identity inside one function, with
/// a round-off residual and a slicing check's error message. It also never
/// called `modal_start`, so it could not see the defect it named. That is the
/// gate-that-cannot-fail pattern, reintroduced two hunks after being removed
/// from `assert!(sound > 0)`.
fn assert_arms_stay_in_their_band(rig: &ModalRig) {
    let n = 3 * rig.axial.len();
    let x0: Vec<f64> = (0..n).map(|i| (i as f64) * 1e-4).collect();
    let p: Vec<f64> = x0.iter().map(|a| a + 1e-3).collect();
    let loaded = driven_band(rig);
    let mut worst_leak = 0.0f64;
    for rank in 1..=rig.sound_rank() {
        let arm = ModalArm {
            rank,
            band: Band::Low,
        };
        let (start, width) = modal_start(rig, arm, &x0, &p, &rig.axial, &loaded);
        assert!(width == rank, "rank {rank} arm reported width {width}");
        let d: Vec<f64> = rig.free.iter().map(|&i| start[i] - x0[i]).collect();
        // ★ The RESIDUAL after projecting `d` back onto the band it claims, not
        // the leak onto a list of excluded modes. Same property — "`d` lies in
        // `span(modes[..rank])`" — but its error floor is the SOUND modes'
        // orthonormality alone, and it catches a component on ANY direction
        // outside the band rather than only on modes that happen to be listed.
        //
        // ⚠ Projecting onto `modes[rank..retained]` was tried and is worse: the
        // unsound modes are not M-orthonormal — that is what makes them unsound —
        // so the measurement inherits THEIR error. It read `2.09e-7` against a
        // `4e-7` bound, a `1.9×` margin on a quantity that has nothing to do
        // with slicing.
        let back = project_onto(&rig.basis.modes()[..rank], &rig.mass, &d);
        let resid: Vec<f64> = d.iter().zip(&back).map(|(a, b)| a - b).collect();
        let d_n = max_or_nan(m_norm(&rig.mass, &d), f64::MIN_POSITIVE);
        worst_leak = max_or_nan(worst_leak, m_norm(&rig.mass, &resid) / d_n);
    }
    // ⚠ FREE-DOF, not the full-DOF `p`. `project_onto` zips mode against input
    // and would have silently truncated, pairing `φ[k]` with the k-th FULL DOF —
    // no wrong verdict, since idempotence holds for any input, but the printed
    // scale would describe a vector that is neither `p` nor `p − x₀`, and it is
    // the exact "lands on the wrong unknowns and every row still prints" hazard
    // `assert_rig_matches_frame` exists for.
    let u: Vec<f64> = rig.free.iter().map(|&i| p[i] - x0[i]).collect();
    let whole = project_onto(&rig.basis.modes()[..rig.sound_rank()], &rig.mass, &u);
    let again = project_onto(&rig.basis.modes()[..rig.sound_rank()], &rig.mass, &whole);
    let scale = whole.iter().fold(0.0f64, |m, a| max_or_nan(m, a.abs()));
    let idem = whole
        .iter()
        .zip(&again)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0f64, max_or_nan);
    println!(
        "  band containment: worst leak {worst_leak:.2e} of ‖d‖_M; idempotence {idem:.2e} \
         on a {scale:.2e} field"
    );
    // ⚠ Tied to the declared standard, like the idempotence bound below it —
    // this assert was `1e-9`, which is 10× TIGHTER than the orthonormality the
    // file calls acceptable. The leak is `Σ_{i<r} G_ji q_i`: off-diagonal Gram
    // entries and nothing else, so its floor IS `‖G − I‖`. A basis that only
    // just met `MODAL_ORTHONORMALITY_TARGET` would have fired this assert with a
    // message naming a slicing bug that does not exist. Applying that principle
    // to one of two asserts in the same function is the same partial-fix pattern
    // this file keeps recording.
    let leak_tol = 10.0 * rig.sound_rank() as f64 * MODAL_ORTHONORMALITY_TARGET;
    assert!(
        worst_leak < leak_tol,
        "a Low arm put {worst_leak:.2e} of its displacement on modes outside the band its \
         label names (tolerance {leak_tol:.1e}), so the rank printed in the table is not \
         the rank that ran"
    );
    // ⚠ Tied to the file's declared orthonormality standard, with one picked
    // factor stated rather than buried.
    // `P(Pu) − Pu = Σ[(ΦᵀMΦ − I)q]φ`, so the relative idempotence error is about
    // `r·‖G − I‖`. A basis that only just meets `MODAL_ORTHONORMALITY_TARGET`
    // must still pass here, or this fires on a basis the file calls acceptable
    // and suppresses the more informative oracle below it. The previous `1e-10`
    // was 100× tighter than that standard, and passed with 1.86× margin.
    // ⚠ The derivation gives `r·ε`; the extra decade is margin, and it also
    // absorbs the max-abs-vs-M-norm conversion the derivation glosses. Both are
    // choices, not consequences.
    let tol = 10.0 * rig.sound_rank() as f64 * MODAL_ORTHONORMALITY_TARGET;
    assert!(
        idem <= tol * max_or_nan(scale, 1e-12),
        "the sliced projector is not idempotent ({idem:.2e} on a {scale:.2e} field, \
         tolerance {tol:.1e}), so it is not a projection"
    );
}

/// The driven band as `(VertexId, LoadAxis)` pairs, for helpers that exercise
/// `modal_start` without an [`ImpactFrame`].
fn driven_band(rig: &ModalRig) -> Vec<(VertexId, LoadAxis)> {
    #[allow(clippy::cast_possible_truncation)]
    let loaded: Vec<(VertexId, LoadAxis)> = rig
        .axial
        .iter()
        .enumerate()
        .filter(|(_, s)| (**s - 1.0).abs() < 1e-9)
        .map(|(v, _)| (v as VertexId, LoadAxis::AxisZ))
        .collect();
    assert!(
        !loaded.is_empty(),
        "no vertex sits at the driven end, so the β path would go untested"
    );
    loaded
}

/// At rank 0 the projector is the zero map, so every arm built on one must
/// reproduce [`Start::AtPrevious`] bit for bit.
///
/// ⚠ **Every arm built on one — which is six of the seven bands, not all of
/// them.** [`Band::RampPlusModalXy`] SUBSTITUTES the analytic profile for `z`
/// rather than projecting, so at rank 0 it writes the full ramp and lands
/// nowhere near `x₀`. That is by construction and it is asserted here, because
/// the section header's "rank 0 IS `PreviousState`" would otherwise be a claim
/// this test does not check and one band does not satisfy.
///
/// ⚠ Run with a REAL driven band, but not for the reason an earlier version of
/// this doc gave. At rank 0 the field is zero, so `have` is `0.0` and `β` takes
/// the fallback whatever `loaded` holds — this cannot exercise the `β` guard and
/// never could. What the real band buys is `want ≠ 0`, which is what makes the
/// `RampPlusModalXy` exception below assert anything at all: with an empty band
/// that arm writes a zero ramp and would look like every other.
fn assert_rank_zero_is_previous_state(rig: &ModalRig) {
    let n = 3 * rig.axial.len();
    let x0: Vec<f64> = (0..n).map(|i| (i as f64) * 1e-4).collect();
    let p: Vec<f64> = x0.iter().map(|a| a + 1e-3).collect();
    let loaded = driven_band(rig);
    for band in [
        Band::Low,
        Band::TipMatched,
        Band::TipMatchedZOnly,
        Band::QuadraticInPlane,
        Band::Random,
        Band::ScaledLikeLow,
    ] {
        let arm = ModalArm { rank: 0, band };
        let (zero, width) = modal_start(rig, arm, &x0, &p, &rig.axial, &loaded);
        assert!(
            width == 0,
            "a rank-0 {} subspace cannot have width {width}",
            band.label()
        );
        assert!(
            zero == x0,
            "rank 0 {} must reproduce Start::AtPrevious bit for bit; it did not",
            band.label()
        );
    }
    let arm = ModalArm {
        rank: 0,
        band: Band::RampPlusModalXy,
    };
    let (ramped, _) = modal_start(rig, arm, &x0, &p, &rig.axial, &loaded);
    assert!(
        ramped.iter().all(|c| c.is_finite()),
        "Band::RampPlusModalXy produced a non-finite coordinate at rank 0"
    );
    assert!(
        ramped != x0,
        "Band::RampPlusModalXy substitutes rather than projects, so at rank 0 it must \
         still write the analytic ramp — if it now reproduces x₀ it has stopped being \
         the in-plane half of the 2×2"
    );
    println!(
        "  rank 0 == AtPrevious for all six projecting bands; ramp+xy substitutes, as designed"
    );
}

/// ★★★ **Does starting Newton in the span of the stick's own low modes cut the
/// iteration count on a real impact frame?**
///
/// The same frozen-frame rig Probe 3 uses: the stick is advanced through a
/// strike and its ring-down, the next strike lands, and then `p = x₀ + dt·v₀`
/// is held **exactly** while only the starting point varies. Same load, same
/// momentum, same answer — only the guess moves. `assert_rig_matches_frame`
/// checks the maps agree, and the `AtP` row is a strict equality against the
/// real `Inertial` path, which is the only evidence that holding `p` fixed is
/// equation-preserving at all.
///
/// ★ This run is a **ceiling test, and deliberately generous**: the basis is
/// fitted on this very stick, and — see [`ModalRig`] — on this very load. If
/// that cannot beat plain `Inertial`, no cheaper or more general basis will.
///
/// # Reading the FAIL cells
///
/// ⚠⚠ **Not one modal arm in this section ever failed to converge.** Every
/// modal failure is `validity-violation`: the START POINT was an inverted
/// configuration, rejected before Newton ran. That is a property of the rig —
/// it hands the start in as `x_prev`, which the solver checks — and a real
/// predictor's first iterate is never checked, so those arms would simply have
/// iterated away from it. The only genuine convergence failure anywhere in the
/// section is `x0 (Previous)` hitting the `500` iteration cap.
///
/// The distinction is why `ImpactFrame::run` returns the kind, and why the
/// iteration and answer-error columns are blanked on a validity trip: on that
/// path `stickrig::outcome_of` synthesises `0` and `x₀`, and an earlier version
/// of this file read both as data.
///
/// # What it read
///
/// Newton iterations, `4` sound modes, one frozen impact frame per ROW:
///
/// ```text
///   impulse  Inertial     x₀   ramp tip/mode1   low r=1  r=2  r=3  r=4   scaled  rand
///    0.25x          7    449            5 / 5         8    6    6    8        5    41
///    1.00x         25   cap             4 / 4         6    8    8   14       41    45
///    2.00x         12   cap             6 / 5        18    9    9   26      107    70
///    8.00x     32 [*]   cap           37 / 25        37   48   54  219       14  inv.
/// ```
///
/// `cap` = iteration cap, a real convergence failure. `inv.` = inverted start,
/// rejected before Newton. `[*]` at `8.00x` the `AtP` row is itself an inverted
/// start, so the neutrality cross-check cannot run there and `32` is the real
/// path's count. `scaled`/`rand` columns are rank 1.
///
/// ## What the controls DO show, and what they do not
///
/// At the game strike a single mode takes `25 → 6` iterations, `4.17×`. It
/// beats the norm-matched scalar shrink `6.83×` and the rank-matched random
/// subspace `7.50×`, and it beats random at every one of the **12**
/// rank×magnitude cells that produced two numbers, from `1.07×` to `15.83×`.
/// (The other four are `8.00x`, where every random arm is an inverted start and
/// so has no iteration count at all — see "Reading the FAIL cells".)
///
/// ⛔ **That is NOT evidence that the win comes from the modes, and an earlier
/// version of this file said it was.** Both controls differ from `Low` on the
/// same axis, and it is not modality:
///
/// - `Random` is a white-noise nodal field. Its badness is roughness.
/// - `ScaledLikeLow` is `α·u`, and `u` is the band-localised velocity
///   increment. Shrinking a band-shaped field leaves it band-shaped, so this
///   control is rough too.
///
/// [`whether_the_shape_of_the_guess_error_sets_the_iteration_count`] already
/// measured rough-against-smooth at `46.8×` on this fixture. So `Low` beating
/// both controls re-measures Probe 2's factor. **The smooth non-modal
/// comparison is already in the table — `smooth:tip-load` and `smooth:mode-1` —
/// and they beat `Low` at every magnitude.**
///
/// ⇒ What is supported: **a smooth, low-strain start beats a rough one, and a
/// POD basis fitted on this fixture supplies one.** What is not supported:
/// that it is *the modes* rather than the smoothness. The missing control is a
/// smooth, element-conforming, non-modal subspace run through the same
/// `project_onto` path at matched amplitude — `Random` matches rank but sits at
/// `0.040` travel against `Low`'s `1.942`, a 50× amplitude gap, and
/// `ScaledLikeLow` matches amplitude but is not a projection.
///
/// ⚠ The "comparable in distance" argument for `Low` vs `scaled` is weaker than
/// it reads: `1.942` against `2.445` is 26 % apart, in a file whose headline is
/// `36×` of cost between fields `1 %` apart. Those two columns are also
/// unweighted Euclidean, while `ScaledLikeLow` is matched in `‖·‖_M` — the
/// matched quantity is not the reported one.
///
/// ⚠ **Distance is still not the variable, and the ramp rows show it.**
/// `smooth:tip-load` starts `7.541` travel from `x₀` and `6.542` from `x*` —
/// further from the answer than `p` — and converges in `4` iterations, while
/// `x₀` at `1.000` hits the cap.
///
/// ## Rank
///
/// Rank is not monotone and rank 4 is the worst arm at three of four magnitudes
/// (`14`, `26`, `219`; tied worst at `0.25x`). `x0->start` jumps from `1.947` to
/// `2.998` there.
/// [`whether_a_pod_mode_is_a_function_of_the_axial_coordinate`] shows what
/// ranks 2–3 add, and it is not finer bending.
///
/// ## Open
///
/// - **Both ends of the sweep invert.** At `0.25x` `Inertial` is already cheap
///   and the scalar shrink wins; at `8.00x` `scaled r=1` takes `14` against
///   `low r=1`'s `37` and `mode-1`'s `25`.
/// - **A `0.040`-travel random nudge off `x₀` turns a `500`-iteration cap into
///   `45` iterations** at `1.00x`. Neither distance nor shape explains it.
///
/// ★ One thing the random control does explain: at `8.00x` it is rejected as an
/// inverted start at every rank while moving `0.040`–`0.106` travel. A random field
/// displaces midside nodes off the edges they bisect and folds the quadratic
/// element — the failure mode `SmoothedInertial`'s graph-Laplacian arm died of,
/// and the reason `InitialGuess`'s docs say a midside node is not an ordinary
/// graph vertex. ⚠ This is now read off the failure KIND rather than off a
/// synthesised `0`, which is how the earlier version reached the same sentence.
///
/// # ★★★ The amplitude hypothesis was wrong, and the way it failed is the
/// sharpest thing in this file
///
/// [`Band::TipMatched`] tested the one difference between `Low` and the ramp:
/// the ramp keeps the full predicted tip displacement, `Low` keeps only the part
/// that projects onto mode 0. Rescale the mode to the same tip and the two
/// should meet. (⚠ Mode **0**, 0-based, as the mode table numbers them. `Low
/// r=1` slices `modes()[..1]`. Mode 1 is one of the two AXIAL modes and is not
/// in this arm at all — an earlier version of both this sentence and
/// `Band::TipMatched`'s doc said "mode 1", which would have made the
/// pure-bending claim self-contradictory.)
///
/// They meet in position and nowhere else. At `1.00x`:
///
/// ```text
///   start                    iters   x0->start   start->x*
///   smooth:mode-1                4       7.713       6.715
///   modal:tipmatch r=1         146       7.643       6.644
///   modal:low r=1                6       1.942       0.944
/// ```
///
/// **`1 %` apart in both distances, `36×` apart in cost.** Rescaling made the
/// modal arm `24×` worse than not rescaling it.
///
/// ## The component split: the in-plane field carries it
///
/// The 2×2, iterations at `1.00x`, rank 1:
///
/// ```text
///                     xy: none      xy: POD
///    z: analytic             4           82
///    z: POD                 10          146
/// ```
///
/// **Adding the POD mode's in-plane field to the analytic profile costs `20×`.
/// Swapping the analytic `z` profile for the POD one costs `2.5×`.**
///
/// ⚠ **Not uniform across the sweep** — an earlier version claimed it was, and
/// a first correction miscounted it. On the same-`z` axis (`tip-z` against
/// `tipmatch`, which is the in-plane comparison proper) **removing the in-plane
/// field wins 12 of the 15 cells where both converge. All three losses are at
/// `0.25x`, ranks 2–4** — the magnitude where `Inertial` is already cheap (`7`)
/// and the smooth arms sit at `5`–`11`, so the losses are a few iterations
/// against a low baseline. ⚠ Not "every arm is within a few iterations of every
/// other", which this said: the rough arms reach `95` there.
///
/// ⚠ Adding in-plane to the analytic `z` costs `1.6×` to `25×` at each of the
/// 15 cells of THAT row that produce a ratio — the 16th, `8.00x` rank 4, is an
/// inverted start. It does not generalise to the POD-`z` row, where at `0.25x` ranks
/// 2–4 adding in-plane HELPS (as far as `0.22×`). And the `z` profile can cost
/// more than the in-plane field does: at `0.25x` rank 2 it is `9.2×`.
///
/// ⇒ POD finds a usable shape; what rides along with it is usually expensive.
/// Zeroing `x`/`y` turns `tipmatch`'s `146` into `10`, and at `1.00x` that arm is stable
/// in rank (`10, 11, 12, 13`) where `tipmatch` is not (`146, 41, 39, 36`).
/// ⚠ That stability is a `1.00x` property: at `0.25x` `xy:none` swings `4.2×`
/// over rank while `xy:β` swings `1.4×`.
///
/// # ⛔ The mechanism that explained this is dead
///
/// The explanation offered here was an axial-strain mismatch: a mode's in-plane
/// field cancels `½(∂w/∂x)²` at its fitted amplitude, so rescaling `w` by `β`
/// should leave `(β² − β)·½(∂w/∂x)²` of spurious axial strain against an axial
/// stiffness `~(L/r)² ≈ 2·10⁴` times the bending stiffness. It predicted that
/// scaling the in-plane part by `β²` would cancel the mismatch.
///
/// It does not. Iterations by in-plane treatment, ranks 1–4:
///
/// ```text
///   impulse   xy: β                xy: β²                xy: none        analytic z
///    0.25x    13, 10,  9,  10      12,  13,  16,  17     11, 46, 28, 16           5
///    1.00x   146, 41, 39,  36     194, 174, 174, 299     10, 11, 12, 13           4
///    2.00x    66, 71, 95, 329      38,  39,  39,  57     45, 16, 19, 39           5
///    8.00x   153, 45, 65, inv.    inverted at every rank 50, 37, 29, inv.        25
/// ```
///
/// `β²` helps at `2.00x`, is a wash at `0.25x` rank 1 (`12` against `13`), and
/// costs `4.2×` and `4.5×` at ranks 2 and 3 and `8.3×` at rank 4 of `1.00x`. At `8.00x` it
/// produces an inverted start at every rank — which is not a convergence result
/// but does say the `β²` field is violently over-scaled.
///
/// ⇒ **The mechanism is struck.** What is kept above is an obituary — one
/// paragraph, past tense, stating the idea and its prediction so this is not
/// re-derived by the next reader. The exposition it replaced (a full derivation
/// plus two "retro-explanations" presented as findings) is deleted. ⚠ An earlier
/// commit claimed that deletion and did not make it, and the sentence you are
/// reading claimed the obituary was not here either; the pattern this project
/// keeps shipping is asserting a removal instead of grepping for one.
///
/// What replaces the mechanism is weaker, and is a description rather than an
/// explanation: **the in-plane field is expensive at nearly every scaling tried,
/// and removing it is usually what works.**
///
/// ⚠ The two things the mechanism claimed to retro-explain — the amplitude
/// dependence, and why plain `Low` wins despite discarding amplitude — go back
/// to being unexplained with it. And "the stiffness half survives
/// independently" does not hold either: that argument rests on `146` vs `10`,
/// the same two cells the mechanism was invented to explain.
///
/// # ⛔ Verdict on the candidate
///
/// Best modal arm against the two references, iterations:
///
/// ```text
///   impulse   Inertial   best modal arm        analytic ramp
///    0.25x           7   6   (low r=2)                     5
///    1.00x          25   6   (low r=1)                     4
///    2.00x          12   9   (low r=2)                     5
///    8.00x          32   29  (tip-z r=3)                  25
/// ```
///
/// **The ramp beats the best modal arm at every magnitude**, and the margin over
/// `Inertial` is large only at `1.00x`. ⚠ `scaled` is excluded above as a
/// control, and it is worth naming that at `8.00x` it takes `14` — beating both
/// the best modal arm and the ramp. It reads the basis only for a scalar `α`.
///
/// ⇒ Modal projection is reproducible and does not clear the bar the
/// beam-specific profile already set — and per [`ModalRig`], the basis it uses
/// was fitted by loading the beam the way that profile describes. It is recorded
/// rather than deleted so the next attempt starts from measurements it can
/// re-run, which is what `SmoothedInertial` could not offer.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn whether_a_modal_start_cuts_iterations_on_a_real_impact_frame() {
    let rig = ModalRig::from_ringdown();
    println!(
        "\n=== ring-down basis: {} of {} retained modes are sound and usable ===",
        rig.sound_rank(),
        rig.retained()
    );
    // ★ The neutrality cross-check is skippable at any magnitude where `p` is an
    // inverted configuration, and at `8.00x` it is. Requiring it at at least ONE
    // magnitude is what stops the section's foundational evidence — that holding
    // `p` fixed reproduces the real `Inertial` path — from silently never being
    // produced while the test stays green.
    // ⚠ Collected before the `any`: short-circuiting would stop running
    // magnitudes as soon as one cross-check succeeded.
    let ran: Vec<bool> = [0.25, 1.00, 2.00, 8.00]
        .into_iter()
        .map(|m| modal_sweep_at(&rig, m))
        .collect();
    let ran = ran.iter().any(|b| *b);
    assert!(
        ran,
        "the neutrality cross-check did not run at ANY magnitude, so nothing in this \
         section is backed by evidence that the fixed-p construction is equation-preserving"
    );
}

/// Everything `modal_start` reads must mean the same thing in the basis and in
/// the frame it is applied to.
///
/// The two are built from separately enriched meshes and agree only because both
/// go through `rig()` on the same `GRID`. If any of these maps diverged, the
/// projection would land on the wrong unknowns and every row would still print.
fn assert_rig_matches_frame(rig: &ModalRig, probe: &ImpactFrame) {
    // ⚠ The realistic divergence has EQUAL length, since both rigs come from the
    // same `GRID`. Reporting two lengths would print "360 vs 360" for exactly
    // the defect this exists to catch, so name the first differing entry.
    let theirs = probe.solver.free_dof_indices();
    assert!(
        rig.free.len() == theirs.len(),
        "the basis spans {} free DOFs and the impact frame {}",
        rig.free.len(),
        theirs.len()
    );
    let diff = rig.free.iter().zip(theirs).position(|(a, b)| a != b);
    assert!(
        diff.is_none(),
        "the basis and the impact frame disagree about which DOFs are free: the first \
         difference is at free[{}], {} for the basis against {} for the frame, so the \
         projection would land on the wrong unknowns",
        diff.unwrap_or_default(),
        rig.free[diff.unwrap_or_default()],
        theirs[diff.unwrap_or_default()],
    );
    // ★ The index map is not the only thing `modal_start` reads. `mass` is the
    // metric every projection is taken in, and a wrong one would make every
    // modal row wrong while every orthonormality check in this file stayed
    // green — the basis is fitted in the same metric it is later checked in, so
    // that check cannot see it.
    //
    // ⚠ This is NOT a full oracle: both rigs compute mass by the same code
    // path, so a systematically wrong formula passes both. What it catches is
    // the two rigs having drifted apart, which is the failure that can happen
    // here.
    let their_mass = probe.solver.mass_per_free_dof();
    let worst = rig
        .mass
        .iter()
        .zip(&their_mass)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0f64, max_or_nan);
    assert!(
        worst == 0.0,
        "the basis's mass metric and the impact frame's differ by {worst:.2e}"
    );
    assert!(
        rig.axial == probe.axial,
        "the basis and the impact frame disagree about the axial coordinate map"
    );
}

/// One frozen impact frame, every arm.
///
/// Split out of the test only because the per-magnitude body IS the
/// instrument and the test around it is a loop over four magnitudes.
///
/// Returns whether the neutrality cross-check RAN at this magnitude — it cannot
/// where `p` is itself an inverted configuration, and the caller requires it to
/// have run somewhere.
fn modal_sweep_at(rig: &ModalRig, magnitude: f64) -> bool {
    let probe = ImpactFrame::at_strike(magnitude, STRIKE_PERIOD);
    assert_rig_matches_frame(rig, &probe);
    println!(
        "\n=== REAL impact frame: impulse {magnitude:.2}x, struck at frame {}, \
         after one prior strike ===\n  p is {:.1} mm from x0 at the tip; the \
         answer is {:.1} mm from x0. **Inertial baseline: {} iters**",
        STRIKE_PERIOD,
        1e3 * probe.p_tip,
        1e3 * probe.answer_tip,
        probe.star_iters,
    );
    println!(
        "{:>16} {:>8} {:>6} {:>10} {:>11} {:>10} {:>18}",
        "start", "iters", "width", "x0->start", "start->x*", "answer err", "outcome"
    );
    let baseline = probe.star_iters;

    let row = |start: Start, width: usize| -> (Option<usize>, Option<&'static str>) {
        let (failure, iters, dist, answer_err) = probe.run(start, Some(rig));
        // ★ Both distances, in units of `travel = ‖x* − x₀‖`. Without the
        // first column the table cannot support its own headline: "the same
        // distance from the answer, a different cost" is a claim ABOUT
        // distance, and one distance is not enough to make it.
        let moved = dof_distance(&probe.start_point(start, Some(rig)), &probe.x0) / probe.travel;
        // ⚠ A validity trip SYNTHESISES both of these (see `ImpactFrame::run`),
        // so they are blanked rather than printed in the same columns as
        // measurements. `x0->start` and `start->x*` stay real either way: they
        // describe the START, which exists whatever the outcome was.
        let tripped = failure == Some(FAIL_VALIDITY);
        let it_col = if tripped {
            "--".to_owned()
        } else {
            iters.to_string()
        };
        let err_col = if tripped {
            "--".to_owned()
        } else {
            format!("{answer_err:.2e}")
        };
        println!(
            "{:>16} {it_col:>8} {width:>6} {moved:>10.3} {dist:>11.3} {err_col:>10} {:>18}",
            start.label(),
            failure.unwrap_or("ok")
        );
        if failure.is_none() {
            // Piloted, not guessed: the largest answer error observed over every
            // converging arm in this sweep is `4.5e-7` (`tip-z r=3` at `0.25x`),
            // so `1e-5` sits `22×` above the worst real reading and two orders
            // below the `1e-3` it replaced. ⚠ An earlier version of this comment
            // said `2.4e-7`, which is the SECOND largest — the max row was
            // missed, and a pilot figure read off the wrong row is how a
            // threshold ends up tighter than the data it was fitted to.
            // ⚠ It can still only catch a DIFFERENT root. It cannot resolve the
            // sensitivity this file's own conclusion turns on — `2.5×` of cost
            // between curves agreeing to `1.2 %` — so it supports "the same
            // answer", never "the same path".
            assert!(
                answer_err < 1e-5,
                "{} reached a DIFFERENT answer ({answer_err:.2e} away) on the same \
                 equation — this is changing the simulation, not the way it is solved",
                start.label()
            );
            (Some(iters), None)
        } else {
            (None, failure)
        }
    };

    // ★★★ The neutrality cross-check, carried over from Probe 3 rather than left
    // there. EVERY number in this section rests on `ImpactFrame::run`'s
    // `v = (p − s)/dt` being equation-preserving, and the only evidence for that
    // is this equality: where `p` is a valid configuration, starting AT `p` must
    // reproduce the real `Inertial` path exactly. Probe 4 computed this value
    // and dropped it on the floor for four commits.
    // ⚠ The KIND is read here rather than assumed. An earlier version printed
    // "failed a validity check — `p` is inverted here" for ANY failure, in the
    // same commit whose thesis is that the kinds are not interchangeable.
    let (at_p, at_p_kind) = row(Start::AtP, 0);
    let cross_check_ran = at_p.is_some();
    match (at_p, at_p_kind) {
        (Some(i), _) => assert!(
            i == baseline,
            "the fixed-p construction took {i} iterations from `p` where the real \
             Inertial path took {baseline}. Holding `p` fixed is then NOT equivalent to \
             what the solver does, and every row in this section is invalid"
        ),
        (None, kind) => println!(
            "  note: starting AT p ended in `{}` — the real Inertial path never has to \
             hold `p` as `x_prev`, so the baseline stays its {baseline} iters and the \
             neutrality cross-check could not run at this magnitude.",
            kind.unwrap_or("an unnamed failure")
        ),
    }
    row(Start::AtPrevious, 0);
    row(Start::Smoothed(Shape::TipLoadCurve), 0);
    let ramp = row(Start::Smoothed(Shape::FirstMode), 0).0;

    let mut verdict: Vec<String> = Vec::new();
    for rank in 1..=rig.sound_rank() {
        let mut got: Vec<(Band, Option<usize>)> = Vec::new();
        for band in [
            Band::Low,
            Band::TipMatched,
            Band::TipMatchedZOnly,
            Band::QuadraticInPlane,
            Band::RampPlusModalXy,
            Band::Random,
            Band::ScaledLikeLow,
        ] {
            let arm = ModalArm { rank, band };
            let width = modal_start(rig, arm, &probe.x0, &probe.p, &probe.axial, &probe.loaded).1;
            // ⚠ A TRIPWIRE, not a measurement: `modal_start` clamps to
            // `sound_rank()` and this loop is bounded by it, so `width == rank`
            // holds by construction and this cannot fail today. It is kept to
            // catch a future edit that widens the loop bound — the hazard
            // `modal_start`'s docs name — and it is labelled as such rather than
            // left to read like a check that measures something.
            assert!(
                width == rank,
                "the {} arm labelled r={rank} projected onto {width} directions",
                band.label()
            );
            got.push((band, row(Start::Modal(arm), width).0));
        }
        verdict.extend(modal_verdict(rank, baseline, ramp, &got));
    }
    for v in &verdict {
        println!("  {v}");
    }
    cross_check_ran
}

/// The three summary lines one rank produces: the control comparison, the 2×2
/// that splits the tip-matched gap, and the in-plane scaling row.
///
/// `low` is the subject; each control is reported as its own count and the
/// factor it costs OVER `low`, so `>1.00x` means `low` was cheaper.
///
/// ⚠ **It does NOT mean "the modes won"**, which this doc used to say and the
/// printed labels used to assert. Both controls are rough fields, so a `low`
/// win separates smooth from rough and not modal from non-modal — the labels
/// now say which axis each control varies, and nothing more.
fn modal_verdict(
    rank: usize,
    baseline: usize,
    ramp: Option<usize>,
    got: &[(Band, Option<usize>)],
) -> Vec<String> {
    let find = |b: Band| got.iter().find(|g| g.0 == b).and_then(|g| g.1);
    let against = |other: Option<usize>| -> String {
        match (other, find(Band::Low)) {
            (Some(o), Some(low)) => format!("{o} ({:.2}x)", o as f64 / low as f64),
            (Some(o), None) => format!("{o} (--)"),
            (None, _) => "FAILED".to_owned(),
        }
    };
    let headline = find(Band::Low).map_or_else(
        || format!("r={rank}: low FAILED to converge"),
        |low| {
            format!(
                "r={rank}: low {low} vs Inertial {baseline} ({:.2}x); \
                 vs scaled {} (rough, norm-matched); vs rand {} (rough, \
                 rank-matched); vs tipmatch {} (rescaled)",
                baseline as f64 / low as f64,
                against(find(Band::ScaledLikeLow)),
                against(find(Band::Random)),
                against(find(Band::TipMatched)),
            )
        },
    );
    // ★ The four cells share one `β` and decompose exactly: (POD-z, POD-xy) is
    // (POD-z, none) plus the in-plane half of (analytic-z, POD-xy).
    let cell = |v: Option<usize>| v.map_or_else(|| "FAIL".to_owned(), |i| i.to_string());
    let split = format!(
        "      2x2 r={rank}  z:analytic|xy:none {}   z:POD|xy:none {}   \
         z:analytic|xy:POD {}   z:POD|xy:POD {}",
        cell(ramp),
        cell(find(Band::TipMatchedZOnly)),
        cell(find(Band::RampPlusModalXy)),
        cell(find(Band::TipMatched)),
    );
    // ⚠ Labelled by WHAT WAS DONE, not by what it was once thought to show. An
    // earlier version printed "= AMPLITUDE" on the tipmatch column and called
    // this line "the prediction the axial-strain mechanism makes" — both
    // interpretations were refuted, and an instrument that keeps asserting a
    // dead reading on every run is how a struck claim comes back.
    let quad = format!(
        "      in-plane r={rank}  xy:beta {}   xy:beta^2 {}   xy:none {}   analytic-z {}",
        cell(find(Band::TipMatched)),
        cell(find(Band::QuadraticInPlane)),
        cell(find(Band::TipMatchedZOnly)),
        cell(ramp),
    );
    vec![headline, split, quad]
}

/// ★★ **Is a POD mode a function of `x/L`, the way a [`Shape`] profile is?**
///
/// The 2×2 left one factor unseparated. With the in-plane field gone, the POD
/// `z` profile still costs `2.5×` the analytic one at `1.00x` (`10` vs `4`)
/// while sitting within `1.16×` at `8.00x` (`29` vs `25`). ⚠ Both are
/// best-arm-over-rank; the ranks differ (`r=1` and `r=3`). At matched rank 1 the
/// `8.00x` figure is `2.0×`. Both analytic curves — the static
/// tip-load shape and the vibration mode — read `4`, so it is not WHICH curve.
///
/// Exactly two things can differ. A `Shape` profile is a function of the axial
/// coordinate alone: every vertex at a given `x` gets the same `z`. A POD mode
/// is a finite-element field with no such constraint, so it may carry
/// **cross-sectional variation** — different `z` at the same `x`, depending on
/// where in the section the vertex sits.
///
/// ⚠ **This measures the mode field. It runs no solve and proves nothing about
/// iteration counts** — it decides whether an averaging arm would be fixing a
/// real feature or a phantom, and the honest order is to look before building.
///
/// Reported per mode, all relative to the mode's peak `|z|`:
///
/// - `share` — the in-plane fraction of the mode's own mass-norm. ★ This is the
///   column the conclusion rests on, and it is a real fraction because the modes
///   are M-orthonormal.
/// - `spread` — `(max z − min z)` within one axial station. This is the whole
///   question: `0` means the mode already IS a function of `x/L`.
/// - `in-plane` — RMS `√(x²+y²)`, the field the 2×2 showed carries `20×`.
/// - `dev(mode-1)` / `dev(tip-load)` — how far the station-mean profile is from
///   each analytic curve, both normalised at the driven end.
///
/// # What it read — the question was wrong, and the answer is better
///
/// ```text
///   mode   share   spread   in-plane/peak   dev(mode-1)   dev(tip-load)   sigma/sigma_0 [*]
///      0   0.020    0.001           0.017         0.012           0.018          1.00e0
///      1   0.999    0.933          22.338         1.491           1.462         1.49e-2
///      2   0.999    0.005          18.343         1.015           0.986         5.21e-3
///      3   0.078    0.003           0.088         1.074           1.044         7.50e-4
///
///   [*] sigma/sigma_0 is NOT printed by this test — it comes from
///       `whether_the_band_projector_is_a_projector` and is reproduced here so
///       the ordering argument below can be read in one place.
/// ```
///
/// ⚠ `dev(...)` normalises each mode's station-mean profile by its own value at
/// the driven end. For the two axial modes that value is a large fraction of an
/// already-tiny transverse field (`−0.533` and `−0.997` of each mode's own
/// transverse peak), so the normalisation is stable but what it normalises is
/// `0.2 %` of the mode's energy — `√(1 − share²)` = `4.5 %` of its norm. ⚠ Not
/// `1 − share`, which is the operation two paragraphs down calls fabricated.
/// Their `dev` figures therefore say "not a bending profile" and nothing
/// quantitative. The `share` column is what the conclusion rests on.
///
/// ⛔ **Cross-sectional variation is not the answer.** Mode 0's spread is
/// `0.001` — it already IS a function of `x/L`, to a tenth of a percent. Had
/// the averaging arm been built first, it would have averaged a field that was
/// already flat.
///
/// ★★★ **What the table shows instead: modes 1 and 2 are AXIAL modes.** The
/// `share` column is the fraction of each mode's own mass-norm lying in the
/// in-plane DOFs — a real fraction, since `PodBasis` returns M-orthonormal
/// modes so `‖φ‖_M = 1`. Modes 1 and 2 read `0.999`: they are stretching
/// motions with a trace of bending, not bending modes. Modes 0 and 3 read
/// `0.020` and `0.078`, so their transverse norms are `√(1 − share²)` =
/// `99.98 %` and `99.70 %`. Mode 0 is the analytic first bending mode to
/// `1.2 %`.
///
/// ⚠ The `in-plane/peak` column beside it is an RMS over a station divided by a
/// GLOBAL transverse peak — two normalisations, so its complement is not a
/// share. An earlier version of this file reported "`98.3 %` transverse" from
/// `1 − 0.017` on that column. That number was fabricated; `share` is the
/// measurement it needed.
///
/// ⇒ **Consistent with the in-plane finding and with the rank
/// non-monotonicity**: raising the rank past 1 does not add finer bending
/// detail, it adds stretching. ⚠ Stated as consistency, not as cause — the
/// direct test is an arm using modes 0 and 3 and skipping 1–2, it is one line of
/// code, and it is not built. This file has had two mechanism hypotheses
/// refuted after being stated more confidently than this.
///
/// ⚠ And the tidy version of it — "`low r=1` is best because it is the only
/// pure-bending arm" — holds at `1.00x` only. At `0.25x` the best is `low r=2`,
/// which includes an axial mode; at `8.00x` it is `tip-z r=3`, and `low r=1`
/// (`37`) is worse there than plain `Inertial` (`32`).
///
/// ★★ **And it suggests POD is the wrong ordering for a predictor.** POD ranks
/// by energy IN THE SNAPSHOTS, and on that measure a modest axial oscillation
/// can outrank a stiffer bending mode — which is what `σ/σ₀` shows here, two
/// axial modes at ranks 1–2 above a bending mode at rank 3. If a predictor wants
/// the SOFTEST modes rather than the most energetic ones, those are different
/// orderings and nothing in the fit knows the difference.
///
/// ⚠ A hypothesis about an untried lever, not a finding. Nothing here measures
/// a frequency-ordered basis.
///
/// ★ It also sharpens how violent the in-plane sensitivity is. Mode 0 puts only
/// `2.0 %` of its mass-norm in-plane, and scaling that by `β ≈ 3.9` is the whole
/// difference between `tipmatch r=1`'s `146` iterations and `tip-z r=1`'s `10`.
///
/// ⚠ That is a restatement of two cells of the 2×2, not new evidence for the
/// struck mechanism. An earlier version called it independent support for the
/// mechanism's "stiffness half"; it is the same `146` and `10` the mechanism was
/// invented to explain, and splitting a refuted mechanism in two and reviving
/// the half that survives on its own motivating data is not a test.
///
/// ⚠ **The residual `2.5×` is still not explained, only bounded.** `tip-z r=1`
/// IS mode 0 with the in-plane zeroed, and its profile agrees with the analytic
/// curve to `1.2 %` — yet the two cost `10` and `4`. Two curves agreeing to one
/// percent are worth `2.5×`, which is the same order of sensitivity this whole
/// file keeps running into (`46.8×` on shape at matched distance, `36×` at `1 %`
/// apart in position). **The start's shape matters far below the level any
/// position metric here can resolve**, and that is the finding to carry, not the
/// individual ratios.
///
/// ▶ Two untried levers, in order of cost. **Skip the axial modes** — an arm on
/// modes 0 and 3 — which is the direct test of everything above and is one line.
/// Then **order the basis by frequency** rather than by singular value: each POD
/// mode has a time coefficient over the ring-down, so its dominant frequency
/// falls out of the fit that already ran, with no stiffness matrix. The second
/// is only worth building if the first says the ordering is what matters.
#[test]
#[ignore = "diagnostic — run explicitly"]
fn whether_a_pod_mode_is_a_function_of_the_axial_coordinate() {
    let rig = ModalRig::from_ringdown();
    // Axial stations, in rest order. Tet10 midside nodes put vertices at every
    // half-element, so this is 2·nx+1 stations for a (4,1,2) grid.
    let mut stations: Vec<f64> = rig.axial.clone();
    stations.sort_by(f64::total_cmp);
    stations.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    println!(
        "\n=== POD mode structure: {} vertices over {} axial stations, \
         {} sound modes ===",
        rig.axial.len(),
        stations.len(),
        rig.sound_rank()
    );

    for k in 0..rig.sound_rank() {
        // Scatter the mode onto full DOFs. A constrained vertex has no free DOF
        // and stays zero, which is what the clamp does anyway.
        let mut full = vec![0.0; 3 * rig.axial.len()];
        for (&i, &v) in rig.free.iter().zip(&rig.basis.modes()[k]) {
            full[i] = v;
        }
        let peak = full
            .iter()
            .skip(2)
            .step_by(3)
            .fold(0.0f64, |m, a| max_or_nan(m, a.abs()));
        assert!(
            peak > 0.0,
            "mode {k} has no transverse content at all, so every ratio below \
             would be a division by zero dressed as a measurement"
        );
        // ★★ The in-plane share of the mode's OWN mass-norm — a real fraction,
        // because `PodBasis` returns M-orthonormal modes so `‖φ‖_M = 1`.
        //
        // ⚠ The `in-plane` column below is an RMS divided by a global transverse
        // PEAK: two different normalisations, so its complement to 1 is not a
        // transverse share and an earlier version of this file reported one
        // anyway ("98.3 % transverse"). This is the quantity that claim needed,
        // and it costs nothing since the modes are already orthonormal.
        let inplane_m2: f64 = rig
            .free
            .iter()
            .enumerate()
            .filter(|(_, i)| **i % 3 != 2)
            .map(|(j, _)| rig.mass[j] * rig.basis.modes()[k][j] * rig.basis.modes()[k][j])
            .sum();
        let inplane_share = inplane_m2.max(0.0).sqrt();
        // ⚠ `inplane_m2` is the ADDITIVE (energy) share and sums to 1 with the
        // transverse one; `inplane_share` is its square root, a norm ratio,
        // whose complement to 1 is NOT the transverse ratio — that is
        // `√(1 − share²)`. Both are reported so neither has to be inferred, and
        // the bound is asserted because complementing an unbounded quantity is
        // exactly how "98.3 % transverse" got into this file.
        // ⚠ The bound that matters is on the WHOLE mode, not on the in-plane
        // part. `inplane_m2` is a subset sum, so `‖φ‖_M = 0.5` halves every share
        // and still passes a `share <= 1` test — the headline "0.999 of its
        // mass-norm is in-plane" would then be wrong by 2× with the gate green.
        // The `ΦᵀMΦ = I` check lives in a different test on a different rig
        // instance, so it does not cover this one.
        let mode_norm = m_norm(&rig.mass, &rig.basis.modes()[k]);
        assert!(
            (mode_norm - 1.0).abs() < 1e-6,
            "mode {k} has ‖φ‖_M = {mode_norm:.6}, not 1, so the in-plane figure is not \
             a share of anything"
        );

        let mut rows: Vec<(f64, f64, f64, f64)> = Vec::new();
        for &s in &stations {
            let at: Vec<usize> = (0..rig.axial.len())
                .filter(|&v| (rig.axial[v] - s).abs() < 1e-9)
                .collect();
            let zs: Vec<f64> = at.iter().map(|&v| full[3 * v + 2]).collect();
            let mean = zs.iter().sum::<f64>() / zs.len() as f64;
            let lo = zs.iter().fold(f64::INFINITY, |m, a| min_or_nan(m, *a));
            let hi = zs.iter().fold(f64::NEG_INFINITY, |m, a| max_or_nan(m, *a));
            let inplane = (at
                .iter()
                .map(|&v| full[3 * v].powi(2) + full[3 * v + 1].powi(2))
                .sum::<f64>()
                / at.len() as f64)
                .sqrt();
            rows.push((s, mean / peak, (hi - lo) / peak, inplane / peak));
        }

        // Normalise the station-mean profile at the driven end, exactly as
        // `smoothed_start` normalises a `Shape` at `s = 1`, so the deviation is
        // between two curves that agree there by construction.
        let tip_mean = rows.last().expect("stations are non-empty").1;
        // ⚠ `peak > 0.0` above does NOT guard this one. `dev` divides by the
        // station-mean `z` at the driven end, and a mode with a transverse node
        // there gives an arbitrarily amplified deviation with that assert green
        // — which matters precisely for the axial modes, whose transverse
        // content is smallest and least trustworthy.
        // Piloted, and now printed in the row above so it cannot rot: the four
        // sound modes read `1.000`, `−0.533`, `−0.997`, `−0.998` of their own
        // transverse peak, so `1e-3` sits `500×` below the smallest observed.
        // ⚠ It is a guard against a transverse NODE at the driven end, which
        // would make `dev` arbitrary. Nothing here says a future fixture cannot
        // produce one — if this fires, the fix is to report `dev` as unavailable
        // for that mode, not to lower the threshold.
        assert!(
            tip_mean.abs() > 1e-3,
            "mode {k}'s station-mean z at the driven end is {tip_mean:.2e} of its own \
             peak, so dev(...) below would be normalised by a node and would not \
             measure a shape difference"
        );
        let dev = |shape: Shape| -> f64 {
            let unit = shape.at(1.0);
            rows.iter()
                .map(|&(s, mean, _, _)| (mean / tip_mean - shape.at(s) / unit).abs())
                .fold(0.0f64, max_or_nan)
        };
        let worst_spread = rows.iter().fold(0.0f64, |m, r| max_or_nan(m, r.2));
        let worst_inplane = rows.iter().fold(0.0f64, |m, r| max_or_nan(m, r.3));
        println!(
            "\n  mode {k}: in-plane ‖·‖_M share {inplane_share:.3} (energy \
             {inplane_m2:.4}, transverse norm {:.4}), worst spread {worst_spread:.3}, \
             worst in-plane/peak {worst_inplane:.3}, tip_mean {tip_mean:.3}, \
             dev(mode-1) {:.3}, dev(tip-load) {:.3}",
            (1.0 - inplane_m2).max(0.0).sqrt(),
            dev(Shape::FirstMode),
            dev(Shape::TipLoadCurve),
        );
        println!(
            "  {:>7} {:>9} {:>9} {:>9}",
            "s", "mean z", "spread", "in-plane"
        );
        for &(s, mean, spread, inplane) in &rows {
            println!("  {s:>7.3} {mean:>9.3} {spread:>9.3} {inplane:>9.3}");
        }
    }
}
