//! Forward-dynamics conformance against MuJoCo (golden-value oracle).
//!
//! sim-core is a port of MuJoCo; this harness certifies that its forward
//! dynamics actually match MuJoCo's across a matrix of joint types × topologies.
//! For each MJCF fixture and `(qpos, qvel)` sample, MuJoCo's outputs are frozen
//! as checked-in golden JSON (see `conformance/gen_golden.py`); this test loads
//! the SAME MJCF through `mjcf::load_model`, runs sim-core's forward, and asserts
//! agreement.
//!
//! The golden values are MuJoCo's, not sim-core's, so they change only when a
//! fixture/sample or MuJoCo's version changes — never when sim-core changes. A
//! real divergence therefore cannot be "re-blessed" away. A nightly drift guard
//! regenerates against the latest MuJoCo to catch upstream behavior changes.
//!
//! Compared quantities are convention-independent: world poses (`xpos`, `xmat`)
//! and generalized quantities (`qM`, `qfrc_bias`, `qacc`). `cvel` is not
//! compared here; sim-conformance-tests' `com_frame_parity` compares it with
//! MuJoCo's.
#![allow(clippy::expect_used)] // test harness: expect() gives a clear panic site

use serde::Deserialize;

#[derive(Deserialize)]
struct Golden {
    fixture: String,
    nq: usize,
    nv: usize,
    nbody: usize,
    samples: Vec<Sample>,
}

#[derive(Deserialize)]
struct Sample {
    qpos: Vec<f64>,
    qvel: Vec<f64>,
    xpos: Vec<[f64; 3]>,
    xmat: Vec<[f64; 9]>,
    #[serde(rename = "qM")]
    qm: Vec<Vec<f64>>,
    qfrc_bias: Vec<f64>,
    qacc: Vec<f64>,
}

/// Per-quantity absolute tolerances. Poses and the mass matrix are exact
/// rigid-body algebra and match to round-off; `qacc` carries the `M⁻¹` solve so
/// it gets a slightly looser bound. These are the MACHINE-EXACT bounds enforced
/// for every fixture/quantity except the documented [`known_coriolis_divergence`].
const TOL_POSE: f64 = 1e-9;
const TOL_QM: f64 = 1e-9;
const TOL_BIAS: f64 = 1e-9;
const TOL_QACC: f64 = 1e-7;

/// Per-fixture `(qfrc_bias_tol, qacc_tol)` overrides for documented, regression-
/// guarded divergences from MuJoCo on the velocity-coupling (Coriolis) generalized
/// force. Pose and `qM` stay machine-exact for every fixture; only the listed ones
/// loosen `qfrc_bias`/`qacc`. Mirrors the transition harness's `known_limit`.
///
/// CLOSED — `two_link_hinge` and `three_link_spatial`, the two divergences this
/// list held; how each was fixed is in the git history.
///
/// No open divergences remain — every fixture/quantity is held to the machine-exact
/// bounds above.
const fn known_coriolis_divergence(_fixture: &str) -> Option<(f64, f64)> {
    None
}

/// One fixture: the MJCF source and its golden JSON, both checked in.
struct Fixture {
    xml: &'static str,
    golden: &'static str,
}

fn fixtures() -> Vec<Fixture> {
    vec![
        Fixture {
            xml: include_str!("conformance/fixtures/single_hinge.xml"),
            golden: include_str!("conformance/golden/single_hinge.json"),
        },
        Fixture {
            xml: include_str!("conformance/fixtures/two_link_hinge.xml"),
            golden: include_str!("conformance/golden/two_link_hinge.json"),
        },
        Fixture {
            xml: include_str!("conformance/fixtures/three_link_spatial.xml"),
            golden: include_str!("conformance/golden/three_link_spatial.json"),
        },
    ]
}

/// Accumulate a mismatch report rather than panicking on the first failure, so a
/// single run surfaces every divergence (like the transition harness).
fn check_close(
    failures: &mut Vec<String>,
    fixture: &str,
    sample: usize,
    what: &str,
    got: f64,
    want: f64,
    tol: f64,
) {
    // `<=` fails a NaN, which `>` would let through.
    let close = (got - want).abs() <= tol;
    if !close {
        failures.push(format!(
            "{fixture}[s{sample}] {what}: got {got:+.9e} want {want:+.9e} (Δ {:+.2e}, tol {tol:.0e})",
            got - want
        ));
    }
}

#[test]
fn forward_matches_mujoco_golden() {
    let mut failures = Vec::new();

    for fx in fixtures() {
        let g: Golden = serde_json::from_str(fx.golden).expect("parse golden json");
        let model = sim_mjcf::load_model(fx.xml).expect("load model from mjcf");

        // Model-layout parity first: a dof/qpos ordering mismatch would make
        // every downstream comparison meaningless, so certify it up front.
        assert_eq!(model.nq, g.nq, "{}: nq", g.fixture);
        assert_eq!(model.nv, g.nv, "{}: nv", g.fixture);
        assert_eq!(model.nbody, g.nbody, "{}: nbody", g.fixture);
        // A golden with no samples would pass vacuously (zero comparisons).
        assert!(
            !g.samples.is_empty(),
            "{}: golden has no samples",
            g.fixture
        );

        // Pose and mass matrix are always machine-exact; the Coriolis generalized
        // force gets a documented per-fixture ratchet (see known_coriolis_divergence).
        let (tol_bias, tol_qacc) =
            known_coriolis_divergence(&g.fixture).unwrap_or((TOL_BIAS, TOL_QACC));

        for (si, sample) in g.samples.iter().enumerate() {
            let mut data = model.make_data();
            data.qpos.as_mut_slice().copy_from_slice(&sample.qpos);
            data.qvel.as_mut_slice().copy_from_slice(&sample.qvel);
            data.forward(&model).expect("forward");

            for b in 0..model.nbody {
                let xp = data.xpos[b];
                for (k, axis) in ["x", "y", "z"].iter().enumerate() {
                    check_close(
                        &mut failures,
                        &g.fixture,
                        si,
                        &format!("xpos[{b}].{axis}"),
                        xp[k],
                        sample.xpos[b][k],
                        TOL_POSE,
                    );
                }
                // Compare rotation MATRICES (row-major) — avoids the quaternion
                // double-cover (q and −q are the same rotation).
                let rot = data.xquat[b].to_rotation_matrix();
                let m = rot.matrix();
                for row in 0..3 {
                    for col in 0..3 {
                        check_close(
                            &mut failures,
                            &g.fixture,
                            si,
                            &format!("xmat[{b}][{row}{col}]"),
                            m[(row, col)],
                            sample.xmat[b][row * 3 + col],
                            TOL_POSE,
                        );
                    }
                }
            }

            for i in 0..g.nv {
                for j in 0..g.nv {
                    check_close(
                        &mut failures,
                        &g.fixture,
                        si,
                        &format!("qM[{i}][{j}]"),
                        data.qM[(i, j)],
                        sample.qm[i][j],
                        TOL_QM,
                    );
                }
                check_close(
                    &mut failures,
                    &g.fixture,
                    si,
                    &format!("qfrc_bias[{i}]"),
                    data.qfrc_bias[i],
                    sample.qfrc_bias[i],
                    tol_bias,
                );
                check_close(
                    &mut failures,
                    &g.fixture,
                    si,
                    &format!("qacc[{i}]"),
                    data.qacc[i],
                    sample.qacc[i],
                    tol_qacc,
                );
            }
        }
    }

    assert!(
        failures.is_empty(),
        "sim-core forward diverged from MuJoCo golden ({} mismatches):\n  {}",
        failures.len(),
        failures.join("\n  ")
    );
}

/// `cortenforge-sim-mjcf`'s dev-dependency `serde_json` parses golden JSON
/// floats to the exact `f64` Python wrote (`features = ["float_roundtrip"]`,
/// ledger L272), matching `str::parse::<f64>` bit for bit even when `sim-mjcf`
/// is tested without `sim-conformance-tests` in the build graph.
#[test]
fn golden_json_parses_each_float_to_exact_bits() {
    let mut checked = 0usize;
    for fx in fixtures() {
        for raw in fx
            .golden
            .split(|c: char| !(c.is_ascii_alphanumeric() || matches!(c, '.' | '+' | '-')))
            .filter(|t| t.contains('.') && (t.as_bytes()[0].is_ascii_digit() || t.starts_with('-')))
        {
            if let Ok(want) = raw.parse::<f64>()
                && let Ok(got) = serde_json::from_str::<f64>(raw)
            {
                assert_eq!(
                    got.to_bits(),
                    want.to_bits(),
                    "JSON float {raw:?}: serde_json {got:e} ({:016x}) vs parse {want:e} ({:016x})",
                    got.to_bits(),
                    want.to_bits()
                );
                checked += 1;
            }
        }
    }
    assert!(checked > 100, "checked {checked} floats");
}
