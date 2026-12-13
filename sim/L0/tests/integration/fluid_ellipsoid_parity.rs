//! Ellipsoid and inertia-box fluid forces and velocity derivatives against
//! MuJoCo 3.5.0 (`mj_inertiaBoxFluidModel`, `mj_ellipsoidFluidModel`,
//! `mj_addedMassForces`, `mj_viscousForces`, `engine_passive.c:732-991`;
//! `mjd_ellipsoidFluid`, `mjd_inertiaBoxFluid`,
//! `engine_derivative.c:711-742, 1184-1686`; ledgers L424, L447).
//!
//! The golden is `assets/golden/fluid/ellipsoid.json`, written by
//! `scripts/gen_fluid_ellipsoid_reference.py` on the unfused MuJoCo 3.5.0
//! oracle. On macOS arm64, where the golden was generated, every recorded
//! value (`geom_fluid`, `qfrc_fluid`, `qacc`, `qDeriv`, `qpos`, `qvel`) is
//! compared bit for bit through 300 steps; on other platforms each value is
//! checked within [`TOL`] relative to `max(1, |theirs|)` so any `NaN` fails.

use serde_json::Value;
use sim_core::Integrator;
use sim_mjcf::load_model;

const BITWISE: bool = cfg!(all(target_os = "macos", target_arch = "aarch64"));
const TOL: f64 = 1e-11;

fn golden() -> Value {
    serde_json::from_str(include_str!("../assets/golden/fluid/ellipsoid.json"))
        .expect("fluid ellipsoid golden parses")
}

fn double(v: &Value) -> f64 {
    f64::from_bits(u64::from_str_radix(v.as_str().expect("hex"), 16).expect("hex bits"))
}

fn doubles(v: &Value) -> Vec<f64> {
    v.as_array().expect("array").iter().map(double).collect()
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| x.as_f64().expect("number"))
        .collect()
}

fn indices(v: &Value) -> Vec<usize> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| usize::try_from(x.as_u64().expect("index")).expect("index"))
        .collect()
}

fn assert_same_slice(what: &str, ours: &[f64], theirs: &[f64]) {
    assert_eq!(ours.len(), theirs.len(), "{what}: length");
    for (i, (&a, &b)) in ours.iter().zip(theirs).enumerate() {
        let ok = if BITWISE {
            a.to_bits() == b.to_bits() && !a.is_nan()
        } else {
            a.is_finite() && b.is_finite() && (a - b).abs() <= TOL * b.abs().max(1.0)
        };
        assert!(
            ok,
            "{what}[{i}]: ours {a:e} ({:016x}), MuJoCo {b:e} ({:016x})",
            a.to_bits(),
            b.to_bits()
        );
    }
}

/// Every golden fluid scene — a free box with `fluidshape="ellipsoid"` under
/// density, viscosity and wind (L424, Euler and `implicitfast`, unturned and
/// turned with custom `fluidcoef`), and a free body with an off-centre fluid
/// capsule beside an inertia-box sphere (L447, from rest under Euler and
/// moving under `implicitfast`) — matches MuJoCo 3.5.0 through 300 steps.
#[test]
fn fluid_ellipsoid_and_inertia_box_trajectories_match_mujoco() {
    let g = golden();
    let cases = g["cases"].as_array().expect("cases");
    assert_eq!(cases.len(), 7, "golden fluid cases");

    for case in cases {
        let name = case["name"].as_str().expect("name");
        let model = load_model(case["xml"].as_str().expect("xml")).expect("load");
        let mj_geom_fluid = case["geom_fluid"].as_array().expect("geom_fluid");
        assert_eq!(model.geom_fluid.len(), mj_geom_fluid.len(), "{name}: ngeom");
        for (g_idx, (ours_gf, mj_gf)) in model.geom_fluid.iter().zip(mj_geom_fluid).enumerate() {
            assert_same_slice(
                &format!("{name} geom_fluid[{g_idx}]"),
                ours_gf,
                &doubles(mj_gf),
            );
        }

        let qvel0 = floats(&case["qvel0"]);
        let mut d0 = model.make_data();
        d0.qvel.as_mut_slice().copy_from_slice(&qvel0);
        d0.forward(&model).expect("initial forward");
        assert_same_slice(
            &format!("{name} t0 qfrc_fluid"),
            d0.qfrc_fluid.as_slice(),
            &doubles(&case["t0_qfrc_fluid"]),
        );
        assert_same_slice(
            &format!("{name} t0 qacc"),
            d0.qacc.as_slice(),
            &doubles(&case["t0_qacc"]),
        );

        let rownnz = indices(&case["D_rownnz"]);
        let rowadr = indices(&case["D_rowadr"]);
        let colind = indices(&case["D_colind"]);

        let mut data = model.make_data();
        data.qvel.as_mut_slice().copy_from_slice(&qvel0);
        let checkpoints = case["steps"].as_array().expect("steps");
        let mut next = 0;
        let last_step = usize::try_from(
            checkpoints.last().expect("checkpoints")["step"]
                .as_u64()
                .expect("step"),
        )
        .expect("step");

        for step in 1..=last_step {
            data.step(&model).expect("step");
            if next < checkpoints.len() && checkpoints[next]["step"].as_u64() == Some(step as u64) {
                let cp = &checkpoints[next];
                next += 1;
                let at = format!("{name} step {step}");
                if model.integrator != Integrator::Euler {
                    let qderiv: Vec<f64> = (0..model.nv)
                        .flat_map(|r| (rowadr[r]..rowadr[r] + rownnz[r]).map(move |j| (r, j)))
                        .map(|(r, j)| data.qDeriv[(r, colind[j])])
                        .collect();
                    assert_same_slice(&format!("{at} qDeriv"), &qderiv, &doubles(&cp["qDeriv"]));
                }
                assert_same_slice(
                    &format!("{at} qpos"),
                    data.qpos.as_slice(),
                    &doubles(&cp["qpos"]),
                );
                assert_same_slice(
                    &format!("{at} qvel"),
                    data.qvel.as_slice(),
                    &doubles(&cp["qvel"]),
                );

                let mut df = model.make_data();
                df.qpos.copy_from(&data.qpos);
                df.qvel.copy_from(&data.qvel);
                df.forward(&model).expect("checkpoint forward");
                assert_same_slice(
                    &format!("{at} qfrc_fluid"),
                    df.qfrc_fluid.as_slice(),
                    &doubles(&cp["qfrc_fluid"]),
                );
            }
        }
        assert_eq!(next, checkpoints.len(), "{name}: all checkpoints visited");
    }
}
