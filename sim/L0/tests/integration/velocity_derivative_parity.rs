//! The velocity derivative `qDeriv` against MuJoCo 3.5.0's, which adds the
//! actuators' term, then the passive forces', then the bias force's
//! (`mjd_smooth_vel`, `engine_derivative.c:1792-1812`).
//!
//! The golden is `assets/golden/velocity_derivative/velocity_derivative.json`,
//! from `scripts/gen_velocity_derivative_reference.py` on the unfused oracle:
//! a chain of three damped hinges and a damped slide under a damped fixed
//! tendon and a damped spatial tendon, with velocity actuators on a hinge and
//! on both tendons, so each of the chain's entries of `qDeriv` sums an
//! actuator's term and more than one passive term; 8 drawn states under
//! implicit and under implicitfast, one step each; and an undamped slide whose
//! actuator's kv is 1e-31, whose term MuJoCo adds however small. `qDeriv` is
//! compared on D's pattern, and the step's qpos and qvel, bit for bit on the
//! golden's platform (see `matches_golden`).

use serde_json::Value;

fn golden() -> Value {
    serde_json::from_str(include_str!(
        "../assets/golden/velocity_derivative/velocity_derivative.json"
    ))
    .expect("velocity derivative golden parses")
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| x.as_f64().expect("number"))
        .collect()
}

fn usizes(v: &Value) -> Vec<usize> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| usize::try_from(x.as_u64().expect("index")).expect("fits"))
        .collect()
}

/// Bit for bit on macOS arm64, where the golden was made. The states turn
/// hinges through `sin` and `cos`, which another platform's libm may round
/// otherwise by an ulp; there each entry is within `1e-13 · max(1,
/// |MuJoCo's|)`, a NaN failing.
fn matches_golden(ours: &[f64], mj: &[f64]) -> bool {
    ours.len() == mj.len()
        && ours.iter().zip(mj).all(|(a, b)| {
            a.to_bits() == b.to_bits()
                || (!cfg!(all(target_os = "macos", target_arch = "aarch64"))
                    && (a - b).abs() <= 1e-13 * b.abs().max(1.0))
        })
}

#[test]
fn velocity_derivative_sums_as_mujoco() {
    let golden = golden();
    let mut failures = Vec::new();
    let mut compared = 0;
    for case in golden["cases"].as_array().expect("cases") {
        let integrator = case["integrator"].as_str().expect("integrator");
        let model = sim_mjcf::load_model(case["xml"].as_str().expect("xml")).expect("load");
        let (rownnz, rowadr, colind) = (
            usizes(&case["D_rownnz"]),
            usizes(&case["D_rowadr"]),
            usizes(&case["D_colind"]),
        );
        for (k, state) in case["states"]
            .as_array()
            .expect("states")
            .iter()
            .enumerate()
        {
            let mut data = model.make_data();
            data.qpos
                .as_mut_slice()
                .copy_from_slice(&floats(&state["qpos"]));
            data.qvel
                .as_mut_slice()
                .copy_from_slice(&floats(&state["qvel"]));
            data.ctrl
                .as_mut_slice()
                .copy_from_slice(&floats(&state["ctrl"]));
            data.step(&model).expect("step");
            let ours: Vec<f64> = (0..model.nv)
                .flat_map(|r| (rowadr[r]..rowadr[r] + rownnz[r]).map(move |j| (r, j)))
                .map(|(r, j)| data.qDeriv[(r, colind[j])])
                .collect();
            let mj = floats(&state["qDeriv"]);
            if !matches_golden(&ours, &mj) {
                failures.push(format!(
                    "{integrator} state {k}: qDeriv {ours:?}, MuJoCo {mj:?}"
                ));
            }
            for (what, ours, mj) in [
                ("qpos", data.qpos.as_slice(), floats(&state["qpos_after"])),
                ("qvel", data.qvel.as_slice(), floats(&state["qvel_after"])),
            ] {
                if !matches_golden(ours, &mj) {
                    failures.push(format!(
                        "{integrator} state {k}: {what} after the step {ours:?}, MuJoCo {mj:?}"
                    ));
                }
            }
            compared += 1;
        }
    }
    assert_eq!(
        compared, 17,
        "2 integrators of 8 states, and the tiny actuator"
    );
    assert!(
        failures.is_empty(),
        "{} differ:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

/// Registry `D-FLUID-DERIV` (ledger L546): `mjd_ellipsoid_fluid` scales `B` by
/// `geom_fluid[gid][0]` (`interaction_coef`), and `mjd_fluid_vel` runs whenever
/// `density != 0 || viscosity != 0` (including negative `density` / `viscosity`
/// on ellipsoid fluid geoms), matching `mj_fluid` and central finite
/// differences of `qfrc_smooth` (`Implicit`) and symmetrized `qfrc_fluid`
/// (`ImplicitFast`).
#[test]
fn ellipsoid_fluid_velocity_derivative_matches_finite_differences() {
    let xml = r#"<mujoco>
  <option integrator="implicit" density="1.2" viscosity="0.1" wind="0.4 -0.3 0.2" timestep="0.002"/>
  <worldbody>
    <body name="b" pos="0 0 1" euler="15 -20 35">
      <freejoint/>
      <geom name="g" type="ellipsoid" size="0.2 0.15 0.1" mass="1.5" fluidshape="ellipsoid"/>
    </body>
  </worldbody>
</mujoco>"#;

    let qvel0 = [0.8, -0.5, 0.4, 1.1, -0.7, 0.9];
    let eps = 1e-7;

    for (label, coef, density, viscosity) in [
        ("coef_0.5", 0.5, 1.2, 0.1),
        ("coef_2.0", 2.0, 1.2, 0.1),
        ("neg_both", 1.0, -1.2, -0.1),
        ("neg_density_only", 1.0, -1.2, 0.0),
        ("neg_viscosity_only", 1.0, 0.0, -0.1),
    ] {
        // 1. Implicit: qDeriv == ∂(qfrc_passive + qfrc_actuator - qfrc_bias)/∂qvel
        let mut model = sim_mjcf::load_model(xml).expect("load");
        model.geom_fluid[0][0] = coef;
        model.density = density;
        model.viscosity = viscosity;

        let mut nominal = model.make_data();
        nominal.qvel.as_mut_slice().copy_from_slice(&qvel0);
        nominal.forward(&model).expect("forward");
        let max_fluid = nominal
            .qfrc_fluid
            .iter()
            .fold(0.0_f64, |acc, &v| acc.max(v.abs()));
        assert!(
            max_fluid > 1e-3,
            "{label}: expected nonzero qfrc_fluid, got {max_fluid}"
        );

        let mut stepped = model.make_data();
        stepped.qvel.as_mut_slice().copy_from_slice(&qvel0);
        stepped.step(&model).expect("step implicit");

        let mut fd_smooth = [[0.0_f64; 6]; 6];
        let mut fd_fluid = [[0.0_f64; 6]; 6];
        for col in 0..6 {
            let mut dp = model.make_data();
            let mut dm = model.make_data();
            dp.qvel.as_mut_slice().copy_from_slice(&qvel0);
            dm.qvel.as_mut_slice().copy_from_slice(&qvel0);
            dp.qvel[col] += eps;
            dm.qvel[col] -= eps;
            dp.forward(&model).expect("forward +eps");
            dm.forward(&model).expect("forward -eps");
            for row in 0..6 {
                let fp = dp.qfrc_passive[row] + dp.qfrc_actuator[row] - dp.qfrc_bias[row];
                let fm = dm.qfrc_passive[row] + dm.qfrc_actuator[row] - dm.qfrc_bias[row];
                fd_smooth[row][col] = (fp - fm) / (2.0 * eps);
                fd_fluid[row][col] = (dp.qfrc_fluid[row] - dm.qfrc_fluid[row]) / (2.0 * eps);
            }
        }

        for (r, smooth_row) in fd_smooth.iter().enumerate() {
            for (c, &want) in smooth_row.iter().enumerate() {
                let got = stepped.qDeriv[(r, c)];
                assert!(
                    got.is_finite() && (got - want).abs() <= 1e-7,
                    "{label} Implicit qDeriv[({r}, {c})] = {got}, FD = {want} (diff {})",
                    (got - want).abs()
                );
            }
        }

        // 2. ImplicitFast: no Coriolis term and symmetrized fluid B -> 0.5 * (FD_fluid + FD_fluid^T).
        model.integrator = sim_core::Integrator::ImplicitFast;
        let mut fast = model.make_data();
        fast.qvel.as_mut_slice().copy_from_slice(&qvel0);
        fast.step(&model).expect("step implicitfast");
        for (r, row_r) in fd_fluid.iter().enumerate() {
            for (c, (&rc, row_c)) in row_r.iter().zip(&fd_fluid).enumerate() {
                let got = fast.qDeriv[(r, c)];
                let want = 0.5 * (rc + row_c[r]);
                assert!(
                    got.is_finite() && (got - want).abs() <= 1e-7,
                    "{label} ImplicitFast qDeriv[({r}, {c})] = {got}, sym FD = {want} (diff {})",
                    (got - want).abs()
                );
            }
        }
    }
}
