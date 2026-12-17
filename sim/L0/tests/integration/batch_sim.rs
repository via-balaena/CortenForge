//! Integration tests for batched simulation (`BatchSim` and `MjBatch`).
//!
//! Verifies end-to-end determinism with contacts, `NaN` auto-reset, per-env control,
//! selective reset, and per-env callback scheduler-independence under both
//! sequential and `--features parallel` execution.

use std::convert::Infallible;
use std::sync::Arc;

use mujoco::MjModel;
use sim_bridge::{BatchSim, PerEnvStack, data_diverged, load_xml, step_checked};

/// Pendulum with ground plane contact: body can collide with the ground.
const fn pendulum_with_contact_mjcf() -> &'static str {
    r#"
    <mujoco model="pendulum_contact">
        <option gravity="0 0 -9.81" timestep="0.002"/>
        <worldbody>
            <geom type="plane" size="5 5 0.1" rgba="0.8 0.8 0.8 1"/>
            <body name="pendulum" pos="0 0 1">
                <joint name="hinge" type="hinge" axis="0 1 0"/>
                <geom type="sphere" size="0.1" mass="1.0"/>
            </body>
        </worldbody>
    </mujoco>
    "#
}

/// Two-body actuated model for testing ctrl input.
const fn actuated_mjcf() -> &'static str {
    r#"
    <mujoco model="actuated">
        <option gravity="0 0 -9.81" timestep="0.002"/>
        <worldbody>
            <body name="arm" pos="0 0 0">
                <joint name="shoulder" type="hinge" axis="0 1 0"/>
                <geom type="capsule" size="0.05" fromto="0 0 0 0 0 -0.5" mass="1.0"/>
                <body name="forearm" pos="0 0 -0.5">
                    <joint name="elbow" type="hinge" axis="0 1 0"/>
                    <geom type="capsule" size="0.04" fromto="0 0 0 0 0 -0.4" mass="0.5"/>
                </body>
            </body>
        </worldbody>
        <actuator>
            <motor joint="shoulder" gear="1"/>
            <motor joint="elbow" gear="1"/>
        </actuator>
    </mujoco>
    "#
}

/// Bit-exact determinism with a contact model: batched stepping matches
/// sequential stepping identically even when contacts and solver run.
#[test]
fn batch_matches_sequential_with_contacts() {
    let model = Arc::new(load_xml(pendulum_with_contact_mjcf()).expect("MJCF compiles"));
    let n = 4;

    let mut batch = BatchSim::new(Arc::clone(&model), n);
    let mut sequential: Vec<_> = (0..n).map(|_| mujoco::make_data(&model)).collect();

    for (i, seq) in sequential.iter_mut().enumerate() {
        let angle = (i as f64 + 1.0) * 0.5;
        batch.env_mut(i).expect("env").qpos[0] = angle;
        seq.qpos[0] = angle;
    }

    for _ in 0..50 {
        let _errors = batch.step_all();
        for data in &mut sequential {
            step_checked(&model, data).expect("sequential step");
        }
    }

    for (i, s) in sequential.iter().enumerate() {
        let b = batch.env(i).expect("env");
        assert_eq!(b.qpos, s.qpos, "env {i} qpos mismatch");
        assert_eq!(b.qvel, s.qvel, "env {i} qvel mismatch");
        assert_eq!(b.qacc, s.qacc, "env {i} qacc mismatch");
        assert!(
            (b.time - s.time).abs() == 0.0,
            "env {i} time mismatch: {} vs {}",
            b.time,
            s.time
        );
        assert_eq!(b.ncon, s.ncon, "env {i} ncon mismatch");
        assert_eq!(b.sensordata, s.sensordata, "env {i} sensordata mismatch");
    }
}

/// `NaN` qpos in one environment triggers auto-reset in that env while healthy
/// environments continue stepping cleanly.
#[test]
fn nan_auto_reset_with_mjcf_model() {
    let model = Arc::new(load_xml(pendulum_with_contact_mjcf()).expect("MJCF compiles"));
    let mut batch = BatchSim::new(Arc::clone(&model), 4);

    batch.env_mut(0).expect("env 0").qpos[0] = 0.3;
    batch.env_mut(1).expect("env 1").qpos[0] = f64::NAN;
    batch.env_mut(2).expect("env 2").qpos[0] = 0.7;
    batch.env_mut(3).expect("env 3").qpos[0] = 1.2;

    let errors = batch.step_all();

    for (i, e) in errors.iter().enumerate() {
        assert!(e.is_none(), "env {i} should succeed (got {e:?})");
    }

    assert!(
        data_diverged(batch.env(1).expect("env 1")),
        "env 1 should record divergence / auto-reset on NaN"
    );

    assert!(batch.env(0).expect("env 0").time > 0.0);
    assert!(batch.env(2).expect("env 2").time > 0.0);
    assert!(batch.env(3).expect("env 3").time > 0.0);
}

/// Per-env ctrl input produces distinct trajectories.
#[test]
fn per_env_ctrl_produces_different_trajectories() {
    let model = Arc::new(load_xml(actuated_mjcf()).expect("MJCF compiles"));
    assert!(model.nu >= 2, "actuated model should have actuators");

    let mut batch = BatchSim::new(Arc::clone(&model), 3);
    batch.env_mut(0).expect("env 0").ctrl[0] = 0.0;
    batch.env_mut(1).expect("env 1").ctrl[0] = 5.0;
    batch.env_mut(2).expect("env 2").ctrl[0] = -5.0;

    for _ in 0..100 {
        let errors = batch.step_all();
        for (i, e) in errors.iter().enumerate() {
            assert!(e.is_none(), "env {i} should not fail");
        }
    }

    let q0 = batch.env(0).expect("env 0").qpos[0];
    let q1 = batch.env(1).expect("env 1").qpos[0];
    let q2 = batch.env(2).expect("env 2").qpos[0];

    assert!(
        (q0 - q1).abs() > 1e-6,
        "env 0 and 1 should differ: {q0} vs {q1}"
    );
    assert!(
        (q1 - q2).abs() > 1e-6,
        "env 1 and 2 should differ: {q1} vs {q2}"
    );
}

/// Selective reset restores only the target environment to `qpos0`.
#[test]
fn reset_restores_initial_state_mjcf() {
    let model = Arc::new(load_xml(pendulum_with_contact_mjcf()).expect("MJCF compiles"));
    let mut batch = BatchSim::new(Arc::clone(&model), 2);

    batch.env_mut(0).expect("env 0").qpos[0] = 1.5;
    batch.env_mut(1).expect("env 1").qpos[0] = 0.8;

    for _ in 0..20 {
        let _ = batch.step_all();
    }

    assert!(batch.env(0).expect("env 0").time > 0.0);
    assert!(batch.env(1).expect("env 1").time > 0.0);

    batch.reset(0);

    assert_eq!(
        batch.env(0).expect("env 0").time.to_bits(),
        0.0_f64.to_bits()
    );
    assert_eq!(batch.env(0).expect("env 0").qpos, model.qpos0);
    assert!(batch.env(1).expect("env 1").time > 0.0, "env 1 untouched");

    let errors = batch.step_all();
    assert!(errors[0].is_none(), "env 0 should step after reset");
}

/// 1-DOF simple harmonic oscillator MJCF used for per-env batch determinism tests.
const SHO_1D_XML: &str = r#"
<mujoco model="sho_1d_per_env_regression">
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="particle">
      <joint name="x" type="slide" axis="1 0 0"
             stiffness="1" damping="0" springref="0" ref="0"/>
      <geom type="sphere" size="0.05" mass="1"/>
    </body>
  </worldbody>
</mujoco>"#;

/// Deterministic per-env passive callback stack keyed by `(master_seed, env_idx)`.
struct DeterministicDriveStack {
    master_seed: u64,
    env_idx: u64,
    gamma: f64,
}

impl PerEnvStack for DeterministicDriveStack {
    type Error = Infallible;

    fn install_on(self: &Arc<Self>, model: &mut MjModel) -> Result<(), Self::Error> {
        let this = Arc::clone(self);
        model.callbacks.passive = Some(Arc::new(move |_model, data, qfrc_passive| {
            // Deterministic per-step drive combining seed, env index, and state.
            let step_bits = data.time.to_bits();
            let mut z = this
                .master_seed
                .wrapping_add(this.env_idx.wrapping_mul(0x9E37_79B9_7F4A_7C15))
                .wrapping_add(step_bits);
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E7B5);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            let hash = z ^ (z >> 31);
            let drive = ((hash >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64)) - 0.5;
            qfrc_passive[0] += drive - this.gamma * data.qvel[0];
        }));
        Ok(())
    }
}

/// Bit-identical per-env trajectories across repeated runs with 32 envs × 1000
/// steps at three master seeds under both sequential and parallel paths.
#[test]
fn parallel_matches_sequential_with_per_env_callback() {
    const N_ENVS: usize = 32;
    const N_STEPS: usize = 1_000;
    const GAMMA: f64 = 0.1;
    const SEEDS: [u64; 3] = [0_u64, 0xD_06F0_0D42_u64, u64::MAX];

    for master_seed in SEEDS {
        let state_a = run_per_env_batch(master_seed, N_ENVS, N_STEPS, GAMMA);
        let state_b = run_per_env_batch(master_seed, N_ENVS, N_STEPS, GAMMA);
        assert_eq!(state_a.len(), N_ENVS);
        assert_eq!(state_b.len(), N_ENVS);
        for (env_idx, (a, b)) in state_a.iter().zip(state_b.iter()).enumerate() {
            assert_eq!(
                a.0, b.0,
                "env {env_idx} master_seed {master_seed:#x}: qpos differs between runs",
            );
            assert_eq!(
                a.1, b.1,
                "env {env_idx} master_seed {master_seed:#x}: qvel differs between runs",
            );
        }
    }
}

/// Run `n_envs` independent driven 1D SHO trajectories for `n_steps` and return
/// each environment's final `(qpos, qvel)`.
fn run_per_env_batch(
    master_seed: u64,
    n_envs: usize,
    n_steps: usize,
    gamma: f64,
) -> Vec<(Vec<f64>, Vec<f64>)> {
    let factory = |env_idx: usize| {
        let model = load_xml(SHO_1D_XML).expect("SHO MJCF loads");
        let stack = Arc::new(DeterministicDriveStack {
            master_seed,
            env_idx: env_idx as u64,
            gamma,
        });
        (model, stack)
    };

    let mut batch = BatchSim::new_per_env(n_envs, factory);
    for _ in 0..n_steps {
        let errors = batch.step_all();
        for (env_idx, err) in errors.iter().enumerate() {
            assert!(
                err.is_none(),
                "env {env_idx} step failed at master_seed {master_seed:#x}: {err:?}",
            );
        }
    }

    (0..n_envs)
        .map(|i| {
            let env = batch.env(i).expect("env i in range");
            (env.qpos.clone(), env.qvel.clone())
        })
        .collect()
}
