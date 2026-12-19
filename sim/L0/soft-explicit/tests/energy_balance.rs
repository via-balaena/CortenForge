//! The energy balance's gate, `gates::energy_balance_from`: undamped, on
//! impact, and from a restarted state.
//!
//! The central difference's works and kinetic energy are at the half step,
//! `t_{n+½}`, where the displacements, and so `U`, are at `t_{n+1}`. Read
//! there, `U` is `½ Δt |dU/dt|` off, an error of first order in the step
//! that a step load or an impact makes large. The gate reads
//! `Monitors::half_step_internal_energy` instead: `U(u_n) − ½ Δt f_n · v`,
//! which on a linear body is `½ u_nᵀ K u_{n+1}`, the energy the scheme
//! conserves.

#![allow(clippy::unwrap_used, clippy::cast_precision_loss, clippy::float_cmp)]

use sim_soft_explicit::ExplicitModel;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::{Executor, Monitors};
use sim_soft_explicit::fixtures::conformance::{self, SILICONE};
use sim_soft_explicit::stepping::{Sample, Stepper, StepperConfig, gates};

/// A 0.5 m column of the silicone in 16 layers, held at its foot, moving
/// only along its axis, under its weight.
fn column() -> ExplicitModel {
    let layers = 16;
    let (positions, elements) = conformance::block((1, 1, layers), 0.5 / layers as f64);
    let held = positions.iter().map(|p| p[2] == 0.0).collect();
    let nodes = positions.len();
    let count = elements.len();
    ExplicitModel::new(positions, elements, vec![SILICONE; count], held)
        .unwrap()
        .with_constraints(vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]; nodes])
        .unwrap()
        .with_gravity([0.0, 0.0, -9.81])
        .unwrap()
}

/// The samples with `U` read at the step's end, as the gate once read it.
fn at_the_steps_end(samples: &[Sample]) -> Vec<Sample> {
    samples
        .iter()
        .map(|s| Sample {
            monitors: Monitors {
                half_step_internal_energy: s.monitors.internal_energy,
                ..s.monitors
            },
            ..*s
        })
        .collect()
}

#[test]
fn an_undamped_column_loaded_by_its_weight_balances_at_the_half_step() {
    // Its weight applied at once, from rest: it rings, with nothing to damp it.
    let model = column();
    let executor = cpu::f64::CpuExecutor::new(&model, &conformance::nowhere()).unwrap();
    let mut stepper = Stepper::new(executor, StepperConfig::new(0.0), 0.0);
    stepper.run_until(0.1).unwrap();
    let samples = stepper.samples();
    let balance = gates::energy_balance(samples).unwrap();
    let at_end = gates::energy_balance(&at_the_steps_end(samples)).unwrap();
    println!("undamped column: {balance:.2e} at the half step, {at_end:.2e} at the step's end");
    assert!(balance < 1e-4, "the balance is off by {balance:e}");
    assert!(
        at_end > 1e-2,
        "read at the step's end, U is a first-order error away: {at_end:e}"
    );
}

#[test]
fn an_impact_balances_from_its_start() {
    // A free block of 3 × 3 × 2 cubes of 10 mm, 0.2 mm above a floor and
    // falling onto it at 0.198 m/s, undamped: its kinetic energy is where the
    // run starts, and the contact takes some of it.
    for friction in [0.0, 0.5] {
        let model = conformance::block_model((3, 3, 2), |_| SILICONE, |_| false).unwrap();
        let floor = conformance::floor(
            ([-0.01, -0.01, -0.005], [0.04, 0.04, 0.005], 0.001),
            1.0,
            vec![conformance::IDENTITY],
            friction,
        );
        let mut executor = cpu::f64::CpuExecutor::new(&model, &floor).unwrap();
        let nodes = model.node_masses().len();
        executor.set_state(
            0.0,
            &vec![[0.0, 0.0, 2e-4]; nodes],
            &vec![[0.0, 0.0, -0.198]; nodes],
            None,
        );
        let start = executor.monitors();
        assert_eq!(
            start.half_step_internal_energy, start.internal_energy,
            "before a step, the half-step energy is U"
        );
        let mut stepper = Stepper::new(executor, StepperConfig::new(0.0), 0.0);
        stepper.run_until(0.03).unwrap();
        let samples = stepper.samples();
        let last = samples.last().unwrap().monitors;
        assert!(
            last.contact_work < 0.0,
            "the floor must take energy from the block"
        );
        let balance = gates::energy_balance_from(&start, samples).unwrap();
        let at_end = gates::energy_balance_from(&start, &at_the_steps_end(samples)).unwrap();
        let from_zero = gates::energy_balance(samples).unwrap();
        println!(
            "impact, friction {friction}: {balance:.2e} from its start; {at_end:.2e} with U at the step's end; \
             {from_zero:.2e} counted from no energy"
        );
        assert!(balance < 1e-3, "the balance is off by {balance:e}");
        assert!(
            at_end > 1e-2,
            "at the step's end, an impact's U is far off: {at_end:e}"
        );
        assert!(
            from_zero > 1.0,
            "counted from no energy, the block's own kinetic energy is missing: {from_zero:e}"
        );
    }
}

#[test]
fn a_run_restarted_from_a_settled_state_balances_from_its_start() {
    // Settle the column, then start a fresh executor from it at rest with its
    // sag doubled, and let it ring, undamped: the restart's internal energy
    // is all there at its first read.
    let model = column();
    let settle = cpu::f64::CpuExecutor::new(&model, &conformance::nowhere()).unwrap();
    let wave_speed = ((SILICONE.lambda + 2.0 * SILICONE.mu) / SILICONE.density).sqrt();
    let damping = std::f64::consts::PI * wave_speed / 0.5;
    let mut settling = Stepper::new(settle, StepperConfig::new(damping), 0.0);
    settling.run_until(0.4).unwrap();
    let settled = settling.executor_mut().snapshot();

    let mut executor = cpu::f64::CpuExecutor::new(&model, &conformance::nowhere()).unwrap();
    let doubled: Vec<[f64; 3]> = settled
        .displacements
        .iter()
        .map(|u| u.map(|x| 2.0 * x))
        .collect();
    let rest = vec![[0.0; 3]; doubled.len()];
    executor.set_state(0.4, &doubled, &rest, None);
    let start = executor.monitors();
    assert!(start.internal_energy > 0.0 && start.kinetic_energy == 0.0);
    let mut stepper = Stepper::new(executor, StepperConfig::new(0.0), 0.4);
    stepper.run_until(0.45).unwrap();
    let samples = stepper.samples();
    let balance = gates::energy_balance_from(&start, samples).unwrap();
    let from_zero = gates::energy_balance(samples).unwrap();
    println!("restarted column: {balance:.2e} from its start, {from_zero:.2e} from no energy");
    assert!(balance < 1e-4, "the balance is off by {balance:e}");
    assert!(
        from_zero > 0.5,
        "counted from no energy, the restart's own energy is missing: {from_zero:e}"
    );
}

#[test]
fn after_set_state_the_half_step_energy_is_the_states_own() {
    // A moving column, set to its own state: there is no last step to go back
    // half of, so the half-step energy is `U`, bit for bit.
    let model = column();
    let executor = cpu::f64::CpuExecutor::new(&model, &conformance::nowhere()).unwrap();
    let mut stepper = Stepper::new(executor, StepperConfig::new(0.0), 0.0);
    stepper.run_until(0.01).unwrap();
    let moving = stepper.samples().last().unwrap().monitors;
    assert!(
        moving.half_step_internal_energy.is_finite() && moving.internal_energy.is_finite(),
        "half-step and internal energies must be finite: {}, {}",
        moving.half_step_internal_energy,
        moving.internal_energy
    );
    assert_ne!(
        moving.half_step_internal_energy, moving.internal_energy,
        "after a step of a moving body, the two differ"
    );
    let executor = stepper.executor_mut();
    let state = executor.snapshot();
    assert!(
        state.velocities.iter().flatten().all(|c| c.is_finite()),
        "velocities must be finite"
    );
    assert!(
        state.velocities.iter().any(|v| v[2] != 0.0),
        "expected nonzero vertical velocity"
    );
    executor.set_state(0.01, &state.displacements, &state.velocities, None);
    let set = executor.monitors();
    assert_eq!(
        set.half_step_internal_energy.to_bits(),
        set.internal_energy.to_bits()
    );
}
