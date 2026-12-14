//! Gravity in the soft body (`docs/SOFT_ROCKET_CATCH_PLAN.md` §5, R1).
//!
//! A column held at its foot, and moving only along its axis as between
//! frictionless walls, settles under its own weight. Its static state is
//! uniaxial strain, whose exact solution in the solver's own law is one
//! dimensional: the axial first Piola stress `P_zz(λ)` at
//! `F = diag(1, 1, λ)` balances the weight above, `P_zz(λ(Z)) = −ρ g (H − Z)`,
//! and the top moves by `∫₀ᴴ (λ(Z) − 1) dZ`. At small strain that is
//! `ρ g H² / (2 (λ + 2μ))`.

#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::float_cmp
)]

use sim_soft_explicit::ExplicitModel;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::Executor;
use sim_soft_explicit::f64 as shared;
use sim_soft_explicit::f64::Material;
use sim_soft_explicit::fixtures::conformance::{self, SILICONE};
use sim_soft_explicit::stepping::{Stepper, StepperConfig, gates};

/// Gravity's acceleration, along −z.
const G: f64 = 9.81;

/// The column's height: at the silicone's `λ + 2μ`, 1.17 × 10⁶ Pa, its foot
/// takes an axial strain of 0.45 %.
const HEIGHT: f64 = 0.5;

/// How long a column settles: at [`damping`]'s rate, about 42 decay times
/// of its slowest mode, so what is left of its motion is below rounding.
const SETTLE: f64 = 0.4;

/// A column `layers` cubes tall and one wide, `HEIGHT` high, of `material`:
/// its foot held, every other node moving only along z, under gravity.
fn column(layers: usize, material: Material) -> ExplicitModel {
    let (positions, elements) = conformance::block((1, 1, layers), HEIGHT / layers as f64);
    let held = positions.iter().map(|p| p[2] == 0.0).collect();
    let nodes = positions.len();
    let count = elements.len();
    ExplicitModel::new(positions, elements, vec![material; count], held)
        .unwrap()
        .with_constraints(vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]; nodes])
        .unwrap()
        .with_gravity([0.0, 0.0, -G])
        .unwrap()
}

/// Mass damping twice the column's lowest angular frequency, `(π/2) c / H`
/// with `c` the axial wave speed: that mode critically damped, and every
/// mode decaying at least as fast as `e^{−αt/2}`.
fn damping(material: Material) -> f64 {
    let wave_speed = ((material.lambda + 2.0 * material.mu) / material.density).sqrt();
    2.0 * std::f64::consts::FRAC_PI_2 * wave_speed / HEIGHT
}

/// The axial first Piola stress in uniaxial strain, `F = diag(1, 1, stretch)`.
fn axial_stress(material: Material, stretch: f64) -> f64 {
    let h = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, stretch - 1.0];
    shared::first_piola(h, material)[8]
}

/// The stretch in `(0.5, 1]` at which the axial stress is `stress`, which is
/// compressive: by bisection, the stress rising with the stretch.
fn stretch_at(material: Material, stress: f64) -> f64 {
    let (mut low, mut high) = (0.5, 1.0);
    for _ in 0..100 {
        let middle = 0.5 * (low + high);
        if axial_stress(material, middle) > stress {
            high = middle;
        } else {
            low = middle;
        }
    }
    0.5 * (low + high)
}

/// The exact top displacement, `∫₀ᴴ (λ(Z) − 1) dZ` by Simpson's rule (it is
/// negative: the column shortens).
fn exact_sag(material: Material) -> f64 {
    let intervals = 2000;
    let width = HEIGHT / f64::from(intervals);
    let strain = |z: f64| stretch_at(material, -material.density * G * (HEIGHT - z)) - 1.0;
    let inner: f64 = (1..intervals)
        .map(|i| {
            let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
            weight * strain(f64::from(i) * width)
        })
        .sum();
    (strain(0.0) + inner + strain(HEIGHT)) * width / 3.0
}

/// The top's mean displacement along z after the column has settled, and
/// the run.
fn settle<E: Executor>(
    executor: E,
    model: &ExplicitModel,
    material: Material,
) -> (f64, Stepper<E>) {
    let mut stepper = Stepper::new(executor, StepperConfig::new(damping(material)), 0.0);
    stepper.run_until(SETTLE).unwrap();
    let snapshot = stepper.executor_mut().snapshot();
    let top: Vec<f64> = model
        .rest_positions()
        .iter()
        .zip(&snapshot.displacements)
        .filter(|(p, _)| (p[2] - HEIGHT).abs() < 1e-12)
        .map(|(_, u)| u[2])
        .collect();
    assert_eq!(top.len(), 4, "the top has four nodes");
    (top.iter().sum::<f64>() / 4.0, stepper)
}

/// The kinetic over the internal energy at a run's last read.
fn last_kinetic_over_internal<E: Executor>(stepper: &Stepper<E>) -> f64 {
    let last = stepper.samples().last().unwrap().monitors;
    last.kinetic_energy / last.internal_energy
}

#[test]
fn the_oracle_is_the_small_strain_sag_to_first_order() {
    // The exact sag against `ρ g H² / (2 (λ + 2μ))`: they part by a fraction
    // of the order of the strain, here 0.45 % at the foot.
    let exact = exact_sag(SILICONE);
    let linear =
        -SILICONE.density * G * HEIGHT * HEIGHT / (2.0 * (SILICONE.lambda + 2.0 * SILICONE.mu));
    let gap = exact / linear - 1.0;
    println!(
        "exact {exact:.6e} m, small strain {linear:.6e} m, apart by {:.3} %",
        100.0 * gap
    );
    assert!(
        gap.abs() < 0.005,
        "the oracle is off the small-strain sag by {gap:e}"
    );
}

#[test]
fn a_confined_column_settles_to_the_exact_sag() {
    let exact = exact_sag(SILICONE);
    let mut errors = Vec::new();
    for layers in [8, 16, 32] {
        let model = column(layers, SILICONE);
        let executor = cpu::f64::CpuExecutor::new(&model, &conformance::nowhere()).unwrap();
        let (sag, stepper) = settle(executor, &model, SILICONE);
        let error = sag / exact - 1.0;
        let calm = last_kinetic_over_internal(&stepper);
        println!(
            "{layers} layers: sag {sag:.6e} m against {exact:.6e} m, error {:.4} %, {} steps, K/U {calm:.1e}",
            100.0 * error,
            stepper.steps()
        );
        assert!(calm < 1e-10, "{layers} layers: not settled, K/U {calm:e}");
        errors.push(error);
    }
    let finest = errors[errors.len() - 1];
    assert!(
        finest.abs() <= 0.01,
        "the finest column is {finest:e} off the exact sag"
    );
}

#[test]
fn the_column_settles_at_f32_as_at_f64() {
    // What a GPU runs: the f32 executor's sag against the f64 executor's.
    let model = column(32, SILICONE);
    let (wide, _) = settle(
        cpu::f64::CpuExecutor::new(&model, &conformance::nowhere()).unwrap(),
        &model,
        SILICONE,
    );
    let (narrow, _) = settle(
        cpu::f32::CpuExecutor::new(&model, &conformance::nowhere()).unwrap(),
        &model,
        SILICONE,
    );
    let gap = narrow / wide - 1.0;
    println!("f32 {narrow:.9e} m, f64 {wide:.9e} m, apart by {gap:.2e}");
    assert!(gap.abs() < 1e-4, "f32 settles {gap:e} away from f64");
}

#[test]
fn the_energy_balance_closes_with_gravitys_work_and_that_work_is_the_drop_in_potential() {
    let model = column(16, SILICONE);
    let executor = cpu::f64::CpuExecutor::new(&model, &conformance::nowhere()).unwrap();
    let (_, mut stepper) = settle(executor, &model, SILICONE);
    let samples = stepper.samples();
    let last = samples.last().unwrap().monitors;
    assert_eq!(last.contact_work, 0.0, "nothing touches the column");
    assert!(
        last.gravity_work > 0.0,
        "gravity must do work as the column sags"
    );
    let balance = gates::energy_balance(samples).unwrap();
    // Settled from rest, mass damping has removed what the sag stored:
    // gravity's work is twice the internal energy, to first order in strain.
    let ratio = last.gravity_work / last.internal_energy;
    println!(
        "gravity's work {:.6e} J, internal {:.6e} J (ratio {ratio:.4}), damped {:.6e} J, balance {balance:.2e}",
        last.gravity_work, last.internal_energy, last.damping_loss
    );
    assert!(balance <= 0.01, "the energy balance is off by {balance:e}");
    assert!(
        (ratio - 2.0).abs() < 0.02,
        "gravity's work over the internal energy is {ratio}"
    );

    // Each node's weight times its displacement, summed: the potential's drop.
    let snapshot = stepper.executor_mut().snapshot();
    let drop: f64 = model
        .node_gravity_forces()
        .iter()
        .zip(&snapshot.displacements)
        .map(|(f, u)| shared::vec3_dot(*f, *u))
        .sum();
    let gap = last.gravity_work / drop - 1.0;
    println!("the potential's drop {drop:.9e} J, gravity's work apart by {gap:.2e}");
    assert!(
        gap.abs() < 1e-6,
        "gravity's work is {gap:e} off the potential's drop"
    );
}

#[test]
fn a_block_resting_on_a_floor_is_held_up_by_its_weight_with_no_node_inside() {
    // A free block of 3 × 3 × 2 cubes of 10 mm set on a frictional floor at
    // z = 0. The contact law predicts each step's landing with the node's
    // weight in it, so a resting node is put back on the floor before it
    // sinks, and never starts a step inside it; without its weight in the
    // prediction it would sink `g Δt²` a step and be pushed out the next.
    let model = conformance::block_model((3, 3, 2), |_| SILICONE, |_| false)
        .unwrap()
        .with_gravity([0.0, 0.0, -G])
        .unwrap();
    let floor = conformance::floor(
        ([-0.01, -0.01, -0.005], [0.04, 0.04, 0.005], 0.001),
        1.0,
        vec![conformance::IDENTITY],
        0.5,
    );
    let weight: f64 = model.node_masses().iter().sum::<f64>() * G;
    // Twice the block's lowest frequency, a shear mode's, about (π/2) c_s / h
    // with h = 20 mm: damped at the axial modes' frequency instead, that mode
    // is overdamped and settles a hundred times slower.
    let shear_speed = (SILICONE.mu / SILICONE.density).sqrt();
    let damping = std::f64::consts::PI * shear_speed / 0.02;
    let executor = cpu::f64::CpuExecutor::new(&model, &floor).unwrap();
    let mut stepper = Stepper::new(executor, StepperConfig::new(damping), 0.0);
    stepper.run_until(0.1).unwrap();
    let last = stepper.samples().last().unwrap().monitors;
    let held = last.contact_force[2] / weight - 1.0;
    println!(
        "{} steps of {:.2e} s: the floor holds {:.9e} N of the block's {weight:.9e} N ({held:.1e} off), \
         deepest a node started a step inside {:.1e} m, its weight's step g Δt² {:.1e} m",
        stepper.steps(),
        stepper.dt(),
        last.contact_force[2],
        last.max_penetration,
        G * stepper.dt() * stepper.dt()
    );
    assert!(
        held.abs() < 1e-9,
        "the floor holds {held:e} off the block's weight"
    );
    assert!(
        last.max_penetration < 1e-3 * G * stepper.dt() * stepper.dt(),
        "a node started a step {:e} m inside the floor",
        last.max_penetration
    );
}

#[test]
fn without_gravity_a_node_s_weight_is_minus_zero_and_adds_nothing() {
    let model = conformance::block_model((2, 1, 1), |_| SILICONE, |_| false).unwrap();
    assert!(!model.has_gravity());
    let minus_zero = (-0.0_f64).to_bits();
    for force in model.node_gravity_forces() {
        assert!(force.iter().all(|f| f.to_bits() == minus_zero), "{force:?}");
    }
    // Gravity along z alone: x and y stay `−0`.
    let model = model.with_gravity([0.0, 0.0, -G]).unwrap();
    assert!(model.has_gravity());
    for (force, &mass) in model.node_gravity_forces().iter().zip(model.node_masses()) {
        assert_eq!(force[0].to_bits(), minus_zero);
        assert_eq!(force[1].to_bits(), minus_zero);
        assert_eq!(force[2], -mass * G);
    }
    // Why `−0`: it is the one value adding which keeps every bit, a zero's
    // sign included, at both precisions.
    for x in [0.0, -0.0, 1.5, -1.5, f64::MIN_POSITIVE, f64::INFINITY] {
        assert_eq!((x + -0.0).to_bits(), x.to_bits());
        let narrow = x as f32;
        assert_eq!((narrow + -0.0_f32).to_bits(), narrow.to_bits());
    }
    assert_ne!((-0.0 + 0.0_f64).to_bits(), (-0.0_f64).to_bits());
}

#[test]
fn a_gravity_that_is_not_finite_is_refused() {
    let model = conformance::block_model((1, 1, 1), |_| SILICONE, |_| false).unwrap();
    for gravity in [
        [f64::NAN, 0.0, 0.0],
        [0.0, f64::INFINITY, 0.0],
        [0.0, 0.0, f64::NEG_INFINITY],
    ] {
        let error = model.clone().with_gravity(gravity).unwrap_err();
        assert!(
            matches!(error, sim_soft_explicit::ModelError::InvalidGravity { .. }),
            "{error}"
        );
    }
}
