//! The coupling (`docs/SOFT_ROCKET_CATCH_PLAN.md` §6, R2): a free rigid body
//! as the soft body's obstacle, pushed by the contact's totals each step.
//!
//! - **The integrator alone**: free flight on its exact parabola; an
//!   axisymmetric body's torque-free motion as Euler's equations give it; a
//!   constant moment turning a body by `½ (M / I) t²`.
//! - **The step's poses and totals**: posed step by step, the contact reads
//!   what a two-sample track gives it; the step's totals are the monitors'
//!   of one step; a free body coupled flies as the integrator alone.
//! - **Momentum**: a body striking a free-floating block keeps the total
//!   linear and angular momentum.
//! - **A run from a set state** is the same on a fresh executor as on one
//!   that ran before.
//! - **The bounce**: a heavy body dropped on a confined pad stays in contact
//!   for half the period of the pad's spring and leaves at the speed it came.

#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::float_cmp
)]

mod common;

use common::{max_or_nan, min_or_nan};
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::{Executor, ObstacleError};
use sim_soft_explicit::f64::{
    Pose, first_piola, pose_rotate, pose_unrotate, vec3_add, vec3_cross, vec3_dot, vec3_length,
    vec3_scale, vec3_sub,
};
use sim_soft_explicit::fixtures::conformance::IDENTITY;
use sim_soft_explicit::fixtures::coupling::{
    self, BOUNCE_SPEED, Coupled, PAD, PAD_AREA, PAD_HEIGHT,
};
use sim_soft_explicit::rigid::{BodyError, BodySample, BodyState, RigidBody};
use sim_soft_explicit::stepping::{Stepper, StepperConfig};

/// The booster (plan §3) under a gravity along no axis.
fn booster(gravity: [f64; 3]) -> RigidBody {
    RigidBody::new(25_000.0, 3.0e6, 6.0e4, gravity).unwrap()
}

/// A pose at `at` with the rotation `q`, normalized.
fn posed(q: [f64; 4], at: [f64; 3]) -> Pose {
    let norm = q.iter().map(|x| x * x).sum::<f64>().sqrt();
    Pose {
        qw: q[0] / norm,
        qx: q[1] / norm,
        qy: q[2] / norm,
        qz: q[3] / norm,
        tx: at[0],
        ty: at[1],
        tz: at[2],
    }
}

const fn position(state: &BodyState) -> [f64; 3] {
    [state.pose.tx, state.pose.ty, state.pose.tz]
}

#[test]
fn free_flight_lies_on_the_exact_parabola_at_every_step() {
    // Started half a step back under gravity, the kick–drift's positions are
    // `x₀ + v₀ t + ½ g t²` at every step, exactly but for rounding; and its
    // kinetic and potential energies, both read at the half step, sum to a
    // constant.
    let g = [0.3, -0.2, -9.81];
    let body = booster(g);
    let (x0, v0, dt) = ([1.0, -2.0, 30.0], [1.5, 0.5, 10.0], 4.0e-3);
    let mut state = body.start_state(posed([1.0, 0.0, 0.0, 0.0], x0), v0, [0.0; 3], dt);
    let energy = |s: &BodyState| body.kinetic_energy(s) + body.potential_energy(s, dt);
    let (start_energy, kinetic) = (energy(&state), body.kinetic_energy(&state));
    let (mut worst_position, mut worst_energy, mut travel) = (0.0_f64, 0.0_f64, 0.0_f64);
    for n in 1..=2000 {
        state = body.step(&state, [0.0; 3], [0.0; 3], dt);
        let t = f64::from(n) * dt;
        let exact = vec3_add(vec3_add(x0, vec3_scale(v0, t)), vec3_scale(g, 0.5 * t * t));
        worst_position = max_or_nan(
            worst_position,
            vec3_length(vec3_sub(position(&state), exact)),
        );
        worst_energy = max_or_nan(worst_energy, (energy(&state) - start_energy).abs());
        travel = max_or_nan(travel, vec3_length(vec3_sub(exact, x0)));
    }
    println!(
        "over 2000 steps of {dt} s and {travel:.1} m: off the parabola by {worst_position:.2e} m, \
         the energy by {:.2e} of the kinetic",
        worst_energy / kinetic
    );
    assert!(
        worst_position < 1e-12 * travel,
        "free flight is {worst_position:e} m off its parabola"
    );
    assert!(
        worst_energy < 1e-12 * kinetic,
        "free flight's energy moved by {worst_energy:e} J"
    );
    assert_eq!(state.angular_momentum, [0.0; 3]);
    assert_eq!(
        state.pose.qw, 1.0,
        "a body with no angular momentum does not turn"
    );
}

#[test]
fn a_free_axisymmetric_body_turns_as_eulers_equations_say() {
    // Torque-free, the angular momentum is constant in the world, and in the
    // body frame Euler's equations turn its transverse part about the axis
    // at `Ω = (I_t − I_a) ω₃ / I_t`, with `ω₃` constant. The integrator turns
    // the body by its closed-form motion, so this holds at any step.
    let body = booster([0.0; 3]);
    let (it, ia) = (body.transverse_inertia(), body.axial_inertia());
    let pose = posed([0.95, 0.2, -0.15, 0.1], [0.0; 3]);
    let omega_body = [0.2, -0.1, 3.0];
    let momentum_body = [it * omega_body[0], it * omega_body[1], ia * omega_body[2]];
    let momentum = pose_rotate(pose, momentum_body);
    let rate = (it - ia) * omega_body[2] / it;
    let axis = |p: Pose| pose_rotate(p, [0.0, 0.0, 1.0]);
    let cone = vec3_dot(axis(pose), momentum) / vec3_length(momentum);
    for (dt, steps) in [(1.0e-3, 20_000), (0.05, 400), (0.7, 29)] {
        let mut state = BodyState {
            pose,
            velocity: [0.0; 3],
            angular_momentum: momentum,
        };
        let (mut worst, mut worst_cone) = (0.0_f64, 0.0_f64);
        for n in 1..=steps {
            state = body.step(&state, [0.0; 3], [0.0; 3], dt);
            assert_eq!(
                state.angular_momentum, momentum,
                "a free body's L is constant"
            );
            let t = f64::from(n) * dt;
            let (c, s) = ((rate * t).cos(), (rate * t).sin());
            let expected = [
                omega_body[0] * c + omega_body[1] * s,
                omega_body[1] * c - omega_body[0] * s,
                omega_body[2],
            ];
            let found = pose_unrotate(
                state.pose,
                body.angular_velocity(state.pose, state.angular_momentum),
            );
            worst = max_or_nan(worst, vec3_length(vec3_sub(found, expected)));
            worst_cone = max_or_nan(
                worst_cone,
                (vec3_dot(axis(state.pose), momentum) / vec3_length(momentum) - cone).abs(),
            );
        }
        let scale = vec3_length(omega_body);
        println!(
            "{steps} steps of {dt} s: ω in the body frame off Euler's by {:.2e} of |ω|, \
             the cone's cosine by {worst_cone:.1e}",
            worst / scale
        );
        assert!(
            worst < 1e-9 * scale,
            "off Euler's equations by {worst:e} rad/s at Δt = {dt}"
        );
        assert!(worst_cone < 1e-12, "the cone moved by {worst_cone:e}");
    }
}

#[test]
fn a_free_body_precesses_about_its_angular_momentum_at_l_over_i_t() {
    // In the world, the axis precesses about `L` at `|L| / I_t`.
    let body = booster([0.0; 3]);
    let pose = posed([0.9, -0.3, 0.25, 0.05], [0.0; 3]);
    let momentum = [4.0e5, -2.0e5, 1.5e5];
    let (dt, steps) = (0.02, 1000);
    let rate = vec3_length(momentum) / body.transverse_inertia();
    let unit = vec3_scale(momentum, 1.0 / vec3_length(momentum));
    let start = pose_rotate(pose, [0.0, 0.0, 1.0]);
    let mut state = BodyState {
        pose,
        velocity: [0.0; 3],
        angular_momentum: momentum,
    };
    let mut worst = 0.0_f64;
    for n in 1..=steps {
        state = body.step(&state, [0.0; 3], [0.0; 3], dt);
        // Rodrigues: the start's axis turned about `L` by `rate t`.
        let angle = rate * f64::from(n) * dt;
        let along = vec3_scale(unit, vec3_dot(unit, start));
        let across = vec3_sub(start, along);
        let expected = vec3_add(
            vec3_add(along, vec3_scale(across, angle.cos())),
            vec3_scale(vec3_cross(unit, across), angle.sin()),
        );
        worst = max_or_nan(
            worst,
            vec3_length(vec3_sub(pose_rotate(state.pose, [0.0, 0.0, 1.0]), expected)),
        );
    }
    println!("{steps} steps of {dt} s: the axis is off its precession by {worst:.2e}");
    assert!(worst < 1e-11, "the axis is off its precession by {worst:e}");
}

#[test]
fn a_constant_moment_turns_a_body_by_half_its_angular_acceleration_times_t_squared() {
    // About a transverse axis, from rest: started half a step back, as free
    // flight is, the angle is `½ (M / I_t) t²` at every step.
    let body = booster([0.0; 3]);
    let (moment, dt) = (6.0e4, 2.0e-3);
    let mut state = BodyState {
        pose: IDENTITY,
        velocity: [0.0; 3],
        angular_momentum: [-0.5 * dt * moment, 0.0, 0.0],
    };
    let mut worst = 0.0_f64;
    for n in 1..=1500 {
        state = body.step(&state, [0.0; 3], [moment, 0.0, 0.0], dt);
        let t = f64::from(n) * dt;
        let angle = 2.0 * state.pose.qx.atan2(state.pose.qw);
        worst = max_or_nan(
            worst,
            (angle - 0.5 * moment / body.transverse_inertia() * t * t).abs(),
        );
        assert_eq!(
            [state.pose.qy, state.pose.qz],
            [0.0, 0.0],
            "it turns about x alone"
        );
    }
    println!("1500 steps of {dt} s: off ½ (M / I) t² by {worst:.2e} rad");
    assert!(worst < 1e-13, "off ½ (M / I) t² by {worst:e} rad");
}

#[test]
fn a_body_with_no_mass_or_a_gravity_that_is_not_finite_is_refused() {
    assert_eq!(
        RigidBody::new(0.0, 1.0, 1.0, [0.0; 3]),
        Err(BodyError::Mass)
    );
    assert_eq!(
        RigidBody::new(1.0, f64::NAN, 1.0, [0.0; 3]),
        Err(BodyError::Mass)
    );
    assert_eq!(
        RigidBody::new(1.0, 1.0, -1.0, [0.0; 3]),
        Err(BodyError::Mass)
    );
    assert_eq!(
        RigidBody::new(1.0, 1.0, 1.0, [0.0, f64::INFINITY, 0.0]),
        Err(BodyError::Gravity)
    );
}

/// One step's phases, as the stepping loop runs them.
fn one_step<E: Executor>(executor: &mut E, time: f64, dt: f64) {
    executor.element_dilations();
    executor.gather_volume_changes();
    executor.nodal_pressures();
    executor.element_forces();
    executor.gather_forces();
    executor.contact(time, dt, 0.0);
    executor.integrate(dt, 0.0);
    executor.boundary_conditions(dt, 0.0);
}

/// The strike's block pressed into by its body: two poses 0.5 mm into it and
/// 0.6 mm in, with no turn, so a track's samples stay exactly unit.
fn pressing(fixture: &Coupled) -> (Pose, Pose) {
    let now = Pose {
        tz: fixture.pose.tz - 0.0007,
        ..fixture.pose
    };
    (
        now,
        Pose {
            tz: now.tz - 0.0001,
            ..now
        },
    )
}

#[test]
fn posed_step_by_step_the_contact_reads_what_a_two_sample_track_gives_it() {
    // A track of the same two poses, a step apart, interpolates them at the
    // step's start and end exactly when their quaternions are exactly unit,
    // so the two runs agree word for word, at both precisions.
    let fixture = coupling::strike().unwrap();
    let (now, next) = pressing(&fixture);
    let dt = 1.0e-5;
    macro_rules! compare {
        ($executor:ty) => {{
            let mut tracked = <$executor>::new(&fixture.model, &fixture.obstacle).unwrap();
            tracked.set_poses(0.0, dt, &[now, next]).unwrap();
            let mut posed = <$executor>::new(&fixture.model, &fixture.obstacle).unwrap();
            posed.set_step_poses(now, next).unwrap();
            one_step(&mut tracked, 0.0, dt);
            // The step's time is ignored when posed step by step.
            one_step(&mut posed, 123.0, dt);
            let (a, b) = (tracked.phase_outputs(), posed.phase_outputs());
            assert!(
                a.normal_forces.iter().any(|&f| f > 0.0),
                "the body presses the block"
            );
            assert_eq!(a, b, "the phases differ");
            assert_eq!(tracked.snapshot(), posed.snapshot(), "the states differ");
            assert_eq!(tracked.monitors(), posed.monitors(), "the monitors differ");
        }};
    }
    compare!(cpu::f64::CpuExecutor);
    compare!(cpu::f32::CpuExecutor);
}

#[test]
fn set_poses_returns_to_the_track_and_set_state_anchors_to_now() {
    let fixture = coupling::strike().unwrap();
    let (now, next) = pressing(&fixture);
    // Back on the track, a run is the run of an executor never posed step by
    // step.
    let mut fresh = cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    let mut returned = cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    returned.set_step_poses(now, next).unwrap();
    returned.set_poses(0.0, 1.0, &[now]).unwrap();
    fresh.set_poses(0.0, 1.0, &[now]).unwrap();
    for n in 0..5 {
        one_step(&mut fresh, f64::from(n) * 1.0e-5, 1.0e-5);
        one_step(&mut returned, f64::from(n) * 1.0e-5, 1.0e-5);
    }
    assert_eq!(fresh.snapshot(), returned.snapshot());
    assert_eq!(fresh.monitors(), returned.monitors());
    // Posed step by step, a state set without anchors is anchored against
    // `now`, as it is against a track that holds `now`.
    let displacements = vec![[0.0, 0.0, -0.0001]; fixture.model.node_count()];
    let velocities = vec![[0.0; 3]; fixture.model.node_count()];
    let mut on_track = cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    on_track.set_poses(0.0, 1.0, &[now]).unwrap();
    on_track.set_state(0.0, &displacements, &velocities, None);
    let mut posed = cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    posed.set_step_poses(now, next).unwrap();
    posed.set_state(55.0, &displacements, &velocities, None);
    let anchors = on_track.snapshot().anchors;
    assert!(
        anchors.iter().flatten().all(|c| c.is_finite()),
        "anchors must be finite"
    );
    assert!(
        anchors.iter().any(|a| a[2] != 0.0),
        "expected nonzero anchor z"
    );
    assert_eq!(anchors, posed.snapshot().anchors);
}

#[test]
fn step_poses_that_are_not_unit_or_finite_are_refused() {
    let fixture = coupling::strike().unwrap();
    let mut executor = cpu::f64::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    let bad = [
        Pose {
            qw: 0.5,
            ..IDENTITY
        },
        Pose {
            tx: f64::NAN,
            ..IDENTITY
        },
    ];
    for pose in bad {
        for (now, next) in [(pose, IDENTITY), (IDENTITY, pose)] {
            assert!(matches!(
                executor.set_step_poses(now, next),
                Err(ObstacleError::Invalid { reason }) if reason.contains("unit")
            ));
        }
    }
}

#[test]
fn the_step_contact_is_the_monitors_of_that_step_alone() {
    // Read every step, the monitors average one step: its totals, word for
    // word. The body is pushed by their negatives.
    let fixture = coupling::strike().unwrap();
    let executor = cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    let config = StepperConfig {
        monitor_every: 1,
        ..StepperConfig::new(0.0)
    };
    let mut stepper = fixture.stepper_with(executor, config).unwrap();
    assert_eq!(
        stepper.executor_mut().step_contact().unwrap().force,
        [0.0; 3],
        "zero before a step"
    );
    stepper.run_until(0.004).unwrap();
    let (reads, steps) = (stepper.samples(), stepper.body_samples());
    assert_eq!(reads.len(), steps.len());
    let mut touching = 0;
    for (read, step) in reads.iter().zip(steps) {
        assert_eq!(read.step, step.step);
        assert_eq!(step.force, read.monitors.contact_force.map(|f| -f));
        assert_eq!(step.moment, read.monitors.contact_moment.map(|m| -m));
        assert_eq!(step.normal_force, read.monitors.normal_force);
        touching += usize::from(step.normal_force > 0.0);
    }
    println!("{} steps, {touching} touching", steps.len());
    assert!(touching > 10, "the body touched on {touching} steps");
}

#[test]
fn a_coupled_body_out_of_reach_flies_as_the_integrator_alone() {
    // Word for word: with no contact, each step's prediction is where the
    // body ends, and the body is the integrator's.
    let fixture = coupling::strike().unwrap();
    let body = RigidBody::new(0.04, 4.0e-5, 1.8e-5, [0.4, -0.3, -9.81]).unwrap();
    let executor = cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    let mut stepper = Stepper::new(executor, StepperConfig::new(0.0), 0.0);
    let pose = Pose {
        tz: 1.0,
        ..fixture.pose
    };
    let start = body.start_state(pose, [0.1, 0.0, 0.5], [1e-5, 2e-5, -3e-5], stepper.dt());
    stepper.couple(body, start).unwrap();
    stepper.run_until(0.05).unwrap();
    let mut state = start;
    for sample in stepper.body_samples() {
        state = body.step(&state, [0.0; 3], [0.0; 3], sample.dt);
        assert_eq!(sample.state, state);
        assert_eq!(sample.predicted, state.pose);
        assert_eq!(sample.force, [0.0; 3]);
        assert_eq!(sample.acceleration, body.gravity());
    }
    assert_eq!(stepper.body().unwrap().1, &state);
    assert!(stepper.body_samples().len() > 200);
}

/// The total linear momentum, and angular momentum about the world origin,
/// of the soft body's nodes and the coupled body.
fn totals<E: Executor>(
    stepper: &mut Stepper<E>,
    masses: &[f64],
    rest: &[[f64; 3]],
) -> ([f64; 3], [f64; 3]) {
    let snapshot = stepper.executor_mut().snapshot();
    let (body, state) = stepper.body().unwrap();
    let (mut linear, mut angular) = (body.momentum(state), body.world_angular_momentum(state));
    for (a, (&m, v)) in masses.iter().zip(&snapshot.velocities).enumerate() {
        let p = vec3_scale(*v, m);
        linear = vec3_add(linear, p);
        let at = vec3_add(rest[a], snapshot.displacements[a]);
        angular = vec3_add(angular, vec3_cross(at, p));
    }
    (linear, angular)
}

/// The strike run on `executor` to 10 ms, its totals taken every 10 steps:
/// the largest drift of each, relative to the body's momentum and angular
/// momentum at the start, and the block's share of the momentum at the end.
fn strike_drift<E: Executor>(executor: E) -> (f64, f64, f64) {
    let fixture = coupling::strike().unwrap();
    let (masses, rest) = (
        fixture.model.node_masses().to_vec(),
        fixture.model.rest_positions().to_vec(),
    );
    let mut stepper = fixture.stepper(executor).unwrap();
    let (linear, angular) = totals(&mut stepper, &masses, &rest);
    let (body, state) = stepper.body().unwrap();
    let (scale, angular_scale) = (
        vec3_length(body.momentum(state)),
        vec3_length(body.world_angular_momentum(state)),
    );
    let (mut worst, mut worst_angular) = (0.0_f64, 0.0_f64);
    // 10 ms, in reads of 10 steps.
    let reads = (0.01 / (10.0 * stepper.dt())).ceil() as usize;
    for _ in 0..reads {
        for _ in 0..10 {
            stepper.step().unwrap();
        }
        let (l, a) = totals(&mut stepper, &masses, &rest);
        worst = max_or_nan(worst, vec3_length(vec3_sub(l, linear)) / scale);
        worst_angular = max_or_nan(
            worst_angular,
            vec3_length(vec3_sub(a, angular)) / angular_scale,
        );
    }
    let (body, state) = stepper.body().unwrap();
    let share = 1.0 - vec3_dot(body.momentum(state), linear) / vec3_dot(linear, linear);
    (worst, worst_angular, share)
}

#[test]
fn a_body_striking_a_free_block_keeps_the_total_momentum() {
    // The nodes gain `Δt F` each step and the body loses it, so the total is
    // kept but for the nodes' rounding: within 10⁻⁵ of the body's at f32.
    // The moment is taken about the body's centre at the step's start, with
    // each node where it was then, which is what keeps the angular momentum
    // too (central differences keep `Σ m xₙ × vₙ₊½` but for `Δt Σ xₙ × fₙ`).
    let fixture = coupling::strike().unwrap();
    for (name, (linear, angular, share)) in [
        (
            "f32",
            strike_drift(cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap()),
        ),
        (
            "f64",
            strike_drift(cpu::f64::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap()),
        ),
    ] {
        println!(
            "{name}: the block took {:.1} % of the momentum; the total moved by {linear:.2e} of the body's, \
             the angular momentum by {angular:.2e}",
            100.0 * share
        );
        assert!(share > 0.3, "the block took {share} of the momentum");
        let bar = if name == "f32" { 1e-5 } else { 1e-12 };
        assert!(linear < bar, "{name}: the momentum moved by {linear:e}");
        assert!(
            angular < bar,
            "{name}: the angular momentum moved by {angular:e}"
        );
    }
}

#[test]
fn a_run_from_a_set_state_is_the_same_on_a_fresh_executor_as_on_one_that_ran_before() {
    // The sizing (R4) runs catch after catch on one executor, each from the
    // settled pocket: nothing of one run may reach the next. Here the strike,
    // set to a state just after the impact on a fresh executor, and on the
    // one whose run gave the state after it ran on a step, its nodes then
    // sticking and slipping.
    let fixture = coupling::strike().unwrap();
    let mut first = fixture
        .stepper(cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap())
        .unwrap();
    while first
        .body_samples()
        .iter()
        .filter(|s| s.normal_force > 0.0)
        .count()
        < 2
    {
        first.step().unwrap();
    }
    let time = first.time();
    let state = first.executor_mut().snapshot();
    let (body, at) = first.body().map(|(b, s)| (*b, *s)).unwrap();
    first.step().unwrap();
    // Nodes stuck on the step before the reused run's: their friction under
    // its limit.
    let outputs = first.executor_mut().phase_outputs();
    assert!(
        outputs
            .contact_forces
            .iter()
            .flatten()
            .all(|c| c.is_finite()),
        "non-finite contact force on the step before",
    );
    assert!(
        outputs.normal_forces.iter().all(|n| n.is_finite()),
        "non-finite normal force on the step before",
    );
    let friction = fixture.obstacle.friction;
    let stuck = outputs
        .contact_forces
        .iter()
        .zip(&outputs.normal_forces)
        .filter(|&(f, &n)| {
            n > 0.0 && max_or_nan(vec3_dot(*f, *f) - n * n, 0.0).sqrt() < 0.99 * friction * n
        })
        .count();
    assert!(stuck > 0, "no node stuck on the step before");
    let run = |mut executor: cpu::f32::CpuExecutor| {
        executor.set_state(
            time,
            &state.displacements,
            &state.velocities,
            Some(&state.anchors),
        );
        let mut stepper = Stepper::new(executor, StepperConfig::new(fixture.damping), time);
        stepper.couple(body, at).unwrap();
        for _ in 0..20 {
            stepper.step().unwrap();
        }
        stepper
    };
    let mut fresh = run(cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap());
    let mut reused = run(first.into_executor().unwrap());
    assert!(
        fresh.body_samples()[0].normal_force > 0.0,
        "the body presses the block from the first step"
    );
    assert_eq!(fresh.body_samples(), reused.body_samples(), "the body");
    assert_eq!(fresh.samples(), reused.samples(), "the reads");
    let (a, b) = (
        fresh.executor_mut().snapshot(),
        reused.executor_mut().snapshot(),
    );
    assert_eq!(a.displacements, b.displacements, "the displacements");
    assert_eq!(a.velocities, b.velocities, "the velocities");
    assert_eq!(a.anchors, b.anchors, "the anchors");
}

#[test]
fn an_executor_taken_from_a_coupled_run_holds_the_obstacle_still_without_the_coupling() {
    // The executor of a coupled run, given to a loop without the coupling,
    // kept the run's last two step poses: on every step the obstacle jumped
    // back and moved through that step's motion again, doing work on whatever
    // it touched. It comes back on a track of one pose, the body's last, and
    // stays there. Here, struck mid-impact, the free block is still under the
    // body: the old executor's first uncoupled step did 8 % of the work done
    // so far again; after it the block was out of reach.
    let fixture = coupling::strike().unwrap();
    let mut coupled = fixture
        .stepper(cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap())
        .unwrap();
    while coupled
        .body_samples()
        .iter()
        .filter(|s| s.normal_force > 0.0)
        .count()
        < 2
    {
        coupled.step().unwrap();
    }
    let time = coupled.time();
    // The obstacle's work so far: cumulative, so a still obstacle keeps it.
    let before = coupled.executor_mut().monitors().obstacle_work;
    let config = StepperConfig {
        monitor_every: 1,
        ..StepperConfig::new(fixture.damping)
    };
    let mut free = Stepper::new(coupled.into_executor().unwrap(), config, time);
    for _ in 0..20 {
        free.step().unwrap();
    }
    let work: Vec<f64> = free
        .samples()
        .iter()
        .map(|s| s.monitors.obstacle_work)
        .collect();
    println!("  the obstacle's work at the handoff {before:e}, then at each read {work:?}");
    assert!(
        work.iter().all(|&w| w == before),
        "the obstacle did work after the coupling was dropped: {before:e} at the handoff, then {work:?}"
    );
}

/// A bounce on `executor`, run until the body has left the pad and 0.1 s
/// more, read every 10 steps.
fn bounce_run<E: Executor>(fixture: &Coupled, executor: E, safety: f64) -> Stepper<E> {
    let config = StepperConfig {
        safety,
        monitor_every: 10,
        ..StepperConfig::new(fixture.damping)
    };
    let mut stepper = fixture.stepper_with(executor, config).unwrap();
    let mut left = None;
    loop {
        stepper.step().unwrap();
        let sample = *stepper.body_samples().last().unwrap();
        if left.is_none() && sample.state.velocity[2] > 0.0 && sample.normal_force == 0.0 {
            left = Some(sample.time);
        }
        if left.is_some_and(|t| stepper.time() > t + 0.1) {
            break;
        }
        assert!(stepper.time() < 3.0, "the body never left the pad");
    }
    let end = stepper.time();
    stepper.run_until(end).unwrap();
    stepper
}

/// The contact's duration with the pad's own law, at finite strain: the
/// body on a massless pad in uniaxial strain, `m ẍ = A P_zz(1 − x / h)`
/// from first touch at the bounce's speed until it is back, by fourth-order
/// Runge–Kutta at a millionth of the linear half period. A closer reference
/// than `π √(m / k)`: the pad stiffens as it is pressed.
fn nonlinear_duration(mass: f64) -> f64 {
    let force = |x: f64| {
        let h = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -x / PAD_HEIGHT];
        PAD_AREA * first_piola(h, PAD)[8]
    };
    let stiffness = (PAD.lambda + 2.0 * PAD.mu) * PAD_AREA / PAD_HEIGHT;
    let dt = std::f64::consts::PI * (mass / stiffness).sqrt() * 1e-6;
    // `x` is how far the pad is pressed, `v` its rate.
    let (mut x, mut v, mut t) = (0.0_f64, BOUNCE_SPEED, 0.0);
    let rate = |x: f64, v: f64| (v, force(x) / mass);
    loop {
        let (k1x, k1v) = rate(x, v);
        let (k2x, k2v) = rate(x + 0.5 * dt * k1x, v + 0.5 * dt * k1v);
        let (k3x, k3v) = rate(x + 0.5 * dt * k2x, v + 0.5 * dt * k2v);
        let (k4x, k4v) = rate(x + dt * k3x, v + dt * k3v);
        let next = x + dt / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x);
        if next < 0.0 {
            // Back at the surface within this step: by the line through it.
            return t + dt * x / (x - next);
        }
        v += dt / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
        x = next;
        t += dt;
    }
}

/// What a bounce reads: the contact's duration, the speed out over the
/// speed in, and the pad's peak strain; and, each at its worst over the run
/// and relative to the body's kinetic energy at impact:
///
/// - `books`: the body's change in kinetic energy plus the obstacle's work
///   on the pad;
/// - `offset`: `Σ ½ m Δt² |a|²`, what the books lose by reading the body's
///   kinetic energy at the half step against the obstacle's move over the
///   step;
/// - `system`: the change in the body's kinetic energy plus the pad's
///   `U + K + D`, all at the half step.
///
/// And `gap`, the farthest the pad met the body from where it went, `x̃ − x`
/// at a step's end (plan §6a), over the farthest it would have without the
/// prediction, `Δt² |F| / m`.
struct Bounce {
    duration: f64,
    rebound: f64,
    strain: f64,
    books: f64,
    offset: f64,
    system: f64,
    gap: f64,
}

fn bounce_readings<E: Executor>(fixture: &Coupled, stepper: &Stepper<E>) -> Bounce {
    let body = &fixture.body;
    let samples: &[BodySample] = stepper.body_samples();
    let touching: Vec<&BodySample> = samples.iter().filter(|s| s.normal_force > 0.0).collect();
    let (first, last) = (touching[0], touching[touching.len() - 1]);
    assert!(
        touching.len() == (last.step - first.step + 1) as usize,
        "the contact broke and came back"
    );
    // From the step the base reached the pad to the step it left.
    let duration = last.time - first.time + first.dt;
    let out = samples.last().unwrap().state.velocity[2];
    let lowest = samples
        .iter()
        .map(|s| s.state.pose.tz)
        .fold(f64::INFINITY, min_or_nan);
    let strain = (first.state.pose.tz - lowest) / PAD_HEIGHT;
    let impact = 0.5 * body.mass() * BOUNCE_SPEED * BOUNCE_SPEED;
    // The kinetic energy over the first step: none of the pad's force yet.
    let kinetic_start = body.kinetic_energy(&samples[0].state);
    let (mut offset, mut gap, mut unpredicted) = (0.0, 0.0_f64, 0.0_f64);
    let mut running = std::collections::HashMap::new();
    for s in samples {
        offset += 0.5 * body.mass() * s.dt * s.dt * vec3_dot(s.acceleration, s.acceleration);
        running.insert(s.step, offset);
        let predicted = [s.predicted.tx, s.predicted.ty, s.predicted.tz];
        gap = max_or_nan(gap, vec3_length(vec3_sub(predicted, position(&s.state))));
        unpredicted = max_or_nan(
            unpredicted,
            s.dt * s.dt * vec3_length(s.force) / body.mass(),
        );
    }
    let (mut books, mut system, mut closed) = (0.0_f64, 0.0_f64, 0.0_f64);
    for read in stepper.samples() {
        let at = samples.iter().find(|s| s.step == read.step).unwrap();
        let (m, kinetic) = (
            read.monitors,
            body.kinetic_energy(&at.state) - kinetic_start,
        );
        let book = kinetic + m.obstacle_work;
        books = max_or_nan(books, book.abs());
        closed = max_or_nan(closed, (book + running[&read.step]).abs());
        system = max_or_nan(
            system,
            (kinetic + m.half_step_internal_energy + m.kinetic_energy + m.damping_loss).abs(),
        );
    }
    println!(
        "  books + offset at worst {:.2e} of the impact energy; the pad met the body {gap:.2e} m from where it went, \
         {unpredicted:.2e} m unpredicted",
        closed / impact
    );
    Bounce {
        duration,
        rebound: out / BOUNCE_SPEED,
        strain,
        books: books / impact,
        offset: offset / impact,
        system: system / impact,
        gap: gap / unpredicted,
    }
}

#[test]
fn a_heavy_body_bounces_off_a_confined_pad_for_half_its_period() {
    // The pad is a spring of stiffness `k = (λ + 2μ) A / h`, 5 700 times
    // lighter than the body: the body stays on it for `π √(m / k)` and leaves
    // at the speed it came.
    //
    // The whole system's energy holds: the body's kinetic energy and the
    // pad's `U + K + D`, all read at the half step. The body's books alone,
    // its change in kinetic energy plus the obstacle's work, are off by the
    // offset of reading `½ m v²` at the half step against the obstacle's
    // move over the step, `Σ ½ m Δt² |a|²`: for a bounce of `N` steps,
    // `(π² / 2) / N`, first order in the step.
    //
    // Predicted from the step before's force, the body's end is off where
    // the pad met it by `Δt² |ΔF| / m`, against `Δt² |F| / m` unpredicted.
    let fixture = coupling::bounce().unwrap();
    let stiffness = (PAD.lambda + 2.0 * PAD.mu) * PAD_AREA / PAD_HEIGHT;
    let period = std::f64::consts::PI * (fixture.body.mass() / stiffness).sqrt();
    let pad_mass: f64 = fixture.model.node_masses().iter().sum();
    println!(
        "the pad: {pad_mass:.2} kg, k = {stiffness:.4e} N/m; half its period under the body {period:.5} s"
    );
    let exact = nonlinear_duration(fixture.body.mass());
    println!(
        "with the pad's own law at finite strain, {exact:.5} s ({:+.3} %)",
        100.0 * (exact / period - 1.0)
    );
    let mut readings = Vec::new();
    for safety in [0.9, 0.45] {
        let executor = cpu::f64::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
        let stepper = bounce_run(&fixture, executor, safety);
        let dt = stepper.dt();
        let r = bounce_readings(&fixture, &stepper);
        println!(
            "safety {safety}, Δt {dt:.3e} s, {:.0} steps in contact: {:.5} s ({:+.3} % off the finite-strain law's), out at {:.6} of the speed in, \
             peak strain {:.3} %; of the impact energy, the books {:.3e} (the offset {:.3e}), \
             the system {:.2e}; the gap {:.2e} of the unpredicted",
            r.duration / dt,
            r.duration,
            100.0 * (r.duration / exact - 1.0),
            r.rebound,
            100.0 * r.strain,
            r.books,
            r.offset,
            r.system,
            r.gap
        );
        assert!(r.strain < 0.01, "the pad strained {} %", 100.0 * r.strain);
        assert!(
            (r.duration / period - 1.0).abs() < 0.02,
            "in contact for {} s",
            r.duration
        );
        assert!(
            (r.duration / exact - 1.0).abs() < 0.005,
            "in contact for {} s, against {exact} s at finite strain",
            r.duration
        );
        assert!(
            (r.rebound - 1.0).abs() < 0.02,
            "out at {} of the speed in",
            r.rebound
        );
        assert!(r.books < 0.01, "the body's books are off by {}", r.books);
        assert!(
            (r.books / r.offset - 1.0).abs() < 0.01,
            "the books ({}) are not the read's offset ({})",
            r.books,
            r.offset
        );
        assert!(
            r.gap < 0.05,
            "the pad met the body {} of the unpredicted gap away",
            r.gap
        );
        assert!(r.system < 1e-4, "the system's energy moved by {}", r.system);
        readings.push(r);
    }
    let (coarse, fine) = (&readings[0], &readings[1]);
    let books_order = (coarse.books / fine.books).log2();
    println!("halving the step: the books fall at order {books_order:.2}");
    assert!(
        (books_order - 1.0).abs() < 0.1,
        "the books fall at order {books_order}"
    );
}
