//! The coupling on CUDA (`docs/SOFT_ROCKET_CATCH_PLAN.md` §6, R2 and R3): a
//! free body coupled to the soft body as its obstacle, bit for bit with the
//! CPU executor at f32: striking a block, bouncing on a pad, and the booster
//! striking the 10k pocket's funnel at the nominal arrival's speed.
//!
//! The body is integrated on the host at f64 from each step's contact totals
//! (`Executor::step_contact`), the same code for both executors. So if the
//! totals are bit for bit, so is every pose the body gives the soft body, and
//! the run stays bit for bit to its end: every body step, every monitor read
//! and the final state are compared.
//!
//! Skips without a CUDA device, unless `CF_REQUIRE_CUDA` is set.

#![allow(clippy::unwrap_used, clippy::panic, clippy::cast_precision_loss)]

use sim_cuda::soft::CudaExecutor;
use sim_cuda::test_support::context_or_skip;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::{Executor, Monitors};
use sim_soft_explicit::fixtures::catch::{
    Band, Booster, GRAVITY, Pit, Pocket, PocketMesh, plan_liner, settle, settle_damping,
};
use sim_soft_explicit::fixtures::coupling::{
    self, BOOSTER_AXIAL_INERTIA, BOOSTER_MASS, BOOSTER_TRANSVERSE_INERTIA, Coupled,
};
use sim_soft_explicit::rigid::{BodySample, RigidBody};
use sim_soft_explicit::stepping::{Stepper, StepperConfig};

/// Every value of a body's step, as bits.
fn body_bits(s: &BodySample) -> Vec<u64> {
    let p = |pose: sim_soft_explicit::f64::Pose| {
        [
            pose.qw, pose.qx, pose.qy, pose.qz, pose.tx, pose.ty, pose.tz,
        ]
    };
    let mut values = vec![s.time, s.dt, s.normal_force];
    values.extend(p(s.state.pose));
    values.extend(s.state.velocity);
    values.extend(s.state.angular_momentum);
    values.extend(p(s.predicted));
    values.extend(s.force);
    values.extend(s.moment);
    values.extend(s.acceleration);
    let mut bits: Vec<u64> = values.iter().map(|x| x.to_bits()).collect();
    bits.push(s.step);
    bits
}

/// Every monitor, as bits.
fn monitor_bits(m: &Monitors) -> Vec<u64> {
    let mut values = vec![
        m.kinetic_energy,
        m.internal_energy,
        m.half_step_internal_energy,
        m.contact_kinetic_energy,
        m.normal_force,
        m.contact_work,
        m.gravity_work,
        m.obstacle_work,
        m.damping_loss,
        m.max_penetration,
        m.deepest_prediction,
    ];
    values.extend(m.contact_force);
    values.extend(m.contact_moment);
    let mut bits: Vec<u64> = values.iter().map(|x| x.to_bits()).collect();
    bits.extend([m.steps, m.inverted_element_steps, m.coarse_corrections]);
    bits
}

/// `fixture` run to `end` coupled, on the CPU at f32 and on CUDA: every body
/// step, every read and the final state, bit for bit. Returns the steps the
/// body touched the soft body on.
fn coupled_runs_agree(name: &str, fixture: &Coupled, end: f64) -> Option<usize> {
    let context = context_or_skip(name)?;
    let mut cpu = fixture
        .stepper(cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap())
        .unwrap();
    let mut cuda = fixture
        .stepper(CudaExecutor::new(&context, &fixture.model, &fixture.obstacle).unwrap())
        .unwrap();
    cpu.run_until(end).unwrap();
    cuda.run_until(end).unwrap();
    assert_eq!(cpu.steps(), cuda.steps(), "{name}: the steps");
    let (a, b) = (cpu.body_samples(), cuda.body_samples());
    assert_eq!(a.len(), b.len(), "{name}: the body's steps");
    for (x, y) in a.iter().zip(b) {
        assert_eq!(
            body_bits(x),
            body_bits(y),
            "{name}: the body at step {}",
            x.step
        );
    }
    assert_eq!(
        cpu.samples().len(),
        cuda.samples().len(),
        "{name}: the reads"
    );
    for (x, y) in cpu.samples().iter().zip(cuda.samples()) {
        assert_eq!(
            monitor_bits(&x.monitors),
            monitor_bits(&y.monitors),
            "{name}: the read at step {}",
            x.step
        );
    }
    let (sa, sb) = (
        cpu.executor_mut().snapshot(),
        cuda.executor_mut().snapshot(),
    );
    assert_eq!(sa, sb, "{name}: the final state");
    assert_eq!(
        cpu.executor_mut().step_contact(),
        cuda.executor_mut().step_contact(),
        "{name}: the last step's totals"
    );
    let touching = cpu
        .body_samples()
        .iter()
        .filter(|s| s.normal_force > 0.0)
        .count();
    Some(touching)
}

#[test]
fn a_body_striking_a_free_block_is_bit_for_bit_coupled() {
    let fixture = coupling::strike().unwrap();
    if let Some(touching) = coupled_runs_agree("strike", &fixture, 0.01) {
        println!("strike: bit for bit, {touching} steps touching");
        assert!(
            touching > 10,
            "the body touched the block on {touching} steps"
        );
    }
}

#[test]
fn a_heavy_body_bouncing_on_a_pad_is_bit_for_bit_coupled() {
    let fixture = coupling::bounce().unwrap();
    if let Some(touching) = coupled_runs_agree("bounce", &fixture, 1.0) {
        println!("bounce: bit for bit, {touching} steps touching");
        assert!(
            touching > 1000,
            "the body touched the pad on {touching} steps"
        );
    }
}

#[test]
fn the_step_contact_reads_the_cpus_and_set_poses_returns_to_the_track() {
    // One step posed step by step, its totals read, then back on the track.
    let Some(context) = context_or_skip("step contact") else {
        return;
    };
    let fixture = coupling::strike().unwrap();
    let now = sim_soft_explicit::f64::Pose {
        tz: fixture.pose.tz - 0.0007,
        ..fixture.pose
    };
    let next = sim_soft_explicit::f64::Pose {
        tz: now.tz - 0.0001,
        ..now
    };
    let mut cpu = cpu::f32::CpuExecutor::new(&fixture.model, &fixture.obstacle).unwrap();
    let mut cuda = CudaExecutor::new(&context, &fixture.model, &fixture.obstacle).unwrap();
    assert_eq!(
        cuda.step_contact(),
        cpu.step_contact(),
        "zero before a step"
    );
    for executor in [&mut cpu as &mut dyn Executor, &mut cuda] {
        executor.set_step_poses(now, next).unwrap();
        // Anchored against `now`.
        let n = executor.node_count();
        executor.set_state(9.0, &vec![[0.0, 0.0, -1e-4]; n], &vec![[0.0; 3]; n], None);
    }
    let step = |e: &mut dyn Executor, time: f64| {
        e.element_dilations();
        e.gather_volume_changes();
        e.nodal_pressures();
        e.element_forces();
        e.gather_forces();
        e.contact(time, 1.0e-5, 0.0);
        e.integrate(1.0e-5, 0.0);
        e.boundary_conditions(1.0e-5, 0.0);
    };
    step(&mut cpu, 0.0);
    step(&mut cuda, 7.0);
    let totals = cpu.step_contact().unwrap();
    assert!(totals.normal_force > 0.0, "the body presses the block");
    assert_eq!(cuda.step_contact(), Some(totals));
    assert_eq!(cpu.snapshot(), cuda.snapshot());
    for executor in [&mut cpu as &mut dyn Executor, &mut cuda] {
        executor.set_poses(0.0, 1.0, &[now]).unwrap();
    }
    step(&mut cpu, 0.0);
    step(&mut cuda, 0.0);
    assert_eq!(cpu.step_contact(), cuda.step_contact());
    assert_eq!(cpu.monitors(), cuda.monitors());
}

/// The two executors' coupled runs, bit for bit: every body step, every
/// read and the final state.
fn agree<A: Executor, B: Executor>(name: &str, cpu: &mut Stepper<A>, cuda: &mut Stepper<B>) {
    assert_eq!(cpu.steps(), cuda.steps(), "{name}: the steps");
    let (a, b) = (cpu.body_samples(), cuda.body_samples());
    assert_eq!(a.len(), b.len(), "{name}: the body's steps");
    for (x, y) in a.iter().zip(b) {
        assert_eq!(
            body_bits(x),
            body_bits(y),
            "{name}: the body at step {}",
            x.step
        );
    }
    assert_eq!(
        cpu.samples().len(),
        cuda.samples().len(),
        "{name}: the reads"
    );
    for (x, y) in cpu.samples().iter().zip(cuda.samples()) {
        assert_eq!(
            monitor_bits(&x.monitors),
            monitor_bits(&y.monitors),
            "{name}: the read at step {}",
            x.step
        );
    }
    assert_eq!(
        cpu.executor_mut().snapshot(),
        cuda.executor_mut().snapshot(),
        "{name}: the final state"
    );
}

#[test]
fn the_booster_striking_the_10k_pockets_funnel_is_bit_for_bit_coupled() {
    // The catch's own geometry, which the strike and the bounce do not have:
    // the booster's curved field with its finer bricks, many nodes held at
    // once, sticking and slipping. The settled pocket, then the booster let
    // go 5 cm above where the funnel narrows to its radius, at the nominal
    // arrival's 10 m/s. The liner's face slips, then sticks to it and is
    // sheared down, and on the 10k pocket, which grips far too hard (plan
    // §7, R3), the shear throws the booster back up.
    let Some(context) = context_or_skip("the booster striking the funnel") else {
        return;
    };
    let (pit, band, booster) = (Pit::PLAN, Band::PLAN, Booster::PLAN);
    let profile = band.profile(pit).unwrap();
    let pocket = Pocket::new(pit, &profile, PocketMesh::TenK).unwrap();
    let model = pocket.model(plan_liner(), GRAVITY).unwrap();
    let friction = 0.5;
    let obstacle = booster
        .obstacle(booster.upright(0.0, 0.0, pit.depth + 5.0), friction)
        .unwrap();
    let damping = settle_damping(&pocket, &profile, plan_liner());
    let mut on_cpu = Stepper::new(
        cpu::f32::CpuExecutor::new(&model, &obstacle).unwrap(),
        StepperConfig::new(damping),
        0.0,
    );
    let mut on_cuda = Stepper::new(
        CudaExecutor::new(&context, &model, &obstacle).unwrap(),
        StepperConfig::new(damping),
        0.0,
    );
    assert!(settle(&mut on_cpu, 10.0).unwrap());
    let start = on_cpu.time();
    on_cuda.run_until(start).unwrap();

    let touch = band.top(pit) + (booster.radius - band.radius) / band.half_angle.tan();
    let body = RigidBody::new(
        BOOSTER_MASS,
        BOOSTER_TRANSVERSE_INERTIA,
        BOOSTER_AXIAL_INERTIA,
        [0.0, 0.0, -GRAVITY],
    )
    .unwrap();
    let pose = booster.upright(0.0, 0.0, touch + 0.05);
    let mut cpu = Stepper::new(
        on_cpu.into_executor().unwrap(),
        StepperConfig::new(0.0),
        start,
    );
    let mut cuda = Stepper::new(
        on_cuda.into_executor().unwrap(),
        StepperConfig::new(0.0),
        start,
    );
    for stepper in [&mut cpu as &mut dyn Couple, &mut cuda] {
        stepper.start(body, pose);
    }
    // The CPU's run step by step, its nodes' contacts counted.
    let end = start + 0.6;
    let (mut stuck, mut slipped) = (0_usize, 0_usize);
    loop {
        cpu.step().unwrap();
        let outputs = cpu.executor_mut().phase_outputs();
        for (f, &n) in outputs.contact_forces.iter().zip(&outputs.normal_forces) {
            if n > 0.0 {
                let along = (f.iter().map(|c| c * c).sum::<f64>() - n * n)
                    .max(0.0)
                    .sqrt();
                if along < 0.99 * friction * n {
                    stuck += 1;
                } else {
                    slipped += 1;
                }
            }
        }
        if cpu.time() >= end {
            break;
        }
    }
    while cuda.steps() < cpu.steps() {
        cuda.step().unwrap();
    }
    agree("funnel", &mut cpu, &mut cuda);
    let touching = cpu
        .body_samples()
        .iter()
        .filter(|s| s.normal_force > 0.0)
        .count();
    let last = cpu.body_samples().last().unwrap();
    println!(
        "funnel: bit for bit over {} steps, {touching} touching; node-steps stuck {stuck}, \
         slipping {slipped}; at the end {:+.3} m/s, held up by {:.3} of its weight",
        cpu.steps(),
        last.state.velocity[2],
        -last.force[2] / (BOOSTER_MASS * GRAVITY),
    );
    assert!(touching > 100, "the booster touched on {touching} steps");
    assert!(
        stuck > 1000 && slipped > 100,
        "node-steps stuck {stuck}, slipping {slipped}"
    );
}

/// A stepper the booster can be coupled to at rest at a pose.
trait Couple {
    fn start(&mut self, body: RigidBody, pose: sim_soft_explicit::f64::Pose);
}

impl<E: Executor> Couple for Stepper<E> {
    fn start(&mut self, body: RigidBody, pose: sim_soft_explicit::f64::Pose) {
        let state = body.start_state(pose, [0.0, 0.0, -10.0], [0.0; 3], self.dt());
        self.couple(body, state).unwrap();
    }
}
