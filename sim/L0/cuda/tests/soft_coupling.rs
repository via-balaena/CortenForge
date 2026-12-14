//! The coupling on CUDA (`docs/SOFT_ROCKET_CATCH_PLAN.md` §6, R2): a free
//! body coupled to the soft body as its obstacle, bit for bit with the CPU
//! executor at f32.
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
use sim_soft_explicit::fixtures::coupling::{self, Coupled};
use sim_soft_explicit::rigid::BodySample;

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
