//! R3 on CUDA (`docs/SOFT_ROCKET_CATCH_PLAN.md` §7): the pocket settling
//! under its own weight at each of its four sizes, and bit for bit with the
//! CPU executor at f32 on the 10k pocket.
//!
//! Skips without a CUDA device, unless `CF_REQUIRE_CUDA` is set.

#![allow(clippy::unwrap_used, clippy::cast_precision_loss)]

use std::time::Instant;

use sim_cuda::soft::CudaExecutor;
use sim_cuda::test_support::context_or_skip;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::{Executor, Obstacle};
use sim_soft_explicit::fixtures::catch::{
    Band, Booster, GRAVITY, Pit, Pocket, PocketMesh, settle, settle_damping, starting_liner,
};
use sim_soft_explicit::stepping::{Stepper, StepperConfig, gates};
use sim_soft_explicit::{ExplicitModel, f64::Pose};

/// The plan's pocket on `mesh`, its model, the booster held out of reach 5 m
/// above the mouth, and the settle's critical damping.
fn plan_pocket(mesh: PocketMesh) -> (Pocket, ExplicitModel, Obstacle, f64) {
    let pit = Pit::PLAN;
    let profile = Band::PLAN.profile(pit).unwrap();
    let pocket = Pocket::new(pit, &profile, mesh).unwrap();
    let model = pocket.model(starting_liner(), GRAVITY).unwrap();
    let booster = Booster::PLAN;
    let above: Pose = booster.upright(0.0, 0.0, pit.depth + 5.0);
    let obstacle = booster.obstacle(above, 0.5).unwrap();
    let damping = settle_damping(&pocket, &profile, starting_liner());
    (pocket, model, obstacle, damping)
}

#[test]
fn the_10k_pockets_settle_is_bit_for_bit_with_the_cpu() {
    let Some(context) = context_or_skip("the 10k pocket's settle") else {
        return;
    };
    let (_, model, obstacle, damping) = plan_pocket(PocketMesh::TenK);
    let config = StepperConfig::new(damping);
    let mut on_cpu = Stepper::new(
        cpu::f32::CpuExecutor::new(&model, &obstacle).unwrap(),
        config,
        0.0,
    );
    let mut on_cuda = Stepper::new(
        CudaExecutor::new(&context, &model, &obstacle).unwrap(),
        config,
        0.0,
    );
    assert!(settle(&mut on_cpu, 10.0).unwrap());
    let end = on_cpu.time();
    on_cuda.run_until(end).unwrap();
    assert_eq!(on_cpu.steps(), on_cuda.steps());
    assert_eq!(on_cpu.samples().len(), on_cuda.samples().len());
    for (a, b) in on_cpu.samples().iter().zip(on_cuda.samples()) {
        assert_eq!(a.monitors, b.monitors, "the read at step {}", a.step);
    }
    assert_eq!(
        on_cpu.executor_mut().snapshot(),
        on_cuda.executor_mut().snapshot()
    );
    println!(
        "the 10k pocket settled in {} steps ({end:.3} s), bit for bit",
        on_cpu.steps()
    );
}

#[test]
fn each_pocket_settles_to_one_shape_at_two_dampings_with_no_element_inverted() {
    let Some(context) = context_or_skip("the pockets' settles") else {
        return;
    };
    for mesh in [
        PocketMesh::TenK,
        PocketMesh::FiftyK,
        PocketMesh::HundredK,
        PocketMesh::TwoHundredK,
    ] {
        let (pocket, model, obstacle, critical) = plan_pocket(mesh);
        let top = Band::PLAN.top(Pit::PLAN);
        let mut shapes = Vec::new();
        for damping in [critical, 0.5 * critical] {
            let executor = CudaExecutor::new(&context, &model, &obstacle).unwrap();
            let mut stepper = Stepper::new(executor, StepperConfig::new(damping), 0.0);
            let started = Instant::now();
            let calm = settle(&mut stepper, 10.0).unwrap();
            let wall = started.elapsed().as_secs_f64();
            let u = stepper.executor_mut().snapshot().displacements;
            let sag = u.iter().map(|d| -d[2]).fold(0.0, f64::max);
            let band: Vec<f64> = pocket
                .bore_nodes()
                .iter()
                .filter(|(_, z)| *z < top - 0.5 && *z > top - 1.5)
                .map(|(n, _)| -u[*n as usize][2])
                .collect();
            println!(
                "{mesh:?} at {damping:.1} s⁻¹: settled {calm} in {} steps of {:.3e} s ({:.3} s), \
                 {:.0} µs a step; the largest sag {sag:.4} m, the band's face {:.4} m",
                stepper.steps(),
                stepper.dt(),
                stepper.time(),
                1e6 * wall / stepper.steps() as f64,
                band.iter().sum::<f64>() / band.len() as f64,
            );
            assert!(calm, "{mesh:?} did not settle at {damping} s⁻¹");
            assert!(
                !gates::inverted(stepper.samples()),
                "{mesh:?}: an inverted element"
            );
            shapes.push(u);
        }
        let largest = shapes[0]
            .iter()
            .map(|d| d.iter().map(|c| c * c).sum::<f64>().sqrt())
            .fold(0.0, f64::max);
        let apart = shapes[0]
            .iter()
            .zip(&shapes[1])
            .map(|(a, b)| (0..3).map(|c| (a[c] - b[c]).powi(2)).sum::<f64>().sqrt())
            .fold(0.0, f64::max);
        println!(
            "{mesh:?}: the two shapes differ by {:.3e} of the largest displacement",
            apart / largest
        );
        assert!(
            apart < 0.01 * largest,
            "{mesh:?}: the shapes differ by {apart} m"
        );
    }
}
