//! R2's measurement (`docs/SOFT_ROCKET_CATCH_PLAN.md` §6b): what coupling a
//! free body costs a step on the CUDA executor.
//!
//! A coupled step waits for the device: the body's next pose needs the
//! step's contact totals, read back (`Executor::step_contact`), where an
//! uncoupled step is queued and the host goes on. On each tube mesh, the same
//! steps run twice from rest: the mandrel held still on its track, and the
//! mandrel as a free body at the same pose, at rest. The clock runs over
//! `STEPS` steps after `WARM_UP`, monitor reads included, to a final
//! snapshot.
//!
//! `cargo run --release -p sim-cuda --example coupled_timing -- [10k] [50k] [100k]`

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::cast_precision_loss)]

use std::f64::consts::TAU;
use std::time::Instant;

use sim_cuda::soft::CudaExecutor;
use sim_soft_explicit::executor::Executor;
use sim_soft_explicit::fixtures::golden::THICK_TUBE;
use sim_soft_explicit::fixtures::tube::{
    ECOFLEX_00_30_VISCOUS_TIME, Insertion, Mesh, Tube, TubeRun,
};
use sim_soft_explicit::rigid::RigidBody;
use sim_soft_explicit::stepping::{Stepper, StepperConfig};

const MU: f64 = 23.0e3;
const DENSITY: f64 = 1070.0;
/// Steps before the clock starts: the step's graph is captured at the first.
const WARM_UP: u64 = 200;
/// Steps timed.
const STEPS: u64 = 3000;

/// Leg 0's run on `mesh`, as `tube_timing` makes it.
fn leg0_run(mesh: Mesh) -> TubeRun {
    TubeRun {
        mesh,
        case: THICK_TUBE[0],
        mu: MU,
        viscous_time: ECOFLEX_00_30_VISCOUS_TIME,
        density: DENSITY,
        insertion: Insertion::plan(10.0 * TubeRun::shear_period(MU, DENSITY)),
        window: 0.1,
        friction: 0.0,
        grid_cell: Tube::plan(mesh).inner_radius / 20.0,
        stabilization: 0.0,
    }
}

/// Wall time a step over `STEPS` steps after `WARM_UP`, in µs.
fn time_steps<E: Executor>(stepper: &mut Stepper<E>) -> f64 {
    for _ in 0..WARM_UP {
        stepper.step().expect("a warm-up step");
    }
    let _ = stepper.executor_mut().snapshot();
    let started = Instant::now();
    for _ in 0..STEPS {
        stepper.step().expect("a timed step");
    }
    let _ = stepper.executor_mut().snapshot();
    started.elapsed().as_secs_f64() / STEPS as f64 * 1e6
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let wanted = |name: &str| args.is_empty() || args.iter().any(|a| a == name);
    let context = sim_cuda::Context::first().expect("a CUDA device");
    for (name, mesh) in [
        ("10k", Mesh::TenK),
        ("50k", Mesh::FiftyK),
        ("100k", Mesh::HundredK),
    ] {
        if !wanted(name) {
            continue;
        }
        let spec = leg0_run(mesh);
        let tube = Tube::plan(mesh);
        let model = spec.model(&tube).expect("the model");
        let obstacle = spec.obstacle(&tube).expect("the obstacle");
        let start = obstacle.poses[0];
        let damping = 2.0 * 0.05 * (TAU / TubeRun::shear_period(spec.mu, spec.density));
        let config = StepperConfig::new(damping);

        let mut held = CudaExecutor::new(&context, &model, &obstacle).expect("the executor");
        held.set_poses(0.0, 1.0, &[start]).expect("a held track");
        let mut held = Stepper::new(held, config, 0.0);
        let held_time = time_steps(&mut held);

        let free = CudaExecutor::new(&context, &model, &obstacle).expect("the executor");
        let mut free = Stepper::new(free, config, 0.0);
        let body = RigidBody::new(1.0, 1.0e-4, 1.0e-4, [0.0; 3]).expect("the body");
        let state = body.start_state(start, [0.0; 3], [0.0; 3], free.dt());
        free.couple(body, state).expect("a coupled body");
        let free_time = time_steps(&mut free);

        println!(
            "{name:<5} nodes {:>6}  Δt {:.3e} s  held {held_time:>7.2} us/step  coupled {free_time:>7.2} us/step  \
             the coupling {:>6.2} us/step ({:+.0} %)",
            model.node_count(),
            free.dt(),
            free_time - held_time,
            100.0 * (free_time / held_time - 1.0),
        );
    }
}
