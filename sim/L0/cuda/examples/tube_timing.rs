//! M6a's timing (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, "M6, extended"): Leg 0's
//! runs (the spike plan's §10a) on the CUDA executor, timed as Leg 0 timed
//! the wgpu executor. The clock runs from the stepping loop's start to the
//! final snapshot, every step, estimate and monitor read included; building
//! the model and the executor (and the JIT) is not.
//!
//! `cargo run --release -p sim-cuda --example tube_timing -- [10k] [50k] [100k] [cpu]`
//!
//! With no arguments it runs all three meshes on CUDA. `cpu` adds the CPU
//! executor at f32 on the 10k tube (set `RAYON_NUM_THREADS` to compare like
//! with like). Each run prints its steps, its wall time a step, simulated
//! over wall time, and where the host's time went: the step estimates, the
//! monitor reads, and the rest (the phases, queued and launched).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::cast_precision_loss)]

use std::f64::consts::TAU;
use std::time::{Duration, Instant};

use sim_cuda::soft::CudaExecutor;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::{
    Executor, HeldMass, Monitors, ObstacleError, PhaseOutputs, Snapshot, StepContact, TopMode,
};
use sim_soft_explicit::f64::Pose;
use sim_soft_explicit::fixtures::golden::THICK_TUBE;
use sim_soft_explicit::fixtures::tube::{
    ECOFLEX_00_30_VISCOUS_TIME, Insertion, Mesh, Tube, TubeRun,
};
use sim_soft_explicit::stepping::{Stepper, StepperConfig};

const MU: f64 = 23.0e3;
const DENSITY: f64 = 1070.0;

/// Leg 0's run on `mesh`: plan §15b's case 0, the tube example's defaults.
fn leg0_run(mesh: Mesh) -> TubeRun {
    let mut insertion = Insertion::plan(10.0 * TubeRun::shear_period(MU, DENSITY));
    insertion.hold = 0.2;
    TubeRun {
        mesh,
        case: THICK_TUBE[0],
        mu: MU,
        viscous_time: ECOFLEX_00_30_VISCOUS_TIME,
        density: DENSITY,
        insertion,
        window: 0.1,
        friction: 0.0,
        grid_cell: Tube::plan(mesh).inner_radius / 20.0,
        stabilization: 0.0,
    }
}

/// An executor whose calls are timed on the host, by kind.
struct Timed<E> {
    inner: E,
    estimates: Duration,
    reads: Duration,
    rest: Duration,
}

impl<E: Executor> Timed<E> {
    fn time<T>(slot: &mut Duration, call: impl FnOnce() -> T) -> T {
        let started = Instant::now();
        let out = call();
        *slot += started.elapsed();
        out
    }
}

impl<E: Executor> Executor for Timed<E> {
    fn node_count(&self) -> usize {
        self.inner.node_count()
    }
    fn shortest_edge(&self) -> f64 {
        self.inner.shortest_edge()
    }
    fn epsilon(&self) -> f64 {
        self.inner.epsilon()
    }
    fn set_state(
        &mut self,
        time: f64,
        displacements: &[[f64; 3]],
        velocities: &[[f64; 3]],
        anchors: Option<&[[f64; 3]]>,
    ) {
        Self::time(&mut self.rest, || {
            self.inner
                .set_state(time, displacements, velocities, anchors);
        });
    }
    fn set_poses(
        &mut self,
        start: f64,
        interval: f64,
        poses: &[Pose],
    ) -> Result<(), ObstacleError> {
        self.inner.set_poses(start, interval, poses)
    }
    fn set_step_poses(&mut self, now: Pose, next: Pose) -> Result<(), ObstacleError> {
        self.inner.set_step_poses(now, next)
    }
    fn step_contact(&mut self) -> Option<StepContact> {
        Self::time(&mut self.rest, || self.inner.step_contact())
    }
    fn held_mass(&mut self, time: f64, dt: f64, damping: f64) -> Option<HeldMass> {
        Self::time(&mut self.rest, || self.inner.held_mass(time, dt, damping))
    }
    fn element_dilations(&mut self) {
        Self::time(&mut self.rest, || self.inner.element_dilations());
    }
    fn gather_volume_changes(&mut self) {
        Self::time(&mut self.rest, || self.inner.gather_volume_changes());
    }
    fn nodal_pressures(&mut self) {
        Self::time(&mut self.rest, || self.inner.nodal_pressures());
    }
    fn element_forces(&mut self) {
        Self::time(&mut self.rest, || self.inner.element_forces());
    }
    fn gather_forces(&mut self) {
        Self::time(&mut self.rest, || self.inner.gather_forces());
    }
    fn contact(&mut self, time: f64, dt: f64, damping: f64) {
        Self::time(&mut self.rest, || self.inner.contact(time, dt, damping));
    }
    fn integrate(&mut self, dt: f64, damping: f64) {
        Self::time(&mut self.rest, || self.inner.integrate(dt, damping));
    }
    fn boundary_conditions(&mut self, dt: f64, damping: f64) {
        Self::time(&mut self.rest, || {
            self.inner.boundary_conditions(dt, damping);
        });
    }
    fn accumulate(&mut self) {
        Self::time(&mut self.rest, || self.inner.accumulate());
    }
    fn clear_accumulators(&mut self) {
        Self::time(&mut self.rest, || self.inner.clear_accumulators());
    }
    fn monitors(&mut self) -> Monitors {
        Self::time(&mut self.reads, || self.inner.monitors())
    }
    fn snapshot(&mut self) -> Snapshot {
        Self::time(&mut self.reads, || self.inner.snapshot())
    }
    fn phase_outputs(&mut self) -> PhaseOutputs {
        Self::time(&mut self.reads, || self.inner.phase_outputs())
    }
    fn estimate_top_mode(
        &mut self,
        iterations: usize,
        perturbation: f64,
        viscous_weight: f64,
    ) -> TopMode {
        Self::time(&mut self.estimates, || {
            self.inner
                .estimate_top_mode(iterations, perturbation, viscous_weight)
        })
    }
}

/// Leg 0's run on `executor`, timed; prints one line.
fn run<E: Executor>(label: &str, run: &TubeRun, executor: E) {
    let damping = 2.0 * 0.05 * (TAU / TubeRun::shear_period(run.mu, run.density));
    let timed = Timed {
        inner: executor,
        estimates: Duration::ZERO,
        reads: Duration::ZERO,
        rest: Duration::ZERO,
    };
    let started = Instant::now();
    let mut stepper = Stepper::new(timed, StepperConfig::new(damping), 0.0);
    let window = run.insertion.end() - run.window;
    stepper.run_until(window).expect("the run up to the window");
    stepper.open_window();
    stepper.run_until(run.insertion.end()).expect("the window");
    stepper.close_window();
    let _snapshot = stepper.executor_mut().snapshot();
    let wall = started.elapsed().as_secs_f64();
    let steps = stepper.steps() as f64;
    let per_step = |seconds: f64| seconds / steps * 1e6;
    let t = stepper.executor();
    println!(
        "{label:<14} steps {:>6}  estimates {:>3}  wall {wall:>7.3} s  {:>7.2} us/step  \
         simulated/wall {:>5.3}  |  host: estimates {:>6.2}  reads {:>6.2}  phases {:>6.2} us/step",
        stepper.steps(),
        stepper.estimates(),
        per_step(wall),
        stepper.time() / wall,
        per_step(t.estimates.as_secs_f64()),
        per_step(t.reads.as_secs_f64()),
        per_step(t.rest.as_secs_f64()),
    );
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let all = args.is_empty();
    let wanted = |name: &str| all || args.iter().any(|a| a == name);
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
        let cuda = CudaExecutor::new(&context, &model, &obstacle).expect("the CUDA executor");
        run(&format!("{name} cuda"), &spec, cuda);
        if name == "10k" && args.iter().any(|a| a == "cpu") {
            let cpu = cpu::f32::CpuExecutor::new(&model, &obstacle).expect("the CPU executor");
            run(&format!("{name} cpu f32"), &spec, cpu);
        }
    }
}
