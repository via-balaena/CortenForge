//! R3's measurement (`docs/SOFT_ROCKET_CATCH_PLAN.md` §9, decision 10): the
//! booster at rest in the band, its rocking frequency and decay.
//!
//! The pocket settles at its own damping. The booster is driven in on a
//! track, its speed rising and falling smoothly to a peak of 1 m/s, until
//! its base is 2.4 m below the band's top, and held there while the liner
//! settles again. Then it is let go as a free body under gravity, with no
//! mass damping, and watched for 5 s.
//!
//! `cargo run --release -p sim-cuda --example catch_rocking -- [10k] [50k] [100k]`

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss
)]

use std::f64::consts::PI;

use sim_cuda::soft::CudaExecutor;
use sim_soft_explicit::executor::Executor;
use sim_soft_explicit::fixtures::catch::{
    Band, Booster, GRAVITY, Pit, Pocket, PocketMesh, settle, settle_damping, starting_liner,
};
use sim_soft_explicit::fixtures::coupling::{
    BOOSTER_AXIAL_INERTIA, BOOSTER_MASS, BOOSTER_TRANSVERSE_INERTIA,
};
use sim_soft_explicit::rigid::RigidBody;
use sim_soft_explicit::stepping::{Stepper, StepperConfig, gates};

/// Friction between the liner and the booster (plan §4a).
const FRICTION: f64 = 0.5;
/// How far below the band's top the base comes to rest.
const DEPTH_IN_BAND: f64 = 2.4;
/// How long the booster is watched once let go.
const WATCH: f64 = 5.0;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let wanted = |name: &str| args.is_empty() || args.iter().any(|a| a == name);
    let context = sim_cuda::Context::first().expect("a CUDA device");
    let (pit, band, booster) = (Pit::PLAN, Band::PLAN, Booster::PLAN);
    let profile = band.profile(pit).unwrap();
    let weight = BOOSTER_MASS * GRAVITY;
    for (name, mesh) in [
        ("10k", PocketMesh::TenK),
        ("50k", PocketMesh::FiftyK),
        ("100k", PocketMesh::HundredK),
    ] {
        if !wanted(name) {
            continue;
        }
        let pocket = Pocket::new(pit, &profile, mesh).unwrap();
        let model = pocket.model(starting_liner(), GRAVITY).unwrap();
        let from = pit.depth + 0.5;
        let to = band.top(pit) - DEPTH_IN_BAND;
        let obstacle = booster
            .obstacle(booster.upright(0.0, 0.0, from), FRICTION)
            .unwrap();
        let damping = settle_damping(&pocket, &profile, starting_liner());
        let executor = CudaExecutor::new(&context, &model, &obstacle).unwrap();
        let mut stepper = Stepper::new(executor, StepperConfig::new(damping), 0.0);
        assert!(settle(&mut stepper, 10.0).unwrap(), "the pocket settles");

        // In on a track: z(t) = from + (to − from)(1 − cos(πt/T))/2, its
        // peak speed π (from − to) / 2T held to 1 m/s.
        let duration = 0.5 * PI * (from - to);
        let interval = 1e-3;
        let start = stepper.time();
        let samples = (duration / interval).ceil() as usize + 1;
        let track: Vec<_> = (0..samples)
            .map(|s| {
                let t = (s as f64 * interval).min(duration);
                let base = from + (to - from) * 0.5 * (1.0 - (PI * t / duration).cos());
                booster.upright(0.0, 0.0, base)
            })
            .collect();
        stepper
            .executor_mut()
            .set_poses(start, interval, &track)
            .unwrap();
        stepper.run_until(start + duration).unwrap();
        let held = settle(&mut stepper, start + duration + 20.0).unwrap();
        let (dt_held, hold_end) = (stepper.dt(), stepper.time());
        let grip = stepper.executor_mut().step_contact().unwrap();
        println!(
            "{name}: settled, driven in over {duration:.2} s and held ({held}, {:.2} s); the band \
             pushes up {:.3} of the booster's weight, normal force {:.2} MN; step {dt_held:.3e} s; \
             inverted {}",
            hold_end - start - duration,
            -grip.force[2] / weight,
            grip.normal_force / 1e6,
            gates::inverted(stepper.samples()),
        );

        // Let go.
        let executor = stepper.into_executor();
        let mut free = Stepper::new(executor, StepperConfig::new(0.0), hold_end);
        let body = RigidBody::new(
            BOOSTER_MASS,
            BOOSTER_TRANSVERSE_INERTIA,
            BOOSTER_AXIAL_INERTIA,
            [0.0, 0.0, -GRAVITY],
        )
        .unwrap();
        let pose = booster.upright(0.0, 0.0, to);
        let state = body.start_state(pose, [0.0; 3], [0.0; 3], free.dt());
        free.couple(body, state).unwrap();
        free.run_until(hold_end + WATCH).unwrap();
        report(&free, weight, pose.tz);
    }
}

/// The free booster's motion: its rise, its frequency and decay, and how
/// much its force swings from one step to the next.
fn report<E: Executor>(free: &Stepper<E>, weight: f64, start: f64) {
    let samples = free.body_samples();
    let z: Vec<f64> = samples.iter().map(|s| s.state.pose.tz - start).collect();
    let v: Vec<f64> = samples.iter().map(|s| s.state.velocity[2]).collect();
    let lowest = z.iter().copied().fold(f64::INFINITY, f64::min);
    let rise = z
        .iter()
        .enumerate()
        .map(|(i, &h)| h - z[..=i].iter().copied().fold(f64::INFINITY, f64::min))
        .fold(0.0, f64::max);
    let up = v.iter().copied().fold(0.0, f64::max);
    // Upward zero crossings of the velocity, and the velocity's peaks
    // between them.
    let crossings: Vec<usize> = (1..v.len())
        .filter(|&i| v[i - 1] < 0.0 && v[i] >= 0.0)
        .collect();
    let peaks: Vec<f64> = crossings
        .windows(2)
        .map(|w| v[w[0]..w[1]].iter().copied().fold(0.0, f64::max))
        .collect();
    let period = if crossings.len() > 1 {
        (samples[*crossings.last().unwrap()].time - samples[crossings[0]].time)
            / (crossings.len() - 1) as f64
    } else {
        f64::NAN
    };
    let decay = if peaks.len() > 1 && peaks[0] > 0.0 && *peaks.last().unwrap() > 0.0 {
        // ξ from the logarithmic decrement per cycle.
        let delta = (peaks[0] / peaks.last().unwrap()).ln() / (peaks.len() - 1) as f64;
        delta / (4.0 * PI * PI + delta * delta).sqrt()
    } else {
        f64::NAN
    };
    // Step to step: the largest second difference of the force, over the
    // weight. A smooth motion's is small; a chatter's is of the weight.
    let chatter = samples
        .windows(3)
        .map(|w| (w[2].force[2] - 2.0 * w[1].force[2] + w[0].force[2]).abs() / weight)
        .fold(0.0, f64::max);
    // Chatter turns the force back every step: the share of steps whose
    // change in force turns back from the last step's, both over 1 % of the
    // weight. A smooth motion turns back twice a period.
    let turns = samples
        .windows(3)
        .filter(|w| {
            let (a, b) = (w[1].force[2] - w[0].force[2], w[2].force[2] - w[1].force[2]);
            a * b < 0.0 && a.abs() > 0.01 * weight && b.abs() > 0.01 * weight
        })
        .count() as f64
        / samples.len() as f64;
    let last = samples.last().unwrap();
    println!("  the force turns back on {:.2} % of steps", 100.0 * turns);
    println!(
        "  let go: lowest {lowest:+.4} m, rises up to {rise:.4} m, at up to {up:.3} m/s; \
         period {period:.3} s ({:.2} Hz), ξ {decay:.4} over {} cycles; \
         at the end {:+.2e} m/s, held up by {:.4} of its weight; \
         chatter {chatter:.3e} of the weight",
        1.0 / period,
        peaks.len().saturating_sub(1),
        last.state.velocity[2],
        last.force[2] / weight,
    );
}
