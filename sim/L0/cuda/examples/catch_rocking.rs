//! R3's measurement (`docs/SOFT_ROCKET_CATCH_PLAN.md` §9, decision 10): the
//! booster at rest in the band, its rocking frequency and decay.
//!
//! The pocket settles at its own damping. The booster is driven in on a
//! track, its speed rising and falling smoothly to a peak of 1 m/s, until
//! its base is 2.4 m below the band's top, and held there while the liner
//! settles again. Then it is let go as a free body under gravity, with no
//! mass damping, and watched for 5 s. The drive shears the liner down, and
//! the sheared liner pushes the booster back up: let go, it bounces on the
//! liner at the band's rocking frequency, which is what this reads.
//!
//! `cargo run --release -p sim-cuda --example catch_rocking -- [10k] [50k] [100k] [200k] [tau=<s>] [mu=<f>] [hold]`,
//! `tau` the liner's viscous time (Ecoflex 00-30's by default).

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
    Band, Booster, GRAVITY, Pit, Pocket, PocketMesh, liner, settle, settle_damping, starting_liner,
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
/// The steps after the release the roughness and the misses leave out.
const SKIP: usize = 50;
/// The speed under which the booster is at rest (T3, plan §8).
const MOVING: f64 = 0.01;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    // `tau=<s>` sets the liner's viscous time; the starting liner's otherwise.
    let tau = args
        .iter()
        .find_map(|a| a.strip_prefix("tau="))
        .map(|t| t.parse::<f64>().expect("a viscous time in seconds"));
    let material = tau.map_or_else(starting_liner, liner);
    // `mu=<f>` sets the friction; `hold` stops at the hold, with no release.
    let friction = args
        .iter()
        .find_map(|a| a.strip_prefix("mu="))
        .map_or(FRICTION, |m| {
            m.parse::<f64>().expect("a friction coefficient")
        });
    let hold_only = args.iter().any(|a| a == "hold");
    let meshes: Vec<&String> = args
        .iter()
        .filter(|a| !a.starts_with("tau=") && !a.starts_with("mu=") && *a != "hold")
        .collect();
    let wanted = |name: &str| meshes.is_empty() || meshes.iter().any(|a| *a == name);
    let context = sim_cuda::Context::first().expect("a CUDA device");
    let (pit, band, booster) = (Pit::PLAN, Band::PLAN, Booster::PLAN);
    let profile = band.profile(pit).unwrap();
    let weight = BOOSTER_MASS * GRAVITY;
    for (name, mesh) in [
        ("10k", PocketMesh::TenK),
        ("50k", PocketMesh::FiftyK),
        ("100k", PocketMesh::HundredK),
        ("200k", PocketMesh::TwoHundredK),
    ] {
        if !wanted(name) {
            continue;
        }
        let pocket = Pocket::new(pit, &profile, mesh).unwrap();
        let model = pocket.model(material, GRAVITY).unwrap();
        let from = pit.depth + 0.5;
        let to = band.top(pit) - DEPTH_IN_BAND;
        let obstacle = booster
            .obstacle(booster.upright(0.0, 0.0, from), friction)
            .unwrap();
        let damping = settle_damping(&pocket, &profile, material);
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

        if hold_only {
            continue;
        }
        // Let go.
        let executor = stepper
            .into_executor()
            .expect("the held booster's last pose is a sound pose");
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
        let started = std::time::Instant::now();
        free.run_until(hold_end + WATCH).unwrap();
        let wall = started.elapsed().as_secs_f64();
        println!(
            "  coupled: {} steps of {:.3e} s, {:.0} µs a step",
            free.steps(),
            free.dt(),
            1e6 * wall / free.steps() as f64
        );
        report(&free, weight, pose.tz);
    }
}

/// The free booster's motion: its rise, its frequency and decay, how rough
/// its force is from one step to the next, and how far its predictions
/// missed.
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
    // between them, while those peaks are over 1 cm/s: below that, the
    // crossings are the liner's own small motions, not the rocking.
    let crossings: Vec<usize> = (1..v.len())
        .filter(|&i| v[i - 1] < 0.0 && v[i] >= 0.0)
        .collect();
    let peaks: Vec<f64> = crossings
        .windows(2)
        .map(|w| v[w[0]..w[1]].iter().copied().fold(0.0, f64::max))
        .take_while(|&peak| peak > MOVING)
        .collect();
    let cycles = peaks.len();
    // The median cycle: near rest, the liner's own motions can cut one
    // short with a crossing of their own.
    let mut lengths: Vec<f64> = crossings
        .windows(2)
        .take(cycles)
        .map(|w| samples[w[1]].time - samples[w[0]].time)
        .collect();
    lengths.sort_by(f64::total_cmp);
    let period = lengths.get(cycles / 2).copied().unwrap_or(f64::NAN);
    let decay = if cycles > 1 {
        // ξ from the logarithmic decrement per cycle.
        let delta = (peaks[0] / peaks[cycles - 1]).ln() / (cycles - 1) as f64;
        delta / (4.0 * PI * PI + delta * delta).sqrt()
    } else {
        f64::NAN
    };
    // When it last moved at 1 cm/s or more: T3 asks for rest within 5 s.
    let resting = samples
        .iter()
        .rposition(|s| s.state.velocity.iter().map(|c| c * c).sum::<f64>().sqrt() >= MOVING)
        .map_or(0.0, |i| samples[i].time - samples[0].time);
    // Past the release's first steps: the force's roughness, the rms of its
    // second difference over the weight (a smooth 3 Hz swing of 7 times the
    // weight at 1 ms steps has 2e-3; a chatter's is of the weight), and how
    // far the body ended from where the soft body met it.
    let settled = &samples[SKIP.min(samples.len())..];
    let rough = (settled
        .windows(3)
        .map(|w| ((w[2].force[2] - 2.0 * w[1].force[2] + w[0].force[2]) / weight).powi(2))
        .sum::<f64>()
        / settled.len().saturating_sub(2).max(1) as f64)
        .sqrt();
    let miss: Vec<f64> = settled
        .iter()
        .map(|s| {
            let (p, q) = (s.predicted, s.state.pose);
            ((p.tx - q.tx).powi(2) + (p.ty - q.ty).powi(2) + (p.tz - q.tz).powi(2)).sqrt()
        })
        .collect();
    let worst = miss.iter().copied().fold(0.0, f64::max);
    let rms = (miss.iter().map(|m| m * m).sum::<f64>() / miss.len().max(1) as f64).sqrt();
    let last = samples.last().unwrap();
    // The force over the last 0.1 s, against its step-to-step roughness.
    let tail: Vec<f64> = samples
        .iter()
        .filter(|s| s.time > last.time - 0.1)
        .map(|s| s.force[2] / weight)
        .collect();
    let held = tail.iter().sum::<f64>() / tail.len() as f64;
    println!(
        "  let go: lowest {lowest:+.4} m, rises up to {rise:.4} m, at up to {up:.3} m/s; \
         period {period:.3} s ({:.2} Hz), ξ {decay:.4} over {cycles} cycles; \
         under 1 cm/s from {resting:.2} s on; at the end {:+.2e} m/s, held up by {held:.4} of \
         its weight over its last 0.1 s; \
         force roughness {rough:.2e} of the weight; prediction missed by {rms:.2e} m rms, \
         {worst:.2e} m at worst",
        1.0 / period,
        last.state.velocity[2],
    );
}
