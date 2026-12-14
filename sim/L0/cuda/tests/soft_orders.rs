//! Random but legal call orders through the `Executor` trait, the CPU executor
//! at f32 against the CUDA one, compared bit for bit at every read: partial
//! steps, phases repeated or skipped, a contact step that differs from the
//! integrate's, the damping changing, and reads, `set_state`, `set_poses`,
//! `clear_accumulators` and `accumulate` between phases (M5's review, which
//! wrote it as a probe: with the step's check dropped from
//! `Pending::must_launch_before` it fails within seconds).
//!
//! `CF_ORDER_SEEDS` and `CF_ORDER_OPS` set its size: by default 4 seeds of
//! 300 operations on each fixture. Skips without a CUDA device, unless
//! `CF_REQUIRE_CUDA` is set.

// A test: each case is listed in full where it runs, and indices are small.
#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::too_many_lines,
    clippy::too_many_arguments,
    clippy::missing_const_for_fn,
    clippy::float_cmp
)]

use sim_cuda::soft::CudaExecutor;
use sim_cuda::test_support::context_or_skip;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::{Executor, Monitors, PhaseOutputs, Snapshot, TopMode};
use sim_soft_explicit::fixtures::conformance::{self, Fixture};

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

fn flat(v: &[[f64; 3]]) -> Vec<f64> {
    v.iter().flatten().copied().collect()
}

fn snap_values(s: &Snapshot) -> Vec<f64> {
    let mut v = flat(&s.displacements);
    v.extend(flat(&s.velocities));
    v.extend(flat(&s.anchors));
    v.extend(flat(&s.displacement_sums));
    v.extend(&s.normal_force_sums);
    v.extend(flat(&s.friction_sums));
    v.push(s.accumulated_steps as f64);
    v
}

fn out_values(o: &PhaseOutputs) -> Vec<f64> {
    let mut v = o.dilations.clone();
    v.extend(&o.volume_changes);
    v.extend(&o.pressures);
    v.extend(o.element_forces.iter().flatten());
    v.extend(o.element_viscous_forces.iter().flatten());
    v.extend(flat(&o.elastic_forces));
    v.extend(flat(&o.viscous_forces));
    v.extend(flat(&o.contact_forces));
    v.extend(&o.normal_forces);
    v
}

fn mon_values(m: &Monitors) -> Vec<f64> {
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
    values.extend([m.steps, m.inverted_element_steps, m.coarse_corrections].map(|n| n as f64));
    values
}

fn mode_values(t: &TopMode) -> Vec<f64> {
    vec![t.omega_squared, t.damping_quotient]
}

fn differ(a: &[f64], b: &[f64]) -> Option<String> {
    if a.len() != b.len() {
        return Some(format!("len {} vs {}", a.len(), b.len()));
    }
    let n = a
        .iter()
        .zip(b)
        .filter(|(x, y)| x.to_bits() != y.to_bits())
        .count();
    a.iter()
        .zip(b)
        .position(|(x, y)| x.to_bits() != y.to_bits())
        .map(|k| {
            format!(
                "{n} of {} differ, first at {k}: {:e} vs {:e}",
                a.len(),
                a[k],
                b[k]
            )
        })
}

fn phase(e: &mut dyn Executor, k: u64, time: f64, dt: f64, damping: f64) {
    match k {
        0 => e.element_dilations(),
        1 => e.gather_volume_changes(),
        2 => e.nodal_pressures(),
        3 => e.element_forces(),
        4 => e.gather_forces(),
        5 => e.contact(time, dt, damping),
        6 => e.integrate(dt, damping),
        _ => e.boundary_conditions(dt, damping),
    }
}

fn fuzz(context: &sim_cuda::Context, f: &Fixture, seed: u64, ops: usize) -> Vec<String> {
    let mut cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
    let mut cuda = CudaExecutor::new(context, &f.model, &f.obstacle).unwrap();
    let mut rng = Rng(seed);
    let mut log: Vec<String> = Vec::new();
    let moved: Vec<sim_soft_explicit::f64::Pose> = f
        .obstacle
        .poses
        .iter()
        .map(|p| sim_soft_explicit::f64::Pose {
            tz: p.tz + 0.0003,
            ..*p
        })
        .collect();
    for e in [&mut cpu as &mut dyn Executor, &mut cuda] {
        e.set_state(
            f.time,
            &f.displacements,
            &f.velocities,
            f.anchors.as_deref(),
        );
    }
    let mut time = f.time;
    for _ in 0..ops {
        let op = rng.below(20);
        let dts = [f.dt, 0.5 * f.dt];
        let dampings = [f.damping, 0.0, 2.0 * f.damping];
        let dt = dts[rng.below(2) as usize];
        let damping = dampings[rng.below(3) as usize];
        log.push(format!("op {op} dt {dt:e} damping {damping}"));
        let mut reads: Vec<(String, Vec<f64>, Vec<f64>)> = Vec::new();
        match op {
            0..=7 => {
                for e in [&mut cpu as &mut dyn Executor, &mut cuda] {
                    phase(e, op, time, dt, damping);
                }
            }
            8 => {
                cpu.accumulate();
                cuda.accumulate();
            }
            9 => {
                cpu.clear_accumulators();
                cuda.clear_accumulators();
            }
            10 => {
                let (a, b) = (cpu.monitors(), cuda.monitors());
                reads.push(("monitors".into(), mon_values(&a), mon_values(&b)));
            }
            11 => {
                let (a, b) = (cpu.snapshot(), cuda.snapshot());
                reads.push(("snapshot".into(), snap_values(&a), snap_values(&b)));
            }
            12 => {
                let (a, b) = (cpu.phase_outputs(), cuda.phase_outputs());
                reads.push(("outputs".into(), out_values(&a), out_values(&b)));
            }
            13 => {
                let iterations = rng.below(5) as usize;
                let weight = [0.0, 2.0 / dt, 1e30][rng.below(3) as usize];
                let p = cpu.epsilon().sqrt() * cpu.shortest_edge();
                let (a, b) = (
                    cpu.estimate_top_mode(iterations, p, weight),
                    cuda.estimate_top_mode(iterations, p, weight),
                );
                reads.push((
                    format!("estimate {iterations} {weight}"),
                    mode_values(&a),
                    mode_values(&b),
                ));
            }
            14 => {
                let anchors = if rng.below(2) == 0 {
                    None
                } else {
                    f.anchors.clone()
                };
                for e in [&mut cpu as &mut dyn Executor, &mut cuda] {
                    e.set_state(time, &f.displacements, &f.velocities, anchors.as_deref());
                }
            }
            15 => {
                let track = if rng.below(2) == 0 {
                    &moved
                } else {
                    &f.obstacle.poses
                };
                cpu.set_poses(f.obstacle.start, f.obstacle.interval, track)
                    .unwrap();
                cuda.set_poses(f.obstacle.start, f.obstacle.interval, track)
                    .unwrap();
            }
            16 | 17 => {
                let window = rng.below(2) == 0;
                for e in [&mut cpu as &mut dyn Executor, &mut cuda] {
                    for k in 0..8 {
                        phase(e, k, time, dt, damping);
                    }
                    if window {
                        e.accumulate();
                    }
                }
                time += dt;
            }
            18 => {
                // Contact's dt differs from integrate's.
                let other = if dt == f.dt { 0.5 * f.dt } else { f.dt };
                for e in [&mut cpu as &mut dyn Executor, &mut cuda] {
                    for k in 0..5 {
                        phase(e, k, time, dt, damping);
                    }
                    e.contact(time, other, damping);
                    e.integrate(dt, damping);
                    e.boundary_conditions(dt, damping);
                }
                time += dt;
            }
            _ => {
                time += 0.37 * f.dt;
            }
        }
        for (name, a, b) in reads {
            if let Some(d) = differ(&a, &b) {
                let tail = log
                    .iter()
                    .rev()
                    .take(12)
                    .rev()
                    .cloned()
                    .collect::<Vec<_>>()
                    .join(" | ");
                return vec![format!(
                    "{} seed {seed}: {name}: {d}\n   last ops: {tail}",
                    f.name
                )];
            }
        }
    }
    // Final full comparison.
    let (a, b) = (cpu.snapshot(), cuda.snapshot());
    let mut fails = Vec::new();
    if let Some(d) = differ(&snap_values(&a), &snap_values(&b)) {
        fails.push(format!("{} seed {seed}: final snapshot: {d}", f.name));
    }
    let (a, b) = (cpu.monitors(), cuda.monitors());
    if let Some(d) = differ(&mon_values(&a), &mon_values(&b)) {
        fails.push(format!("{} seed {seed}: final monitors: {d}", f.name));
    }
    fails
}

#[test]
fn random_call_orders_match_the_cpu_bit_for_bit() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    let seeds: u64 = std::env::var("CF_ORDER_SEEDS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(4);
    let ops: usize = std::env::var("CF_ORDER_OPS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(300);
    let mut failures = Vec::new();
    for f in conformance::all().unwrap() {
        for seed in 1..=seeds {
            failures.extend(fuzz(
                &context,
                &f,
                seed.wrapping_mul(0x9E37_79B9_7F4A_7C15).wrapping_add(1),
                ops,
            ));
        }
    }
    for f in &failures {
        println!("{f}");
    }
    assert!(failures.is_empty(), "{} failures", failures.len());
}
