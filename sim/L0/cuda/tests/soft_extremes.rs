//! Extreme states, steps, damping and obstacles through the safe API, the CPU
//! executor at f32 against the CUDA one (M5's review, which wrote it as a
//! probe):
//!
//! - `NaN`, infinities, values past f32's range, subnormals and `−0` in a
//!   node's displacement or velocity, or in every displacement;
//! - a step of 0, negative, `NaN`, infinite, subnormal or huge, and damping
//!   `NaN`, infinite, negative or huge;
//! - obstacles `check_obstacle` accepts at f64 that narrow badly at f32: a
//!   cell of 1e-50 or 1e300, an origin or pose at 1e300, friction of 1e300.
//!
//! After two steps every read must agree value for value. A `NaN` matches a
//! `NaN` whatever its bits: x86 and PTX make different `NaN`s, which the
//! executor's contract sets aside. The device must not fault: a read past a
//! buffer would. Skips without a CUDA device, unless `CF_REQUIRE_CUDA` is set.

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
use sim_soft_explicit::executor::{Executor, Monitors, Obstacle, PhaseOutputs, Snapshot};
use sim_soft_explicit::fixtures::conformance::{self, Fixture};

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

/// (bit differences, differences that are not `NaN` against `NaN`, first such).
fn differ(a: &[f64], b: &[f64]) -> (usize, usize, Option<String>) {
    let bits = a
        .iter()
        .zip(b)
        .filter(|(x, y)| x.to_bits() != y.to_bits())
        .count();
    let real: Vec<usize> = a
        .iter()
        .zip(b)
        .enumerate()
        .filter(|(_, (x, y))| x.to_bits() != y.to_bits() && !(x.is_nan() && y.is_nan()))
        .map(|(k, _)| k)
        .collect();
    let first = real.first().map(|&k| {
        format!(
            "at {k}: {:e} ({:#x}) vs {:e} ({:#x})",
            a[k],
            a[k].to_bits(),
            b[k],
            b[k].to_bits()
        )
    });
    (bits, real.len(), first)
}

fn run_case(
    context: &sim_cuda::Context,
    name: &str,
    f: &Fixture,
    obstacle: &Obstacle,
    displacements: &[[f64; 3]],
    velocities: &[[f64; 3]],
    dt: f64,
    damping: f64,
    report: &mut Vec<String>,
) {
    let mut cpu = cpu::f32::CpuExecutor::new(&f.model, obstacle).unwrap();
    let mut cuda = CudaExecutor::new(context, &f.model, obstacle).unwrap();
    let mut results: Vec<Vec<(String, Vec<f64>)>> = Vec::new();
    for e in [&mut cpu as &mut dyn Executor, &mut cuda] {
        let mut r = Vec::new();
        e.set_state(f.time, displacements, velocities, None);
        r.push(("set".to_string(), snap_values(&e.snapshot())));
        for _ in 0..2 {
            e.element_dilations();
            e.gather_volume_changes();
            e.nodal_pressures();
            e.element_forces();
            e.gather_forces();
            e.contact(f.time, dt, damping);
            e.integrate(dt, damping);
            e.boundary_conditions(dt, damping);
            e.accumulate();
        }
        r.push(("outputs".to_string(), out_values(&e.phase_outputs())));
        r.push(("snapshot".to_string(), snap_values(&e.snapshot())));
        r.push(("monitors".to_string(), mon_values(&e.monitors())));
        let p = e.epsilon().sqrt() * e.shortest_edge();
        let t = e.estimate_top_mode(5, p, 2.0 / f.dt);
        r.push((
            "estimate".to_string(),
            vec![t.omega_squared, t.damping_quotient],
        ));
        results.push(r);
    }
    for ((what, a), (_, b)) in results[0].iter().zip(&results[1]) {
        let (bits, real, first) = differ(a, b);
        if real > 0 {
            report.push(format!(
                "{name} [{}]: {what}: {real} values differ, {} first",
                f.name,
                first.unwrap_or_default()
            ));
        } else if bits > 0 {
            println!("{name} [{}]: {what}: {bits} NaNs with other bits", f.name);
        }
    }
}

#[test]
fn extreme_inputs_agree_with_the_cpu_nan_bits_aside() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    let mut report = Vec::new();
    let specials: [(&str, f64); 10] = [
        ("nan", f64::NAN),
        ("+inf", f64::INFINITY),
        ("-inf", f64::NEG_INFINITY),
        ("1e30", 1e30),
        ("-1e30", -1e30),
        ("f32 subnormal", 1e-40),
        ("-0", -0.0),
        ("f64 tiny", 1e-320),
        ("past f32 max", 1e39),
        ("3e38", 3e38),
    ];
    for f in [
        conformance::tube().unwrap(),
        conformance::fine_grid().unwrap(),
        conformance::viscous().unwrap(),
        conformance::moving_and_turning().unwrap(),
    ] {
        let surface = f.model.surface_incidence();
        let node = (0..f.model.node_count())
            .find(|&a| !surface.of(a).is_empty())
            .unwrap();
        for (label, x) in specials {
            for which in 0..2 {
                let mut d = f.displacements.clone();
                let mut v = f.velocities.clone();
                if which == 0 {
                    d[node][1] = x;
                } else {
                    v[node][2] = x;
                }
                let name = format!(
                    "{} {label}",
                    if which == 0 {
                        "displacement"
                    } else {
                        "velocity"
                    }
                );
                run_case(
                    &context,
                    &name,
                    &f,
                    &f.obstacle,
                    &d,
                    &v,
                    f.dt,
                    f.damping,
                    &mut report,
                );
            }
            // The whole state.
            let d: Vec<[f64; 3]> = f.displacements.iter().map(|_| [x, x, x]).collect();
            run_case(
                &context,
                &format!("all {label}"),
                &f,
                &f.obstacle,
                &d,
                &f.velocities,
                f.dt,
                f.damping,
                &mut report,
            );
        }
        for (label, dt, damping) in [
            ("dt 0", 0.0, f.damping),
            ("dt -", -f.dt, f.damping),
            ("dt nan", f64::NAN, f.damping),
            ("dt inf", f64::INFINITY, f.damping),
            ("dt f32 subnormal", 1e-45, f.damping),
            ("dt 1e30", 1e30, f.damping),
            ("damping nan", f.dt, f64::NAN),
            ("damping inf", f.dt, f64::INFINITY),
            ("damping -", f.dt, -30.0),
            ("damping 1e39", f.dt, 1e39),
        ] {
            run_case(
                &context,
                label,
                &f,
                &f.obstacle,
                &f.displacements,
                &f.velocities,
                dt,
                damping,
                &mut report,
            );
        }
        // Obstacles that check_obstacle accepts at f64 but narrow badly.
        let mut tiny_cell = f.obstacle.clone();
        tiny_cell.grid.cell_size = 1e-50;
        let mut far = f.obstacle.clone();
        far.grid.origin_x = 1e300;
        let mut big_cell = f.obstacle.clone();
        big_cell.grid.cell_size = 1e300;
        let mut huge_friction = f.obstacle.clone();
        huge_friction.friction = 1e300;
        let mut far_pose = f.obstacle.clone();
        for p in &mut far_pose.poses {
            p.tx = 1e300;
        }
        let mut tiny_interval = f.obstacle.clone();
        tiny_interval.interval = 1e-300;
        for (label, o) in [
            ("cell 1e-50", tiny_cell),
            ("origin 1e300", far),
            ("cell 1e300", big_cell),
            ("friction 1e300", huge_friction),
            ("pose tx 1e300", far_pose),
            ("interval 1e-300", tiny_interval),
        ] {
            // Each is accepted, so the executors must take it.
            sim_soft_explicit::executor::check_obstacle(&o).unwrap();
            run_case(
                &context,
                label,
                &f,
                &o,
                &f.displacements,
                &f.velocities,
                f.dt,
                f.damping,
                &mut report,
            );
        }
    }
    assert!(report.is_empty(), "{report:#?}");
}
