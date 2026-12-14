//! The CUDA executor against the CPU executor at f32, bit for bit
//! (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M5): on every conformance fixture,
//! every phase's outputs, the state, the window's sums and the monitors
//! after a step, and the step estimate; and whole runs through the stepping
//! loop, a step at a time as a graph.
//!
//! Each test skips without a CUDA device, unless `CF_REQUIRE_CUDA` is set.

#![allow(clippy::unwrap_used, clippy::panic, clippy::cast_precision_loss)]

use sim_cuda::soft::CudaExecutor;
use sim_cuda::test_support::context_or_skip;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::{Executor, Monitors, PhaseOutputs, Snapshot, TopMode};
use sim_soft_explicit::fixtures::conformance::{self, Fixture};
use sim_soft_explicit::stepping::{Sample, Stepper, StepperConfig};

/// What one step of a fixture gives an executor.
struct Step {
    /// The state set, as the executor holds it.
    before: Snapshot,
    /// Phases 1–6's outputs after phases 1–8.
    outputs: PhaseOutputs,
    /// The state after phases 1–8, and the window's sums of them.
    after: Snapshot,
    /// The monitors read after phases 1–8.
    monitors: Monitors,
    /// The state after phases 1–7 alone, from the same start.
    integrated: Snapshot,
    /// The step estimate at the state set, at a viscous weight of `2/Δt`.
    mode: TopMode,
}

fn set(e: &mut dyn Executor, f: &Fixture) {
    e.set_state(
        f.time,
        &f.displacements,
        &f.velocities,
        f.anchors.as_deref(),
    );
}

fn phases(e: &mut dyn Executor, f: &Fixture, last: usize) {
    let steps: [&dyn Fn(&mut dyn Executor); 8] = [
        &|e| e.element_dilations(),
        &|e| e.gather_volume_changes(),
        &|e| e.nodal_pressures(),
        &|e| e.element_forces(),
        &|e| e.gather_forces(),
        &|e| e.contact(f.time, f.dt, f.damping),
        &|e| e.integrate(f.dt, f.damping),
        &|e| e.boundary_conditions(f.dt, f.damping),
    ];
    for phase in &steps[..last] {
        phase(e);
    }
}

/// One step of `f` on `e` in a window, phases 1–7 again from the same start,
/// and the estimate there. The window first takes the state set and is
/// cleared, so its sums hold the step alone.
fn step(e: &mut dyn Executor, f: &Fixture) -> Step {
    set(e, f);
    e.accumulate();
    e.clear_accumulators();
    let before = e.snapshot();
    phases(e, f, 8);
    e.accumulate();
    let outputs = e.phase_outputs();
    let after = e.snapshot();
    let monitors = e.monitors();
    set(e, f);
    phases(e, f, 7);
    let integrated = e.snapshot();
    set(e, f);
    let perturbation = e.epsilon().sqrt() * e.shortest_edge();
    let mode = e.estimate_top_mode(100, perturbation, 2.0 / f.dt);
    Step {
        before,
        outputs,
        after,
        monitors,
        integrated,
        mode,
    }
}

/// Each array a step gives, by name.
fn arrays(s: &Step) -> Vec<(&'static str, Vec<f64>)> {
    let flat = |v: &[[f64; 3]]| v.iter().flatten().copied().collect::<Vec<f64>>();
    let o = &s.outputs;
    vec![
        (
            "the state set: displacements",
            flat(&s.before.displacements),
        ),
        ("the state set: velocities", flat(&s.before.velocities)),
        ("the state set: anchors", flat(&s.before.anchors)),
        ("1 dilations", o.dilations.clone()),
        ("2 volume changes", o.volume_changes.clone()),
        ("3 pressures", o.pressures.clone()),
        (
            "4 element forces",
            o.element_forces.iter().flatten().copied().collect(),
        ),
        (
            "4 element viscous forces",
            o.element_viscous_forces.iter().flatten().copied().collect(),
        ),
        ("5 elastic forces", flat(&o.elastic_forces)),
        ("5 viscous forces", flat(&o.viscous_forces)),
        ("6 contact forces", flat(&o.contact_forces)),
        ("6 normal forces", o.normal_forces.clone()),
        ("6 anchors", flat(&s.after.anchors)),
        ("7 displacements", flat(&s.integrated.displacements)),
        ("7 velocities", flat(&s.integrated.velocities)),
        ("8 displacements", flat(&s.after.displacements)),
        ("8 velocities", flat(&s.after.velocities)),
        (
            "accumulated displacements",
            flat(&s.after.displacement_sums),
        ),
        (
            "accumulated normal forces",
            s.after.normal_force_sums.clone(),
        ),
        ("accumulated friction", flat(&s.after.friction_sums)),
        ("monitors", monitor_values(&s.monitors)),
        (
            "the estimate",
            vec![s.mode.omega_squared, s.mode.damping_quotient],
        ),
    ]
}

/// Every monitor, as an f64; the counts exactly, being below 2^53.
fn monitor_values(m: &Monitors) -> Vec<f64> {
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

/// Where `a` and `b` first differ in their bits, if they do.
fn first_difference(a: &[f64], b: &[f64]) -> Option<String> {
    if a.len() != b.len() {
        return Some(format!("{} values against {}", a.len(), b.len()));
    }
    let differing = a
        .iter()
        .zip(b)
        .filter(|(x, y)| x.to_bits() != y.to_bits())
        .count();
    a.iter()
        .zip(b)
        .position(|(x, y)| x.to_bits() != y.to_bits())
        .map(|k| {
            format!(
                "{differing} of {} differ, first at {k}: {:e} against {:e}",
                a.len(),
                a[k],
                b[k]
            )
        })
}

#[test]
fn every_phase_and_read_matches_the_cpu_bit_for_bit_on_every_fixture() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    let mut failures = Vec::new();
    for f in conformance::all().unwrap() {
        let mut cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
        let mut cuda = CudaExecutor::new(&context, &f.model, &f.obstacle).unwrap();
        let (c, g) = (step(&mut cpu, &f), step(&mut cuda, &f));
        let mut values = 0;
        for ((name, a), (_, b)) in arrays(&c).into_iter().zip(arrays(&g)) {
            values += a.len();
            if let Some(difference) = first_difference(&a, &b) {
                failures.push(format!("{}, {name}: {difference}", f.name));
            }
        }
        println!("{}: {values} values compared", f.name);
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// Gravity for the bit-for-bit runs under it (`docs/SOFT_ROCKET_CATCH_PLAN.md`
/// R1): about ten times Earth's, and along no axis, so every component of
/// every node's weight is a value the kernels add.
const GRAVITY: [f64; 3] = [17.0, -23.0, -98.1];

/// `f` with gravity.
fn under_gravity(f: Fixture) -> Fixture {
    Fixture {
        model: f.model.with_gravity(GRAVITY).unwrap(),
        ..f
    }
}

#[test]
fn every_phase_and_read_matches_the_cpu_bit_for_bit_under_gravity() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    let mut failures = Vec::new();
    for f in conformance::all().unwrap().into_iter().map(under_gravity) {
        let (differences, step) = compare(&context, &f);
        failures.extend(differences);
        // The CPU's step: the compare above holds the CUDA executor's to it,
        // bit for bit.
        assert!(
            step.monitors.gravity_work != 0.0,
            "{}: gravity did no work on the CPU",
            f.name
        );
        println!("{}: compared under gravity", f.name);
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

#[test]
fn a_run_under_gravity_through_the_stepping_loop_matches_the_cpu_bit_for_bit() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    let mut failures = Vec::new();
    for (f, steps) in [
        (under_gravity(conformance::tube().unwrap()), 1200),
        (under_gravity(conformance::viscous().unwrap()), 600),
    ] {
        let cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
        let cuda = CudaExecutor::new(&context, &f.model, &f.obstacle).unwrap();
        let (a, b) = (
            run(cpu, &f, steps, f.damping),
            run(cuda, &f, steps, f.damping),
        );
        assert_eq!(a.len(), b.len(), "{}: reads", f.name);
        for ((name, x), (_, y)) in a.iter().zip(&b) {
            if let Some(difference) = first_difference(x, y) {
                failures.push(format!("{}, {name}: {difference}", f.name));
            }
        }
        println!(
            "{}: {steps} steps under gravity, {} reads compared",
            f.name,
            a.len() - 7
        );
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// A run's every monitor read and its final state, by bits.
fn run_bits(samples: &[Sample], last: &Snapshot, dt: f64) -> Vec<(String, Vec<f64>)> {
    let mut out: Vec<(String, Vec<f64>)> = samples
        .iter()
        .map(|s| {
            let mut values = vec![s.time, s.dt];
            values.extend(monitor_values(&s.monitors));
            (format!("read at step {}", s.step), values)
        })
        .collect();
    let flat = |v: &[[f64; 3]]| v.iter().flatten().copied().collect::<Vec<f64>>();
    out.push(("final displacements".into(), flat(&last.displacements)));
    out.push(("final velocities".into(), flat(&last.velocities)));
    out.push(("final anchors".into(), flat(&last.anchors)));
    out.push(("window displacements".into(), flat(&last.displacement_sums)));
    out.push((
        "window normal forces".into(),
        last.normal_force_sums.clone(),
    ));
    out.push(("window friction".into(), flat(&last.friction_sums)));
    out.push(("final step".into(), vec![dt]));
    out
}

/// `steps` steps of `f`'s model and obstacle from its state through the
/// stepping loop, a window open over the second half, and the obstacle's
/// track moved 0.2 mm along z at three quarters (as K6's legs change it);
/// every read and the final state.
fn run(e: impl Executor, f: &Fixture, steps: u64, damping: f64) -> Vec<(String, Vec<f64>)> {
    let mut e = e;
    set(&mut e, f);
    let mut stepper = Stepper::new(e, StepperConfig::new(damping), f.time);
    let moved: Vec<sim_soft_explicit::f64::Pose> = f
        .obstacle
        .poses
        .iter()
        .map(|p| sim_soft_explicit::f64::Pose {
            tz: p.tz + 0.0002,
            ..*p
        })
        .collect();
    for k in 0..steps {
        if k == steps / 2 {
            stepper.open_window();
        }
        if k == 3 * steps / 4 {
            stepper
                .executor_mut()
                .set_poses(f.obstacle.start, f.obstacle.interval, &moved)
                .unwrap();
        }
        stepper.step().unwrap();
    }
    let dt = stepper.dt();
    let last = stepper.executor_mut().snapshot();
    run_bits(stepper.samples(), &last, dt)
}

#[test]
fn a_run_through_the_stepping_loop_matches_the_cpu_bit_for_bit() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    // The frictional tube pressed onto its mandrel, and a viscous block, each
    // over a re-estimate of the step (every 500 steps).
    let mut failures = Vec::new();
    for (f, steps) in [
        (conformance::tube().unwrap(), 1200),
        (conformance::viscous().unwrap(), 600),
    ] {
        let cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
        let cuda = CudaExecutor::new(&context, &f.model, &f.obstacle).unwrap();
        let (a, b) = (
            run(cpu, &f, steps, f.damping),
            run(cuda, &f, steps, f.damping),
        );
        assert_eq!(a.len(), b.len(), "{}: reads", f.name);
        for ((name, x), (_, y)) in a.iter().zip(&b) {
            if let Some(difference) = first_difference(x, y) {
                failures.push(format!("{}, {name}: {difference}", f.name));
            }
        }
        println!("{}: {steps} steps, {} reads compared", f.name, a.len() - 7);
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// A fixture from `model` against `obstacle`, deformed by `displacements`,
/// for a step of `f`'s time, step and damping.
fn custom(
    name: &'static str,
    model: sim_soft_explicit::ExplicitModel,
    obstacle: sim_soft_explicit::executor::Obstacle,
    displacements: Vec<[f64; 3]>,
    time: f64,
) -> Fixture {
    Fixture {
        name,
        velocities: conformance::velocities(&model),
        model,
        obstacle,
        time,
        dt: 1e-5,
        damping: 30.0,
        displacements,
        anchors: None,
        shows: |_, _| true,
    }
}

/// The step `f` gives the CPU at f32 and the CUDA executor, compared array
/// by array; the differences, and the CPU's step.
fn compare(context: &sim_cuda::Context, f: &Fixture) -> (Vec<String>, Step) {
    let mut cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
    let mut cuda = CudaExecutor::new(context, &f.model, &f.obstacle).unwrap();
    let (c, g) = (step(&mut cpu, f), step(&mut cuda, f));
    let failures = arrays(&c)
        .into_iter()
        .zip(arrays(&g))
        .filter_map(|((name, a), (_, b))| {
            first_difference(&a, &b).map(|d| format!("{}, {name}: {d}", f.name))
        })
        .collect();
    (failures, c)
}

#[test]
fn inverted_elements_are_counted_as_the_cpu_counts_them() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    // A node of a block pushed 25 mm down through the layer under it: the
    // elements around it turn inside out.
    let model = conformance::block_model((3, 3, 2), |_| conformance::SILICONE, |_| false).unwrap();
    let mut displacements = conformance::deformation(&model, 0.03, 0.01);
    let pushed = model
        .rest_positions()
        .iter()
        .position(|p| {
            (p[0] - 0.01).abs() < 1e-9 && (p[1] - 0.01).abs() < 1e-9 && (p[2] - 0.01).abs() < 1e-9
        })
        .unwrap();
    displacements[pushed][2] -= 0.025;
    let f = custom(
        "a node pushed through",
        model,
        conformance::nowhere(),
        displacements,
        0.0,
    );
    let (failures, cpu) = compare(&context, &f);
    assert!(failures.is_empty(), "{failures:#?}");
    assert!(cpu.monitors.inverted_element_steps > 0, "nothing inverted");
}

#[test]
fn a_contact_past_65_536_surface_nodes_sums_as_the_cpu_sums_it() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    // A slab of 300 × 240 cubes, one thick, so all 145 082 nodes are on its
    // surface, its 72 541 bottom nodes pressed by a floor 0.5 mm up into it:
    // the contact sums span 567 blocks of 256, so each of the 256 lanes that
    // sum the blocks' partials takes two or three.
    let model =
        conformance::block_model((300, 240, 1), |_| conformance::SILICONE, |p| p[2] > 0.005)
            .unwrap();
    let floor = conformance::floor(
        ([-0.02, -0.02, -0.01], [3.02, 2.42, 0.01], 0.01),
        1.0,
        vec![sim_soft_explicit::f64::Pose {
            tz: 0.0005,
            ..conformance::IDENTITY
        }],
        0.3,
    );
    let displacements = conformance::deformation(&model, 3.0, 0.0001);
    let f = custom("a slab on a floor", model, floor, displacements, 0.0);
    let surface = f.model.node_count();
    assert!(surface > 256 * 256, "{surface} surface nodes");
    let (failures, cpu) = compare(&context, &f);
    assert!(failures.is_empty(), "{failures:#?}");
    let in_contact = cpu
        .outputs
        .normal_forces
        .iter()
        .filter(|&&n| n > 0.0)
        .count();
    assert!(in_contact > 256 * 128, "{in_contact} in contact");
}

#[test]
fn a_nan_in_the_state_stops_the_loop_where_it_stops_the_cpus() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    // A NaN on a surface node of the tube: its contact lookups read the grid
    // at a NaN point, where they must stay in bounds, and the next read
    // stops the loop.
    let f = conformance::tube().unwrap();
    let surface = f.model.surface_incidence();
    let node = (0..f.model.node_count())
        .find(|&a| !surface.of(a).is_empty())
        .unwrap();
    let stop = |e: &mut dyn Executor| {
        set(e, &f);
        let mut displacements = f.displacements.clone();
        displacements[node][0] = f64::NAN;
        e.set_state(f.time, &displacements, &f.velocities, None);
    };
    let mut cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
    let mut cuda = CudaExecutor::new(&context, &f.model, &f.obstacle).unwrap();
    let mut stopped_after = Vec::new();
    for e in [&mut cpu as &mut dyn Executor, &mut cuda] {
        stop(e);
        let mut ran = 0;
        let steps = loop {
            phases(e, &f, 8);
            ran += 1;
            let m = e.monitors();
            if !m.finite() {
                break ran;
            }
            assert!(ran < 10, "no NaN in the monitors");
        };
        stopped_after.push(steps);
    }
    assert_eq!(
        stopped_after[0], stopped_after[1],
        "steps to the first non-finite read"
    );
    assert_eq!(stopped_after[0], 1);
}

#[test]
fn an_estimate_that_stops_at_once_matches_the_cpu() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    // Every node held: the start vector is zero, so the iteration stops at its
    // first step with no quotient taken, on the device as on the CPU. Viscous,
    // so the damping quotient is taken of that stopped vector too (0/0, a NaN
    // on both). And zero iterations, where nothing is taken either.
    let model = conformance::block_model(
        (2, 2, 1),
        |_| conformance::material(23.0e3, 0.49, 7.0),
        |_| true,
    )
    .unwrap();
    let f = custom(
        "every node held",
        model,
        conformance::nowhere(),
        vec![[0.0; 3]; 18],
        0.0,
    );
    let mut cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
    let mut cuda = CudaExecutor::new(&context, &f.model, &f.obstacle).unwrap();
    for iterations in [0, 1, 100] {
        let estimates: Vec<TopMode> = [&mut cpu as &mut dyn Executor, &mut cuda]
            .into_iter()
            .map(|e| {
                set(e, &f);
                let perturbation = e.epsilon().sqrt() * e.shortest_edge();
                e.estimate_top_mode(iterations, perturbation, 2.0 / f.dt)
            })
            .collect();
        let same = |a: f64, b: f64| a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan());
        assert!(
            same(estimates[0].omega_squared, estimates[1].omega_squared)
                && same(estimates[0].damping_quotient, estimates[1].damping_quotient),
            "{iterations} iterations: {:?} against {:?}",
            estimates[0],
            estimates[1]
        );
        assert_eq!(estimates[0].omega_squared.to_bits(), 0.0_f64.to_bits());
    }
}

#[test]
fn an_estimate_that_stops_partway_matches_the_cpu() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    // Two ways to stop after the first iteration, found by M6's review:
    // - a perturbation of 1e-12: the shift rounds away, `K v` is zero, and
    //   the second iteration stops at a zero next iterate;
    // - the viscous block at a weight of 1e38: the first next iterate
    //   overflows, its factor is 0, and the second iteration stops at a zero
    //   (or NaN) iterate.
    // Only a stop after the first iteration shows whether the guards keep
    // the quotient and the vector returned; each case must stop that way.
    let same = |a: &TopMode, b: &TopMode| {
        let one = |x: f64, y: f64| x.to_bits() == y.to_bits() || (x.is_nan() && y.is_nan());
        one(a.omega_squared, b.omega_squared) && one(a.damping_quotient, b.damping_quotient)
    };
    let mut cases: Vec<(Fixture, f64, Option<f64>)> = conformance::all()
        .unwrap()
        .into_iter()
        .map(|f| (f, 1e-12, None))
        .collect();
    cases.push((conformance::viscous().unwrap(), 0.0, Some(1e38)));
    let (mut failures, mut stopped_partway) = (Vec::new(), 0);
    for (f, perturbation, weight) in &cases {
        let mut cpu = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
        let mut cuda = CudaExecutor::new(&context, &f.model, &f.obstacle).unwrap();
        set(&mut cpu, f);
        set(&mut cuda, f);
        let perturbation = if *perturbation > 0.0 {
            *perturbation
        } else {
            cpu.epsilon().sqrt() * cpu.shortest_edge()
        };
        let weight = weight.unwrap_or(2.0 / f.dt);
        let mut on_cpu = Vec::new();
        for iterations in [1, 2, 3, 7] {
            let a = cpu.estimate_top_mode(iterations, perturbation, weight);
            let b = cuda.estimate_top_mode(iterations, perturbation, weight);
            if !same(&a, &b) {
                failures.push(format!(
                    "{}, {iterations} iterations: {a:?} against {b:?}",
                    f.name
                ));
            }
            on_cpu.push(a);
        }
        // The second iteration ran (its result is not the first's), and the
        // iteration stopped there (the third and seventh give the second's).
        if !same(&on_cpu[0], &on_cpu[1])
            && same(&on_cpu[1], &on_cpu[2])
            && same(&on_cpu[1], &on_cpu[3])
        {
            stopped_partway += 1;
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
    assert!(
        stopped_partway >= 2,
        "only {stopped_partway} cases stopped partway"
    );
    println!(
        "{stopped_partway} of {} cases stopped partway, all as on the CPU",
        cases.len()
    );
}
