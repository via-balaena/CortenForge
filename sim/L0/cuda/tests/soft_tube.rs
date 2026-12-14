//! The tube's run, identical (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M5): K2's
//! run on the 10k tube (`sim-soft-explicit`'s `tests/tube_release.rs`), the
//! mandrel inserted over ten shear periods and held, with the measurement
//! window at the end. It goes through `TubeRun::run` on the CPU executor at
//! f32 and on the CUDA executor. Every monitor read, the steps, the step
//! size, the final state and window sums, and the band's reading must match
//! bit for bit.
//!
//! Release only, and in `coverage_skip_binaries`: about 13 000 steps on the
//! CPU. Skips without a CUDA device, unless `CF_REQUIRE_CUDA` is set.

#![cfg(not(debug_assertions))]
#![allow(clippy::unwrap_used, clippy::panic, clippy::cast_precision_loss)]

use sim_cuda::soft::CudaExecutor;
use sim_cuda::test_support::context_or_skip;
use sim_soft_explicit::cpu;
use sim_soft_explicit::fixtures::golden::THICK_TUBE;
use sim_soft_explicit::fixtures::tube::{
    ECOFLEX_00_30_VISCOUS_TIME, Insertion, Mesh, TubeResult, TubeRun,
};

const MU: f64 = 23.0e3;
const DENSITY: f64 = 1070.0;

/// K2's run, as `tube_release` makes it: the worst corner of the 10k tube,
/// frictionless, loaded over 10 axial-shear periods.
fn k2_run() -> TubeRun {
    TubeRun {
        mesh: Mesh::TenK,
        case: THICK_TUBE[1],
        mu: MU,
        viscous_time: ECOFLEX_00_30_VISCOUS_TIME,
        density: DENSITY,
        insertion: Insertion::plan(10.0 * TubeRun::shear_period(MU, DENSITY)),
        window: 0.1,
        friction: 0.0,
        grid_cell: 0.0005,
        stabilization: 0.0,
    }
}

/// Every value a run gives, as bits, by name.
fn bits(result: &TubeResult) -> Vec<(String, Vec<u64>)> {
    let to_bits = |values: &[f64]| values.iter().map(|x| x.to_bits()).collect::<Vec<u64>>();
    let flat = |v: &[[f64; 3]]| {
        v.iter()
            .flatten()
            .map(|x| x.to_bits())
            .collect::<Vec<u64>>()
    };
    let mut out: Vec<(String, Vec<u64>)> = result
        .samples
        .iter()
        .map(|s| {
            let m = &s.monitors;
            let mut values = vec![
                s.time,
                s.dt,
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
            let mut words = to_bits(&values);
            words.extend([m.steps, m.inverted_element_steps, m.coarse_corrections]);
            (format!("read at step {}", s.step), words)
        })
        .collect();
    let s = &result.snapshot;
    out.extend([
        (
            "steps, estimates and the last step".to_string(),
            vec![result.steps, result.estimates, result.dt.to_bits()],
        ),
        ("final displacements".to_string(), flat(&s.displacements)),
        ("final velocities".to_string(), flat(&s.velocities)),
        ("final anchors".to_string(), flat(&s.anchors)),
        (
            "window displacements".to_string(),
            flat(&s.displacement_sums),
        ),
        (
            "window normal forces".to_string(),
            to_bits(&s.normal_force_sums),
        ),
        ("window friction".to_string(), flat(&s.friction_sums)),
        (
            "the band's reading".to_string(),
            to_bits(&[
                result.axial_stretch_error,
                result.reading.axial_stretch,
                result.max_penetration,
            ]),
        ),
    ]);
    out
}

#[test]
fn k2s_run_on_the_10k_tube_matches_the_cpu_bit_for_bit() {
    let Some(context) = context_or_skip("the CUDA soft executor") else {
        return;
    };
    let run = k2_run();
    let started = std::time::Instant::now();
    let cpu = run
        .run(|model, obstacle| cpu::f32::CpuExecutor::new(model, obstacle).unwrap())
        .unwrap();
    let on_cpu = started.elapsed();
    let started = std::time::Instant::now();
    let cuda = run
        .run(|model, obstacle| CudaExecutor::new(&context, model, obstacle).unwrap())
        .unwrap();
    let on_cuda = started.elapsed();
    let (a, b) = (bits(&cpu), bits(&cuda));
    assert_eq!(a.len(), b.len(), "reads");
    let differing: Vec<&str> = a
        .iter()
        .zip(&b)
        .filter(|(x, y)| x.1 != y.1)
        .map(|(x, _)| x.0.as_str())
        .collect();
    assert!(differing.is_empty(), "differ: {differing:?}");
    // In contact over the window, so the contact sums are exercised.
    let last = cpu.samples.last().unwrap().monitors;
    assert!(last.normal_force > 0.0 && last.coarse_corrections > 0);
    let words: usize = a.iter().map(|(_, w)| w.len()).sum();
    println!(
        "{} steps, {} estimates, {} reads: {words} words identical; the CPU at f32 \
         took {on_cpu:.1?}, CUDA {on_cuda:.1?}, building each model and executor included",
        cpu.steps,
        cpu.estimates,
        cpu.samples.len()
    );
}
