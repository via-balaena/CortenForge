//! The executors' conformance fixtures (`fixtures::conformance`) on the CPU
//! executor at f32 alone: each builds, its step clears its margins, and it
//! shows what it is for. A GPU executor's suite compares against these runs;
//! here they are checked where no GPU is.

#![allow(clippy::unwrap_used)]

use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::Executor;
use sim_soft_explicit::fixtures::conformance::{self, ConformanceError, Fixture};

/// The state the fixture sets, then phases 1–6: the outputs the margins
/// read.
fn margins(f: &Fixture) -> conformance::Margins {
    let mut e = cpu::f32::CpuExecutor::new(&f.model, &f.obstacle).unwrap();
    e.set_state(
        f.time,
        &f.displacements,
        &f.velocities,
        f.anchors.as_deref(),
    );
    let before = e.snapshot();
    e.element_dilations();
    e.gather_volume_changes();
    e.nodal_pressures();
    e.element_forces();
    e.gather_forces();
    e.contact(f.time, f.dt, f.damping);
    conformance::margins(f, &before, &e.phase_outputs())
}

#[test]
fn every_fixture_clears_its_margins_and_shows_what_it_is_for() {
    let all = conformance::all().unwrap();
    assert_eq!(all.len(), 9);
    for f in &all {
        let m = margins(f);
        m.assert_clear(f.name);
        assert!(
            (f.shows)(&f.model, &m),
            "{}: not what it is for, {m:?}",
            f.name
        );
        assert_eq!(f.displacements.len(), f.model.node_count(), "{}", f.name);
        assert_eq!(f.velocities.len(), f.model.node_count(), "{}", f.name);
    }
}

#[test]
#[should_panic(expected = "a node 0e0 m from touching")]
fn a_margin_not_clear_fails_naming_it() {
    let mut m = margins(&conformance::two_materials().unwrap());
    m.touch = 0.0;
    m.assert_clear("a fixture");
}

#[test]
fn a_fixtures_failure_says_what_failed() {
    assert_eq!(
        ConformanceError::Unreached { depth: 0.04 }.to_string(),
        "the insertion never reaches 0.04 m"
    );
    let empty = conformance::block_model((0, 0, 0), |_| conformance::SILICONE, |_| false);
    assert!(matches!(
        empty.map_err(ConformanceError::from),
        Err(ConformanceError::Model(_))
    ));
}
