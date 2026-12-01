//! A joint's `springdamper` (time constant, damping ratio), as MuJoCo 3.5.0
//! reads, checks and compiles it: read on a body's joint and a class's, the
//! pair checked first among the joint's faults (`mjCJoint::Compile`,
//! `user_objects.cc:2888-2891`), and the joint's stiffness and damping made
//! from its dofs' `dof_invweight0` after `mj_setConst` (`AutoSpringDamper`,
//! `user_model.cc:2337-2373`, `:5128-5129`). Each value is MuJoCo's for the
//! same document (measured 2026-12-01); the trajectories are the census's.

#![allow(clippy::expect_used, clippy::unreadable_literal)]

use sim_mjcf::load_model;

/// `(case, document, MuJoCo's jnt_stiffness, MuJoCo's dof_damping)`.
const LOADS: &[(&str, &str, &[f64], &[f64])] = &[
    (
        "hinge",
        // a hinge
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[39.37462792499209],
        &[7.874925584998419],
    ),
    (
        "slide",
        // a slide
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="slide" axis="1 0 0" springdamper="0.2 0.5"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        &[418.87902047863906],
        &[41.88790204786391],
    ),
    (
        "ball",
        // a ball: each dof the damping
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="ball" springdamper="0.1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[4.632309167646127],
        &[0.9264618335292255, 0.9264618335292255, 0.9264618335292255],
    ),
    (
        "free",
        // a free joint: the mean over its six dofs' inverse weights
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="free" springdamper="0.3 0.7"/><geom size="0.1 0.2 0.3" type="box"/></body></worldbody></mujoco>"#,
        &[56.26107301767628],
        &[
            16.540755467196828,
            16.540755467196828,
            16.540755467196828,
            16.540755467196828,
            16.540755467196828,
            16.540755467196828,
        ],
    ),
    (
        "chain",
        // two hinges in a chain
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" springdamper="0.05 0.3"/><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody></mujoco>"#,
        &[43.83078771731793, 248.12370041721684],
        &[8.766157543463587, 2.2331133037549513],
    ),
    (
        "class",
        // a class's
        r#"<mujoco><default><default class="k"><joint springdamper="0.1 1"/></default></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" class="k"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[39.37462792499209],
        &[7.874925584998419],
    ),
    (
        "overwrites_written",
        // over a written stiffness and damping
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1" stiffness="5" damping="3"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[39.37462792499209],
        &[7.874925584998419],
    ),
    (
        "zero_pair",
        // `0 0`: none, the written values kept
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0 0" stiffness="5" damping="3"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[5.0],
        &[3.0],
    ),
    (
        "armature",
        // with armature
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1" armature="0.05"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[44.37462792499208],
        &[8.874925584998419],
    ),
    (
        "implicitfast",
        // under implicitfast
        r#"<mujoco><option integrator="implicitfast"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[39.37462792499209],
        &[7.874925584998419],
    ),
    (
        "springref",
        // with a springref
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1" springref="0.4"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[39.37462792499209],
        &[7.874925584998419],
    ),
    (
        "in_free_body",
        // a hinge below a free body
        r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><body pos="0 0 -0.4"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1"/><geom size="0.05" pos="0 0 -0.2"/></body></body></worldbody></mujoco>"#,
        &[0.0, 0.19460668373511766],
        &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.038921336747023534],
    ),
    (
        "root_default",
        // the root class's
        r#"<mujoco><default><joint springdamper="0.1 1"/></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[39.37462792499209],
        &[7.874925584998419],
    ),
    (
        "class_zero_overrides",
        // a joint's `0 0` over its class's pair
        r#"<mujoco><default><default class="k"><joint springdamper="0.1 1"/></default></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" class="k" springdamper="0 0"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[0.0],
        &[0.0],
    ),
    (
        "euler",
        // under Euler
        r#"<mujoco><option integrator="Euler"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[39.37462792499209],
        &[7.874925584998419],
    ),
    (
        "nested_inherit",
        // a child class's pair, its parent's
        r#"<mujoco><default><default class="p"><joint springdamper="0.4 0.5" stiffness="3"/><default class="c"><joint damping="7"/></default></default></default><worldbody><geom type="plane" size="5 5 .1"/><body pos="0 0 2"><joint class="c" type="hinge"/><geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.05"/></body></worldbody></mujoco>"#,
        &[0.11126473981463852],
        &[0.02225294796292771],
    ),
    (
        "tiny_values",
        // a time constant and a ratio of 1e-20: each divisor at least mjMINVAL
        r#"<mujoco><default></default><worldbody><geom type="plane" size="5 5 .1"/><body pos="0 0 2"><joint type="hinge" springdamper="1e-20 1"/><geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.05"/></body><body pos="1 0 2"><joint type="hinge" springdamper="1 1e-20"/><geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.05"/></body></worldbody></mujoco>"#,
        &[4450589592585.542, 4450589592585.542],
        &[8901179185171.084, 0.008901179185171084],
    ),
];

/// `(case, document, this crate's words, MuJoCo's)`: MuJoCo's own for the
/// pair's check; for a count, this crate's words for every attribute of a
/// fixed count (both refuse).
const REFUSED: &[(&str, &str, &str, &str)] = &[
    (
        "zero_ratio",
        // a ratio of 0
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 0"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        "when defined, springdamper values must be positive in joint",
        "when defined, springdamper values must be positive in joint",
    ),
    (
        "negative_time",
        // a negative time constant
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="-0.1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        "when defined, springdamper values must be positive in joint",
        "when defined, springdamper values must be positive in joint",
    ),
    (
        "one_value",
        // one value
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        "expected exactly 2 values, found 1 in attribute 'springdamper'",
        "attribute 'springdamper' does not have enough data",
    ),
    (
        "three_values",
        // three values
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0.1 1 2"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        "expected exactly 2 values, found 3 in attribute 'springdamper'",
        "attribute 'springdamper' has too much data",
    ),
    (
        "zero_time",
        // a time constant of 0
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" springdamper="0 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        "when defined, springdamper values must be positive in joint",
        "when defined, springdamper values must be positive in joint",
    ),
    (
        "before_a_backwards_range",
        // checked before the joint's range
        r#"<mujoco><default></default><worldbody><geom type="plane" size="5 5 .1"/><body pos="0 0 2" ><joint type="hinge" springdamper="-1 1" limited="true" range="1 0"/><geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.05"/></body></worldbody></mujoco>"#,
        "when defined, springdamper values must be positive in joint",
        "when defined, springdamper values must be positive in joint",
    ),
    (
        "read_after_limited",
        // read after `limited`, as MuJoCo's `OneJoint`: its fault named
        r#"<mujoco><default></default><worldbody><geom type="plane" size="5 5 .1"/><body pos="0 0 2" ><joint type="hinge" springdamper="1" limited="maybe"/><geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.05"/></body></worldbody></mujoco>"#,
        "invalid keyword \"maybe\" in attribute 'limited'",
        "invalid keyword: 'maybe'",
    ),
];

/// Within 1e-12 of MuJoCo's, relative above 1; false for a `NaN`.
fn close(got: &[f64], want: &[f64]) -> bool {
    got.len() == want.len()
        && got
            .iter()
            .zip(want)
            .all(|(g, w)| (g - w).abs() <= 1e-12 * w.abs().max(1.0))
}

#[test]
fn each_joints_stiffness_and_damping_is_mujocos() {
    let mut differ = Vec::new();
    for &(case, xml, stiffness, damping) in LOADS {
        let model = load_model(xml).expect(case);
        if !close(&model.jnt_stiffness, stiffness) || !close(&model.dof_damping, damping) {
            differ.push(format!(
                "{case}: jnt_stiffness {:?} (MuJoCo {stiffness:?}), dof_damping {:?} (MuJoCo {damping:?})",
                model.jnt_stiffness, model.dof_damping
            ));
        }
    }
    assert!(differ.is_empty(), "{}", differ.join("\n"));
}

#[test]
fn each_fault_is_mujocos() {
    let mut missed = Vec::new();
    for &(case, xml, words, mujoco) in REFUSED {
        let error = load_model(xml)
            .err()
            .map(|e| e.to_string())
            .unwrap_or_default();
        if !error.contains(words) {
            missed.push(format!(
                "{case}: {error} (expected {words}; MuJoCo: {mujoco})"
            ));
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// Under this crate's `implicitspringdamper` integrator (an extension,
/// `D-IMPLICITSPRINGDAMPER`), whose implicit parameters come from the joint's
/// stiffness and damping, a spring made from `springdamper` steps as the same
/// stiffness and damping written, bit for bit.
#[test]
fn the_implicit_integrator_takes_the_made_spring() {
    let pendulum = |joint: &str| {
        format!(
            r#"<mujoco><option integrator="implicitspringdamper"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" {joint}/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#
        )
    };
    let made = load_model(&pendulum(r#"springdamper="0.1 1""#)).expect("made");
    let (k, d) = (made.jnt_stiffness[0], made.dof_damping[0]);
    let written =
        load_model(&pendulum(&format!(r#"stiffness="{k:?}" damping="{d:?}""#))).expect("written");
    let run = |model: &sim_core::Model| {
        let mut data = model.make_data();
        data.qpos[0] = 0.3;
        for _ in 0..20 {
            data.step(model).expect("step");
        }
        (data.qpos[0].to_bits(), data.qvel[0].to_bits())
    };
    assert_eq!(run(&made), run(&written));
}
