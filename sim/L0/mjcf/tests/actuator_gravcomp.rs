//! A joint's `actuatorgravcomp`: its body's gravity compensation reaches the
//! joint through `qfrc_actuator`, as MuJoCo 3.5.0's `mj_fwdActuation` adds
//! it after the transmission (`engine_forward.c:548-562`), past its early
//! return (`:288-291`): with no actuator, or actuation disabled, the joint
//! gets none, through `qfrc_actuator` or `qfrc_passive`. Each value is
//! MuJoCo's for the same document.

#![allow(clippy::expect_used)]

use sim_mjcf::load_model;

/// A hinge whose body's gravity compensation goes to the actuation, and an
/// actuator of no force on it.
const WITH_ACTUATOR: &str = r#"<mujoco><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0 0 0"/></actuator></mujoco>"#;

/// The same hinge with no actuator.
const NO_ACTUATOR: &str = r#"<mujoco><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody></mujoco>"#;

/// [`WITH_ACTUATOR`] with actuation disabled.
const ACTUATION_DISABLED: &str = r#"<mujoco><option><flag actuation="disable"/></option><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0 0 0"/></actuator></mujoco>"#;

/// [`WITH_ACTUATOR`] with gravity disabled.
const GRAVITY_DISABLED: &str = r#"<mujoco><option><flag gravity="disable"/></option><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0 0 0"/></actuator></mujoco>"#;

/// [`WITH_ACTUATOR`] with sleep enabled (its tree awake).
const SLEEP_ENABLED: &str = r#"<mujoco><option><flag sleep="enable"/></option><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0 0 0"/></actuator></mujoco>"#;

/// `qfrc_actuator`, `qfrc_passive` and `qacc` after a forward pass.
fn forces(xml: &str) -> (f64, f64, f64) {
    let model = load_model(xml).expect("loads");
    let mut data = model.make_data();
    data.forward(&model).expect("forward");
    (data.qfrc_actuator[0], data.qfrc_passive[0], data.qacc[0])
}

/// Within 1e-12 of MuJoCo's, relative above 1; false for a `NaN`.
fn close(got: f64, want: f64) -> bool {
    (got - want).abs() <= 1e-12 * want.abs().max(1.0)
}

#[test]
fn an_actuator_takes_the_joints_gravity_compensation() {
    let (actuator, passive, qacc) = forces(WITH_ACTUATOR);
    assert!(close(actuator, -5.886), "qfrc_actuator {actuator}");
    assert!(passive == 0.0, "qfrc_passive {passive}");
    assert!(close(qacc, 0.0), "qacc {qacc}");
}

/// With sleep enabled the routing is MuJoCo's too.
#[test]
fn with_sleep_enabled_an_actuator_takes_it_too() {
    let (actuator, passive, qacc) = forces(SLEEP_ENABLED);
    assert!(close(actuator, -5.886), "qfrc_actuator {actuator}");
    assert!(passive == 0.0, "qfrc_passive {passive}");
    assert!(close(qacc, 0.0), "qacc {qacc}");
}

#[test]
fn with_no_actuator_the_joint_gets_none() {
    for (name, xml) in [
        ("no actuator", NO_ACTUATOR),
        ("actuation disabled", ACTUATION_DISABLED),
    ] {
        let (actuator, passive, qacc) = forces(xml);
        assert!(actuator == 0.0, "{name}: qfrc_actuator {actuator}");
        assert!(passive == 0.0, "{name}: qfrc_passive {passive}");
        assert!(close(qacc, 31.308_510_638_297_87), "{name}: qacc {qacc}");
    }
}

#[test]
fn with_gravity_disabled_there_is_none_to_route() {
    let (actuator, _, qacc) = forces(GRAVITY_DISABLED);
    assert!(actuator == 0.0 && qacc == 0.0, "{actuator} {qacc}");
}

/// A ball joint's three dofs take its gravity compensation, MuJoCo's values
/// for the same document.
#[test]
fn a_ball_joint_takes_its_gravity_compensation_on_each_dof() {
    let xml = r#"<mujoco><worldbody><body pos="0 0 1" gravcomp="1"><joint name="b" type="ball" actuatorgravcomp="true"/><geom size="0.1" pos="0.3 0.1 0" mass="2"/></body><body pos="1 0 1"><joint name="h" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="h"/></actuator></mujoco>"#;
    let model = load_model(xml).expect("loads");
    let mut data = model.make_data();
    data.forward(&model).expect("forward");
    let want = [1.962_000_000_000_000_2, -5.886, 0.0, 0.0];
    for (dof, (&got, want)) in data.qfrc_actuator.iter().zip(want).enumerate() {
        assert!(close(got, want), "dof {dof}: {got} vs MuJoCo {want}");
    }
}

/// MuJoCo computes and routes the compensation under any nonzero gravity
/// (`engine_passive.c:496`, `engine_forward.c:548`): 1e-17 gives MuJoCo's
/// −6.0000000000000004e-18, not 0.
#[test]
fn a_tiny_gravity_is_compensated() {
    let xml = r#"<mujoco><option gravity="0 0 -1e-17"/><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0 0 0"/></actuator></mujoco>"#;
    let model = load_model(xml).expect("loads");
    let mut data = model.make_data();
    data.forward(&model).expect("forward");
    let (got, want) = (data.qfrc_actuator[0], -6.000_000_000_000_000_4e-18);
    assert!(
        (got - want).abs() <= 1e-9 * want.abs(),
        "{got} vs MuJoCo {want}"
    );
}
