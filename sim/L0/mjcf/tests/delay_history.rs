//! An actuator's and a sensor's delay and history as MuJoCo 3.5.0's compiler
//! checks and compiles them (Rigid-loading RL-12b, book L48, ledger L34's
//! sim-mjcf half), and a joint sensor's joint type (ledger L392): each
//! document of RL-12b's start set measured on MuJoCo 3.5.0, by path, in its
//! own process (2026-12-04).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// `(what, document, MuJoCo 3.5.0's reason, this crate's error)`: MuJoCo
/// refuses each for a history or joint-type fault, or for another fault
/// beside one (`mjCActuator::Compile`'s and `mjCSensor::Compile`'s order,
/// actuators before sensors), and this crate names the same fault of the
/// same element.
const REFUSED: &[(&str, &str, &str, &str)] = &[
    (
        "delay no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" delay="0.01"/></actuator></mujoco>"#,
        "setting delay > 0 without a history buffer",
        "invalid delay on <actuator>: setting delay > 0 without a history buffer (actuator #0)",
    ),
    (
        "cap over",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="16777217"/></actuator></mujoco>"#,
        "at most 2^24 samples in history buffer, got 16777217",
        "invalid nsample on <actuator>: at most 2^24 samples in history buffer, got 16777217 (actuator #0)",
    ),
    (
        "ctrlrange and delay no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" ctrllimited="true" ctrlrange="1 0" delay="0.01"/></actuator></mujoco>"#,
        "invalid control range for actuator",
        "invalid ctrlrange on <actuator>: invalid control range for actuator (actuator #0)",
    ),
    (
        "ctrlrange and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" ctrllimited="true" ctrlrange="1 0" nsample="16777217"/></actuator></mujoco>"#,
        "invalid control range for actuator",
        "invalid ctrlrange on <actuator>: invalid control range for actuator (actuator #0)",
    ),
    (
        "neg delay then no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="-0.01"/><motor joint="s" delay="0.01"/></actuator></mujoco>"#,
        "setting delay > 0 without a history buffer",
        "invalid delay on <actuator>: setting delay > 0 without a history buffer (actuator #1)",
    ),
    (
        "over buffer then cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.03"/><motor joint="s" nsample="16777217"/></actuator></mujoco>"#,
        "at most 2^24 samples in history buffer, got 16777217",
        "invalid nsample on <actuator>: at most 2^24 samples in history buffer, got 16777217 (actuator #1)",
    ),
    (
        "delay no buffer and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" delay="0.01" nsample="0"/><motor joint="s" nsample="16777217"/></actuator></mujoco>"#,
        "setting delay > 0 without a history buffer",
        "invalid delay on <actuator>: setting delay > 0 without a history buffer (actuator #0)",
    ),
    (
        "positive phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" interval="0.03 0.01"/></sensor></mujoco>"#,
        "positive phase in sensor",
        "positive phase in sensor (sensor #0)",
    ),
    (
        "phase minus period",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" interval="0.03 -0.03"/></sensor></mujoco>"#,
        "phase must be greater than -period in sensor",
        "phase must be greater than -period in sensor (sensor #0)",
    ),
    (
        "phase below minus period",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" interval="0.03 -0.04"/></sensor></mujoco>"#,
        "phase must be greater than -period in sensor",
        "phase must be greater than -period in sensor (sensor #0)",
    ),
    (
        "negative interval",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" interval="-0.03"/></sensor></mujoco>"#,
        "negative interval in sensor",
        "negative interval in sensor (sensor #0)",
    ),
    (
        "cap over",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="16777217"/></sensor></mujoco>"#,
        "at most 2^24 samples in sensor history buffer, got 16777217",
        "at most 2^24 samples in sensor history buffer, got 16777217 (sensor #0)",
    ),
    (
        "delay no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" delay="0.01"/></sensor></mujoco>"#,
        "setting delay > 0 without a history buffer",
        "setting delay > 0 without a history buffer (sensor #0)",
    ),
    (
        "noise and delay no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" noise="-1" delay="0.01"/></sensor></mujoco>"#,
        "negative noise in sensor",
        "negative noise in sensor (sensor #0)",
    ),
    (
        "noise and positive phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" noise="-1" nsample="2" interval="0.03 0.01"/></sensor></mujoco>"#,
        "negative noise in sensor",
        "negative noise in sensor (sensor #0)",
    ),
    (
        "cutoff and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" cutoff="-1" nsample="16777217"/></sensor></mujoco>"#,
        "negative cutoff in sensor",
        "negative cutoff in sensor (sensor #0)",
    ),
    (
        "positive phase and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="0.03 0.01" nsample="16777217"/></sensor></mujoco>"#,
        "positive phase in sensor",
        "positive phase in sensor (sensor #0)",
    ),
    (
        "jointpos ball",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="ba"/></sensor></mujoco>"#,
        "joint must be slide or hinge in sensor",
        "joint must be slide or hinge in sensor (sensor #0)",
    ),
    (
        "jointvel ball",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointvel joint="ba"/></sensor></mujoco>"#,
        "joint must be slide or hinge in sensor",
        "joint must be slide or hinge in sensor (sensor #0)",
    ),
    (
        "ballquat hinge",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><ballquat joint="h"/></sensor></mujoco>"#,
        "joint must be ball in sensor",
        "joint must be ball in sensor (sensor #0)",
    ),
    (
        "ballangvel slide",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><ballangvel joint="s"/></sensor></mujoco>"#,
        "joint must be ball in sensor",
        "joint must be ball in sensor (sensor #0)",
    ),
    (
        "jointactfrc ball",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointactuatorfrc joint="ba"/></sensor></mujoco>"#,
        "joint must be slide or hinge in sensor",
        "joint must be slide or hinge in sensor (sensor #0)",
    ),
    (
        "jointpos free",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="fr"/></sensor></mujoco>"#,
        "joint must be slide or hinge in sensor",
        "joint must be slide or hinge in sensor (sensor #0)",
    ),
    (
        "ballquat free",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><ballquat joint="fr"/></sensor></mujoco>"#,
        "joint must be ball in sensor",
        "joint must be ball in sensor (sensor #0)",
    ),
    (
        "jointpos ball and positive phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="ba" nsample="2" interval="0.03 0.01"/></sensor></mujoco>"#,
        "positive phase in sensor",
        "positive phase in sensor (sensor #0)",
    ),
    (
        "negative delay then ball",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" delay="-0.01"/><jointpos joint="ba"/></sensor></mujoco>"#,
        "joint must be slide or hinge in sensor",
        "joint must be slide or hinge in sensor (sensor #1)",
    ),
    (
        "ball then noise",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="ba"/><jointpos joint="h" noise="-1"/></sensor></mujoco>"#,
        "joint must be slide or hinge in sensor",
        "joint must be slide or hinge in sensor (sensor #0)",
    ),
    (
        "ballquat hinge and noise",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><ballquat joint="h" noise="-1"/></sensor></mujoco>"#,
        "negative noise in sensor",
        "negative noise in sensor (sensor #0)",
    ),
    (
        "interval without nsample and ball",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="0.03"/><ballquat joint="h"/></sensor></mujoco>"#,
        "joint must be ball in sensor",
        "joint must be ball in sensor (sensor #1)",
    ),
    (
        "act neg delay sensor positive phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="-0.01"/></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03 0.01"/></sensor></mujoco>"#,
        "positive phase in sensor",
        "positive phase in sensor (sensor #0)",
    ),
    (
        "act cap sensor ball",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="16777217"/></actuator><sensor><jointpos joint="ba"/></sensor></mujoco>"#,
        "at most 2^24 samples in history buffer, got 16777217",
        "invalid nsample on <actuator>: at most 2^24 samples in history buffer, got 16777217 (actuator #0)",
    ),
    (
        "act delay over sensor cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.03"/></actuator><sensor><jointpos joint="h" nsample="16777217"/></sensor></mujoco>"#,
        "at most 2^24 samples in sensor history buffer, got 16777217",
        "at most 2^24 samples in sensor history buffer, got 16777217 (sensor #0)",
    ),
    (
        "sensor ball act no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" delay="0.01"/></actuator><sensor><jointpos joint="ba"/></sensor></mujoco>"#,
        "setting delay > 0 without a history buffer",
        "invalid delay on <actuator>: setting delay > 0 without a history buffer (actuator #0)",
    ),
];

#[test]
fn a_history_or_joint_type_fault_is_refused_as_mujoco_refuses_it() {
    let mut missed = Vec::new();
    for &(what, xml, mujoco, expected) in REFUSED {
        match load_model(xml) {
            Err(e) if e.to_string() == expected && expected.contains(mujoco) => {}
            Err(e) => missed.push(format!("{what}: {e} (MuJoCo: {mujoco})")),
            Ok(_) => missed.push(format!("{what}: loads (MuJoCo: {mujoco})")),
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// `(what, document, this crate's error)`: MuJoCo 3.5.0 loads each and takes
/// its history other than written (a negative delay, an interval with no
/// buffer, a phase with no period, a delay longer than its buffer); this crate
/// refuses it, naming the registry row (`D-HISTORY-*`, stricter), after every
/// check MuJoCo makes.
const STRICTER: &[(&str, &str, &str)] = &[
    (
        "neg delay buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="-0.01"/></actuator></mujoco>"#,
        "invalid delay on <actuator>: a negative delay (registry D-HISTORY-NEGATIVE-DELAY) (actuator #0)",
    ),
    (
        "neg delay no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" delay="-0.01"/></actuator></mujoco>"#,
        "invalid delay on <actuator>: a negative delay (registry D-HISTORY-NEGATIVE-DELAY) (actuator #0)",
    ),
    (
        "delay over buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.03"/></actuator></mujoco>"#,
        "invalid delay on <actuator>: delay 0.03 is longer than the history buffer, 2 samples of timestep 0.01 (registry D-HISTORY-DELAY-PAST-BUFFER) (actuator #0)",
    ),
    (
        "delay past tol",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.0200001"/></actuator></mujoco>"#,
        "invalid delay on <actuator>: delay 0.0200001 is longer than the history buffer, 2 samples of timestep 0.01 (registry D-HISTORY-DELAY-PAST-BUFFER) (actuator #0)",
    ),
    (
        "class delay over",
        r#"<mujoco><option timestep="0.01"/><default><motor nsample="2" delay="0.5"/></default><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h"/></actuator></mujoco>"#,
        "invalid delay on <actuator>: delay 0.5 is longer than the history buffer, 2 samples of timestep 0.01 (registry D-HISTORY-DELAY-PAST-BUFFER) (actuator #0)",
    ),
    (
        "dt0002 census like",
        r#"<mujoco><option timestep="0.002"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="5" delay="0.02"/></actuator></mujoco>"#,
        "invalid delay on <actuator>: delay 0.02 is longer than the history buffer, 5 samples of timestep 0.002 (registry D-HISTORY-DELAY-PAST-BUFFER) (actuator #0)",
    ),
    (
        "phase without period",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" interval="0 -0.01"/></sensor></mujoco>"#,
        "invalid interval on <sensor>: a phase with no period (registry D-HISTORY-PHASE-NO-PERIOD) (sensor #0)",
    ),
    (
        "phase without period no nsample",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="0 -0.01"/></sensor></mujoco>"#,
        "invalid interval on <sensor>: a phase with no period (registry D-HISTORY-PHASE-NO-PERIOD) (sensor #0)",
    ),
    (
        "interval without nsample",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="0.03"/></sensor></mujoco>"#,
        "invalid interval on <sensor>: an interval with no history buffer (nsample must be > 0, registry D-HISTORY-INTERVAL-NO-BUFFER) (sensor #0)",
    ),
    (
        "negative delay",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" delay="-0.01"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: a negative delay (registry D-HISTORY-NEGATIVE-DELAY) (sensor #0)",
    ),
    (
        "delay over buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" delay="0.03"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.03 is longer than the history buffer, 2 samples of timestep 0.01 (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
];

#[test]
fn a_history_mujoco_takes_otherwise_is_refused() {
    let mut missed = Vec::new();
    for &(what, xml, expected) in STRICTER {
        match load_model(xml) {
            Err(e) if e.to_string() == expected && expected.contains("registry D-HISTORY-") => {}
            Err(e) => missed.push(format!("{what}: {e}")),
            Ok(_) => missed.push(format!("{what}: loads")),
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// `(what, document, MuJoCo 3.5.0's reason, this crate's error)`: a history
/// this crate refuses and MuJoCo takes, beside a keyframe MuJoCo refuses
/// (after the sensors): the keyframe's fault is named, as MuJoCo names it
/// (measured 2026-12-05, outside RL-12b's pre-registered start set).
const ORDER: &[(&str, &str, &str, &str)] = &[
    (
        "act neg delay keyframe size",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="-0.01"/></actuator><keyframe><key qpos="0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"/></keyframe></mujoco>"#,
        "keyframe '': invalid qpos size, expected 13, got 20",
        "invalid qpos on <key>: length 20 does not match 13 (key #0)",
    ),
    (
        "sensor interval no buffer keyframe size",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="0.03"/></sensor><keyframe><key qpos="0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"/></keyframe></mujoco>"#,
        "keyframe '': invalid qpos size, expected 13, got 20",
        "invalid qpos on <key>: length 20 does not match 13 (key #0)",
    ),
];

#[test]
fn a_history_this_crate_refuses_waits_for_mujocos_faults() {
    let mut missed = Vec::new();
    for &(what, xml, mujoco, expected) in ORDER {
        match load_model(xml) {
            Err(e) if e.to_string() == expected => {}
            Err(e) => missed.push(format!("{what}: {e} (MuJoCo: {mujoco})")),
            Ok(_) => missed.push(format!("{what}: loads (MuJoCo: {mujoco})")),
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// `(what, document, each actuator's nsample, each sensor's nsample, each
/// sensor's interval as (period, phase), nhistory)`: MuJoCo loads each, with
/// these values (its `actuator_history`, `sensor_history`, `sensor_interval`,
/// `nhistory`).
#[allow(clippy::type_complexity)]
const LOADS: &[(&str, &str, &[i32], &[i32], &[(f64, f64)], usize)] = &[
    (
        "cap at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="16777216"/></actuator></mujoco>"#,
        &[16_777_216],
        &[],
        &[],
        33_554_434,
    ),
    (
        "delay at buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.02"/></actuator></mujoco>"#,
        &[2],
        &[],
        &[],
        6,
    ),
    (
        "delay within tol",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.020000000000001"/></actuator></mujoco>"#,
        &[2],
        &[],
        &[],
        6,
    ),
    (
        "delay at buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" delay="0.02"/></sensor></mujoco>"#,
        &[],
        &[2],
        &[(0.0, 0.0)],
        6,
    ),
    (
        "nsample neg",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-1"/></actuator></mujoco>"#,
        &[-1],
        &[],
        &[],
        0,
    ),
    (
        "interp no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" interp="linear"/></actuator></mujoco>"#,
        &[0],
        &[],
        &[],
        0,
    ),
    (
        "filter delay",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><general joint="h" dyntype="filter" dynprm="0.1" nsample="3" delay="0.02"/></actuator></mujoco>"#,
        &[3],
        &[],
        &[],
        8,
    ),
    (
        "interval phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" interval="0.03 -0.01"/></sensor></mujoco>"#,
        &[],
        &[2],
        &[(0.03, -0.01)],
        6,
    ),
    (
        "cap at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="16777216"/></sensor></mujoco>"#,
        &[],
        &[16_777_216],
        &[(0.0, 0.0)],
        33_554_434,
    ),
    (
        "delay over buffer interval",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" delay="0.03" interval="0.05"/></sensor></mujoco>"#,
        &[],
        &[2],
        &[(0.05, 0.0)],
        6,
    ),
    (
        "framepos interval phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><framepos objtype="body" objname="b" nsample="3" interval="0.02 -0.01"/></sensor></mujoco>"#,
        &[],
        &[3],
        &[(0.02, -0.01)],
        14,
    ),
    (
        "ballangvel ball ok",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><ballangvel joint="ba" nsample="2" delay="0.01"/></sensor></mujoco>"#,
        &[],
        &[2],
        &[(0.0, 0.0)],
        10,
    ),
];

#[test]
#[allow(clippy::float_cmp)] // the interval as written, read exactly
fn a_history_mujoco_loads_is_compiled_as_mujoco_compiles_it() {
    for &(what, xml, actuators, sensors, intervals, nhistory) in LOADS {
        let model = load_model(xml).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!(model.actuator_nsample, actuators, "{what}");
        assert_eq!(model.sensor_nsample, sensors, "{what}");
        assert_eq!(model.sensor_interval, intervals, "{what}");
        assert_eq!(model.nhistory, nhistory, "{what}");
    }
}
