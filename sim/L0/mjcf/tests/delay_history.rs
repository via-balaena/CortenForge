//! An actuator's and a sensor's delay and history as MuJoCo 3.5.0's compiler
//! checks and compiles them (Rigid-loading RL-12b, book L48, ledger L34's
//! sim-mjcf half), and a joint sensor's joint type (ledger L392): each
//! document measured on MuJoCo 3.5.0, by path, in its own process —
//! RL-12b's start set (2026-12-04), the documents its review round 1 and
//! fix-diff pass wrote or asked for (2026-12-05), and RL-12c1's start set
//! (2026-12-05: an interval sensor's span, ledger L512; a negative `nsample`
//! beside a buffer, L511), three loads added after its hand mutants, three
//! stricter documents and a load for review round 1's surviving mutants, and a
//! stricter one for its fix-diff pass.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::fmt::Write as _;

use sim_core::InterpolationType;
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
        "invalid interval on <sensor>: negative interval in sensor (sensor #0)",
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
        "invalid delay on <sensor>: setting delay > 0 without a history buffer (sensor #0)",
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
    (
        "a negative period and a positive phase",
        r#"<mujoco model="ra"><option timestep="0.002"/><worldbody><body name="b1"><joint name="h" type="hinge" range="-1 1" limited="true"/><geom name="g1" type="capsule" size="0.05 0.1" mass="1"/><site name="site0"/><camera name="cam0"/><body name="b2" pos="0 0 0.3"><joint name="s" type="slide"/><geom type="sphere" size="0.05" mass="1"/><body name="b3" pos="0 0 0.3"><joint name="ball" type="ball"/><geom type="sphere" size="0.05" mass="1"/></body></body></body><body name="fb" pos="1 0 0"><freejoint name="free"/><geom type="box" size="0.1 0.1 0.1" mass="1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" interval="-0.1 0.5"/></sensor></mujoco>"#,
        "negative interval in sensor",
        "invalid interval on <sensor>: negative interval in sensor (sensor #0)",
    ),
    (
        "a positive phase with a period of 0",
        r#"<mujoco model="ra"><option timestep="0.002"/><worldbody><body name="b1"><joint name="h" type="hinge" range="-1 1" limited="true"/><geom name="g1" type="capsule" size="0.05 0.1" mass="1"/><site name="site0"/><camera name="cam0"/><body name="b2" pos="0 0 0.3"><joint name="s" type="slide"/><geom type="sphere" size="0.05" mass="1"/><body name="b3" pos="0 0 0.3"><joint name="ball" type="ball"/><geom type="sphere" size="0.05" mass="1"/></body></body></body><body name="fb" pos="1 0 0"><freejoint name="free"/><geom type="box" size="0.1 0.1 0.1" mass="1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" interval="0 0.5"/></sensor></mujoco>"#,
        "positive phase in sensor",
        "positive phase in sensor (sensor #0)",
    ),
    (
        "a period of -1e-300",
        r#"<mujoco model="ra"><option timestep="0.002"/><worldbody><body name="b1"><joint name="h" type="hinge" range="-1 1" limited="true"/><geom name="g1" type="capsule" size="0.05 0.1" mass="1"/><site name="site0"/><camera name="cam0"/><body name="b2" pos="0 0 0.3"><joint name="s" type="slide"/><geom type="sphere" size="0.05" mass="1"/><body name="b3" pos="0 0 0.3"><joint name="ball" type="ball"/><geom type="sphere" size="0.05" mass="1"/></body></body></body><body name="fb" pos="1 0 0"><freejoint name="free"/><geom type="box" size="0.1 0.1 0.1" mass="1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" interval="-1e-300"/></sensor></mujoco>"#,
        "negative interval in sensor",
        "invalid interval on <sensor>: negative interval in sensor (sensor #0)",
    ),
    (
        "negative interval and delay no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="-0.03" delay="0.01"/></sensor></mujoco>"#,
        "negative interval in sensor",
        "invalid interval on <sensor>: negative interval in sensor (sensor #0)",
    ),
    (
        "muscle lmin and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><muscle joint="h" lmin="1.5" nsample="16777217"/></actuator></mujoco>"#,
        "lmin<1<lmax required in muscle",
        "invalid gainprm on <actuator>: lmin<1<lmax required in muscle (actuator #0)",
    ),
    (
        "muscle range and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><muscle joint="h" range="1.2 0.5" nsample="16777217"/></actuator></mujoco>"#,
        "range[0]<range[1] required in muscle",
        "invalid gainprm on <actuator>: range[0]<range[1] required in muscle (actuator #0)",
    ),
    (
        "actrange no dynamics and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><general joint="h" actlimited="true" actrange="0 1" nsample="16777217"/></actuator></mujoco>"#,
        "actrange specified but dyntype is 'none' in actuator",
        "invalid actrange on <actuator>: actrange specified but dyntype is 'none' in actuator (actuator #0)",
    ),
    (
        "phase at minus period and cap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="0.1 -0.3" nsample="16777217"/></sensor></mujoco>"#,
        "phase must be greater than -period in sensor",
        "phase must be greater than -period in sensor (sensor #0)",
    ),
    (
        "ball jointpos and phase at minus period",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="ba" nsample="2" interval="0.1 -0.3"/></sensor></mujoco>"#,
        "phase must be greater than -period in sensor",
        "phase must be greater than -period in sensor (sensor #0)",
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
/// buffer, a phase with no period, a delay longer than its buffer's span, a
/// negative `nsample` beside a buffer); this crate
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
    (
        "delay just past tol",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.02000000000005"/></actuator></mujoco>"#,
        "invalid delay on <actuator>: delay 0.02000000000005 is longer than the history buffer, 2 samples of timestep 0.01 (registry D-HISTORY-DELAY-PAST-BUFFER) (actuator #0)",
    ),
    (
        "negative delay and interval no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" interval="0.03" delay="-0.01"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: a negative delay (registry D-HISTORY-NEGATIVE-DELAY) (sensor #0)",
    ),
    (
        "interval past span",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03" delay="0.0425"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.0425 is longer than the history buffer, 2 samples at interval 0.03 of timestep 0.01, spanning 4 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "interval rb3",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03" delay="0.05"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.05 is longer than the history buffer, 2 samples at interval 0.03 of timestep 0.01, spanning 4 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "interval nonmultiple past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="3" interval="0.025" delay="0.065"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.065 is longer than the history buffer, 3 samples at interval 0.025 of timestep 0.01, spanning 6 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "interval under dt past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="3" interval="0.005" delay="0.035"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.035 is longer than the history buffer, 3 samples at interval 0.005 of timestep 0.01, spanning 3 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "interval one sample past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="1" interval="0.03" delay="0.02"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.02 is longer than the history buffer, 1 samples at interval 0.03 of timestep 0.01, spanning 1 timestep (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "interval phase past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03 -0.01" delay="0.045"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.045 is longer than the history buffer, 2 samples at interval 0.03 of timestep 0.01, spanning 4 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "interval past tol",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03" delay="0.0400001"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.0400001 is longer than the history buffer, 2 samples at interval 0.03 of timestep 0.01, spanning 4 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "interval framepos past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><framepos objtype="site" objname="st" nsample="2" interval="0.02" delay="0.04"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.04 is longer than the history buffer, 2 samples at interval 0.02 of timestep 0.01, spanning 3 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "cubic one sample past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="1" interp="cubic" delay="0.015"/></actuator><sensor></sensor></mujoco>"#,
        "invalid delay on <actuator>: delay 0.015 is longer than the history buffer, 1 samples of timestep 0.01 (registry D-HISTORY-DELAY-PAST-BUFFER) (actuator #0)",
    ),
    (
        "act beside act",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" delay="0.02"/><motor joint="h" nsample="-1"/></actuator><sensor></sensor></mujoco>"#,
        "invalid nsample on <actuator>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (actuator #1)",
    ),
    (
        "sens beside act",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" delay="0.02"/></actuator><sensor><jointpos joint="h" nsample="-1"/></sensor></mujoco>"#,
        "invalid nsample on <sensor>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (sensor #0)",
    ),
    (
        "act beside sens",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-1"/></actuator><sensor><jointpos joint="h" nsample="2"/></sensor></mujoco>"#,
        "invalid nsample on <actuator>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (actuator #0)",
    ),
    (
        "beside buffer no delay",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2"/><motor joint="h" nsample="-1"/></actuator><sensor></sensor></mujoco>"#,
        "invalid nsample on <actuator>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (actuator #1)",
    ),
    (
        "neg before sens buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-2"/></actuator><sensor><jointvel joint="h" nsample="3"/></sensor></mujoco>"#,
        "invalid nsample on <actuator>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (actuator #0)",
    ),
    (
        "neg class",
        r#"<mujoco><option timestep="0.01"/><default><motor nsample="-1"/></default><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h"/></actuator><sensor><jointpos joint="h" nsample="2"/></sensor></mujoco>"#,
        "invalid nsample on <actuator>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (actuator #0)",
    ),
    (
        "neg cubic beside",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2"/><motor joint="h" nsample="-1" interp="cubic"/></actuator><sensor></sensor></mujoco>"#,
        "invalid nsample on <actuator>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (actuator #1)",
    ),
    (
        "neg interval beside",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.02"/></actuator><sensor><jointpos joint="h" nsample="-1" interval="0.03"/></sensor></mujoco>"#,
        "invalid interval on <sensor>: an interval with no history buffer (nsample must be > 0, registry D-HISTORY-INTERVAL-NO-BUFFER) (sensor #0)",
    ),
    (
        "neg delay and neg nsample",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2"/><motor joint="h" nsample="-1" delay="-0.01"/></actuator><sensor></sensor></mujoco>"#,
        "invalid delay on <actuator>: a negative delay (registry D-HISTORY-NEGATIVE-DELAY) (actuator #1)",
    ),
    (
        "a cubic delay inside its span then a sensor negative delay",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" interp="cubic" delay="0.025"/></actuator><sensor><jointpos joint="h" nsample="2" delay="-0.01"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: a negative delay (registry D-HISTORY-NEGATIVE-DELAY) (sensor #0)",
    ),
    (
        "interval past then neg delay",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03" delay="0.05"/><jointvel joint="h" nsample="2" delay="-0.01"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.05 is longer than the history buffer, 2 samples at interval 0.03 of timestep 0.01, spanning 4 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "neg nsample then past buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-1"/><motor joint="h" nsample="2" delay="0.03"/></actuator><sensor></sensor></mujoco>"#,
        "invalid nsample on <actuator>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (actuator #0)",
    ),
    (
        "interval half ratio past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.015" delay="0.025"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: delay 0.025 is longer than the history buffer, 2 samples at interval 0.015 of timestep 0.01, spanning 2 timesteps (registry D-HISTORY-DELAY-PAST-BUFFER) (sensor #0)",
    ),
    (
        "negative beside one sample",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="1" delay="0.01"/></actuator><sensor><jointpos joint="h" nsample="-3"/></sensor></mujoco>"#,
        "invalid nsample on <sensor>: a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE) (sensor #0)",
    ),
    (
        "phase no period and negative",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2"/></actuator><sensor><jointpos joint="h" nsample="-1" interval="0 -0.01"/></sensor></mujoco>"#,
        "invalid interval on <sensor>: a phase with no period (registry D-HISTORY-PHASE-NO-PERIOD) (sensor #0)",
    ),
    (
        "three samples past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" delay="0.035"/></actuator><sensor></sensor></mujoco>"#,
        "invalid delay on <actuator>: delay 0.035 is longer than the history buffer, 3 samples of timestep 0.01 (registry D-HISTORY-DELAY-PAST-BUFFER) (actuator #0)",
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
/// this crate refuses and MuJoCo takes, beside a fault MuJoCo meets after the
/// sensors (a keyframe, a length range, the init sleep): MuJoCo's is named, as
/// MuJoCo names it (measured 2026-12-05: the keyframes outside RL-12b's
/// pre-registered start set; the length ranges and init sleeps its review
/// round 1's, RW-2 and RB-2; RL-12c1's span and negative `nsample` beside
/// each, its start set).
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
    (
        "a sensor's negative delay beside a length range MuJoCo refuses",
        r#"<mujoco model="m"><option timestep="0.002"/><worldbody><site name="s0" pos="0 0 1"/><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/><site name="s1" pos="0 0 0"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><muscle tendon="t"/></actuator><sensor><jointpos joint="h" delay="-0.01"/></sensor></mujoco>"#,
        "Invalid lengthrange (0, 0) in actuator 0",
        "Invalid lengthrange (0, 0) in actuator 0",
    ),
    (
        "an actuator's negative delay beside a length range MuJoCo refuses",
        r#"<mujoco model="m"><option timestep="0.002"/><worldbody><site name="s0" pos="0 0 1"/><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/><site name="s1" pos="0 0 0"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><muscle tendon="t" nsample="2" delay="-0.01"/></actuator></mujoco>"#,
        "Invalid lengthrange (0, 0) in actuator 0",
        "Invalid lengthrange (0, 0) in actuator 0",
    ),
    (
        "an actuator's delay past its buffer beside a length range MuJoCo refuses",
        r#"<mujoco model="m"><option timestep="0.002"/><worldbody><site name="s0" pos="0 0 1"/><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/><site name="s1" pos="0 0 0"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><muscle tendon="t" nsample="2" delay="0.1"/></actuator></mujoco>"#,
        "Invalid lengthrange (0, 0) in actuator 0",
        "Invalid lengthrange (0, 0) in actuator 0",
    ),
    (
        "a negative delay beside a length range that does not converge",
        r#"<mujoco model="m"><compiler><lengthrange maxforce="1e-6"/></compiler><option timestep="0.002"><flag sleep="enable"/></option><worldbody><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/></body></worldbody><actuator><muscle joint="h" delay="-0.01"/></actuator></mujoco>"#,
        "Lengthrange computation did not converge in actuator 0:",
        "Lengthrange computation did not converge in actuator 0:
  eval (-0.000279302, -0.000217279)
  range (-0.000279302, 0.000279302)",
    ),
    (
        "a delay past its buffer beside a length range that does not converge",
        r#"<mujoco model="m"><compiler><lengthrange maxforce="1e-6"/></compiler><option timestep="0.002"><flag sleep="enable"/></option><worldbody><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/></body></worldbody><actuator><muscle joint="h" nsample="2" delay="0.05"/></actuator></mujoco>"#,
        "Lengthrange computation did not converge in actuator 0:",
        "Lengthrange computation did not converge in actuator 0:
  eval (-0.000279302, -0.000217279)
  range (-0.000279302, 0.000279302)",
    ),
    (
        "an interval with no buffer beside a length range that does not converge",
        r#"<mujoco model="m"><compiler><lengthrange maxforce="1e-6"/></compiler><option timestep="0.002"><flag sleep="enable"/></option><worldbody><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/></body></worldbody><actuator><muscle joint="h"/></actuator><sensor><jointpos joint="h" interval="0.01"/></sensor></mujoco>"#,
        "Lengthrange computation did not converge in actuator 0:",
        "Lengthrange computation did not converge in actuator 0:
  eval (-0.000279302, -0.000217279)
  range (-0.000279302, 0.000279302)",
    ),
    (
        "a negative delay beside an init sleep MuJoCo refuses",
        r#"<mujoco><option timestep="0.002"><flag sleep="enable"/></option><worldbody><geom type="plane" size="5 5 0.1"/><body name="a" pos="0 0 0.0995"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="b" pos="0 0 0.2985" sleep="init"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="c" pos="2 0 1"><joint name="jc" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="sc"/></body></worldbody><sensor><jointpos joint="jc" delay="-0.01"/></sensor></mujoco>"#,
        "engine error: _resetData: 1 trees were marked as sleep='init' but only 0 could be slept.",
        "1 trees were marked as sleep='init' but only 0 could be slept. Body 'b' (id=2) is the root of the first tree that could not be slept.",
    ),
    (
        "a delay past its buffer beside an init sleep MuJoCo refuses",
        r#"<mujoco><option timestep="0.002"><flag sleep="enable"/></option><worldbody><geom type="plane" size="5 5 0.1"/><body name="a" pos="0 0 0.0995"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="b" pos="0 0 0.2985" sleep="init"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="c" pos="2 0 1"><joint name="jc" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="sc"/></body></worldbody><sensor><jointpos joint="jc" nsample="2" delay="0.01"/></sensor></mujoco>"#,
        "engine error: _resetData: 1 trees were marked as sleep='init' but only 0 could be slept.",
        "1 trees were marked as sleep='init' but only 0 could be slept. Body 'b' (id=2) is the root of the first tree that could not be slept.",
    ),
    (
        "an interval with no buffer beside an init sleep MuJoCo refuses",
        r#"<mujoco><option timestep="0.002"><flag sleep="enable"/></option><worldbody><geom type="plane" size="5 5 0.1"/><body name="a" pos="0 0 0.0995"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="b" pos="0 0 0.2985" sleep="init"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="c" pos="2 0 1"><joint name="jc" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="sc"/></body></worldbody><sensor><jointpos joint="jc" interval="0.01"/></sensor></mujoco>"#,
        "engine error: _resetData: 1 trees were marked as sleep='init' but only 0 could be slept.",
        "1 trees were marked as sleep='init' but only 0 could be slept. Body 'b' (id=2) is the root of the first tree that could not be slept.",
    ),
    (
        "a phase with no period beside an init sleep MuJoCo refuses",
        r#"<mujoco><option timestep="0.002"><flag sleep="enable"/></option><worldbody><geom type="plane" size="5 5 0.1"/><body name="a" pos="0 0 0.0995"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="b" pos="0 0 0.2985" sleep="init"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="c" pos="2 0 1"><joint name="jc" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="sc"/></body></worldbody><sensor><jointpos joint="jc" interval="0 -0.01"/></sensor></mujoco>"#,
        "engine error: _resetData: 1 trees were marked as sleep='init' but only 0 could be slept.",
        "1 trees were marked as sleep='init' but only 0 could be slept. Body 'b' (id=2) is the root of the first tree that could not be slept.",
    ),
    (
        "interval past and keyframe",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03" delay="0.05"/></sensor><keyframe><key qpos="0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"/></keyframe></mujoco>"#,
        "keyframe '': invalid qpos size, expected 13, got 20",
        "invalid qpos on <key>: length 20 does not match 13 (key #0)",
    ),
    (
        "neg nsample and keyframe",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2"/><motor joint="h" nsample="-1"/></actuator><sensor></sensor><keyframe><key qpos="0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"/></keyframe></mujoco>"#,
        "keyframe '': invalid qpos size, expected 13, got 20",
        "invalid qpos on <key>: length 20 does not match 13 (key #0)",
    ),
    (
        "interval past and lengthrange",
        r#"<mujoco model="m"><option timestep="0.002"/><worldbody><site name="s0" pos="0 0 1"/><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/><site name="s1" pos="0 0 0"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><muscle tendon="t"/></actuator><sensor><jointpos joint="h" nsample="2" interval="0.01" delay="0.05"/></sensor></mujoco>"#,
        "Invalid lengthrange (0, 0) in actuator 0",
        "Invalid lengthrange (0, 0) in actuator 0",
    ),
    (
        "neg nsample and lengthrange",
        r#"<mujoco model="m"><option timestep="0.002"/><worldbody><site name="s0" pos="0 0 1"/><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/><site name="s1" pos="0 0 0"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><muscle tendon="t" nsample="2"/></actuator><sensor><jointpos joint="h" nsample="-1"/></sensor></mujoco>"#,
        "Invalid lengthrange (0, 0) in actuator 0",
        "Invalid lengthrange (0, 0) in actuator 0",
    ),
    (
        "neg nsample and init sleep",
        r#"<mujoco><option timestep="0.002"><flag sleep="enable"/></option><worldbody><geom type="plane" size="5 5 0.1"/><body name="a" pos="0 0 0.0995"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="b" pos="0 0 0.2985" sleep="init"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="c" pos="2 0 1"><joint name="jc" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="sc"/></body></worldbody><actuator><motor joint="jc" nsample="2"/></actuator><sensor><jointpos joint="jc" nsample="-1"/></sensor></mujoco>"#,
        "engine error: _resetData: 1 trees were marked as sleep='init' but only 0 could be slept.",
        "1 trees were marked as sleep='init' but only 0 could be slept. Body 'b' (id=2) is the root of the first tree that could not be slept.",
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

/// The history MuJoCo 3.5.0 compiles for a document: each actuator's and
/// each sensor's `(nsample, interp, delay, historyadr)` (its `*_history`,
/// `*_delay` and `*_historyadr`), each sensor's interval as `(period, phase)`,
/// and `nhistory`.
struct Compiled {
    actuators: &'static [(i32, i32, f64, i32)],
    sensors: &'static [(i32, i32, f64, i32)],
    intervals: &'static [(f64, f64)],
    nhistory: usize,
}

/// `(what, document, what MuJoCo compiles)`: MuJoCo loads each.
const LOADS: &[(&str, &str, Compiled)] = &[
    (
        "cap at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="16777216"/></actuator></mujoco>"#,
        Compiled {
            actuators: &[(16_777_216, 0, 0.0, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 33_554_434,
        },
    ),
    (
        "delay at buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.02"/></actuator></mujoco>"#,
        Compiled {
            actuators: &[(2, 0, 0.02, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 6,
        },
    ),
    (
        "delay within tol",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.020000000000001"/></actuator></mujoco>"#,
        Compiled {
            actuators: &[(2, 0, 0.020_000_000_000_001, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 6,
        },
    ),
    (
        "delay at buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" delay="0.02"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.02, 0)],
            intervals: &[(0.0, 0.0)],
            nhistory: 6,
        },
    ),
    (
        "nsample neg",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-1"/></actuator></mujoco>"#,
        Compiled {
            actuators: &[(-1, 0, 0.0, -1)],
            sensors: &[],
            intervals: &[],
            nhistory: 0,
        },
    ),
    (
        "interp no buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" interp="linear"/></actuator></mujoco>"#,
        Compiled {
            actuators: &[(0, 1, 0.0, -1)],
            sensors: &[],
            intervals: &[],
            nhistory: 0,
        },
    ),
    (
        "delay just within tol",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" delay="0.02000000000001"/></actuator></mujoco>"#,
        Compiled {
            actuators: &[(2, 0, 0.020_000_000_000_01, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 6,
        },
    ),
    (
        "sensor interp linear",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="3" interp="linear" delay="0.01"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(3, 1, 0.01, 0)],
            intervals: &[(0.0, 0.0)],
            nhistory: 8,
        },
    ),
    (
        "filter delay",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><general joint="h" dyntype="filter" dynprm="0.1" nsample="3" delay="0.02"/></actuator></mujoco>"#,
        Compiled {
            actuators: &[(3, 0, 0.02, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 8,
        },
    ),
    (
        "interval phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" interval="0.03 -0.01"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.0, 0)],
            intervals: &[(0.03, -0.01)],
            nhistory: 6,
        },
    ),
    (
        "cap at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="16777216"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(16_777_216, 0, 0.0, 0)],
            intervals: &[(0.0, 0.0)],
            nhistory: 33_554_434,
        },
    ),
    (
        "delay over buffer interval",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="h" nsample="2" delay="0.03" interval="0.05"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.03, 0)],
            intervals: &[(0.05, 0.0)],
            nhistory: 6,
        },
    ),
    (
        "framepos interval phase",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><framepos objtype="body" objname="b" nsample="3" interval="0.02 -0.01"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(3, 0, 0.0, 0)],
            intervals: &[(0.02, -0.01)],
            nhistory: 14,
        },
    ),
    (
        "ballangvel ball ok",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><sensor><ballangvel joint="ba" nsample="2" delay="0.01"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.01, 0)],
            intervals: &[(0.0, 0.0)],
            nhistory: 10,
        },
    ),
    (
        "interval at span",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03" delay="0.04"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.04, 0)],
            intervals: &[(0.03, 0.0)],
            nhistory: 6,
        },
    ),
    (
        "interval nonmultiple at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="3" interval="0.025" delay="0.06"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(3, 0, 0.06, 0)],
            intervals: &[(0.025, 0.0)],
            nhistory: 8,
        },
    ),
    (
        "interval under dt at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="3" interval="0.005" delay="0.03"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(3, 0, 0.03, 0)],
            intervals: &[(0.005, 0.0)],
            nhistory: 8,
        },
    ),
    (
        "interval one sample at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="1" interval="0.03" delay="0.01"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(1, 0, 0.01, 0)],
            intervals: &[(0.03, 0.0)],
            nhistory: 4,
        },
    ),
    (
        "interval phase at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03 -0.01" delay="0.04"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.04, 0)],
            intervals: &[(0.03, -0.01)],
            nhistory: 6,
        },
    ),
    (
        "interval within tol",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03" delay="0.040000000000004"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.040_000_000_000_004, 0)],
            intervals: &[(0.03, 0.0)],
            nhistory: 6,
        },
    ),
    (
        "interval no delay",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.03"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.0, 0)],
            intervals: &[(0.03, 0.0)],
            nhistory: 6,
        },
    ),
    (
        "interval float period",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="4" interval="0.03" delay="0.095"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(4, 0, 0.095, 0)],
            intervals: &[(0.03, 0.0)],
            nhistory: 10,
        },
    ),
    (
        "cubic act at",
        r#"<mujoco><option timestep="0.002"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" interp="cubic" delay="0.004"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(3, 2, 0.004, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 8,
        },
    ),
    (
        "cubic act gap",
        r#"<mujoco><option timestep="0.002"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" interp="cubic" delay="0.005"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(3, 2, 0.005, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 8,
        },
    ),
    (
        "cubic act n dt",
        r#"<mujoco><option timestep="0.002"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" interp="cubic" delay="0.006"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(3, 2, 0.006, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 8,
        },
    ),
    (
        "cubic sens at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="5" interp="cubic" delay="0.04"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(5, 2, 0.04, 0)],
            intervals: &[(0.0, 0.0)],
            nhistory: 12,
        },
    ),
    (
        "cubic sens gap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="5" interp="cubic" delay="0.045"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(5, 2, 0.045, 0)],
            intervals: &[(0.0, 0.0)],
            nhistory: 12,
        },
    ),
    (
        "cubic one sample at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="1" interp="cubic" delay="0.01"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(1, 2, 0.01, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 4,
        },
    ),
    (
        "cubic two samples gap",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="2" interp="cubic" delay="0.015"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(2, 2, 0.015, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 6,
        },
    ),
    (
        "cubic interval at",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="3" interp="cubic" interval="0.03" delay="0.04"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(3, 2, 0.04, 0)],
            intervals: &[(0.03, 0.0)],
            nhistory: 8,
        },
    ),
    (
        "cubic interval past",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="3" interp="cubic" interval="0.03" delay="0.05"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(3, 2, 0.05, 0)],
            intervals: &[(0.03, 0.0)],
            nhistory: 8,
        },
    ),
    (
        "cubic class gap",
        r#"<mujoco><option timestep="0.01"/><default><motor nsample="3" interp="cubic" delay="0.025"/></default><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(3, 2, 0.025, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 8,
        },
    ),
    (
        "sleep history like",
        r#"<mujoco><option timestep="0.002"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="3" delay="0.004" interp="cubic"/><motor joint="s" nsample="4" delay="0.003" interp="linear"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(3, 2, 0.004, 0), (4, 1, 0.003, 8)],
            sensors: &[],
            intervals: &[],
            nhistory: 18,
        },
    ),
    (
        "act alone",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-1"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(-1, 0, 0.0, -1)],
            sensors: &[],
            intervals: &[],
            nhistory: 0,
        },
    ),
    (
        "sens alone",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="-1"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(-1, 0, 0.0, -1)],
            intervals: &[(0.0, 0.0)],
            nhistory: 0,
        },
    ),
    (
        "two alone",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-1"/></actuator><sensor><jointpos joint="h" nsample="-3"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[(-1, 0, 0.0, -1)],
            sensors: &[(-3, 0, 0.0, -1)],
            intervals: &[(0.0, 0.0)],
            nhistory: 0,
        },
    ),
    (
        "interval float ratio at",
        r#"<mujoco><option timestep="0.003"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h" nsample="2" interval="0.009" delay="0.0105"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(2, 0, 0.0105, 0)],
            intervals: &[(0.009, 0.0)],
            nhistory: 6,
        },
    ),
    (
        "plain actuator beside buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h"/><motor joint="s" nsample="2" delay="0.02"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(0, 0, 0.0, -1), (2, 0, 0.02, 0)],
            sensors: &[],
            intervals: &[],
            nhistory: 6,
        },
    ),
    (
        "plain sensor beside buffer",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator></actuator><sensor><jointpos joint="h"/><jointvel joint="h" nsample="2" delay="0.01"/></sensor></mujoco>"#,
        Compiled {
            actuators: &[],
            sensors: &[(0, 0, 0.0, -1), (2, 0, 0.01, 0)],
            intervals: &[(0.0, 0.0), (0.0, 0.0)],
            nhistory: 6,
        },
    ),
    (
        "negative beside zero alone",
        r#"<mujoco><option timestep="0.01"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><body name="c" pos="0 0 .3"><joint name="s" type="slide"/><geom size=".1"/><body name="d" pos="0 0 .3"><joint name="ba" type="ball"/><geom size=".1"/><site name="st"/></body></body></body><body name="f" pos="1 0 0"><freejoint name="fr"/><geom size=".1"/></body></worldbody><actuator><motor joint="h" nsample="-1"/><motor joint="s"/></actuator><sensor></sensor></mujoco>"#,
        Compiled {
            actuators: &[(-1, 0, 0.0, -1), (0, 0, 0.0, -1)],
            sensors: &[],
            intervals: &[],
            nhistory: 0,
        },
    ),
];

/// `(nsample, interp, delay, historyadr)` of each element of one kind.
fn history(
    nsample: &[i32],
    interp: &[InterpolationType],
    delay: &[f64],
    historyadr: &[i32],
) -> Vec<(i32, i32, f64, i32)> {
    (0..nsample.len())
        .map(|i| (nsample[i], interp[i] as i32, delay[i], historyadr[i]))
        .collect()
}

#[test]
#[allow(clippy::float_cmp)] // the values as written and compiled, read exactly
fn a_history_mujoco_loads_is_compiled_as_mujoco_compiles_it() {
    for (what, xml, compiled) in LOADS {
        let model = load_model(xml).unwrap_or_else(|e| panic!("{what}: {e}"));
        let actuators = history(
            &model.actuator_nsample,
            &model.actuator_interp,
            &model.actuator_delay,
            &model.actuator_historyadr,
        );
        let sensors = history(
            &model.sensor_nsample,
            &model.sensor_interp,
            &model.sensor_delay,
            &model.sensor_historyadr,
        );
        assert_eq!(actuators, compiled.actuators, "{what}");
        assert_eq!(sensors, compiled.sensors, "{what}");
        assert_eq!(model.sensor_interval, compiled.intervals, "{what}");
        assert_eq!(model.nhistory, compiled.nhistory, "{what}");
    }
}

/// History buffers of more than 2^31 - 1 values together, refused where this
/// crate lays them out, before any is made (ledger L513, registry
/// `D-HISTORY-SIZE`). MuJoCo 3.5.0 lays them out with an `int` running
/// address (`user_model.cc:3742`, `:3767`, `:3816`), past which its
/// arithmetic is undefined; not run on MuJoCo, whose buffers here would hold
/// 2^31 doubles or more. Beside a static body's `sleep` policy, which
/// MuJoCo refuses first, in `CopyTree` (measured: it refuses the 64
/// buffers' document below for the policy), this crate names the history.
#[test]
fn a_history_past_2_31_values_is_refused() {
    let full = 16_777_216;
    // An actuator's buffer holds 2 + 2 n values; a frame position's 2 + 4 n.
    for (actuators, sensor, size) in [
        (vec![full; 128], 0, 4_294_967_552_i64),
        (vec![full; 64], 0, 2_147_483_776),
        (
            [vec![full; 63], vec![16_777_152]].concat(),
            0,
            2_147_483_648,
        ),
        (vec![full; 63], 8_388_576, 2_147_483_648),
    ] {
        let mut xml = String::from(
            r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="st"/></body></worldbody><actuator>"#,
        );
        for n in &actuators {
            write!(xml, r#"<motor joint="h" nsample="{n}"/>"#).unwrap();
        }
        write!(
            xml,
            r#"</actuator><sensor><framepos objtype="site" objname="st" nsample="{sensor}"/></sensor></mujoco>"#
        )
        .unwrap();
        let err = load_model(&xml).unwrap_err();
        assert_eq!(
            err.to_string(),
            format!(
                "history buffers of {size} values, more than 2147483647, past which MuJoCo \
                 3.5.0's int running address overflows (registry D-HISTORY-SIZE)"
            ),
            "{} actuators, a sensor of {sensor}",
            actuators.len()
        );
    }
    for (n, words) in [
        (full, "history buffers of 2147483776 values"),
        (1, "sleep policy only allowed for movable root bodies"),
    ] {
        let mut xml = String::from(
            r#"<mujoco><worldbody><body name="a"><joint name="h" type="hinge"/><geom size=".1"/></body><body name="s" sleep="never"><geom size=".1"/></body></worldbody><actuator>"#,
        );
        for _ in 0..64 {
            write!(xml, r#"<motor joint="h" nsample="{n}"/>"#).unwrap();
        }
        xml.push_str("</actuator></mujoco>");
        let err = load_model(&xml).unwrap_err().to_string();
        assert!(err.starts_with(words), "{n}: {err}");
    }
}
