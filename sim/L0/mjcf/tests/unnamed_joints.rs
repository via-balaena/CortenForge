//! An unnamed joint has no name, in a named body as in an unnamed one, as
//! MuJoCo 3.5.0 leaves it (`jnt_name` "", measured 2026-12-06 on each
//! document below; ledger L377). This crate named it `{body}_joint{n}` before:
//! a reference to that name is refused where MuJoCo refuses it, in this
//! crate's words for a name that names nothing (MuJoCo's differ, ledger L516),
//! and a joint written with that name beside an unnamed one is no repeat.

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_mjcf::load_model;

/// The joints' names as MuJoCo 3.5.0 gives them: none for an unnamed joint,
/// a hinge's, a slide's, two in one body, a free joint, one written
/// `name=""`, one taking its type from a child class.
#[test]
fn an_unnamed_joint_has_no_name() {
    for (doc, names) in [
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><joint type="hinge" axis="1 0 0"/><geom type="sphere" size=".05" pos=".1 0 0"/></body></worldbody></mujoco>"#,
            vec![None, None],
        ),
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><joint type="slide" axis="1 0 0"/><geom type="sphere" size=".05" pos=".1 0 0"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>"#,
            vec![Some("j"), None],
        ),
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom type="sphere" size=".05"/></body></worldbody></mujoco>"#,
            vec![None],
        ),
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint name="" type="hinge" axis="0 1 0"/><geom type="sphere" size=".05" pos=".1 0 0"/></body></worldbody></mujoco>"#,
            vec![None],
        ),
        (
            r#"<mujoco><default><default class="c"><joint type="slide" axis="0 0 1"/></default></default><worldbody><body name="a" pos="0 0 1" childclass="c"><joint/><geom type="sphere" size=".05" pos=".1 0 0"/></body></worldbody></mujoco>"#,
            vec![None],
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        let got: Vec<Option<&str>> = model.jnt_name.iter().map(Option::as_deref).collect();
        assert_eq!(got, names, "{doc}");
        assert_eq!(
            model.jnt_name_to_id.len(),
            names.iter().flatten().count(),
            "{doc}"
        );
    }
}

/// A joint written `a_joint0` beside an unnamed joint of body `a` loads, as
/// MuJoCo 3.5.0 loads it, its name kept.
#[test]
fn a_joint_named_as_this_crate_named_an_unnamed_one_is_no_repeat() {
    let model = load_model(
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><body name="b" pos=".3 0 0"><joint name="a_joint0" type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></body></worldbody></mujoco>"#,
    )
    .unwrap();
    let got: Vec<Option<&str>> = model.jnt_name.iter().map(Option::as_deref).collect();
    assert_eq!(got, [None, Some("a_joint0")]);
    assert_eq!(model.jnt_name_to_id.get("a_joint0"), Some(&1));
}

/// An actuator, a sensor, an equality and a fixed tendon naming an unnamed
/// joint `a_joint0` are refused where MuJoCo 3.5.0 refuses each (measured:
/// the second column, MuJoCo's words; the third, this crate's, which differ,
/// ledger L516; the tuple's are MuJoCo's, `custom_tuples.rs`).
#[test]
fn a_reference_to_the_name_an_unnamed_joint_once_had_is_refused() {
    for (doc, _mujoco, words) in [
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><body name="b" pos=".3 0 0"><joint name="jb" type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></body></worldbody><actuator><motor joint="a_joint0"/></actuator></mujoco>"#,
            "unknown transmission target 'a_joint0' for actuator id = 0",
            "unknown joint 'a_joint0' (actuator #0)",
        ),
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><body name="b" pos=".3 0 0"><joint name="jb" type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></body></worldbody><sensor><jointpos joint="a_joint0"/></sensor></mujoco>"#,
            "unrecognized name 'a_joint0' of sensorized object",
            "unknown joint 'a_joint0' (sensor #0)",
        ),
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><body name="b" pos=".3 0 0"><joint name="jb" type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></body></worldbody><equality><joint joint1="a_joint0" joint2="jb"/></equality></mujoco>"#,
            "unknown element 'a_joint0' in equality constraint",
            "unknown joint 'a_joint0' (equality #0)",
        ),
        (
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><body name="b" pos=".3 0 0"><joint name="jb" type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></body></worldbody><tendon><fixed name="t"><joint joint="a_joint0" coef="1"/></fixed></tendon></mujoco>"#,
            "joint 'a_joint0' not found in tendon 0, wrap 0",
            "unknown joint 'a_joint0' (tendon 't')",
        ),
    ] {
        let Err(err) = load_model(doc) else {
            panic!("{doc}: loaded");
        };
        assert_eq!(err.to_string(), words, "{doc}");
    }
}
