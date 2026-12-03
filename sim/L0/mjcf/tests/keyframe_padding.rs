//! A `<key>` field written shorter than the model's, padded as MuJoCo 3.5.0's
//! `ExpandKeyframe` pads it (`user_model.cc:4754-4797`; ledger L499): `qvel`,
//! `act` and `ctrl` with 0; `qpos` past its last value with what
//! `ComputeReference` writes from each joint, by its class's joint type (a
//! hinge or a slide its `ref` as written, in degrees too; a ball 1 0 0 0; a
//! free joint its body's pose as written; a `<freejoint>` a hinge's), a
//! quaternion made unit after; `mpos` and `mquat` for each mocap body they do
//! not wholly write with its `pos` and `quat` as written (before a frame
//! composes into them; an `euler` or other alternative leaves `quat`
//! identity). A field longer than the model's is refused. Each value was
//! measured on MuJoCo 3.5.0 (2026-12-03, Rigid-loading PR RL-12a3d).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_core::Model;
use sim_mjcf::load_model;

fn load(xml: &str) -> Model {
    load_model(xml).unwrap_or_else(|e| panic!("{xml}: {e}"))
}

/// A free body at 0 0 1, a hinge, a mocap body at 2 0 1, two integrator
/// actuators and a motor: nq 8, nv 7, na 2, nu 3, nmocap 1; `key` its key.
fn model(key: &str) -> String {
    format!(
        r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size=".1"/></body><body pos="1 0 1"><joint name="j" type="hinge"/><geom size=".1"/></body><body mocap="true" pos="2 0 1"><geom size=".1" contype="0" conaffinity="0"/></body></worldbody><actuator><general joint="j" dyntype="integrator"/><general joint="j" dyntype="integrator"/><motor joint="j"/></actuator><keyframe><key {key}/></keyframe></mujoco>"#
    )
}

fn close(got: &[f64], want: &[f64]) -> bool {
    got.len() == want.len() && got.iter().zip(want).all(|(a, b)| (a - b).abs() <= 1e-12)
}

#[test]
fn a_short_field_is_padded_as_mujoco_pads_it() {
    let k = |key: &str| load(&model(key)).keyframes[0].clone();
    let key = k(r#"qpos="0 0""#);
    assert!(
        close(
            key.qpos.as_slice(),
            &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]
        ),
        "{:?}",
        key.qpos
    );
    let key = k(r#"qvel="1""#);
    assert!(
        close(key.qvel.as_slice(), &[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        "{:?}",
        key.qvel
    );
    let key = k(r#"act="1""#);
    assert!(close(key.act.as_slice(), &[1.0, 0.0]), "{:?}", key.act);
    let key = k(r#"ctrl="1""#);
    assert!(
        close(key.ctrl.as_slice(), &[1.0, 0.0, 0.0]),
        "{:?}",
        key.ctrl
    );
    // A mocap body's group not wholly written takes its written pos.
    let key = k(r#"mpos="1""#);
    assert!(
        close(key.mpos[0].as_slice(), &[2.0, 0.0, 1.0]),
        "{:?}",
        key.mpos
    );
    let key = k(r#"mquat="1 0""#);
    let q = key.mquat[0];
    assert!(close(&[q.w, q.i, q.j, q.k], &[1.0, 0.0, 0.0, 0.0]), "{q:?}");
}

#[test]
fn a_short_qpos_takes_each_joints_value_as_mujoco_computes_it() {
    for (xml, want) in [
        // A `<freejoint>`, which takes no class: a hinge's, 0, then a unit
        // quaternion, not its body's pose.
        (
            r#"<mujoco><worldbody><body pos="5 6 7" quat="0 1 0 0"><freejoint/><geom size=".1"/></body></worldbody><keyframe><key qpos="1"/></keyframe></mujoco>"#,
            vec![1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        ),
        (
            r#"<mujoco><worldbody><body pos="5 6 7"><joint type="free"/><geom size=".1"/></body><body pos="8 9 10" quat="0 0 0 1"><freejoint/><geom size=".1"/></body></worldbody><keyframe><key qpos="1"/></keyframe></mujoco>"#,
            vec![
                1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
            ],
        ),
        // A hinge's ref as written, in degrees; a slide's; a ball's identity.
        (
            r#"<mujoco><compiler angle="degree"/><worldbody><body><joint type="hinge" ref="90"/><geom size=".1"/></body><body><joint type="hinge" ref="45"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.1"/></keyframe></mujoco>"#,
            vec![0.1, 45.0],
        ),
        (
            r#"<mujoco><worldbody><body pos="3 3 3"><joint type="slide" ref="0.4"/><geom size=".1"/></body><body><joint type="ball"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.1"/></keyframe></mujoco>"#,
            vec![0.1, 1.0, 0.0, 0.0, 0.0],
        ),
        // Ending inside a quaternion: the written values, padded, made unit.
        (
            r#"<mujoco><worldbody><body pos="5 6 7"><freejoint/><geom size=".1"/></body></worldbody><keyframe><key qpos="1 2 3 0.5"/></keyframe></mujoco>"#,
            vec![1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0],
        ),
    ] {
        let m = load(xml);
        let got = m.keyframes[0].qpos.as_slice();
        assert!(close(got, &want), "{xml}: {got:?}");
    }
}

#[test]
fn a_short_mocap_field_takes_each_bodys_pose_as_written() {
    // Two mocap bodies, the second's group cut short: both of its places
    // take its pos, the first's written ones stay.
    let m = load(
        r#"<mujoco><worldbody><body mocap="true" pos="1 2 3"/><body mocap="true" pos="4 5 6" quat="0 0 1 0"/></worldbody><keyframe><key mpos="9 9 9 8" mquat="0 1 0 0"/></keyframe></mujoco>"#,
    );
    let key = &m.keyframes[0];
    assert!(
        close(key.mpos[0].as_slice(), &[9.0, 9.0, 9.0]),
        "{:?}",
        key.mpos
    );
    assert!(
        close(key.mpos[1].as_slice(), &[4.0, 5.0, 6.0]),
        "{:?}",
        key.mpos
    );
    let q = key.mquat[1];
    assert!(close(&[q.w, q.i, q.j, q.k], &[0.0, 0.0, 1.0, 0.0]), "{q:?}");
    // In a turned frame: its pos and quat as written, not the frame's; a
    // field not written takes the compiled pose.
    let m = load(
        r#"<mujoco><worldbody><frame pos="1 1 1" euler="0 0 90"><body mocap="true" pos="2 0 0"/></frame></worldbody><keyframe><key mpos="9"/><key mquat="1"/></keyframe></mujoco>"#,
    );
    let h = std::f64::consts::FRAC_1_SQRT_2;
    assert!(
        close(m.keyframes[0].mpos[0].as_slice(), &[2.0, 0.0, 0.0]),
        "{:?}",
        m.keyframes[0].mpos
    );
    let q = m.keyframes[0].mquat[0];
    assert!(close(&[q.w, q.i, q.j, q.k], &[h, 0.0, 0.0, h]), "{q:?}");
    assert!(
        close(m.keyframes[1].mpos[0].as_slice(), &[1.0, 3.0, 1.0]),
        "{:?}",
        m.keyframes[1].mpos
    );
    let q = m.keyframes[1].mquat[0];
    assert!(close(&[q.w, q.i, q.j, q.k], &[1.0, 0.0, 0.0, 0.0]), "{q:?}");
    // Turned by an alternative: its quat identity; a non-unit quat made unit.
    for xml in [
        r#"<mujoco><worldbody><body mocap="true" pos="1 2 3" euler="0 0 90"/></worldbody><keyframe><key mquat="1"/></keyframe></mujoco>"#,
        r#"<mujoco><worldbody><body mocap="true" pos="1 2 3" axisangle="0 0 1 90"/></worldbody><keyframe><key mquat="1"/></keyframe></mujoco>"#,
        r#"<mujoco><worldbody><body mocap="true" pos="1 2 3" quat="2 0 0 0"/></worldbody><keyframe><key mquat="1 0"/></keyframe></mujoco>"#,
    ] {
        let q = load(xml).keyframes[0].mquat[0];
        assert!(
            close(&[q.w, q.i, q.j, q.k], &[1.0, 0.0, 0.0, 0.0]),
            "{xml}: {q:?}"
        );
    }
}

#[test]
fn a_long_field_is_refused() {
    for key in [
        r#"qpos="0 0 1 1 0 0 0 0 0""#,
        r#"qvel="0 0 0 0 0 0 0 0""#,
        r#"act="1 2 3""#,
        r#"ctrl="1 2 3 4""#,
        r#"mpos="1 2 3 4""#,
        r#"mquat="1 0 0 0 0""#,
    ] {
        let xml = model(key);
        let error = load_model(&xml).expect_err(&xml).to_string();
        assert!(error.contains("does not match"), "{key}: {error}");
    }
}

/// A short `qpos` padded by each joint's CLASS's type, which MuJoCo 3.5.0's
/// `ComputeReference` reads from its copy of the joint's type, set from the
/// class when the joint is made and from the joint only once the bodies
/// compile, after the keyframes are padded (review round 1 RW-1): a write
/// runs into the next joints' places, which those overwrite; a `<freejoint>`
/// takes no class and pads as a hinge of `ref` 0, a cable's joints by the
/// type their cable writes (a hinge where it writes none); a flexcomp's take
/// their class's. Each value measured on MuJoCo
/// 3.5.0 (2026-12-03).
#[test]
fn a_short_qpos_pads_by_each_joints_class_type() {
    for (xml, want) in [
        // a free joint writing a `ref`, under the main class's hinge
        (
            r#"<mujoco><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body pos="5 6 7"><joint type="free" ref="3"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 3.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        ),
        // a hinge in a class of balls, which writes into the next joint's places
        (
            r#"<mujoco><default><default class="b"><joint type="ball"/></default></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body><joint class="b" type="hinge" ref="0.7"/><geom size=".1"/></body><body><joint class="b"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 1.0, 1.0, 0.0, 0.0, 0.0],
        ),
        // a joint in a class of free joints, its body's pose as written
        (
            r#"<mujoco><default><joint type="free"/></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body pos="5 6 7" quat="0 1 0 0"><joint/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 5.0, 6.0, 7.0, 0.0, 1.0, 0.0, 0.0],
        ),
        // a `<freejoint>` under a class of balls, a hinge's
        (
            r#"<mujoco><default><joint type="ball"/></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body pos="5 6 7"><freejoint/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        ),
        // a hinge under a class of free joints before a `<freejoint>`
        (
            r#"<mujoco><default><joint type="free"/></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body pos="5 6 7"><freejoint/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0],
        ),
        // a slide in a `childclass` of balls
        (
            r#"<mujoco><default><default class="b"><joint type="ball"/></default></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body childclass="b"><joint type="slide" ref="0.4"/><geom size=".1"/></body><body><joint type="ball"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 1.0, 1.0, 0.0, 0.0, 0.0],
        ),
        // a hinge in a class of slides, its class's `ref`
        (
            r#"<mujoco><default><default class="s"><joint type="slide" ref="0.9"/></default></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body><joint class="s" type="hinge"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 0.9],
        ),
        // a class's `ref` in degrees
        (
            r#"<mujoco><compiler angle="degree"/><default><default class="h"><joint ref="30"/></default></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body><joint class="h"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 30.0],
        ),
        // a cable's joints under a main class of free joints, hinges'
        (
            r#"<mujoco><default><joint type="free"/></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><composite type="cable" curve="s" count="4 1 1" size="1" initial="none"><geom type="capsule" size=".01"/></composite></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        ),
        // a cable's joints under a main class of slides
        (
            r#"<mujoco><default><joint type="slide" ref="0.3"/></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><composite type="cable" curve="s" count="4 1 1" size="1" initial="none"><geom type="capsule" size=".01"/></composite></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        ),
        // a slide padded after a written hinge (review round 1 RA-9, M09)
        (
            r#"<mujoco><worldbody><body><joint type="hinge"/><geom size=".1"/></body><body><joint type="slide" ref="0.4"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.1"/></keyframe></mujoco>"#,
            vec![0.1, 0.4],
        ),
    ] {
        let m = load(xml);
        let got = m.keyframes[0].qpos.as_slice();
        assert!(close(got, &want), "{xml}: {got:?}");
    }
    // A flexcomp's slides under a main class of balls pad as balls: each
    // writes four values from one place, the last ones past the end of
    // MuJoCo's reference `qpos` (undefined behaviour: it may stop, so not a
    // census document); the places within it as MuJoCo gives them where it
    // loads.
    let flexcomp = r#"<flexcomp name="f" type="grid" count="2 2 1" spacing=".1 .1 .1" dim="2"/>"#;
    let m = load(&format!(
        r#"<mujoco><default><joint type="ball"/></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body>{flexcomp}</worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#
    ));
    let mut want = vec![1.0; 13];
    want[0] = 0.5;
    let got = m.keyframes[0].qpos.as_slice();
    assert!(close(got, &want), "{got:?}");
    // An `mquat` whose group is cut short takes the body's whole `quat`
    // (review round 1 RA-9, M62).
    let q = load(r#"<mujoco><worldbody><body mocap="true" pos="1 2 3" quat="0 1 0 0"/></worldbody><keyframe><key mquat="1 0"/></keyframe></mujoco>"#).keyframes[0].mquat[0];
    assert!(close(&[q.w, q.i, q.j, q.k], &[0.0, 1.0, 0.0, 0.0]), "{q:?}");
}

/// A cable whose `<joint kind="main">` writes `type="free"`: MuJoCo 3.5.0
/// pads a short `qpos` as for free joints, seven values (a body's `pos` and
/// `quat`) for each joint of four, each write running into the next joint's
/// values and the last past the end of its reference `qpos`
/// (`ComputeReference`; measured: of 16 runs, 10 loaded it as `0.5
/// 0.316 0 0 0.949 …` and 6 stopped, killed); this crate pads as for a
/// cable whose `<joint>` writes no type, a hinge's of `ref` 0 (registry
/// D-KEYFRAME-CABLE-FREE). Not a census document: MuJoCo stops on it.
#[test]
fn a_cable_joint_written_free_pads_as_a_hinge() {
    let joint = r#"<joint kind="main" type="free"/>"#;
    let m = load(&format!(
        r#"<mujoco><worldbody><body><joint type="hinge"/><geom size=".1"/></body><composite type="cable" curve="s" count="4 1 1" size="1" initial="none">{joint}<geom type="capsule" size=".01"/></composite></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#
    ));
    let got = m.keyframes[0].qpos.as_slice();
    assert!(
        close(got, &[0.5, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]),
        "{got:?}"
    );
}

/// A cable's joints pad a short `qpos` by the type their `<joint
/// kind="main">` writes, with `ref` 0, as MuJoCo 3.5.0 pads them
/// (`OneComposite` writes the type on the cable's own default,
/// `xml_native_reader.cc:2660`, and `MakeCable` makes each joint from it,
/// `user_composite.cc:419`): a ball's 1 0 0 0 from a free first joint's
/// first place, where a slide, a hinge or no type writes 0 (fix-diff FA-1;
/// measured 2026-12-03).
#[test]
fn a_cable_joint_pads_by_the_type_its_cable_writes() {
    let cable = |joint: &str| {
        format!(
            r#"<mujoco><worldbody><body><joint type="hinge"/><geom size=".1"/></body><composite type="cable" curve="s" count="4 1 1" size="1" initial="free">{joint}<geom type="capsule" size=".01"/></composite></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#
        )
    };
    for (joint, x) in [
        (r#"<joint kind="main" type="ball"/>"#, 1.0),
        ("", 0.0),
        (r#"<joint kind="main" type="slide"/>"#, 0.0),
        (r#"<joint kind="main" type="hinge"/>"#, 0.0),
    ] {
        let xml = cable(joint);
        let qpos = load(&xml).keyframes[0].qpos.clone();
        let want = [
            0.5, x, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
        ];
        assert!(close(qpos.as_slice(), &want), "{xml}: {qpos:?}");
    }
}

/// What MuJoCo 3.5.0's writes leave where they meet (fix-diff FA-4, its X04,
/// X05, X06; measured 2026-12-03): a ball's whole 1 0 0 0 over the values a
/// joint before it wrote into its place; and a free class's pad from its
/// body's `pos` and `quat` as written in a frame, not as the frame turns
/// and moves them.
#[test]
fn a_short_qpos_pad_keeps_what_each_write_leaves() {
    for (xml, want) in [
        (
            r#"<mujoco><default><default class="f"><joint type="free"/></default><default class="b"><joint type="ball"/></default></default><worldbody><body pos="5 6 7" quat="0 1 0 0"><joint class="f" type="hinge"/><geom size=".1"/></body><body><joint class="b"/><geom size=".1"/></body><body><joint type="ball"/><geom size=".1"/></body><body><joint type="slide"/><geom size=".1"/></body></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
        ),
        (
            r#"<mujoco><default><default class="f"><joint type="free"/></default></default><worldbody><body><joint type="hinge"/><geom size=".1"/></body><frame pos="1 2 3" euler="0 0 90"><body pos="5 6 7" quat="0 1 0 0"><joint class="f"/><geom size=".1"/></body></frame></worldbody><keyframe><key qpos="0.5"/></keyframe></mujoco>"#,
            vec![0.5, 5.0, 6.0, 7.0, 0.0, 1.0, 0.0, 0.0],
        ),
    ] {
        let m = load(xml);
        let got = m.keyframes[0].qpos.as_slice();
        assert!(close(got, &want), "{xml}: {got:?}");
    }
}
