//! A `<key>` field written shorter than the model's, padded as MuJoCo 3.5.0's
//! `ExpandKeyframe` pads it (`user_model.cc:4754-4797`; ledger L499): `qvel`,
//! `act` and `ctrl` with 0; `qpos` past its last value with each joint's
//! value from `ComputeReference` as measured (a free joint 0 0 0 1 0 0 0
//! whatever its body's pose, a ball 1 0 0 0, a hinge or a slide its `ref` as
//! written, in degrees too); `mpos` and `mquat` for each mocap body they do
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
        // A free joint pads 0 0 0 1 0 0 0, not its body's pose.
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
