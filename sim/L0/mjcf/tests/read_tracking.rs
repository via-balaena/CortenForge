//! The read-tracking guard (book L47; 11-settled A4-Q4, here at run time):
//! every attribute MuJoCo 3.5.0's schema takes on an element this crate reads
//! is read, or passed over for a reason its reader gives, or the document is
//! refused (registry `D-UNREAD-ATTRIBUTE`), so no attribute the schema takes
//! is dropped without a word. An attribute the schema does not take reaches
//! the parser only in a frame's subtree, which MuJoCo's schema does not check
//! and its reader passes over; it is passed over here too. Every document
//! below was loaded by MuJoCo 3.5.0 on the census's oracle (2026-11-30): each
//! loads there.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{MjcfError, load_model};

/// Whether `error` is the guard's refusal of `attribute`.
fn is_unread(error: &MjcfError, attribute: &str) -> bool {
    matches!(error, MjcfError::Unsupported { .. })
        && error
            .to_string()
            .contains(&format!("attribute '{attribute}' on"))
        && error.to_string().contains("D-UNREAD-ATTRIBUTE")
}

#[test]
fn an_attribute_this_crate_does_not_read_is_refused() {
    // MuJoCo 3.5.0 sets the joint's stiffness and damping from it
    // (`AutoSpringDamper`); sim-mjcf does not.
    for xml in [
        r#"<mujoco><worldbody><body pos="0 0 1"><joint type="hinge" springdamper="0.1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><default><joint springdamper="0.1 1"/></default><worldbody><body pos="0 0 1"><joint type="hinge"/><geom size="0.1"/></body></worldbody></mujoco>"#,
    ] {
        let error = load_model(xml).unwrap_err();
        assert!(is_unread(&error, "springdamper"), "{error}");
    }
}

#[test]
fn what_the_schema_does_not_take_in_a_frames_subtree_is_passed_over() {
    load_model(
        r#"<mujoco><worldbody><frame><body pos="0 0 1"><joint type="hinge" foo="1" align="true"/><geom size="0.1"/></body></frame></worldbody></mujoco>"#,
    )
    .unwrap();
}

#[test]
fn what_has_no_effect_here_is_passed_over() {
    for xml in [
        // <size>: MuJoCo's arena, keyframes and user data (D-ARENA).
        r#"<mujoco><size memory="10M" nkey="1" nuserdata="2"/><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><size njmax="100" nconmax="50" nstack="100000"/><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
        // Saving a model, which this crate does not.
        r#"<mujoco><compiler saveinertial="true"/><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
        // How a mesh is drawn; `params` without `builtin`, which MuJoCo does
        // not read either.
        r#"<mujoco><asset><material name="m"/><mesh name="me" material="m" smoothnormal="true" params="1 2" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset><worldbody><body><geom type="mesh" mesh="me"/></body></worldbody></mujoco>"#,
        // A cable's joint's type, axis and fixed-constraint parameters, which
        // change nothing in MuJoCo's cable (measured: every model array).
        r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" prefix="c"><joint kind="main" damping="0.1" type="hinge" axis="1 0 0" solreffix="0.05 2" solimpfix="0.8 0.9 0.01 0.5 2"/><geom type="capsule" size=".01" mass="0.1"/></composite></worldbody></mujoco>"#,
    ] {
        load_model(xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
    }
}

#[test]
fn a_cables_joints_take_the_composite_joints_margin_and_solver_parameters() {
    // MuJoCo 3.5.0: three ball joints, each jnt_margin 0.01, jnt_solref
    // [0.05, 2], jnt_solimp [0.8, 0.9, 0.01, 0.5, 2], and each dof
    // dof_solref [0.03, 1.5], dof_solimp [0.7, 0.85, 0.02, 0.4, 3].
    let model = load_model(
        r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" prefix="c"><joint kind="main" damping="0.1" margin="0.01" solreflimit="0.05 2" solimplimit="0.8 0.9 0.01 0.5 2" solreffriction="0.03 1.5" solimpfriction="0.7 0.85 0.02 0.4 3"/><geom type="capsule" size=".01" mass="0.1"/></composite></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.jnt_margin, vec![0.01; 3]);
    assert_eq!(model.jnt_solref, vec![[0.05, 2.0]; 3]);
    assert_eq!(model.jnt_solimp, vec![[0.8, 0.9, 0.01, 0.5, 2.0]; 3]);
    assert_eq!(model.dof_solref, vec![[0.03, 1.5]; 9]);
    assert_eq!(model.dof_solimp, vec![[0.7, 0.85, 0.02, 0.4, 3.0]; 9]);
}
