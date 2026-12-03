//! Default classes made and named as MuJoCo 3.5.0 makes and names them (book
//! L16): every top-level `<default>` is the one main class, which `class` and
//! `childclass` may name `main`; a nested class copies its parent as the
//! parent stands when the class is made; and a class name that is empty,
//! repeated or unknown is refused. Each value or refusal is MuJoCo 3.5.0's
//! for the same document (measured).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use approx::assert_relative_eq;
use sim_mjcf::{
    ElementKind, MjcfBody, MjcfCamera, MjcfError, MjcfGeom, MjcfModel, load_model, model_from_mjcf,
    parse_mjcf_str,
};

/// The one joint's damping and armature.
fn joint_values(xml: &str) -> (f64, f64) {
    let model = load_model(xml).unwrap();
    (model.dof_damping[0], model.dof_armature[0])
}

fn refused(xml: &str) -> MjcfError {
    load_model(xml).unwrap_err()
}

fn assert_unknown_class(err: &MjcfError, name: &str) {
    assert!(
        matches!(err, MjcfError::UnknownClass { name: n, .. } if n == name),
        "{err}"
    );
}

#[test]
fn a_top_level_class_named_main_is_the_main_class() {
    let xml = r#"<mujoco><default class="main"><joint damping="2"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (2.0, 0.0));
}

#[test]
fn a_top_level_class_named_main_gives_a_site_its_values() {
    let model = load_model(
        r#"<mujoco><default class="main"><site type="box" size=".1 .2 .3"/></default><worldbody><body><geom size=".1"/><site name="s"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_relative_eq!(model.site_size[0].x, 0.1);
    assert_relative_eq!(model.site_size[0].y, 0.2);
    assert_relative_eq!(model.site_size[0].z, 0.3);
}

/// Inside a `childclass="a"` body, naming `main` takes the main class
/// (damping 2), not the body's class (7).
#[test]
fn an_element_may_name_the_main_class() {
    let xml = r#"<mujoco><default><joint damping="2"/><geom contype="2"/><site type="box" size=".03 .04 .05"/><default class="a"><joint damping="7"/><geom contype="4"/><site type="sphere" size=".2"/></default></default><worldbody><body childclass="a"><joint name="j" type="hinge" class="main"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (2.0, 0.0));
}

#[test]
fn a_site_may_name_the_main_class() {
    let model = load_model(
        r#"<mujoco><default><joint damping="2"/><geom contype="2"/><site type="box" size=".03 .04 .05"/><default class="a"><joint damping="7"/><geom contype="4"/><site type="sphere" size=".2"/></default></default><worldbody><body childclass="a"><geom size=".1"/><site name="s" class="main"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_relative_eq!(model.site_size[0].x, 0.03);
    assert_relative_eq!(model.site_size[0].z, 0.05);
}

#[test]
fn a_body_childclass_may_name_the_main_class() {
    let model = load_model(
        r#"<mujoco><default><joint damping="2"/><geom contype="2"/><site type="box" size=".03 .04 .05"/><default class="a"><joint damping="7"/><geom contype="4"/><site type="sphere" size=".2"/></default></default><worldbody><body childclass="a"><geom size=".1"/><body childclass="main"><joint name="j" type="hinge"/><geom size=".1"/></body></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_relative_eq!(model.dof_damping[0], 2.0);
    assert_eq!(model.geom_contype, vec![4, 2]);
}

#[test]
fn a_frame_childclass_may_name_the_main_class() {
    let model = load_model(
        r#"<mujoco><default><joint damping="2"/><geom contype="2"/><site type="box" size=".03 .04 .05"/><default class="a"><joint damping="7"/><geom contype="4"/><site type="sphere" size=".2"/></default></default><worldbody><body childclass="a"><frame childclass="main"><geom size=".1"/></frame></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.geom_contype, vec![2]);
}

/// Two top-level blocks are one main class, read in document order.
#[test]
fn top_level_blocks_merge_onto_the_main_class() {
    let xml = r#"<mujoco><default><joint damping="2"/></default><default><joint armature=".5"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (2.0, 0.5));
}

#[test]
fn a_top_level_block_named_main_twice_merges() {
    let xml = r#"<mujoco><default class="main"><joint damping="2"/></default><default class="main"><joint armature="1"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (2.0, 1.0));
}

#[test]
fn a_class_in_a_top_level_block_named_main_takes_its_values() {
    let xml = r#"<mujoco><default class="main"><joint damping="2"/><default class="a"><joint armature="1"/></default></default><worldbody><body><joint name="j" type="hinge" class="a"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (2.0, 1.0));
}

/// A class copies the main class as it stood when the class was made, so a
/// later top-level block does not reach it.
#[test]
fn a_class_does_not_see_a_later_top_level_block() {
    let xml = r#"<mujoco><default><default class="a"><joint damping="1"/></default></default><default><joint armature="2"/></default><worldbody><body><joint name="j" type="hinge" class="a"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (1.0, 0.0));
}

/// A block's own elements are read before its nested classes, wherever they
/// are written in it.
#[test]
fn a_class_sees_its_parents_elements_written_after_it() {
    let xml = r#"<mujoco><default><default class="a"><joint damping="1"/></default><joint armature="2"/></default><worldbody><body><joint name="j" type="hinge" class="a"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (1.0, 2.0));
}

#[test]
fn a_top_level_class_written_empty_is_the_main_class() {
    let xml = r#"<mujoco><default class=""><joint damping="2"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#;
    assert_eq!(joint_values(xml), (2.0, 0.0));
}

#[test]
fn an_unknown_class_is_refused() {
    let err = refused(
        r#"<mujoco><default><joint damping="2"/></default><worldbody><body><joint name="j" type="hinge" class="nope"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

#[test]
fn an_empty_class_name_on_an_element_is_refused() {
    let err = refused(
        r#"<mujoco><default><joint damping="2"/></default><worldbody><body><joint name="j" type="hinge" class=""/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert_unknown_class(&err, "");
}

#[test]
fn an_unknown_body_childclass_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><body childclass="nope"><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

#[test]
fn a_renamed_top_level_class_is_refused() {
    let err = refused(
        r#"<mujoco><default class="foo"><joint damping="2"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::RenamedRootClass { name, .. } if name == "foo"),
        "{err}"
    );
}

#[test]
fn a_repeated_class_name_is_refused() {
    let err = refused(
        r#"<mujoco><default><default class="a"/><default class="a"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::DuplicateName { kind: ElementKind::DefaultClass, name, .. } if name == "a"),
        "{err}"
    );
}

#[test]
fn a_nested_class_named_main_is_refused() {
    let err = refused(
        r#"<mujoco><default><default class="main"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::DuplicateName { kind: ElementKind::DefaultClass, name, .. } if name == "main"),
        "{err}"
    );
}

/// Ledger L26's second shape: before this commit's resolver it walked
/// `a`→`a` without end, growing memory (established by reading; not run on
/// that code).
#[test]
fn a_class_nested_in_a_class_of_its_name_is_refused() {
    let err = refused(
        r#"<mujoco><default><default class="a"><default class="a"/></default></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::DuplicateName { kind: ElementKind::DefaultClass, name, .. } if name == "a"),
        "{err}"
    );
}

/// Ledger L26's first shape.
#[test]
fn a_nested_class_without_a_name_is_refused() {
    let err = refused(
        r#"<mujoco><default><joint/><default><joint/></default></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(matches!(&err, MjcfError::EmptyClassName { .. }), "{err}");
}

/// The refusal names the class the nameless one is nested in.
#[test]
fn a_nested_class_without_a_name_is_located_at_its_parent() {
    let err = refused(
        r#"<mujoco><default><default class="a"><default><joint/></default></default></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(matches!(&err, MjcfError::EmptyClassName { .. }), "{err}");
    assert!(err.to_string().ends_with("(default 'a')"), "{err}");
    // Nested in the main class, it names `main`.
    let err = refused(
        r#"<mujoco><default><default><joint/></default></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(err.to_string().ends_with("(default 'main')"), "{err}");
}

#[test]
fn a_nested_class_written_empty_is_refused() {
    let err = refused(
        r#"<mujoco><default><default class=""><joint/></default></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(matches!(&err, MjcfError::EmptyClassName { .. }), "{err}");
}

/// MuJoCo 3.5.0's schema takes each element at most once in a class
/// ("unique element 'joint' found 2 times").
#[test]
fn an_element_written_twice_in_a_class_is_refused() {
    let err = refused(
        r#"<mujoco><default><joint damping="2"/><joint armature=".5"/></default><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::RepeatedElement { element, parent, .. } if element == "joint" && parent == "default"),
        "{err}"
    );
}

#[test]
fn an_unknown_site_class_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><body><geom size=".1"/><site name="s" class="nope"/></body></worldbody></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

#[test]
fn an_unknown_geom_class_in_a_frame_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><body><frame pos="1 0 0"><geom class="nope" size=".1"/></frame></body></worldbody></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

#[test]
fn an_unknown_tendon_class_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><tendon><fixed class="nope"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

#[test]
fn an_unknown_actuator_class_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><actuator><motor joint="j" class="nope"/></actuator></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

#[test]
fn an_unknown_equality_class_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><equality><joint joint1="j" class="nope"/></equality></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

#[test]
fn an_unknown_pair_class_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><geom name="a" size=".1"/><geom name="b" size=".1" pos="1 0 0"/></worldbody><contact><pair geom1="a" geom2="b" class="nope"/></contact></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

/// A sensor's `class` is sim-mjcf's own (MuJoCo 3.5.0 refuses the attribute),
/// checked as the other class names sim-mjcf reads are.
#[test]
fn an_unknown_sensor_class_is_refused() {
    let err = refused(
        r#"<mujoco><worldbody><body><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><sensor><jointpos joint="j" class="nope"/></sensor></mujoco>"#,
    );
    assert_unknown_class(&err, "nope");
}

/// An equality's class is checked when the equality is read, before the
/// bodies, joints or tendons it names, as MuJoCo 3.5.0's `GetClass` comes
/// first: each names an unknown class and a missing element.
#[test]
fn an_equalitys_class_is_checked_before_what_it_names() {
    for xml in [
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><equality><connect class="nope" body1="missing" anchor="0 0 0"/></equality></mujoco>"#,
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><equality><weld class="nope" body1="missing"/></equality></mujoco>"#,
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><equality><joint class="nope" joint1="missing"/></equality></mujoco>"#,
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom size=".1"/></body></worldbody><equality><tendon class="nope" tendon1="missing"/></equality></mujoco>"#,
    ] {
        assert_unknown_class(&refused(xml), "nope");
    }
}

/// A geom's unknown class is refused on the world body's own geoms and a
/// body's, outside any frame.
#[test]
fn an_unknown_geom_class_is_refused() {
    for xml in [
        r#"<mujoco><worldbody><geom class="nope" size=".1"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><body><geom class="nope" size=".1"/></body></worldbody></mujoco>"#,
    ] {
        assert_unknown_class(&refused(xml), "nope");
    }
}

/// A body's unknown `childclass` is refused where it is written, though no
/// element takes it (MuJoCo: "unknown default childclass").
#[test]
fn an_unknown_childclass_on_a_body_without_elements_is_refused() {
    assert_unknown_class(
        &refused(r#"<mujoco><worldbody><body childclass="nope"/></worldbody></mujoco>"#),
        "nope",
    );
}

/// Each equality kind's unknown class is refused. The distance equality is
/// sim-mjcf's own (MuJoCo 3.5.0's schema refuses the element).
#[test]
fn every_equality_kinds_unknown_class_is_refused() {
    for xml in [
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom size=".1"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="hinge"/><geom size=".1"/></body></worldbody><equality><connect class="nope" body1="b1" body2="b2" anchor="0 0 0"/></equality></mujoco>"#,
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom size=".1"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="hinge"/><geom size=".1"/></body></worldbody><equality><weld class="nope" body1="b1" body2="b2"/></equality></mujoco>"#,
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom size=".1"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="hinge"/><geom size=".1"/></body></worldbody><tendon><fixed name="t1"><joint joint="j" coef="1"/></fixed><fixed name="t2"><joint joint="j2" coef="1"/></fixed></tendon><equality><tendon class="nope" tendon1="t1" tendon2="t2"/></equality></mujoco>"#,
        r#"<mujoco><worldbody><body name="b1"><joint name="j" type="hinge"/><geom name="g1" size=".1"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="hinge"/><geom name="g2" size=".1"/></body></worldbody><equality><distance class="nope" geom1="g1" geom2="g2"/></equality></mujoco>"#,
    ] {
        assert_unknown_class(&refused(xml), "nope");
    }
}

/// A mesh takes its class's values, as MuJoCo 3.5.0's asset reader gives
/// it its class (a tetrahedron of volume 1/6 at density 1000: MuJoCo's body
/// mass 1333.33 under its class's scale 2, 166.67 at scale 1).
#[test]
fn a_mesh_takes_its_class() {
    let model = load_model(
        r#"<mujoco><default><default class="m"><mesh scale="2 2 2"/></default></default><asset><mesh name="t" class="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1" face="0 2 1 0 1 3 0 3 2 1 2 3"/></asset><worldbody><body><freejoint/><geom type="mesh" mesh="t"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_relative_eq!(model.body_mass[1], 4000.0 / 3.0, max_relative = 1e-12);
}

#[test]
fn a_mesh_may_name_the_main_class() {
    let model = load_model(
        r#"<mujoco><default><mesh scale="3 3 3"/></default><asset><mesh name="t" class="main" vertex="0 0 0 1 0 0 0 1 0 0 0 1" face="0 2 1 0 1 3 0 3 2 1 2 3"/></asset><worldbody><body><freejoint/><geom type="mesh" mesh="t"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_relative_eq!(model.body_mass[1], 4500.0, max_relative = 1e-12);
}

#[test]
fn a_meshs_own_scale_beats_its_class() {
    let model = load_model(
        r#"<mujoco><default><default class="m"><mesh scale="2 2 2"/></default></default><asset><mesh name="t" class="m" scale="0.5 0.5 0.5" vertex="0 0 0 1 0 0 0 1 0 0 0 1" face="0 2 1 0 1 3 0 3 2 1 2 3"/></asset><worldbody><body><freejoint/><geom type="mesh" mesh="t"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_relative_eq!(model.body_mass[1], 125.0 / 6.0, max_relative = 1e-12);
}

#[test]
fn an_unknown_mesh_class_is_refused() {
    assert_unknown_class(
        &refused(
            r#"<mujoco><asset><mesh name="t" class="nope" vertex="0 0 0 1 0 0 0 1 0 0 0 1" face="0 2 1 0 1 3 0 3 2 1 2 3"/></asset><worldbody><body><freejoint/><geom type="mesh" mesh="t"/></body></worldbody></mujoco>"#,
        ),
        "nope",
    );
}

/// A `<freejoint>` is made without defaults (MuJoCo 3.5.0's
/// `mjs_addFreeJoint`): no class reaches it, the main class or a
/// `childclass`; its own `group` is read. A `<joint type="free">` takes its
/// class.
#[test]
fn a_freejoint_takes_no_class() {
    for xml in [
        r#"<mujoco><default><joint damping="1" armature="0.1" frictionloss="0.2" group="2"/></default><worldbody><body><freejoint/><geom size=".1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><default><default class="c"><joint damping="1" armature="0.1" frictionloss="0.2" group="2"/></default></default><worldbody><body childclass="c"><freejoint/><geom size=".1"/></body></worldbody></mujoco>"#,
    ] {
        let model = load_model(xml).unwrap();
        assert_eq!(model.dof_damping, vec![0.0; 6]);
        assert_eq!(model.dof_armature, vec![0.0; 6]);
        assert_eq!(model.dof_frictionloss, vec![0.0; 6]);
        assert_eq!(model.jnt_group, vec![0]);
    }
}

#[test]
fn a_freejoint_is_not_limited_by_its_bodys_class() {
    let model = load_model(
        r#"<mujoco><default><joint limited="true" range="-1 1"/></default><worldbody><body><freejoint/><geom size=".1"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.jnt_limited, vec![false]);
}

#[test]
fn a_freejoint_reads_its_own_group() {
    let model = load_model(
        r#"<mujoco><default><joint group="2"/></default><worldbody><body><freejoint group="4"/><geom size=".1"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.jnt_group, vec![4]);
}

#[test]
fn a_joint_of_type_free_takes_its_class() {
    let model = load_model(
        r#"<mujoco><default><joint damping="1" armature="0.1" frictionloss="0.2" group="2"/></default><worldbody><body><joint type="free"/><geom size=".1"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.dof_damping, vec![1.0; 6]);
    assert_eq!(model.jnt_group, vec![2]);
}

/// In a frame's subtree, which MuJoCo 3.5.0's schema does not check, a
/// `class` on an `<inertial>`, a `<freejoint>`, a `<composite>`, a
/// `<flexcomp>` or a body's `<plugin>` is looked up as MuJoCo's reader looks
/// up every child's (`GetClass`): an unknown one is refused, a known one
/// changes nothing (ledger L251; the RL-12a2 fix-diff pass's documents and
/// Rigid-loading PR RL-12a3d's, measured on MuJoCo 3.5.0 2026-12-03).
#[test]
fn a_class_on_a_child_it_changes_nothing_in_is_looked_up() {
    for xml in [
        r#"<mujoco><worldbody><frame><body><inertial class="nope" pos="0 0 0" mass="1" diaginertia="1 1 1"/><freejoint/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><frame><body><inertial class="nope" pos="0 0 0" mass="1" diaginertia="1 1 1"/><freejoint/><geom size=".1"/></body></frame></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><body><frame><body><inertial class="nope" pos="0 0 0" mass="1" diaginertia="1 1 1"/><joint/><geom size=".1"/></body></frame><geom size=".1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body><freejoint class="nope"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><composite class="nope" type="cable" curve="s" count="4 1 1" size="1" initial="none"><joint kind="main" damping="0.1"/><geom type="capsule" size=".01"/></composite></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><flexcomp class="nope" name="fc" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2"/></frame></worldbody></mujoco>"#,
        r#"<mujoco><extension><plugin plugin="mujoco.elasticity.cable"/></extension><worldbody><frame><body><freejoint/><plugin class="nope" plugin="mujoco.elasticity.cable"><config key="twist" value="1e6"/><config key="bend" value="1e9"/></plugin><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        // A body's composite and flexcomp, below a frame.
        r#"<mujoco><worldbody><frame><body><freejoint/><geom size=".1"/><composite class="nope" type="cable" curve="s" count="4 1 1" size="1" initial="none"><geom type="capsule" size=".01"/></composite></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body><freejoint/><geom size=".1"/><flexcomp class="nope" name="fc" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2"/></body></frame></worldbody></mujoco>"#,
        // MuJoCo's reader names the class before the compiler's fault.
        r#"<mujoco><worldbody><frame><composite class="nope" type="cable" curve="s" count="4 1 1" size="1" initial="none"><geom type="capsule" size=".01"/></composite></frame><geom size="-1"/></worldbody></mujoco>"#,
        // Of two inertials, the second's class.
        r#"<mujoco><default><default class="c"/></default><worldbody><frame><body><joint/><inertial class="c" pos="0 0 0" mass="1" diaginertia="1 1 1"/><inertial class="nope" pos="0 0 0" mass="2"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
    ] {
        assert_unknown_class(&refused(xml), "nope");
    }
    for xml in [
        r#"<mujoco><default><default class="c"><geom mass="7"/></default></default><worldbody><frame><body><inertial class="c" pos="0 0 0" mass="1" diaginertia="1 1 1"/><freejoint/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><default><default class="c"><joint damping="2" armature="0.5"/></default></default><worldbody><frame><body><freejoint class="c"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><default><default class="c"><geom friction="0.3" mass="7"/><joint damping="2"/></default></default><worldbody><frame><composite class="c" type="cable" curve="s" count="4 1 1" size="1" initial="none"><joint kind="main" damping="0.1"/><geom type="capsule" size=".01"/></composite></frame></worldbody></mujoco>"#,
        r#"<mujoco><default><default class="c"><geom friction="0.3"/></default></default><worldbody><frame><flexcomp type="grid" count="2 2 1" spacing=".1 .1 .1" dim="2" name="f" class="c"/></frame></worldbody></mujoco>"#,
        r#"<mujoco><default><default class="c"><joint damping="3"/></default></default><worldbody><frame><body><freejoint class="main"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
    ] {
        let with = load_model(xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
        let without = load_model(
            &xml.replace(r#" class="c" "#, " ")
                .replace(r#" class="c"/"#, "/")
                .replace(r#" class="main""#, ""),
        )
        .unwrap();
        assert_eq!(
            (with.nbody, with.njnt, with.ngeom, with.nflex),
            (without.nbody, without.njnt, without.ngeom, without.nflex),
            "{xml}"
        );
        assert_eq!(with.body_mass, without.body_mass, "{xml}");
        assert_eq!(with.dof_damping, without.dof_damping, "{xml}");
        assert_eq!(with.dof_armature, without.dof_armature, "{xml}");
        assert_eq!(with.geom_friction, without.geom_friction, "{xml}");
    }
}

/// Review round 1 RB-1's documents: an unknown class on an element of a kind
/// main looked up, written before one on a child a class changes nothing in.
const EARLIER_CLASS_FIRST: &[&str] = &[
    r#"<mujoco>
<worldbody>
  <frame>
    <body name="b">
      <geom class="nope1" size=".1"/>
      <inertial class="nope2" pos="0 0 0" mass="1" diaginertia="1 1 1"/>
    </body>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <frame>
    <body name="b">
      <camera class="nope1"/>
      <inertial class="nope2" pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      <geom size=".1"/>
    </body>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <frame>
    <body name="b">
      <site class="nope1"/>
      <inertial class="nope2" pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      <geom size=".1"/>
    </body>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <frame>
    <body name="b">
      <joint class="nope1"/>
      <inertial class="nope2" pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      <geom size=".1"/>
    </body>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <body name="b">
    <frame>
      <geom class="nope1" size=".1"/>
      <composite class="nope2" type="cable" count="4 1 1" curve="s" size="1" initial="none">
        <geom type="capsule" size=".005"/>
      </composite>
    </frame>
  </body>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <frame>
    <body name="b">
      <geom class="nope1" size=".1"/>
      <flexcomp class="nope2" name="fc" type="grid" count="3 3 1" spacing=".1 .1 .1" dim="2"/>
    </body>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <frame>
    <body name="b">
      <light class="nope1"/>
      <plugin class="nope2" plugin="mujoco.elasticity.cable"/>
      <geom size=".1"/>
    </body>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <frame>
    <body name="b">
      <geom size=".1"/>
      <body name="c" childclass="nope1"><geom size=".1"/></body>
      <inertial class="nope2" pos="0 0 0" mass="1" diaginertia="1 1 1"/>
    </body>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
  <frame>
    <geom class="nope1" size=".1"/>
    <flexcomp class="nope2" name="fc" type="grid" count="3 3 1" spacing=".1 .1 .1" dim="2"/>
  </frame>
</worldbody>
</mujoco>"#,
    r#"<mujoco>
<worldbody>
<frame>
<body name="b">
<geom size=".1"/>
<frame><geom class="n1" size=".1"/></frame>
<inertial class="n2" pos="0 0 0" mass="1"/>
</body>
</frame>
</worldbody>
</mujoco>"#,
];

/// A class on a child it changes nothing in is looked up where it is
/// written, so where an earlier element's class is unknown too, that one is
/// named, as MuJoCo 3.5.0 names it (review round 1 RB-1's documents,
/// measured 2026-12-03: the first class written).
#[test]
fn a_class_on_a_child_it_changes_nothing_in_is_looked_up_where_it_is_written() {
    for xml in EARLIER_CLASS_FIRST {
        // The first class the document writes (`class` or `childclass`).
        let first = xml
            .split("class=\"")
            .nth(1)
            .and_then(|s| s.split('"').next());
        assert_unknown_class(&refused(xml), first.unwrap());
    }
}

/// A class on a child it changes nothing in is named at the child's kind
/// (review round 1 RA-9, M42): an inertial, a flexcomp (a flex), a
/// composite, a freejoint (a joint) and a plugin, each in the body holding
/// it.
#[test]
fn a_class_on_a_child_it_changes_nothing_in_is_named_at_the_child() {
    for (xml, at) in [
        (
            r#"<mujoco><worldbody><frame><body name="b"><inertial class="nope" pos="0 0 0" mass="1" diaginertia="1 1 1"/><freejoint/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
            "(inertial in body 'b')",
        ),
        (
            r#"<mujoco><worldbody><frame><body name="b"><flexcomp class="nope" type="grid" count="2 2 1" spacing=".1 .1 .1" radius=".01" dim="2" name="f"/></body></frame></worldbody></mujoco>"#,
            "(flex in body 'b')",
        ),
        (
            r#"<mujoco><worldbody><frame><body name="b"><freejoint class="nope"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
            "(joint in body 'b')",
        ),
        (
            r#"<mujoco><worldbody><frame><body name="b"><freejoint/><geom size=".1"/><composite class="nope" type="cable" curve="s" count="4 1 1" size="1" initial="none"><geom type="capsule" size=".01"/></composite></body></frame></worldbody></mujoco>"#,
            "(composite in body 'b')",
        ),
        (
            r#"<mujoco><extension><plugin plugin="mujoco.elasticity.cable"/></extension><worldbody><frame><body name="b"><freejoint/><plugin class="nope" plugin="mujoco.elasticity.cable"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
            "(plugin in body 'b')",
        ),
    ] {
        let err = refused(xml);
        assert_unknown_class(&err, "nope");
        assert!(err.to_string().ends_with(at), "{xml}: {err}");
    }
}

/// The elements a class is written on below, each valid but for its class
/// `@c`: the five a class changes nothing in, then the five it sets, and a
/// child body's and a frame's `childclass`.
const CLASSED: [(&str, &str); 12] = [
    (
        "inertial",
        r#"<inertial class="@c" pos="0 0 0" mass="1" diaginertia="1 1 1"/>"#,
    ),
    ("freejoint", r#"<freejoint class="@c"/>"#),
    (
        "composite",
        r#"<composite class="@c" type="cable" count="4 1 1" curve="s" size="1" initial="none"><geom type="capsule" size=".005"/></composite>"#,
    ),
    (
        "flexcomp",
        r#"<flexcomp class="@c" name="f@c" type="grid" count="2 2 1" spacing=".1 .1 .1" dim="2"/>"#,
    ),
    (
        "plugin",
        r#"<plugin class="@c" plugin="mujoco.elasticity.cable"/>"#,
    ),
    ("joint", r#"<joint class="@c"/>"#),
    ("geom", r#"<geom class="@c" size=".1"/>"#),
    ("site", r#"<site class="@c"/>"#),
    ("camera", r#"<camera class="@c"/>"#),
    ("light", r#"<light class="@c"/>"#),
    ("body", r#"<body childclass="@c"><geom size=".1"/></body>"#),
    (
        "frame",
        r#"<frame childclass="@c"><geom size=".1"/></frame>"#,
    ),
];

/// Where two elements `@a` and `@b` sit: in one body, in sibling bodies, in
/// a child body before an element of its parent, in a parent before its
/// child body.
const LAYOUTS: [(&str, &str); 4] = [
    ("same", r#"<body name="b"><geom size=".1"/>@a@b</body>"#),
    (
        "siblings",
        r#"<body name="b1"><geom size=".1"/>@a</body><body name="b2"><geom size=".1"/>@b</body>"#,
    ),
    (
        "child_first",
        r#"<body name="a"><geom size=".1"/><body name="c"><geom size=".1"/>@a</body>@b</body>"#,
    ),
    (
        "parent_first",
        r#"<body name="a"><geom size=".1"/>@a<body name="c"><geom size=".1"/>@b</body></body>"#,
    ),
];

/// A document holding `body` in a frame of the world body (the schema takes
/// a class on a child it changes nothing in only there), with the extension
/// a body's plugin names where one is written.
fn in_a_frame(body: &str) -> String {
    let extension = if body.contains("plugin=") {
        r#"<extension><plugin plugin="mujoco.elasticity.cable"/></extension>"#
    } else {
        ""
    };
    format!("<mujoco>{extension}<worldbody><frame>{body}</frame></worldbody></mujoco>")
}

/// `layout` holding `a` then `b`.
fn laid_out(layout: &str, a: &str, b: &str) -> String {
    in_a_frame(&layout.replace("@a", a).replace("@b", b))
}

/// Of two unknown classes, the one written first is named, whatever the two
/// elements' kinds and wherever they sit, as MuJoCo 3.5.0's reader looks
/// each up where it meets it (`GetClass`, `xml_native_reader.cc:3518`; its
/// words for a `childclass` name the element, not the class). Review round 1
/// RB-1 and fix-diff FA-2 and FW-1 found the order by kind naming the later
/// one; the 506 documents measured on MuJoCo 3.5.0 (2026-12-03) each name
/// the first.
#[test]
fn of_two_unknown_classes_the_first_written_is_named() {
    let mut documents = 0;
    for (a_kind, a) in CLASSED {
        for (b_kind, b) in CLASSED {
            if a_kind == b_kind {
                continue;
            }
            for (layout_name, layout) in LAYOUTS {
                // A free joint only in a top-level body.
                let in_child = match layout_name {
                    "child_first" => a_kind,
                    "parent_first" => b_kind,
                    _ => "",
                };
                if in_child == "freejoint" {
                    continue;
                }
                let xml = laid_out(layout, &a.replace("@c", "n1"), &b.replace("@c", "n2"));
                assert_unknown_class(&refused(&xml), "n1");
                documents += 1;
            }
        }
    }
    assert_eq!(documents, 506);
}

/// An unknown class beside a zero-length `fromto`, a capsule's, a box's or
/// a site's, written before or after it: the class is named, which MuJoCo
/// 3.5.0's reader looks up before its compiler meets the `fromto` (fix-diff
/// FA-2; the 96 documents measured, 2026-12-03).
#[test]
fn an_unknown_class_is_named_before_a_fromto_fault() {
    let fromtos = [
        r#"<geom type="capsule" fromto="0 0 0 0 0 0" size=".1"/>"#,
        r#"<geom type="box" fromto="0 0 0 0 0 0" size=".1 .1 .1"/>"#,
        r#"<site type="capsule" fromto="0 0 0 0 0 0" size=".1"/>"#,
    ];
    let mut documents = 0;
    for (_, element) in CLASSED.iter().take(8) {
        let element = element.replace("@c", "n1");
        for fromto in fromtos {
            for (_, layout) in LAYOUTS.iter().take(2) {
                for (a, b) in [(element.as_str(), fromto), (fromto, element.as_str())] {
                    let xml = laid_out(layout, a, b);
                    assert_unknown_class(&refused(&xml), "n1");
                    documents += 1;
                }
            }
        }
    }
    assert_eq!(documents, 96);
}

/// A `childclass` `n1` around an element `@a`: a body's, a frame's in a
/// body, a frame's around a child body, a frame's in the world body; and
/// whether the element sits in the frame itself, where the schema takes no
/// joint, inertial or plugin.
const AROUND: [(&str, bool); 4] = [
    (
        r#"<body name="b" childclass="n1"><geom size=".1"/>@a</body>"#,
        false,
    ),
    (
        r#"<body name="b"><geom size=".1"/><frame childclass="n1">@a</frame></body>"#,
        true,
    ),
    (
        r#"<body name="b"><geom size=".1"/><frame childclass="n1"><body name="c"><geom size=".1"/>@a</body></frame></body>"#,
        false,
    ),
    (r#"<frame childclass="n1">@a</frame>"#, true),
];

/// An unknown `childclass` around an element whose own class is unknown too:
/// the `childclass` is named, which MuJoCo 3.5.0's reader looks up when it
/// meets the body or frame, before its children (`GetClass`,
/// `xml_native_reader.cc:3518`; its words, "unknown default childclass",
/// name the body or frame; fix-diff FB-1, the 40 documents measured
/// 2026-12-03).
#[test]
fn a_childclass_is_named_before_a_class_it_holds() {
    let mut documents = 0;
    for (around, in_the_frame) in AROUND {
        for (kind, element) in CLASSED {
            if in_the_frame && matches!(kind, "inertial" | "freejoint" | "joint" | "plugin") {
                continue;
            }
            let xml = in_a_frame(&around.replace("@a", &element.replace("@c", "n2")));
            assert_unknown_class(&refused(&xml), "n1");
            documents += 1;
        }
    }
    assert_eq!(documents, 40);
}

/// An unknown class located at the element that writes it, in the body
/// holding it, of the kind MuJoCo 3.5.0's words name (`Element 'camera'`;
/// a flexcomp's a flex and a `<freejoint>`'s a joint, as this crate names
/// them; fix-diff FB-2, the 12 documents measured 2026-12-03).
#[test]
fn an_unknown_class_is_located_at_its_element() {
    let located = [
        "(inertial in body 'b')",
        "(joint in body 'b')",
        "(composite in body 'b')",
        "(flex in body 'b')",
        "(plugin in body 'b')",
        "(joint 'b_joint0' in body 'b')",
        "(geom in body 'b')",
        "(site in body 'b')",
        "(camera in body 'b')",
        "(light in body 'b')",
        "(body)",
        "(frame in body 'b')",
    ];
    for ((kind, element), at) in CLASSED.iter().zip(located) {
        let xml = laid_out(LAYOUTS[0].1, &element.replace("@c", "n1"), "");
        let error = refused(&xml);
        assert_unknown_class(&error, "n1");
        assert!(error.to_string().ends_with(at), "{kind}: {error}");
    }
}

/// A model built or edited in code, whose `items` do not list each element:
/// one no entry reaches is looked up after the listed ones, each list in its
/// own order, child bodies before cameras, as `MjcfBody::items` numbers it
/// (fix-diff FB-3; no MuJoCo document makes such a model). So the child
/// body's class is named first here.
#[test]
fn an_element_no_item_lists_is_looked_up_after_the_listed_ones() {
    let classed_geom = |class: &str| MjcfGeom {
        class: Some(class.to_owned()),
        ..MjcfGeom::default()
    };
    // Built in code: a camera of class n1 beside a child body's geom of n2.
    let mut built = MjcfModel::default();
    let mut body = MjcfBody::new("b");
    body.geoms.push(MjcfGeom::default());
    body.cameras.push(MjcfCamera {
        class: Some("n1".to_owned()),
        ..MjcfCamera::default()
    });
    let mut child = MjcfBody::new("c");
    child.geoms.push(classed_geom("n2"));
    body.children.push(child);
    built.worldbody.children.push(body);
    // Read, then a geom of n1 pushed beside the child body read with n2.
    let xml = laid_out(
        LAYOUTS[0].1,
        r#"<body name="c"><geom class="n2" size=".1"/></body>"#,
        "",
    );
    let mut edited = parse_mjcf_str(&xml).unwrap();
    edited.worldbody.frames[0].bodies[0]
        .geoms
        .push(classed_geom("n1"));
    for model in [built, edited] {
        assert_unknown_class(&model_from_mjcf(&model, None).unwrap_err(), "n2");
    }
}
