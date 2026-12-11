//! A flex's edge equality, as MuJoCo 3.5.0 makes one: an `<equality><flex>`
//! naming the flex, or a `<flexcomp>`'s `<edge equality="true">`, and none
//! otherwise.
//!
//! Each expected value was measured on MuJoCo 3.5.0 for the same document:
//! the `<flex>` ones each vertex a body of its own, the `<flexcomp>` ones in
//! the world body.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::fmt::Write as _;

use sim_core::EqualityType;
use sim_mjcf::{ElementKind, MjcfError, load_model};

/// MuJoCo's default `solref` and `solimp` (`mj_defaultSolRefImp`).
const SOLREF: [f64; 2] = [0.02, 1.0];
const SOLIMP: [f64; 5] = [0.9, 0.95, 0.001, 0.5, 2.0];

/// The bodies `v0`…`v3` at the corners of a unit square at height `z`, each
/// with three slides.
fn square_bodies(z: u32) -> String {
    let slides = r#"<joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/>"#;
    let mut bodies = String::new();
    for i in 0..4 {
        write!(
            bodies,
            r#"<body name="v{i}" pos="{} {} {z}">{slides}<inertial pos="0 0 0" mass="0.1" diaginertia="1e-6 1e-6 1e-6"/></body>"#,
            i % 2,
            i / 2
        )
        .unwrap();
    }
    bodies
}

/// A square flex `f` over [`square_bodies`] at height 0, `default` in
/// `<default>` and `equality` in `<equality>`.
fn square(default: &str, equality: &str) -> String {
    let bodies = square_bodies(0);
    format!(
        r#"<mujoco>
            <default>{default}</default>
            <worldbody>{bodies}</worldbody>
            <deformable>
                <flex name="f" dim="2" body="v0 v1 v2 v3" element="0 1 2  1 3 2">
                    <contact contype="0" conaffinity="0"/>
                </flex>
            </deformable>
            <equality>{equality}</equality>
        </mujoco>"#
    )
}

/// A 2×2 cloth flexcomp `c` with `children` (its `<edge>` and `<pin>`),
/// `default` in `<default>` and `equality` in `<equality>`.
fn cloth(children: &str, default: &str, equality: &str) -> String {
    format!(
        r#"<mujoco>
            <default>{default}</default>
            <worldbody>
                <flexcomp name="c" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2" mass="1">
                    {children}
                    <contact contype="0" conaffinity="0"/>
                </flexcomp>
            </worldbody>
            <equality>{equality}</equality>
        </mujoco>"#
    )
}

/// Two square flexes over bodies `a0`…`a3` at height 0 and `b0`…`b3` at
/// height 2, each vertex a body with three slides: the first flex written
/// with the attributes `first`, the second with `second` (a `name`, or
/// none), and `equality` in `<equality>`.
fn two_squares(first: &str, second: &str, equality: &str) -> String {
    let slides = r#"<joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/>"#;
    let mut bodies = String::new();
    for (prefix, z) in [('a', 0), ('b', 2)] {
        for i in 0..4 {
            write!(
                bodies,
                r#"<body name="{prefix}{i}" pos="{} {} {z}">{slides}<inertial pos="0 0 0" mass="0.1" diaginertia="1e-6 1e-6 1e-6"/></body>"#,
                i % 2,
                i / 2
            )
            .unwrap();
        }
    }
    let flex = |attributes: &str, prefix: char| {
        format!(
            r#"<flex {attributes}dim="2" body="{prefix}0 {prefix}1 {prefix}2 {prefix}3" element="0 1 2  1 3 2"><contact contype="0" conaffinity="0"/></flex>"#
        )
    };
    format!(
        "<mujoco><worldbody>{bodies}</worldbody><deformable>{}{}</deformable><equality>{equality}</equality></mujoco>",
        flex(first, 'a'),
        flex(second, 'b')
    )
}

#[test]
fn a_flex_no_equality_names_has_none() {
    let model = load_model(&square("", "")).unwrap();
    assert_eq!(model.neq, 0);
    assert_eq!(model.flex_edgeequality, vec![false]);
}

#[test]
fn an_equality_flex_names_its_flex() {
    let model = load_model(&square("", r#"<flex flex="f"/>"#)).unwrap();
    assert_eq!(model.eq_type, vec![EqualityType::Flex]);
    assert_eq!(model.eq_obj1id, vec![0]);
    assert_eq!(model.eq_obj2id, vec![usize::MAX]);
    assert_eq!(model.eq_solref, vec![SOLREF]);
    assert_eq!(model.eq_solimp, vec![SOLIMP]);
    assert_eq!(model.eq_active, vec![true]);
    assert_eq!(model.flex_edgeequality, vec![true]);
}

#[test]
fn an_equality_flex_takes_its_class_and_its_written_values() {
    // MuJoCo: the main class's 0.05 and 0.8, a class's 0.04, and a written
    // 0.03 with `active="false"`, which leaves `flex_edgeequality` set.
    let main = r#"<equality solref="0.05 1" solimp="0.8 0.9 0.01 0.5 2"/>"#;
    let model = load_model(&square(main, r#"<flex flex="f"/>"#)).unwrap();
    assert_eq!(model.eq_solref, vec![[0.05, 1.0]]);
    assert_eq!(model.eq_solimp, vec![[0.8, 0.9, 0.01, 0.5, 2.0]]);

    let class = r#"<default class="c"><equality solref="0.04 1"/></default>"#;
    let model = load_model(&square(class, r#"<flex flex="f" class="c"/>"#)).unwrap();
    assert_eq!(model.eq_solref, vec![[0.04, 1.0]]);

    let written = r#"<flex name="e" flex="f" solref="0.03 1" active="false"/>"#;
    let model = load_model(&square("", written)).unwrap();
    assert_eq!(model.eq_solref, vec![[0.03, 1.0]]);
    assert_eq!(model.eq_active, vec![false]);
    assert_eq!(model.eq_name, vec![Some("e".to_string())]);
    assert_eq!(model.flex_edgeequality, vec![true]);
}

#[test]
fn two_equalities_on_one_flex_both_load() {
    let model = load_model(&square(
        "",
        r#"<flex flex="f"/><flex flex="f" solref="0.03 1"/>"#,
    ))
    .unwrap();
    assert_eq!(model.eq_type, vec![EqualityType::Flex; 2]);
    assert_eq!(model.eq_obj1id, vec![0, 0]);
    assert_eq!(model.eq_solref, vec![SOLREF, [0.03, 1.0]]);
}

#[test]
fn an_equality_naming_no_flex_is_refused() {
    // MuJoCo: "unknown element 'nope' in equality constraint".
    let err = load_model(&square("", r#"<flex flex="nope"/>"#)).unwrap_err();
    assert!(
        matches!(&err, MjcfError::UndefinedReference { kind: ElementKind::Flex, name, .. } if name == "nope"),
        "{err}"
    );
}

#[test]
fn an_equality_flex_without_its_flex_is_refused() {
    // MuJoCo: "required attribute missing: 'flex'".
    let err = load_model(&square("", "<flex/>")).unwrap_err();
    assert!(
        matches!(&err, MjcfError::MissingAttribute { element, attribute, .. } if element == "flex" && attribute == "flex"),
        "{err}"
    );
}

#[test]
fn a_flexvert_equality_is_refused() {
    // MuJoCo loads it (an `mjEQ_FLEXVERT`, two rows per vertex), which
    // sim-core does not have.
    let err = load_model(&square("", r#"<flexvert flex="f"/>"#)).unwrap_err();
    assert!(matches!(&err, MjcfError::Unsupported { .. }), "{err}");
}

#[test]
fn a_vertex_equality_is_refused_after_mujocos_checks() {
    // MuJoCo checks a vertex equality's flex as a flex equality's:
    // "unknown element 'nope' in equality constraint", and "rigid flex 'c'
    // in equality constraint 0" for a flexcomp every vertex of which is
    // pinned.
    let err = load_model(&square("", r#"<flexvert flex="nope"/>"#)).unwrap_err();
    assert!(
        matches!(&err, MjcfError::UndefinedReference { kind: ElementKind::Flex, name, .. } if name == "nope"),
        "{err}"
    );
    let err = load_model(&cloth(
        r#"<pin id="0 1 2 3"/>"#,
        "",
        r#"<flexvert flex="c"/>"#,
    ))
    .unwrap_err();
    assert!(
        matches!(&err, MjcfError::InvalidModel { reason, .. } if reason.contains("rigid flex 'c'")),
        "{err}"
    );
    // A rigid flexcomp's `<edge equality="vert">` makes none, and loads, as
    // MuJoCo's; with one pin it makes one (MuJoCo's `mjEQ_FLEXVERT`).
    let model = load_model(&cloth(
        r#"<edge equality="vert"/><pin id="0 1 2 3"/>"#,
        "",
        "",
    ))
    .unwrap();
    assert_eq!(model.neq, 0);
    let err = load_model(&cloth(r#"<edge equality="vert"/><pin id="0"/>"#, "", "")).unwrap_err();
    assert!(matches!(&err, MjcfError::Unsupported { .. }), "{err}");
}

#[test]
fn an_empty_flex_name_binds_the_last_unnamed_flex() {
    // MuJoCo 3.5.0, each document measured (RL-12d C3, ledger L523): its
    // compiler binds `flex=""` to the last unnamed flex (`FindObject`,
    // `user_objects.cc:6005`) and flags each flex whose name is an edge
    // equality's `flex` (`user_model.cc:3433-3442`), so an empty one flags
    // every unnamed flex. A flagged flex's edge Jacobians are made; the rows
    // are the bound flex's alone, none while inactive.
    let s = std::f64::consts::FRAC_1_SQRT_2;
    // MuJoCo's Jacobians of the first flex's five edges, each over its two
    // vertex bodies' slides.
    let jacobians = [
        [s, -s, 0.0, -s, s, 0.0],
        [0.0, -1.0, 0.0, 0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0, 1.0, 0.0],
    ];
    let (u, f, g) = ("", r#"name="f" "#, r#"name="g" "#);
    let name = |attributes: &str| {
        attributes
            .strip_prefix(r#"name=""#)
            .and_then(|rest| rest.strip_suffix(r#"" "#))
            .map(str::to_owned)
    };
    for (names, equality, flagged, bound, rows) in [
        ([u, u], r#"<flex flex=""/>"#, [true, true], vec![1], 5),
        ([f, u], r#"<flex flex=""/>"#, [false, true], vec![1], 5),
        ([u, f], r#"<flex flex=""/>"#, [true, false], vec![0], 5),
        (
            [u, u],
            r#"<flex flex="" name="e"/>"#,
            [true, true],
            vec![1],
            5,
        ),
        (
            [u, u],
            r#"<flex flex=""/><flex flex=""/>"#,
            [true, true],
            vec![1, 1],
            10,
        ),
        (
            [u, f],
            r#"<flex flex="" active="false"/>"#,
            [true, false],
            vec![0],
            0,
        ),
        ([f, g], r#"<flex flex="g"/>"#, [false, true], vec![1], 5),
    ] {
        let xml = two_squares(names[0], names[1], equality);
        let model = load_model(&xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
        assert_eq!(model.flex_name, names.map(name), "{xml}");
        assert_eq!(model.flex_edgeequality, flagged, "{xml}");
        assert_eq!(model.eq_obj1id, bound, "{xml}");
        let mut data = model.make_data();
        data.forward(&model).unwrap();
        assert_eq!(data.efc_type.len(), rows, "{xml}");
        // The first flex's edges: MuJoCo's Jacobians where it is flagged;
        // zeros where it is not, where MuJoCo stores none (ledger L538).
        for (e, jacobian) in jacobians.iter().enumerate() {
            let adr = model.flexedge_J_rowadr[e];
            let made = &data.flexedge_J[adr..adr + model.flexedge_J_rownnz[e]];
            if flagged[0] {
                assert_eq!(made.len(), 6, "{xml}");
                for (made, want) in made.iter().zip(jacobian) {
                    assert!(
                        (made - want).abs() < 1e-12,
                        "edge {e}: {made} against {want}: {xml}"
                    );
                }
            } else {
                assert!(made.iter().all(|&x| x == 0.0), "edge {e}: {made:?}: {xml}");
            }
        }
    }
}

#[test]
fn an_empty_flex_name_with_no_unnamed_flex_is_refused() {
    // MuJoCo 3.5.0: "unknown element '' in equality constraint".
    let xml = two_squares(r#"name="f" "#, r#"name="g" "#, r#"<flex flex=""/>"#);
    let err = load_model(&xml).unwrap_err();
    assert!(
        matches!(&err, MjcfError::UndefinedReference { kind: ElementKind::Flex, name, .. } if name.is_empty()),
        "{err}"
    );
}

#[test]
fn a_flexcomp_named_empty_flags_every_unnamed_flex() {
    // MuJoCo 3.5.0, measured (RL-12d C3): the flexcomp's flex, flex 1, is
    // unnamed, so the equality its `<edge>` asks for, on it, flags the
    // unnamed `<flex>` as well (`user_model.cc:3433-3442`).
    let model = load_model(
        r#"<mujoco><worldbody><body name="a0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-6 1e-6 1e-6"/></body><body name="a1" pos="1 0 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-6 1e-6 1e-6"/></body><body name="a2" pos="0 1 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-6 1e-6 1e-6"/></body><flexcomp name="" type="grid" count="2 2 1" spacing="1 1 1" dim="2"><contact contype="0" conaffinity="0"/><edge equality="true"/></flexcomp></worldbody><deformable><flex dim="2" body="a0 a1 a2" element="0 1 2"><contact contype="0" conaffinity="0"/></flex></deformable></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.flex_name, [None, None]);
    assert_eq!(model.flex_edgenum, [3, 5]);
    assert_eq!(model.flex_edgeequality, [true, true]);
    assert_eq!(model.eq_obj1id, [1]);
    let mut data = model.make_data();
    data.forward(&model).unwrap();
    assert_eq!(data.efc_type.len(), 5);
}

/// Two unnamed 2×2 cloth flexcomps in the world body: the first at height
/// 0, pinned at vertices 2 and 3, with `first` before its `<pin>`; the
/// second at height 3 with `second`.
fn two_unnamed_cloths(first: &str, second: &str) -> String {
    format!(
        r#"<mujoco><worldbody><flexcomp name="" type="grid" count="2 2 1" spacing="1 1 1" dim="2" pos="0 0 0"><contact contype="0" conaffinity="0"/>{first}<pin id="2 3"/></flexcomp><flexcomp name="" type="grid" count="2 2 1" spacing="1 1 1" dim="2" pos="0 0 3"><contact contype="0" conaffinity="0"/>{second}</flexcomp></worldbody></mujoco>"#
    )
}

#[test]
fn an_unnamed_flexcomps_equality_binds_the_last_unnamed_flex() {
    // MuJoCo 3.5.0, measured (RL-12d review round 1): a flexcomp's `Make`
    // names its equality's flex by the flexcomp's name
    // (`user_flexcomp.cc:649`), which the compiler binds as a document's
    // `flex` (`user_objects.cc:6005`): the first unnamed flexcomp's
    // equality binds the second, the last unnamed flex, and is refused
    // when that one is rigid, not for its own.
    let eq = r#"<edge equality="true"/>"#;
    let model = load_model(&two_unnamed_cloths(eq, r#"<pin id="0 1"/>"#)).unwrap();
    assert_eq!(model.flex_edgeequality, [true, true]);
    assert_eq!(model.eq_obj1id, [1]);
    // The second asking for it.
    let second = format!(r#"{eq}<pin id="0 1"/>"#);
    let model = load_model(&two_unnamed_cloths("", &second)).unwrap();
    assert_eq!(model.eq_obj1id, [1]);
    let err = load_model(&two_unnamed_cloths(eq, r#"<pin id="0 1 2 3"/>"#)).unwrap_err();
    assert!(
        matches!(&err, MjcfError::InvalidModel { reason, .. } if reason.contains("rigid flex '' in equality constraint 0")),
        "{err}"
    );
    // A direct flexcomp whose unused free point leaves its compiled flex
    // rigid: beside an unnamed cloth, its equality binds the cloth and
    // loads; alone, it binds its own and is refused (review round 2).
    let own = |cloth: &str| {
        format!(
            r#"<mujoco><worldbody><flexcomp name="" type="direct" dim="1" point="0 0 0 1 0 0 2 0 0" element="0 1"><pin id="0 1"/>{eq}</flexcomp>{cloth}</worldbody></mujoco>"#
        )
    };
    let cloth = r#"<flexcomp name="" type="grid" count="2 2 1" spacing="1 1 1" dim="2" pos="0 0 3"><contact contype="0" conaffinity="0"/><pin id="2 3"/></flexcomp>"#;
    let model = load_model(&own(cloth)).unwrap();
    assert_eq!(model.flex_edgeequality, [true, true]);
    assert_eq!(model.eq_obj1id, [1]);
    let err = load_model(&own("")).unwrap_err();
    assert!(
        matches!(&err, MjcfError::InvalidModel { reason, .. } if reason.contains("rigid flex '' in equality constraint 0")),
        "{err}"
    );
}

#[test]
fn of_two_equalities_refused_after_the_keyframes_the_first_is_named() {
    // MuJoCo loads both documents (registry `D-FLEX-VERT-EQUALITY`); in
    // the second, the empty `flex`s bind the unnamed flex.
    let err = load_model(&square("", r#"<flexvert flex="f"/><flexvert flex="f"/>"#)).unwrap_err();
    assert!(
        matches!(&err, MjcfError::Unsupported { .. }) && err.to_string().ends_with("(equality #0)"),
        "{err}"
    );
    let unnamed = square("", r#"<flexvert flex=""/><flexvert flex=""/>"#)
        .replace(r#"<flex name="f" "#, "<flex ");
    let err = load_model(&unnamed).unwrap_err();
    assert!(
        matches!(&err, MjcfError::Unsupported { .. }) && err.to_string().ends_with("(equality #0)"),
        "{err}"
    );
}

#[test]
fn a_flexcomps_edge_equality_has_mujocos_own_parameters() {
    // MuJoCo: one unnamed active equality on the flexcomp, MuJoCo's default
    // `solref` and `solimp` under a main class that writes others, or the
    // `<edge>`'s own.
    let main = r#"<equality solref="0.05 1" solimp="0.8 0.9 0.01 0.5 2"/>"#;
    let model = load_model(&cloth(r#"<edge equality="true"/>"#, main, "")).unwrap();
    assert_eq!(model.eq_type, vec![EqualityType::Flex]);
    assert_eq!(model.eq_obj1id, vec![0]);
    assert_eq!(model.eq_solref, vec![SOLREF]);
    assert_eq!(model.eq_solimp, vec![SOLIMP]);
    assert_eq!(model.eq_active, vec![true]);
    assert_eq!(model.eq_name, vec![None]);

    let edge = r#"<edge equality="true" solref="0.03 1" solimp="0.7 0.8 0.002 0.5 2"/>"#;
    let model = load_model(&cloth(edge, "", "")).unwrap();
    assert_eq!(model.eq_solref, vec![[0.03, 1.0]]);
    assert_eq!(model.eq_solimp, vec![[0.7, 0.8, 0.002, 0.5, 2.0]]);

    for children in [r#"<edge equality="false"/>"#, ""] {
        let model = load_model(&cloth(children, "", "")).unwrap();
        assert_eq!(model.neq, 0, "{children}");
    }
}

#[test]
fn a_flexcomps_vertex_equality_and_an_unknown_keyword_are_refused() {
    let err = load_model(&cloth(r#"<edge equality="vert"/>"#, "", "")).unwrap_err();
    assert!(matches!(&err, MjcfError::Unsupported { .. }), "{err}");
    // MuJoCo: "invalid keyword: 'yes'".
    let err = load_model(&cloth(r#"<edge equality="yes"/>"#, "", "")).unwrap_err();
    assert!(matches!(&err, MjcfError::InvalidKeyword { .. }), "{err}");
    // MuJoCo reads the `<edge>`'s `solref` whatever its `equality`: "bad
    // format in attribute 'solref'" beside `false` too.
    for equality in ["false", "true"] {
        let edge = format!(r#"<edge equality="{equality}" solref="0.02 x"/>"#);
        assert!(load_model(&cloth(&edge, "", "")).is_err(), "{equality}");
    }
}

#[test]
fn a_flexcomps_equality_follows_the_documents() {
    // MuJoCo makes a flexcomp's equality while it reads `<worldbody>`, after
    // `<equality>`: `f`'s equality, then `c`'s, `f` flex 0 and `c` flex 1
    // (its `eq_obj1id` `[0, 1]`, measured).
    let bodies = square_bodies(1);
    let xml = format!(
        r#"<mujoco>
            <worldbody>
                {bodies}
                <flexcomp name="c" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2" mass="1">
                    <edge equality="true"/>
                    <contact contype="0" conaffinity="0"/>
                </flexcomp>
            </worldbody>
            <deformable>
                <flex name="f" dim="2" body="v0 v1 v2 v3" element="0 1 2  1 3 2">
                    <contact contype="0" conaffinity="0"/>
                </flex>
            </deformable>
            <equality><flex flex="f"/></equality>
        </mujoco>"#
    );
    let model = load_model(&xml).unwrap();
    assert_eq!(model.eq_obj1id, vec![0, 1]);
}

#[test]
fn a_rigid_flexcomp_makes_no_equality_and_one_named_is_refused() {
    // MuJoCo: every vertex pinned makes the flexcomp rigid, and `Make`
    // returns before it makes the `<edge>`'s equality; one naming it is
    // refused, "rigid flex 'c' in equality constraint 0".
    let pinned = r#"<edge equality="true"/><pin id="0 1 2 3"/>"#;
    let model = load_model(&cloth(pinned, "", "")).unwrap();
    assert_eq!(model.neq, 0);

    let err = load_model(&cloth(r#"<pin id="0 1 2 3"/>"#, "", r#"<flex flex="c"/>"#)).unwrap_err();
    assert!(
        matches!(&err, MjcfError::InvalidModel { reason, .. } if reason.contains("rigid flex 'c'")),
        "{err}"
    );

    // One pin: not rigid.
    let model = load_model(&cloth(r#"<pin id="0"/>"#, "", r#"<flex flex="c"/>"#)).unwrap();
    assert_eq!(model.neq, 1);
}
