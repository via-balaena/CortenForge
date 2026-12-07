//! What MuJoCo 3.5.0 keeps as written, which this crate kept otherwise
//! before Rigid-loading RL-12c3: a user data width `<size>` writes where no
//! object of the kind exists (ledger L461); every `<exclude>`, a repeat too,
//! in MuJoCo's order (ledger L390); an actuator's control, force and
//! activation ranges, limited or not, each clamp reading its flag (ledger
//! L364). And a model built in code, or read from an MJB file, whose
//! equality order names an equality twice or leaves one out, refused (ledger
//! L347; no MJCF document can write either).
//!
//! Each document's expected values are MuJoCo 3.5.0's, measured on the
//! document by path.

// The cases are data tables (one assert per row, each naming its document).
#![allow(clippy::unwrap_used, clippy::expect_used)]

use sim_mjcf::{
    EqualityKind, MjcfConnect, MjcfEquality, MjcfWeld, load_model, model_from_mjcf, parse_mjcf_str,
};

/// Documents and MuJoCo's `nuser_body`, `nuser_jnt`, `nuser_geom`,
/// `nuser_site`, `nuser_tendon`, `nuser_actuator`, `nuser_sensor`: the count
/// `<size>` writes, kept with no object of the kind (`user_model.cc:1832-1878`
/// computes only `-1`'s, the longest array, 0 with none).
const NUSER: &[(&str, [i32; 7])] = &[
    (
        r#"<mujoco><size nuser_site="1" nuser_tendon="2" nuser_actuator="3" nuser_sensor="4"/><worldbody/></mujoco>"#,
        [0, 0, 0, 1, 2, 3, 4],
    ),
    (
        r#"<mujoco><size nuser_jnt="2" nuser_geom="3"/><worldbody/></mujoco>"#,
        [0, 2, 3, 0, 0, 0, 0],
    ),
    (
        r#"<mujoco><size nuser_body="2"/><worldbody/></mujoco>"#,
        [2, 0, 0, 0, 0, 0, 0],
    ),
    (
        r#"<mujoco><size nuser_site="2"/><worldbody><site name="s"/></worldbody></mujoco>"#,
        [0, 0, 0, 2, 0, 0, 0],
    ),
    (
        r#"<mujoco><size nuser_body="-1" nuser_jnt="-1" nuser_geom="-1" nuser_site="-1" nuser_tendon="-1" nuser_actuator="-1" nuser_sensor="-1"/><worldbody/></mujoco>"#,
        [0, 0, 0, 0, 0, 0, 0],
    ),
    (
        r#"<mujoco><size nuser_actuator="3"/><worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" user="1"/></actuator></mujoco>"#,
        [0, 0, 0, 0, 0, 3, 0],
    ),
    (
        r#"<mujoco><size nuser_sensor="0" nuser_site="0"/><worldbody/></mujoco>"#,
        [0, 0, 0, 0, 0, 0, 0],
    ),
    (
        r#"<mujoco><compiler discardvisual="true"/><size nuser_geom="3"/><worldbody><geom size="0.1" contype="0" conaffinity="0" group="1"/></worldbody></mujoco>"#,
        [0, 0, 3, 0, 0, 0, 0],
    ),
    (
        r#"<mujoco><size nuser_tendon="2"/><worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody><tendon><fixed><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        [0, 0, 0, 0, 2, 0, 0],
    ),
    (
        r#"<mujoco><size nuser_sensor="2" nuser_actuator="1"/><worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>"#,
        [0, 0, 0, 0, 0, 1, 2],
    ),
];

#[test]
fn a_user_data_width_is_the_count_size_writes() {
    for (doc, want) in NUSER {
        let m = load_model(doc).expect(doc);
        let got = [
            m.nuser_body,
            m.nuser_jnt,
            m.nuser_geom,
            m.nuser_site,
            m.nuser_tendon,
            m.nuser_actuator,
            m.nuser_sensor,
        ];
        assert_eq!(&got, want, "{doc}");
    }
}

/// Excludes of the bodies `world` 0, `a` 1, `b` 2 and `c` 3, and MuJoCo
/// 3.5.0's list for each (measured): each pair `(lower, higher)`, a repeat
/// kept, the list ascending.
const EXCLUDES: &[(&str, &[(usize, usize)])] = &[
    (
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 2"><freejoint/><geom size="0.1"/></body><body name="c" pos="0 0 3"><freejoint/><geom size="0.1"/></body></worldbody><contact><exclude body1="a" body2="b"/><exclude body1="a" body2="b"/></contact></mujoco>"#,
        &[(1, 2), (1, 2)],
    ),
    (
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 2"><freejoint/><geom size="0.1"/></body><body name="c" pos="0 0 3"><freejoint/><geom size="0.1"/></body></worldbody><contact><exclude body1="a" body2="b"/><exclude body1="b" body2="a"/></contact></mujoco>"#,
        &[(1, 2), (1, 2)],
    ),
    (
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 2"><freejoint/><geom size="0.1"/></body><body name="c" pos="0 0 3"><freejoint/><geom size="0.1"/></body></worldbody><contact><exclude body1="b" body2="c"/><exclude body1="a" body2="c"/><exclude body1="a" body2="b"/></contact></mujoco>"#,
        &[(1, 2), (1, 3), (2, 3)],
    ),
    (
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 2"><freejoint/><geom size="0.1"/></body><body name="c" pos="0 0 3"><freejoint/><geom size="0.1"/></body></worldbody><contact><exclude body1="b" body2="c"/><exclude body1="a" body2="b"/><exclude body1="b" body2="c"/><exclude body1="c" body2="b"/></contact></mujoco>"#,
        &[(1, 2), (2, 3), (2, 3), (2, 3)],
    ),
    (
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 2"><freejoint/><geom size="0.1"/></body><body name="c" pos="0 0 3"><freejoint/><geom size="0.1"/></body></worldbody><contact><exclude body1="world" body2="a"/><exclude body1="c" body2="world"/><exclude body1="a" body2="world"/></contact></mujoco>"#,
        &[(0, 1), (0, 1), (0, 3)],
    ),
    (
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 2"><freejoint/><geom size="0.1"/></body><body name="c" pos="0 0 3"><freejoint/><geom size="0.1"/></body></worldbody><contact><exclude body1="c" body2="a"/></contact></mujoco>"#,
        &[(1, 3)],
    ),
];

#[test]
fn every_exclude_is_kept_in_mujocos_order() {
    for (doc, mujoco) in EXCLUDES {
        let m = load_model(doc).expect(doc);
        assert_eq!(m.contact_excludes, *mujoco, "{doc}");
    }
}

/// Three overlapping bodies, `a`, `b` and `c`, two of their pairs excluded,
/// one of them twice in both orders: MuJoCo 3.5.0 lists the one contact left,
/// of geoms 0 and 2 (`mj_forward`, measured; with no exclude, all three). A
/// guard: it passes on the `HashSet` this list replaced too, and pins that a
/// repeated exclude still excludes, not how the list stores it.
#[test]
fn a_repeated_exclude_still_excludes_its_pair() {
    let m = load_model(
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 1.05"><freejoint/><geom size="0.1"/></body><body name="c" pos="0.05 0 1"><freejoint/><geom size="0.1"/></body></worldbody><contact><exclude body1="b" body2="c"/><exclude body1="a" body2="b"/><exclude body1="c" body2="b"/></contact></mujoco>"#,
    )
    .unwrap();
    let mut d = m.make_data();
    d.forward(&m).unwrap();
    let geoms: Vec<_> = d.contacts.iter().take(d.ncon).map(|c| c.geom).collect();
    assert_eq!(geoms, [[Some(0), Some(2)]]);
}

/// A model with two free bodies, `a` and `b`, given `equality`, built.
fn built(equality: MjcfEquality) -> sim_mjcf::Result<sim_core::Model> {
    let mut mjcf = parse_mjcf_str(
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="b" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    mjcf.equality = equality;
    model_from_mjcf(&mjcf, None)
}

#[test]
fn an_equality_order_names_each_equality_once() {
    let connect = || MjcfConnect::new("a", "b");
    let weld = || MjcfWeld::new("a", "b");
    let order = |equality: MjcfEquality, order: &[(EqualityKind, usize)]| MjcfEquality {
        order: order.to_vec(),
        ..equality
    };
    let (c, w) = (EqualityKind::Connect, EqualityKind::Weld);
    let refused: &[(MjcfEquality, &str)] = &[
        (
            order(
                MjcfEquality::new().with_connect(connect()),
                &[(c, 0), (c, 0)],
            ),
            "the equality order names connect #0 twice (equality #1)",
        ),
        (
            order(
                MjcfEquality::new().with_weld(weld()).with_weld(weld()),
                &[(w, 0)],
            ),
            "the equality order does not name weld #1",
        ),
        (
            order(
                MjcfEquality::new()
                    .with_connect(connect())
                    .with_weld(weld()),
                &[],
            ),
            "the equality order does not name connect #0",
        ),
        (
            order(
                MjcfEquality::new()
                    .with_connect(connect())
                    .with_weld(weld()),
                &[(w, 0), (w, 0), (c, 0)],
            ),
            "the equality order names weld #0 twice (equality #1)",
        ),
        // Refused before RL-12c3 too.
        (
            order(MjcfEquality::new(), &[(c, 5)]),
            "the equality order names connect #5, which the model does not hold (equality #0)",
        ),
        (
            order(MjcfEquality::new().with_connect(connect()), &[(w, 0)]),
            "the equality order names weld #0, which the model does not hold (equality #0)",
        ),
    ];
    for (equality, words) in refused {
        let e = built(equality.clone()).expect_err(words);
        assert_eq!(e.to_string(), *words);
    }
    let reversed = order(
        MjcfEquality::new()
            .with_connect(connect())
            .with_weld(weld()),
        &[(w, 0), (c, 0)],
    );
    let m = built(reversed).unwrap();
    assert_eq!(
        m.eq_type,
        [
            sim_core::EqualityType::Weld,
            sim_core::EqualityType::Connect
        ]
    );
    assert_eq!(built(MjcfEquality::new()).unwrap().neq, 0);
}

#[test]
fn an_equality_the_order_leaves_out_is_refused_whatever_its_kind() {
    for (tag, attributes) in [
        ("connect", r#"body1="a" body2="b" anchor="0 0 0""#),
        ("weld", r#"body1="a" body2="b""#),
        ("joint", r#"joint1="j""#),
        ("distance", r#"geom1="g" geom2="h""#),
        ("tendon", r#"tendon1="t""#),
        ("flex", r#"flex="f""#),
    ] {
        let mut mjcf = parse_mjcf_str(&format!(
            "<mujoco><worldbody/><equality><{tag} {attributes}/></equality></mujoco>"
        ))
        .unwrap();
        assert_eq!(mjcf.equality.order.len(), 1, "{tag}");
        mjcf.equality.order.clear();
        let e = model_from_mjcf(&mjcf, None).expect_err(tag);
        assert_eq!(
            e.to_string(),
            format!("the equality order does not name {tag} #0")
        );
    }
}

/// Actuator documents and MuJoCo 3.5.0's `actuator_ctrllimited`,
/// `actuator_forcelimited` and `actuator_actlimited`, then the control, force
/// and activation ranges (measured): each range as written, limited or not,
/// `0 0` where none.
const RANGES: &[(&str, [bool; 3], [(f64, f64); 3])] = &[
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" ctrllimited="false" ctrlrange="-1 1"/></actuator></mujoco>"#,
        [false, false, false],
        [(-1.0, 1.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" forcelimited="false" forcerange="-2 2"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (-2.0, 2.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><general joint="j" dyntype="filter" dynprm="0.1" actlimited="false" actrange="-1 1"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (0.0, 0.0), (-1.0, 1.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" ctrllimited="false" ctrlrange="1 -1"/></actuator></mujoco>"#,
        [false, false, false],
        [(1.0, -1.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" forcelimited="false" forcerange="3 -3"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (3.0, -3.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><general joint="j" dyntype="filter" dynprm="0.1" actlimited="false" actrange="2 -2"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (0.0, 0.0), (2.0, -2.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" ctrllimited="true" ctrlrange="-1 1"/></actuator></mujoco>"#,
        [true, false, false],
        [(-1.0, 1.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><position joint="j" kp="10" ctrllimited="false" ctrlrange="-0.5 0.5"/></actuator></mujoco>"#,
        [false, false, false],
        [(-0.5, 0.5), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" limited="true" range="-1 1"/><geom size="0.1"/></body></worldbody><actuator><muscle joint="j"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><default><motor ctrllimited="false" ctrlrange="-3 3"/></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>"#,
        [false, false, false],
        [(-3.0, 3.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><general joint="j" dyntype="filter" dynprm="0.1"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" ctrlrange="0 0"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" forcelimited="auto"/></actuator></mujoco>"#,
        [false, false, false],
        [(0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><intvelocity joint="j" kp="5" actrange="-1 1"/></actuator></mujoco>"#,
        [false, false, true],
        [(0.0, 0.0), (0.0, 0.0), (-1.0, 1.0)],
    ),
    (
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j" forcerange="-2 2"/></actuator></mujoco>"#,
        [false, true, false],
        [(0.0, 0.0), (-2.0, 2.0), (0.0, 0.0)],
    ),
];

#[test]
fn every_actuator_range_is_stored_as_written() {
    for (doc, limited, ranges) in RANGES {
        let m = load_model(doc).expect(doc);
        let flags = [
            m.actuator_ctrllimited[0],
            m.actuator_forcelimited[0],
            m.actuator_actlimited[0],
        ];
        assert_eq!(flags, *limited, "{doc}");
        let stored = [
            m.actuator_ctrlrange[0],
            m.actuator_forcerange[0],
            m.actuator_actrange[0],
        ];
        assert_eq!(stored, *ranges, "{doc}");
    }
}

/// A range clamps only where limited: a motor's force under a control of 5
/// and of -5, MuJoCo 3.5.0's (`mj_forward`, measured) — a range written but
/// not limited, reversed or not, clamps nothing; a limited control or force
/// range clamps.
#[test]
fn a_range_clamps_only_where_limited() {
    for (doc, want) in [
        (RANGES[0].0, [5.0, -5.0]),
        (RANGES[2].0, [5.0, -5.0]),
        (RANGES[4].0, [5.0, -5.0]),
        (RANGES[5].0, [5.0, -5.0]),
        (RANGES[7].0, [1.0, -1.0]),
        (RANGES[15].0, [2.0, -2.0]),
    ] {
        let m = load_model(doc).expect(doc);
        let mut d = m.make_data();
        let forces = [5.0, -5.0].map(|ctrl| {
            d.ctrl[0] = ctrl;
            d.forward(&m).expect("forward");
            d.actuator_force[0]
        });
        for (got, mujoco) in forces.iter().zip(want) {
            assert!(
                (got - mujoco).abs() < 1e-12,
                "{doc}: forces {forces:?}, MuJoCo's {want:?}"
            );
        }
    }
}
