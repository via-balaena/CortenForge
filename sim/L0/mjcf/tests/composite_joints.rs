//! A cable composite's `<joint>` children, read as MuJoCo 3.5.0's reader
//! reads them (`OneComposite`, `xml_native_reader.cc:2638-2685`): after the
//! composite's skin, geom and site whatever their order in the document, each
//! joint's `kind` first, a second joint refused ("Only particles are allowed
//! to have multiple joints", `mjCComposite::AddDefaultJoint`,
//! `user_composite.cc:91-103`; ledger L502), then its other attributes.
//! Each document and its words were measured on MuJoCo 3.5.0 (2026-12-03,
//! Rigid-loading PR RL-12a3d).

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_mjcf::load_model;

const GEOM: &str = r#"<geom type="capsule" size=".01"/>"#;

/// A cable of `children` in the world body.
fn cable(children: &str) -> String {
    format!(
        r#"<mujoco><worldbody><composite type="cable" curve="s" count="4 1 1" size="1" initial="none">{children}</composite></worldbody></mujoco>"#
    )
}

fn refused(doc: &str, words: &str) {
    let error = load_model(doc)
        .err()
        .unwrap_or_else(|| panic!("{doc}: loads"))
        .to_string();
    assert!(error.contains(words), "{doc}: {error}");
}

#[test]
fn a_cables_second_joint_is_refused() {
    let two = format!(r#"<joint kind="main" damping="1"/><joint kind="main" damping="2"/>{GEOM}"#);
    let three = format!(r#"<joint kind="main"/><joint kind="main"/><joint kind="main"/>{GEOM}"#);
    let inside = |open: &str, close: &str| {
        format!(
            r#"<mujoco><worldbody>{open}<composite type="cable" curve="s" count="4 1 1" size="1" initial="none">{two}</composite>{close}</worldbody></mujoco>"#
        )
    };
    for doc in [
        cable(&two),
        cable(&three),
        // Its other attributes are not read: a second joint's bad damping or
        // type is not named.
        cable(&format!(
            r#"<joint kind="main"/><joint kind="main" damping="x"/>{GEOM}"#
        )),
        cable(&format!(
            r#"<joint kind="main"/><joint kind="main" type="bogus"/>{GEOM}"#
        )),
        inside("<frame>", "</frame>"),
        inside(r#"<body><geom size=".1"/>"#, "</body>"),
        inside(r#"<frame><body><geom size=".1"/>"#, "</body></frame>"),
        inside(r#"<body><geom size=".1"/><frame>"#, "</frame></body>"),
    ] {
        refused(&doc, "Only particles are allowed to have multiple joints");
    }
}

/// A fault in the cable's skin, geom or site is named before its joints',
/// wherever it is written; a second joint's `kind`, and the first joint's
/// attributes, before the second joint's refusal.
#[test]
fn a_cables_children_are_read_in_mujocos_order() {
    let two = r#"<joint kind="main"/><joint kind="main"/>"#;
    for (children, words) in [
        (format!(r#"{two}<geom type="capsule" size="x"/>"#), "'size'"),
        (format!(r#"<geom type="capsule" size="x"/>{two}"#), "'size'"),
        (format!(r#"{two}{GEOM}<site size="x"/>"#), "'size'"),
        (
            format!(r#"{two}{GEOM}<skin group="9"/>"#),
            "skin group must be between 0 and 5",
        ),
        (
            r#"<joint kind="bogus"/><geom type="capsule" size="x"/>"#.to_string(),
            "'size'",
        ),
        (
            format!(r#"<joint kind="main"/><joint kind="bogus"/>{GEOM}"#),
            "'kind'",
        ),
        (
            format!(r#"<joint kind="main"/><joint/>{GEOM}"#),
            "required attribute missing: 'kind'",
        ),
        (
            format!(r#"<joint kind="main" damping="x"/><joint kind="main"/>{GEOM}"#),
            "'damping'",
        ),
        (
            format!(r#"<joint kind="main" type="bogus"/><joint kind="main"/>{GEOM}"#),
            "'type'",
        ),
    ] {
        refused(&cable(&children), words);
    }
}

/// A joint's `type`, `axis`, `solreffix` and `solimpfix`, which change
/// nothing in a cable (ledger L315), each read as MuJoCo reads it.
#[test]
fn a_cable_joints_type_axis_and_fixed_equality_are_read() {
    for (joint, words) in [
        (r#"type="bogus""#, "'type'"),
        (r#"type="Ball""#, "'type'"),
        (r#"axis="1 2""#, "'axis'"),
        (r#"axis="x 0 0""#, "'axis'"),
        (r#"solreffix="1 2 3""#, "'solreffix'"),
        (r#"solimpfix="1 2 3 4 5 6""#, "'solimpfix'"),
        (r#"solimpfix="x""#, "'solimpfix'"),
    ] {
        refused(
            &cable(&format!(r#"<joint kind="main" {joint}/>{GEOM}"#)),
            words,
        );
    }
    for joint in [
        r#"type="ball""#,
        r#"type="hinge""#,
        r#"type="free""#,
        r#"axis="0 1 0""#,
        r#"axis="0 0 0""#,
        r#"solreffix="0.5""#,
    ] {
        let doc = cable(&format!(r#"<joint kind="main" {joint}/>{GEOM}"#));
        assert!(load_model(&doc).is_ok(), "{doc}");
    }
}

/// A cable's first `<skin>` is read and a later one is not, as MuJoCo's
/// `FirstChildElement` reads it (`xml_native_reader.cc:2578`): in a frame,
/// below which MuJoCo checks no schema, of a bad group or an unknown
/// material on one of two skins, the first's is refused.
#[test]
fn a_cables_first_skin_is_read() {
    let cable = |skins: &str| {
        format!(
            r#"<mujoco><asset><material name="m"/></asset><worldbody><frame><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/>{skins}</composite></frame></worldbody></mujoco>"#
        )
    };
    for skins in [
        r#"<skin group="1"/><skin group="9"/>"#,
        r#"<skin material="m"/><skin material="nope"/>"#,
    ] {
        let doc = cable(skins);
        assert!(load_model(&doc).is_ok(), "{doc}");
    }
    refused(
        &cable(r#"<skin group="9"/><skin group="1"/>"#),
        "skin group must be between 0 and 5",
    );
    refused(
        &cable(r#"<skin material="nope"/><skin material="m"/>"#),
        "'nope'",
    );
}
