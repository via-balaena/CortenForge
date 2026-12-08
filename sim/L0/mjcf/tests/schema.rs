//! MuJoCo 3.5.0's schema check (`parser/schema`), as `mjXSchema::Check` makes
//! it, and the XML syntax checked before it: each document's outcome printed
//! by MuJoCo 3.5.0 on the census's oracle (2026-11-28), and this crate's
//! error, which names the same element or attribute.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// `(what, document, MuJoCo's outcome, this crate's error's start, or None
/// where it loads)`.
const CASES: &[(&str, &str, &str, Option<&str>)] = &[
    (
        "a frame's unknown attribute: not checked",
        r#"<mujoco><worldbody><frame bogus="1"><body><geom size="0.1"/></body></frame></worldbody></mujoco>"#,
        "loads",
        None,
    ),
    (
        "a body below a frame: not checked",
        r#"<mujoco><worldbody><frame><body bogus="1"><geom size="0.1"/></body></frame></worldbody></mujoco>"#,
        "loads",
        None,
    ),
    (
        "a body's unknown attribute",
        r#"<mujoco><worldbody><body bogus="1"><geom size="0.1"/></body></worldbody></mujoco>"#,
        "Schema violation: unrecognized attribute: 'bogus'",
        Some("unrecognized attribute 'bogus' on <body>"),
    ),
    (
        "a nested body's unknown attribute",
        r#"<mujoco><worldbody><body><geom size="0.1"/><body bogus="1"><geom size="0.1"/></body></body></worldbody></mujoco>"#,
        "Schema violation: unrecognized attribute: 'bogus'",
        Some("unrecognized attribute 'bogus' on <body>"),
    ),
    (
        "an option's second flag",
        r#"<mujoco><option><flag gravity="disable"/><flag contact="disable"/></option></mujoco>"#,
        "Schema violation: unique element 'flag' found 2 times",
        Some("element <flag> written more than once in <option>"),
    ),
    (
        "an unknown element",
        r#"<mujoco><worldbody><gemo size="0.1"/></worldbody></mujoco>"#,
        "Schema violation: unrecognized element",
        Some("unrecognized element <gemo> in <worldbody>"),
    ),
    (
        "a body under the root, which the body node takes",
        r#"<mujoco><body name="b"><geom size="0.1"/></body></mujoco>"#,
        "loads",
        None,
    ),
    (
        "a body's fault named before an earlier geom's: a body's child bodies first",
        r#"<mujoco><worldbody><geom size="0.1" bogus="1"/><body bogus2="1"><geom size="0.1"/></body></worldbody></mujoco>"#,
        "Schema violation: unrecognized attribute: 'bogus2'",
        Some("unrecognized attribute 'bogus2' on <body>"),
    ),
    (
        "an element's attribute before its child",
        r#"<mujoco><worldbody bogus="1"><gemo/></worldbody></mujoco>"#,
        "Schema violation: unrecognized attribute: 'bogus'",
        Some("unrecognized attribute 'bogus' on <worldbody>"),
    ),
    (
        "a nested default's element",
        r#"<mujoco><default><default class="a"><geom bogus="1"/></default></default></mujoco>"#,
        "Schema violation: unrecognized attribute: 'bogus'",
        Some("unrecognized attribute 'bogus' on <geom>"),
    ),
    (
        "two children each written twice: the last in the schema's order",
        r"<mujoco><visual><global/><global/><quality/><quality/></visual></mujoco>",
        "Schema violation: unique element 'quality' found 2 times",
        Some("element <quality> written more than once in <visual>"),
    ),
    (
        "a child written twice before an unknown one: the unknown one",
        r"<mujoco><visual><global/><global/><bogus/></visual></mujoco>",
        "Schema violation: unrecognized element",
        Some("unrecognized element <bogus> in <visual>"),
    ),
    (
        "a worldbody below the top",
        r#"<mujoco><worldbody><body><worldbody/><geom size="0.1"/></body></worldbody></mujoco>"#,
        "Schema violation: unrecognized element",
        Some("unrecognized element <worldbody> in <body>"),
    ),
    (
        "a frame under the root, checked as a body",
        r#"<mujoco><frame bogus="1"/></mujoco>"#,
        "Schema violation: unrecognized attribute: 'bogus'",
        Some("unrecognized attribute 'bogus' on <frame>"),
    ),
    (
        "an element left open at the end, beside a schema fault: the syntax first",
        r"<mujoco><worldbody><gemo/>",
        "XML parse error 15:",
        Some("XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=1"),
    ),
    (
        "an element left open at the end, after a child written twice: the syntax first",
        r"<mujoco><option><flag/><flag/></option><worldbody>",
        "XML parse error 14:",
        Some(
            "XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=worldbody",
        ),
    ),
    (
        "a flexcomp's elasticity bending_model (the extension is a flex's)",
        r#"<mujoco><worldbody><flexcomp name="c" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2"><elasticity bending_model="bridson"/></flexcomp></worldbody></mujoco>"#,
        "Schema violation: unrecognized attribute: 'bending_model'",
        Some("unrecognized attribute 'bending_model' on <elasticity>"),
    ),
    (
        "a class's muscle lengthrange",
        r#"<mujoco><default><muscle lengthrange="0 1"/></default></mujoco>"#,
        "Schema violation: unrecognized attribute: 'lengthrange'",
        Some("unrecognized attribute 'lengthrange' on <muscle>"),
    ),
    (
        "a class's position actlimited (the extension is an actuator's)",
        r#"<mujoco><default><position actlimited="true"/></default></mujoco>"#,
        "Schema violation: unrecognized attribute: 'actlimited'",
        Some("unrecognized attribute 'actlimited' on <position>"),
    ),
];

#[test]
fn each_document_meets_mujocos_schema_check() {
    for &(what, xml, _mujoco, ours) in CASES {
        match (load_model(xml), ours) {
            (Ok(_), None) => {}
            (Err(e), Some(start)) => assert!(e.to_string().starts_with(start), "{what}: {e}"),
            (Ok(_), Some(start)) => panic!("{what}: loads, where it is refused: {start}"),
            (Err(e), None) => panic!("{what}: refused, where it loads: {e}"),
        }
    }
}

/// A child written twice is named at its parent's line, as MuJoCo 3.5.0 names
/// it ("Element 'option', line 2").
#[test]
fn a_repeated_child_is_named_at_its_parents_line() {
    let err = load_model("<mujoco>\n  <option>\n    <flag/>\n    <flag/>\n  </option>\n</mujoco>")
        .expect_err("refused")
        .to_string();
    assert!(err.ends_with("(line 2: option)"), "{err}");
}

/// An `<include>` in text is opened as MuJoCo 3.5.0's `MjSpec.from_string`
/// opens it, from the process's working directory (the crate's, in a test,
/// which holds no `nope.xml`), wherever it is written, a frame's subtree
/// included, and before a schema fault written ahead of it, as MuJoCo expands
/// every include before it checks the schema (measured: each refused "Error
/// opening file 'nope.xml'" at its `<include>`).
#[test]
fn an_include_in_text_is_opened_before_the_schema_is_checked() {
    for xml in [
        r#"<mujoco><include file="nope.xml"/></mujoco>"#,
        r#"<mujoco><worldbody><include file="nope.xml"/></worldbody></mujoco>"#,
        r#"<mujoco><default><include file="nope.xml"/></default></mujoco>"#,
        r#"<mujoco><worldbody><frame><include file="nope.xml"/></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body><include file="nope.xml"/><geom size="0.1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><bogus/><include file="nope.xml"/></mujoco>"#,
    ] {
        let err = sim_mjcf::parse_mjcf_str(xml)
            .expect_err("refused")
            .to_string();
        assert!(
            err.starts_with("include error: Error opening file 'nope.xml' (line 1: "),
            "{xml}: {err}"
        );
    }
}

/// This crate's extensions (`parser/schema`'s `EXTENSIONS`) take what it
/// reads: a distance equality's name, a class's sensor `user`, and one
/// `<sensor>` in a class, a second named at the class as MuJoCo names a second
/// of a class's elements (the class parser refuses one too, named at the
/// second, `parser/defaults.rs`: hence the whole message).
#[test]
fn the_extensions_take_what_this_crate_reads() {
    let model = load_model(
        r#"<mujoco><worldbody><body><joint name="j" type="hinge"/><geom name="g1" size="0.1"/></body><body pos="1 0 0"><geom name="g2" size="0.1"/></body></worldbody><equality><distance name="d" geom1="g1" geom2="g2" distance="0.5"/></equality></mujoco>"#,
    )
    .expect("loads");
    assert_eq!(model.eq_name, [Some("d".to_owned())]);
    let model = load_model(
        r#"<mujoco><default><sensor user="1 2"/></default><worldbody><body><joint name="j" type="hinge"/><geom name="g1" size="0.1"/></body><body pos="1 0 0"><geom name="g2" size="0.1"/></body></worldbody><sensor><jointpos joint="j"/></sensor></mujoco>"#,
    )
    .expect("loads");
    assert_eq!(model.sensor_user, [vec![1.0, 2.0]]);
    let err = load_model(
        r#"<mujoco><default><sensor noise="0.1"/><sensor noise="0.2"/></default><worldbody><body><joint name="j" type="hinge"/><geom name="g1" size="0.1"/></body><body pos="1 0 0"><geom name="g2" size="0.1"/></body></worldbody></mujoco>"#,
    )
    .expect_err("refused")
    .to_string();
    assert_eq!(
        err,
        "element <sensor> written more than once in <default> (line 1: default)"
    );
}

/// The end with an element open, and an end tag closing another element, are
/// named at the open element's line, in MuJoCo 3.5.0's words ("Line
/// number=3", the `<body>`, both measured).
#[test]
fn a_syntax_error_at_an_open_element_is_named_at_its_line() {
    let body = "<mujoco>\n  <worldbody>\n    <body>\n      <geom size=\"0.1\"/>\n";
    for (xml, words) in [
        (
            body.to_owned(),
            "XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=3",
        ),
        (
            format!("{body}  </worldbody>\n</mujoco>"),
            "XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=3: XMLElement name=body",
        ),
    ] {
        let err = load_model(&xml).expect_err("refused").to_string();
        assert_eq!(err, words);
    }
}

/// What follows the root is not read, as MuJoCo reads the root alone: an
/// `<include>` after it, or in a second root, is not refused (MuJoCo 3.5.0
/// loads both, measured).
#[test]
fn an_include_after_the_root_is_not_looked_at() {
    for xml in [
        r#"<mujoco><worldbody/></mujoco><include file="nope.xml"/>"#,
        r#"<mujoco><worldbody/></mujoco><mujoco><include file="nope.xml"/></mujoco>"#,
    ] {
        assert!(sim_mjcf::parse_mjcf_str(xml).is_ok(), "{xml}");
    }
}
