//! MuJoCo 3.5.0's schema check (`parser/schema`), as `mjXSchema::Check` makes
//! it: each document's outcome printed by MuJoCo 3.5.0 on the census's oracle
//! (2026-11-28), and this crate's error, which names the same element or
//! attribute.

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

/// An `<include>` that reaches the parser unexpanded (`parse_mjcf_str` on a
/// string; a file's are expanded before, `include.rs`) is refused as
/// `load_model` refuses one, wherever it is written.
#[test]
fn an_unexpanded_include_is_refused() {
    for xml in [
        r#"<mujoco><include file="nope.xml"/></mujoco>"#,
        r#"<mujoco><worldbody><include file="nope.xml"/></worldbody></mujoco>"#,
        r#"<mujoco><default><include file="nope.xml"/></default></mujoco>"#,
    ] {
        let err = sim_mjcf::parse_mjcf_str(xml)
            .expect_err("refused")
            .to_string();
        assert!(
            err.starts_with("include error: <include> elements require file-based loading"),
            "{xml}: {err}"
        );
    }
}
