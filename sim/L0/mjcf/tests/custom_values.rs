//! `<custom>`'s numerics and texts, read as MuJoCo 3.5.0's reader reads them
//! (`mjXReader::Custom`, `xml_native_reader.cc:3024-3089`): each refused where
//! that reader refuses it, with no effect where it loads (registry
//! `D-CUSTOM-NUMERIC-TEXT`). Each document was measured on MuJoCo 3.5.0
//! (2026-12-02; most are the start catalog's `cus_num_*` and `cus_txt_*`,
//! Rigid-loading PR RL-12a3c): it loads there, but where a test says MuJoCo
//! refuses it.

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_mjcf::{load_model, parse_mjcf_str};

/// `inner` in a `<custom>` of a model of one free body.
fn outcome(inner: &str) -> Option<String> {
    load_model(&format!(
        r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom>{inner}</custom></mujoco>"#
    ))
    .err()
    .map(|e| e.to_string())
}

#[test]
fn what_mujocos_reader_refuses_of_a_numeric_or_text_is_refused() {
    let ones = |n| vec!["1"; n].join(" ");
    let cases: Vec<(String, &str)> = vec![
        // A name, required; one a numeric before repeats, the text's apart.
        (
            r#"<numeric data="1"/>"#.into(),
            "required attribute missing: 'name'",
        ),
        (
            r#"<numeric name="n" data="1"/><numeric name="n" data="2"/>"#.into(),
            "repeated name 'n' in numeric",
        ),
        // A size of 1 to 500, data taken as its size where none is written
        // (or 501, which means none); more data than a size of 0 or above.
        (
            r#"<numeric name="n"/>"#.into(),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" data=""/>"#.into(),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" size="0"/>"#.into(),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" size="-1"/>"#.into(),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" size="-1" data="1"/>"#.into(),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" size="501"/>"#.into(),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" size="502" data="1"/>"#.into(),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" size="0" data="1"/>"#.into(),
            "attribute 'data'",
        ),
        (
            r#"<numeric name="n" size="2" data="1 2 3"/>"#.into(),
            "attribute 'data'",
        ),
        (
            format!(r#"<numeric name="n" data="{}"/>"#, ones(502)),
            "attribute 'data'",
        ),
        // 501 values and no size: the size they give is out of range.
        (
            format!(r#"<numeric name="n" data="{}"/>"#, ones(501)),
            "custom field size must be between 1 and 500",
        ),
        (
            r#"<numeric name="n" data="1 x"/>"#.into(),
            "attribute 'data'",
        ),
        (
            r#"<numeric name="n" size="2.5" data="1"/>"#.into(),
            "attribute 'size'",
        ),
        // A text's name and data, required, its data not empty.
        (
            r#"<text data="x"/>"#.into(),
            "required attribute missing: 'name'",
        ),
        (
            r#"<text name="t"/>"#.into(),
            "required attribute missing: 'data'",
        ),
        (
            r#"<text name="t" data=""/>"#.into(),
            "text field cannot be empty",
        ),
        (
            r#"<text name="t" data="a"/><text name="t" data="b"/>"#.into(),
            "repeated name 't' in text",
        ),
    ];
    for (inner, words) in cases {
        let error = outcome(&inner).unwrap_or_else(|| panic!("{inner}: loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

#[test]
fn what_mujoco_loads_of_a_numeric_or_text_loads() {
    let ones = ["1"; 500].join(" ");
    let data_500 = format!(r#"<numeric name="n" data="{ones}"/>"#);
    for inner in [
        r#"<numeric name="n" data="1 2 3"/>"#,
        // Empty names, which may repeat; one name in each list.
        r#"<numeric name="" data="1"/><numeric name="" data="2"/>"#,
        r#"<numeric name="a" data="1"/><text name="a" data="x"/><tuple name="a"><element objtype="numeric" objname="a"/></tuple>"#,
        r#"<numeric name="n" size="3"/>"#,
        r#"<numeric name="n" size="500"/>"#,
        r#"<numeric name="n" size="501" data="1 2"/>"#,
        r#"<numeric name="n" size="4" data="1 2"/>"#,
        r#"<numeric name="n" size="+2"/>"#,
        data_500.as_str(),
        r#"<text name="t" data="hello world"/>"#,
        r#"<text name="t" data="  "/>"#,
    ] {
        assert_eq!(outcome(inner), None, "{inner}");
    }
}

/// A repeated name is refused as the element is read, before its other
/// attributes and the elements after it, as MuJoCo's `mjs_setName` refuses
/// it: of a second numeric's repeated name and its size or its data, and of
/// a second text's repeated name and its empty data or a numeric with no size
/// after it, the name (MuJoCo 3.5.0, measured 2026-12-02; review round 1
/// RA-7, fix-diff FA-4).
#[test]
fn a_repeated_name_comes_before_its_elements_values() {
    for (inner, words) in [
        (
            r#"<numeric name="n" data="1"/><numeric name="n" size="0"/>"#,
            "repeated name 'n' in numeric",
        ),
        (
            r#"<text name="t" data="a"/><text name="t" data="b"/><numeric name="n"/>"#,
            "repeated name 't' in text",
        ),
        (
            r#"<numeric name="n" data="1"/><numeric name="n" data="x"/>"#,
            "repeated name 'n' in numeric",
        ),
        (
            r#"<text name="t" data="a"/><text name="t" data=""/>"#,
            "repeated name 't' in text",
        ),
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner}: loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

/// A `NaN`, an infinity or a hexadecimal number in a numeric's data or an
/// element's `prm`, which MuJoCo 3.5.0 loads (measured 2026-12-02), is
/// refused, as every number this crate reads is (registries `D-NONFINITE`,
/// `D-HEX-FLOAT`).
#[test]
fn a_non_finite_or_hexadecimal_value_is_refused() {
    for (inner, words) in [
        (r#"<numeric name="n" data="1 nan"/>"#, "not finite"),
        (r#"<numeric name="n" data="inf"/>"#, "not finite"),
        (r#"<numeric name="n" data="-inf 2"/>"#, "not finite"),
        (r#"<numeric name="n" data="0x10"/>"#, "'data'"),
        (
            r#"<tuple name="t"><element objtype="body" objname="world" prm="nan"/></tuple>"#,
            "not finite",
        ),
        (
            r#"<tuple name="t"><element objtype="body" objname="world" prm="inf"/></tuple>"#,
            "not finite",
        ),
        (
            r#"<tuple name="t"><element objtype="body" objname="world" prm="0x10"/></tuple>"#,
            "'prm'",
        ),
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner}: loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

/// A numeric of size 600 or -1 and 520 values is refused for its size, where
/// MuJoCo 3.5.0 stops (measured 2026-12-02, rc -5; registry
/// `D-CUSTOM-NUMERIC-OVERRUN`; review round 1 RA-2).
#[test]
fn a_numerics_size_is_refused_before_its_data_overruns() {
    let data = vec!["1"; 520].join(" ");
    for size in ["600", "-1"] {
        let error = outcome(&format!(
            r#"<numeric name="n" size="{size}" data="{data}"/>"#
        ))
        .unwrap_or_else(|| panic!("size {size}: loads"));
        assert!(
            error.contains("custom field size must be between 1 and 500"),
            "{error}"
        );
    }
}

/// A numeric's data is its numbers, zeros to its size, and a text's its words
/// as written, as MuJoCo 3.5.0 keeps them (measured 2026-12-02:
/// `numeric_data` 1 2 0 0, `text_data` two spaces).
#[test]
fn a_numerics_data_is_its_numbers_then_zeros() {
    let model = parse_mjcf_str(
        r#"<mujoco><custom><numeric name="n" size="4" data="1 2"/><text name="t" data="  "/></custom></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.numerics[0].data, [1.0, 2.0, 0.0, 0.0]);
    assert_eq!(model.texts[0].data, "  ");
}

/// The text a cable makes, `composite_<prefix>`, is named among the texts: a
/// written text of its name is refused, as MuJoCo 3.5.0 refuses it, for a
/// cable with a prefix and for one with none (measured 2026-12-02; ledger
/// L503).
#[test]
fn a_cables_text_is_named_among_the_texts() {
    for (doc, words) in [
        (
            r#"<mujoco><worldbody><composite type="cable" prefix="c" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/></composite></worldbody><custom><text name="composite_c" data="x"/></custom></mujoco>"#,
            "repeated name 'composite_c' in text",
        ),
        (
            r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/></composite></worldbody><custom><text name="composite_" data="x"/></custom></mujoco>"#,
            "repeated name 'composite_' in text",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .map(|e| e.to_string())
            .unwrap_or_default();
        assert!(error.contains(words), "{doc}: {error}");
    }
}
