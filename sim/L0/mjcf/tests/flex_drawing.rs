//! A flex's drawing — its `rgba`, `flatskin`, `texcoord` and `elemtexcoord`,
//! a `<flexcomp>`'s `rgba`, `flatskin` and `texcoord` — read as MuJoCo
//! 3.5.0's reader reads them (`OneFlex`, `xml_native_reader.cc:1460-1499`;
//! `OneFlexcomp`, `:2702-2766`), the colours and coordinates as floats
//! (ledgers L315, L430). This crate draws nothing and keeps none of them in
//! the model (registry `D-FLEX-VISUAL`). Each document below was measured on
//! MuJoCo 3.5.0 (2026-12-10, Rigid-loading PR RL-12c6's start set): it loads
//! there, but where a test says MuJoCo refuses it.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::Vector4;
use sim_mjcf::{load_model, parse_mjcf_str};

/// A dim-2 `<flex>` on three bodies with `attrs`; `None` where it loads, else
/// the refusal's words.
fn flex(attrs: &str) -> Option<String> {
    flex_of("2", "0 1 2", attrs)
}

/// A `<flex>` of `dim` on three bodies, its `element` ids, with `attrs`.
fn flex_of(dim: &str, element: &str, attrs: &str) -> Option<String> {
    load_model(&format!(
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"/><body name="b" pos="0.1 0 1"/><body name="c" pos="0 0.1 1"/></worldbody><deformable><flex name="f" dim="{dim}" body="a b c" element="{element}" {attrs}/></deformable></mujoco>"#
    ))
    .err()
    .map(|e| e.to_string())
}

/// A 2 x 2 grid `<flexcomp>` with `attrs`.
fn flexcomp(attrs: &str) -> Option<String> {
    load_model(&format!(
        r#"<mujoco><worldbody><body name="h" pos="0 0 1"><flexcomp name="fc" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2" {attrs}><edge equality="false"/></flexcomp></body></worldbody></mujoco>"#
    ))
    .err()
    .map(|e| e.to_string())
}

/// What the reader read is kept as read, so a model built from it, or
/// written to `.mjb` and read back, is checked as the document was.
#[test]
fn the_drawing_is_kept_as_read() {
    let mjcf = parse_mjcf_str(
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"/><body name="b" pos="0.1 0 1"/><body name="c" pos="0 0.1 1"/><body name="h" pos="0 0 2"><flexcomp name="fc" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2" rgba="1 0 0 1" flatskin="true" texcoord="0 0 1 0 0 1 1 1"/></body></worldbody><deformable><flex name="f" dim="2" body="a b c" element="0 1 2" rgba="0 1 0 1" flatskin="true" texcoord="0 0 1 0 0 1" elemtexcoord="0 1 2"/></deformable></mujoco>"#,
    )
    .unwrap();
    let flexcomp = &mjcf.worldbody.children[3].flexcomps[0];
    assert_eq!(
        (
            flexcomp.flex.rgba,
            flexcomp.flex.flatskin,
            flexcomp.texcoord.clone()
        ),
        (
            Vector4::new(1.0, 0.0, 0.0, 1.0),
            true,
            Some(vec![0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0])
        )
    );
    let flex = &mjcf.flex[0];
    assert_eq!(
        (
            flex.rgba,
            flex.flatskin,
            flex.texcoord.clone(),
            flex.elemtexcoord.clone()
        ),
        (
            Vector4::new(0.0, 1.0, 0.0, 1.0),
            true,
            Some(vec![0.0, 0.0, 1.0, 0.0, 0.0, 1.0]),
            Some(vec![0, 1, 2])
        )
    );
    // Unwritten, MuJoCo's defaults (`user_init.c:230-231`) and none.
    let plain = parse_mjcf_str(
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"/><body name="b" pos="0.1 0 1"/><body name="c" pos="0 0.1 1"/></worldbody><deformable><flex name="f" dim="2" body="a b c" element="0 1 2"/></deformable></mujoco>"#,
    )
    .unwrap();
    let flex = &plain.flex[0];
    assert_eq!(
        (
            flex.rgba,
            flex.flatskin,
            flex.texcoord.clone(),
            flex.elemtexcoord.clone()
        ),
        (Vector4::new(0.5, 0.5, 0.5, 1.0), false, None, None)
    );
}

#[test]
fn what_mujocos_reader_refuses_on_a_flex_is_refused() {
    let cases = [
        // Its colour: four floats.
        (
            r#"rgba="1 0 0""#,
            "expected exactly 4 values, found 3 in attribute 'rgba' on <flex>",
        ),
        (
            r#"rgba="1 0 0 1 1""#,
            "expected exactly 4 values, found 5 in attribute 'rgba' on <flex>",
        ),
        (
            r#"rgba="x""#,
            r#"bad number "x" in attribute 'rgba' on <flex>"#,
        ),
        (
            r#"rgba="1e39 0 0 1""#,
            r#"number "1e39" is out of range in attribute 'rgba' on <flex>"#,
        ),
        (
            r#"rgba="1e-40 0 0 1""#,
            r#"number "1e-40" is out of range in attribute 'rgba' on <flex>"#,
        ),
        (
            r#"rgba="1e-310 0 0 1""#,
            r#"number "1e-310" is out of range in attribute 'rgba' on <flex>"#,
        ),
        // `flatskin`: MuJoCo's `bool_map`, exactly `false` or `true`.
        (
            r#"flatskin="maybe""#,
            r#"invalid keyword "maybe" in attribute 'flatskin' on <flex>"#,
        ),
        (
            r#"flatskin="""#,
            r#"invalid keyword "" in attribute 'flatskin' on <flex>"#,
        ),
        (
            r#"flatskin="TRUE""#,
            r#"invalid keyword "TRUE" in attribute 'flatskin' on <flex>"#,
        ),
        (
            r#"flatskin="1""#,
            r#"invalid keyword "1" in attribute 'flatskin' on <flex>"#,
        ),
        // Its texture coordinates: floats, any count.
        (
            r#"texcoord="x""#,
            r#"bad number "x" in attribute 'texcoord' on <flex>"#,
        ),
        (
            r#"texcoord="1e39 0 1 0 0 1""#,
            r#"number "1e39" is out of range in attribute 'texcoord' on <flex>"#,
        ),
        (
            r#"texcoord="1e-40 0 1 0 0 1""#,
            r#"number "1e-40" is out of range in attribute 'texcoord' on <flex>"#,
        ),
        (
            r#"texcoord="1e-310 0 1 0 0 1""#,
            r#"number "1e-310" is out of range in attribute 'texcoord' on <flex>"#,
        ),
        // Its elements' texture coordinate ids: integers, as `strtol` reads them.
        (
            r#"texcoord="0 0 1 0 0 1" elemtexcoord="0.5""#,
            r#"bad number "0.5" in attribute 'elemtexcoord' on <flex>"#,
        ),
        (
            r#"texcoord="0 0 1 0 0 1" elemtexcoord="1e2 0 0""#,
            r#"bad number "1e2" in attribute 'elemtexcoord' on <flex>"#,
        ),
        (
            r#"texcoord="0 0 1 0 0 1" elemtexcoord="0x10 0 0""#,
            r#"bad number "0x10" in attribute 'elemtexcoord' on <flex>"#,
        ),
        (
            r#"texcoord="0 0 1 0 0 1" elemtexcoord="2147483648 0 0""#,
            r#"number "2147483648" is out of range in attribute 'elemtexcoord' on <flex>"#,
        ),
        (
            r#"texcoord="0 0 1 0 0 1" elemtexcoord="-2147483649 0 0""#,
            r#"number "-2147483649" is out of range in attribute 'elemtexcoord' on <flex>"#,
        ),
    ];
    for (attrs, words) in cases {
        let got = flex(attrs).unwrap_or_else(|| panic!("{attrs}: loads, MuJoCo refuses it"));
        assert!(got.contains(words), "{attrs}: {got}");
    }
}

#[test]
fn what_mujoco_loads_loads() {
    for attrs in [
        r#"rgba="1 0 0 1""#,
        "rgba=\"1\t0 0  1\"",
        r#"rgba="""#,
        r#"rgba="3.4028234e38 0 0 1.1754944e-38""#,
        r#"flatskin="true""#,
        r#"flatskin="false""#,
        r#"texcoord="0 0 1 0 0 1""#,
        r#"texcoord="""#,
        r#"texcoord="3.4028234e38 1.1754944e-38 1 0 0 1""#,
        // Its ids, which MuJoCo's compiler does not check (measured: a
        // negative one, one past the coordinates, more than the elements'
        // ids, and ids with no coordinates).
        r#"elemtexcoord="0 1 2""#,
        r#"texcoord="0 0 1 0 0 1" elemtexcoord="-1 0 0""#,
        r#"texcoord="0 0 1 0 0 1" elemtexcoord="9 0 0""#,
        r#"texcoord="0 0 1 0 0 1" elemtexcoord="+1 0 0""#,
        r#"texcoord="0 0 1 0 0 1" elemtexcoord="2147483647 0 0""#,
        r#"texcoord="0 0 1 0 0 1" elemtexcoord="0 1 2 0 1 2""#,
        r#"texcoord="0 0 1 0 0 1" elemtexcoord="""#,
    ] {
        assert_eq!(flex(attrs), None, "{attrs}");
    }
}

/// MuJoCo's reader reads a `<flex>`'s attributes in its order (`OneFlex`:
/// `radius`, `rgba`, `flatskin`, `dim`, `group`, `vertex`, `element`,
/// `texcoord`, `elemtexcoord`), whatever order the document writes them in.
#[test]
fn of_two_faults_on_a_flex_mujocos_is_named() {
    let cases = [
        ("2", "0 1 2", r#"rgba="x" radius="x""#, "'radius'"),
        ("x", "0 1 2", r#"rgba="x""#, "'rgba'"),
        ("x", "0 1 2", r#"radius="x""#, "'radius'"),
        ("2", "0 1 2", r#"flatskin="maybe" rgba="x""#, "'rgba'"),
        ("x", "0 1 2", r#"flatskin="maybe""#, "'flatskin'"),
        ("2", "0 1 2", r#"texcoord="x" group="x""#, "'group'"),
        ("2", "0 1 x", r#"texcoord="x""#, "'element'"),
        ("2", "0 1 x", r#"elemtexcoord="x""#, "'element'"),
        (
            "2",
            "0 1 2",
            r#"elemtexcoord="x" texcoord="x""#,
            "'texcoord'",
        ),
    ];
    for (dim, element, attrs, named) in cases {
        let got = flex_of(dim, element, attrs).unwrap_or_else(|| panic!("{attrs}: loads"));
        assert!(got.contains(named), "{attrs}: {got}");
    }
    // One trade (ledger L353): a vertex count not a multiple of 3, refused
    // here as it is read (the model holds vertices in threes), is named
    // before a later attribute's fault; MuJoCo's compiler counts it after
    // its reader has refused `texcoord`.
    let got = flex(r#"vertex="0 0 0 1" texcoord="x""#).unwrap();
    assert!(got.contains("vert size must be a multiple of 3"), "{got}");
}

/// MuJoCo's reader takes a `NaN` or an infinity in a flex's colour and
/// coordinates with a warning (`ReadAttrVec`, `xml_util.cc:706-708`); this
/// crate refuses it (registry `D-NONFINITE`).
#[test]
fn a_flexs_non_finite_drawing_number_is_refused() {
    for (attrs, words) in [
        (r#"rgba="nan 0 0 1""#, "rgba on <flex> is not finite (NaN)"),
        (
            r#"texcoord="inf 0 1 0 0 1""#,
            "texcoord on <flex> is not finite (inf)",
        ),
    ] {
        let got = flex(attrs).unwrap_or_else(|| panic!("{attrs}: loads"));
        assert!(got.contains(words), "{attrs}: {got}");
    }
    for (attrs, words) in [
        (
            r#"rgba="nan 0 0 1""#,
            "rgba on <flexcomp> is not finite (NaN)",
        ),
        (
            r#"texcoord="inf 0 1 0 0 1 1 1""#,
            "texcoord on <flexcomp> is not finite (inf)",
        ),
    ] {
        let got = flexcomp(attrs).unwrap_or_else(|| panic!("{attrs}: loads"));
        assert!(got.contains(words), "{attrs}: {got}");
    }
}

/// A `<flexcomp>`'s colour and coordinates are read as floats, as MuJoCo's
/// reader reads its flex's (measured: each past a float's range, or a float
/// below the smallest normal one, "number is too large").
#[test]
fn a_flexcomps_drawing_numbers_are_floats() {
    for (attrs, words) in [
        (
            r#"rgba="1e39 0 0 1""#,
            r#"number "1e39" is out of range in attribute 'rgba' on <flexcomp>"#,
        ),
        (
            r#"rgba="1e-40 0 0 1""#,
            r#"number "1e-40" is out of range in attribute 'rgba' on <flexcomp>"#,
        ),
        (
            r#"texcoord="1e39 0 1 0 0 1 1 1""#,
            r#"number "1e39" is out of range in attribute 'texcoord' on <flexcomp>"#,
        ),
        (
            r#"texcoord="1e-40 0 1 0 0 1 1 1""#,
            r#"number "1e-40" is out of range in attribute 'texcoord' on <flexcomp>"#,
        ),
    ] {
        let got = flexcomp(attrs).unwrap_or_else(|| panic!("{attrs}: loads, MuJoCo refuses it"));
        assert!(got.contains(words), "{attrs}: {got}");
    }
    for attrs in [
        r#"rgba="3.4028234e38 0 0 1""#,
        r#"texcoord="3.4028234e38 1.1754944e-38 1 0 0 1 1 1""#,
        r#"flatskin="true" rgba="1 0 0 1" texcoord="0 0 1 0 0 1 1 1""#,
    ] {
        assert_eq!(flexcomp(attrs), None, "{attrs}");
    }
}

/// A `<flex>` of `dim` on `body` among four bodies `a` to `d`, its `element`
/// ids, with `attrs`.
fn flex_on(dim: &str, body: &str, element: &str, attrs: &str) -> Option<String> {
    load_model(&format!(
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"/><body name="b" pos="0.1 0 1"/><body name="c" pos="0 0.1 1"/><body name="d" pos="0 0 1.1"/></worldbody><deformable><flex name="f" dim="{dim}" body="{body}" element="{element}" {attrs}/></deformable></mujoco>"#
    ))
    .err()
    .map(|e| e.to_string())
}

/// MuJoCo's compiler's words for a count of texture coordinates other than
/// two a vertex (`user_mesh.cc:4167-4170`).
const COUNT: &str = "invalid texcoord on <flex>: two texture coordinates per vertex expected";

/// MuJoCo's compiler counts a flex's texture coordinates, two a vertex,
/// where it writes some and its elements' texture coordinate ids none.
#[test]
fn a_flexs_texture_coordinates_are_counted_as_mujocos_compiler_counts_them() {
    for (dim, body, element, texcoord) in [
        ("1", "a b", "0 1", "0.5 0.5"),
        ("1", "a b", "0 1", "0.5 0.5 0.5 0.5 0.5 0.5"),
        ("1", "a b", "0 1", "0.5 0.5 0.5"),
        ("2", "a b c", "0 1 2", "0.5 0.5 0.5 0.5"),
        ("2", "a b c", "0 1 2", "0.5 0.5 0.5 0.5 0.5 0.5 0.5 0.5"),
        ("2", "a b c", "0 1 2", "0.5 0.5 0.5 0.5 0.5"),
        ("3", "a b c d", "0 1 2 3", "0.5 0.5 0.5 0.5 0.5 0.5"),
        (
            "3",
            "a b c d",
            "0 1 2 3",
            "0.5 0.5 0.5 0.5 0.5 0.5 0.5 0.5 0.5 0.5",
        ),
        ("3", "a b c d", "0 1 2 3", "0.5 0.5 0.5 0.5 0.5 0.5 0.5"),
    ] {
        let attrs = format!(r#"texcoord="{texcoord}""#);
        let got = flex_on(dim, body, element, &attrs).unwrap_or_else(|| panic!("{attrs}: loads"));
        assert!(got.contains(COUNT), "dim {dim} {attrs}: {got}");
    }
    // An `elemtexcoord` written empty names no ids: the count is made.
    let got = flex(r#"texcoord="0.5 0.5" elemtexcoord="""#).unwrap();
    assert!(got.contains(COUNT), "{got}");
    // A rigid flex (one body for every vertex), which this crate does not
    // simulate (registry `D-FLEX-VERTEX-BODY`), counted first, as MuJoCo
    // counts it.
    let got = flex_on(
        "2",
        "a",
        "0 1 2",
        r#"vertex="0 0 0 0.1 0 0 0 0.1 0" texcoord="0 0 1 0""#,
    )
    .unwrap();
    assert!(got.contains(COUNT), "{got}");
    // Counted against its vertices, not its one body: two a vertex pass, and
    // it is refused only as this crate's limitation.
    let got = flex_on(
        "2",
        "a",
        "0 1 2",
        r#"vertex="0 0 0 0.1 0 0 0 0.1 0" texcoord="0 0 1 0 0 1""#,
    )
    .unwrap();
    assert!(got.contains("one body for every vertex"), "{got}");
    for (dim, body, element, attrs) in [
        ("1", "a b", "0 1", r#"texcoord="0 0 1 0""#),
        ("2", "a b c", "0 1 2", r#"texcoord="0 0 1 0 0 1""#),
        ("3", "a b c d", "0 1 2 3", r#"texcoord="0 0 1 0 0 1 1 1""#),
        ("2", "a b c", "0 1 2", r#"texcoord="""#),
        // Ids name the coordinates: MuJoCo counts none of either.
        (
            "2",
            "a b c",
            "0 1 2",
            r#"texcoord="0.5 0.5 0.5 0.5" elemtexcoord="0 1 2""#,
        ),
        (
            "2",
            "a b c",
            "0 1 2",
            r#"texcoord="0.5 0.5 0.5" elemtexcoord="0 1 2""#,
        ),
        (
            "3",
            "a b c d",
            "0 1 2 3",
            r#"texcoord="0.5 0.5" elemtexcoord="0 0 0""#,
        ),
    ] {
        assert_eq!(
            flex_on(dim, body, element, attrs),
            None,
            "dim {dim} {attrs}"
        );
    }
}

/// The count is made after the elements' ids are checked and before the
/// material is looked up, the bodies named and a repeated vertex found, as
/// MuJoCo's compiler makes it.
#[test]
fn of_a_count_fault_and_another_mujocos_is_named() {
    let short = r#"texcoord="0.5 0.5 0.5 0.5""#;
    let got = flex_on("2", "a b c", "0 0 9", short).unwrap();
    assert!(got.contains("elem vertex id out of range"), "{got}");
    for (body, element, attrs) in [
        ("a b c", "0 1 2", format!(r#"{short} material="nope""#)),
        ("a b zz", "0 1 2", short.to_string()),
        ("a b c", "0 0 0", short.to_string()),
    ] {
        let got = flex_on("2", body, element, &attrs).unwrap_or_else(|| panic!("{attrs}: loads"));
        assert!(got.contains(COUNT), "{body} {element} {attrs}: {got}");
    }
}
