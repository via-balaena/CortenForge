//! A flex's drawing — its `rgba`, `flatskin`, `texcoord` and `elemtexcoord`,
//! a `<flexcomp>`'s `rgba`, `flatskin` and `texcoord` — read as MuJoCo
//! 3.5.0's reader reads them (`OneFlex`, `xml_native_reader.cc:1460-1499`;
//! `OneFlexcomp`, `:2702-2766`), the colours and coordinates as floats
//! (ledgers L315, L430). This crate draws nothing and keeps none of them in
//! the model (registry `D-FLEX-VISUAL`). MuJoCo's compiler counts the texture
//! coordinates, two a vertex where the elements name no texture coordinate
//! ids (`user_mesh.cc:4167-4170`): a `<flex>`'s, and those a `<flexcomp>`'s
//! Make leaves its flex — the written ones, a material's made pairs, or a
//! mesh file's in their place. Each document below was measured on
//! MuJoCo 3.5.0 (2026-12-10, Rigid-loading PR RL-12c6's start set): it loads
//! there, but where a test says MuJoCo refuses it.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::Vector4;
use sim_mjcf::{load_model, load_model_from_file, parse_mjcf_str};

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
/// `radius`, `rgba`, `flatskin`, `dim`, `group`, `body`, `node`, `vertex`,
/// `element`, `texcoord`, `elemtexcoord`), whatever order the document writes
/// them in.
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

/// MuJoCo's reader requires a `<flex>`'s `body` and `element` where it reads
/// them (`OneFlex`: `body` after `group`, `element` after `vertex`), so a
/// missing one is named before what it reads after it, the children among
/// them, and located at the `<flex>`; an empty `element` is missing, an empty
/// `body` given.
#[test]
fn a_missing_body_or_element_is_named_where_mujocos_reader_reads_it() {
    let flex_with = |attrs: &str, child: &str| {
        load_model(&format!(
            r#"<mujoco><worldbody><body name="a" pos="0 0 1"/><body name="b" pos="0.1 0 1"/><body name="c" pos="0 0.1 1"/></worldbody><deformable><flex name="f" dim="2" {attrs}>{child}</flex></deformable></mujoco>"#
        ))
        .err()
        .map(|e| e.to_string())
    };
    for (attrs, child, named) in [
        (r#"element="0 1 2" texcoord="x""#, "", "missing: 'body'"),
        (r#"element="0 1 2" elemtexcoord="x""#, "", "missing: 'body'"),
        (r#"element="0 1 2" vertex="x""#, "", "missing: 'body'"),
        (r#"texcoord="x""#, "", "missing: 'body'"),
        (
            r#"element="0 1 2""#,
            r#"<contact contype="x"/>"#,
            "missing: 'body'",
        ),
        (r#"element="0 1 2" rgba="x""#, "", "'rgba'"),
        (r#"element="0 1 2" group="x""#, "", "'group'"),
        (r#"body="a b c" texcoord="x""#, "", "missing: 'element'"),
        (
            r#"body="a b c" element="" texcoord="x""#,
            "",
            "missing: 'element'",
        ),
        (r#"body="a b c" elemtexcoord="x""#, "", "missing: 'element'"),
        (r#"body="" texcoord="x""#, "", "missing: 'element'"),
        (
            r#"body="a b c""#,
            r#"<contact contype="x"/>"#,
            "missing: 'element'",
        ),
        (r#"body="a b c" vertex="x""#, "", "'vertex'"),
    ] {
        let got = flex_with(attrs, child).unwrap_or_else(|| panic!("{attrs}: loads"));
        assert!(got.contains(named), "{attrs} {child}: {got}");
    }
    let got = load_model(&format!(
        "<mujoco>\n{}\n<deformable>\n<flex name=\"f\" dim=\"2\" body=\"a b c\">\n<contact/>\n</flex>\n</deformable>\n</mujoco>",
        r#"<worldbody><body name="a" pos="0 0 1"/><body name="b" pos="0.1 0 1"/><body name="c" pos="0 0.1 1"/></worldbody>"#
    ))
    .err()
    .map(|e| e.to_string())
    .expect("loads, MuJoCo refuses it");
    assert!(got.contains("line 4: deformable > flex 'f')"), "{got}");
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
        // MuJoCo copies three element ids an element as their texture
        // coordinate ids, past a dim-1 flex's two (registry
        // `D-FLEX-TEXCOORD-UNDEFINED`).
        ("1", "a b", "0 1", r#"texcoord="0 0 1 0""#),
        ("2", "a b c", "0 1 2", r#"texcoord="0 0 1 0 0 1""#),
        ("3", "a b c d", "0 1 2 3", r#"texcoord="0 0 1 0 0 1 1 1""#),
        ("2", "a b c", "0 1 2", r#"texcoord="""#),
        // Ids name the coordinates: MuJoCo counts none of either. Of an odd
        // count it copies one float past their place (registry
        // `D-FLEX-TEXCOORD-UNDEFINED`).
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

/// A `<flexcomp>` named `fc` in body `h` with `attrs`, a material `m` defined
/// where `material`, as RL-12c6's start set wrote it; `None` where it loads,
/// else the refusal's words.
fn made(material: bool, attrs: &str) -> Option<String> {
    let asset = if material {
        r#"<asset><material name="m"/></asset>"#
    } else {
        ""
    };
    load_model(&format!(
        r#"<mujoco>{asset}<worldbody><body name="h" pos="0 0 1"><flexcomp name="fc" {attrs}><edge equality="false"/></flexcomp></body></worldbody></mujoco>"#
    ))
    .err()
    .map(|e| e.to_string())
}

/// A `<flexcomp>` of `kind` making its points by `count` in `dim`.
fn shape(kind: &str, count: &str, dim: u8) -> String {
    format!(r#"type="{kind}" count="{count}" spacing="0.1 0.1 0.1" dim="{dim}""#)
}

/// A direct `<flexcomp>`'s three points and its one triangle of them.
const DIRECT: &str = r#"type="direct" dim="2" point="0 0 0  0.1 0 0  0 0.1 0" element="0 1 2""#;

/// [`DIRECT`] with a point no element uses written first.
const FIRST_UNUSED: &str =
    r#"type="direct" dim="2" point="5 5 5  0 0 0  0.1 0 0  0 0.1 0" element="1 2 3""#;

/// [`DIRECT`] with a point no element uses written last.
const LAST_UNUSED: &str =
    r#"type="direct" dim="2" point="0 0 0  0.1 0 0  0 0.1 0  5 5 5" element="0 1 2""#;

/// The texture coordinates a `<flexcomp>` writes are its flex's, counted
/// by MuJoCo's compiler two a point after Make drops the points no element
/// uses, cutting them to the points it keeps (`user_flexcomp.cc:383-438`).
#[test]
fn a_flexcomps_written_texture_coordinates_are_counted_on_its_flex() {
    let grid = shape("grid", "2 2 1", 2);
    for attrs in [
        format!(r#"{grid} texcoord="0 0 1 0 0 1""#),
        format!(r#"{grid} texcoord="0 0 1 0 0 1 1 1 0 0""#),
        format!(r#"{grid} texcoord="0 0 1 0 0 1 1""#),
        format!(r#"{} texcoord="0 0""#, shape("box", "2 2 2", 3)),
        format!(r#"{} texcoord="0 0""#, shape("cylinder", "3 3 3", 2)),
        format!(r#"{} texcoord="0 0""#, shape("ellipsoid", "3 3 3", 2)),
        format!(r#"{} texcoord="0 0""#, shape("square", "3 3 1", 2)),
        format!(r#"{} texcoord="0 0""#, shape("disc", "3 3 1", 2)),
        format!(r#"{} texcoord="0 0""#, shape("circle", "6 1 1", 1)),
        format!(r#"{} texcoord="0 0""#, shape("grid", "3 1 1", 1)),
        format!(r#"{} texcoord="0 0""#, shape("grid", "2 2 2", 3)),
        format!(r#"{DIRECT} texcoord="0 0 1 0""#),
        format!(r#"{DIRECT} texcoord="0 0 1 0 0 1 1 1""#),
        format!(r#"{DIRECT} texcoord="0 0 1 0 0""#),
    ] {
        let got =
            made(false, &attrs).unwrap_or_else(|| panic!("{attrs}: loads, MuJoCo refuses it"));
        assert!(got.contains(COUNT), "{attrs}: {got}");
    }
    for attrs in [
        format!(r#"{grid} texcoord="0 0 1 0 0 1 1 1""#),
        format!(r#"{grid} texcoord="""#),
        format!(r#"{DIRECT} texcoord="0 0 1 0 0 1""#),
        format!(r#"{FIRST_UNUSED} texcoord="9 9 0 0 1 0 0 1""#),
        format!(r#"{FIRST_UNUSED} texcoord="9 9 0 0 1 0 0 1 7 7""#),
        format!(r#"{LAST_UNUSED} texcoord="0 0 1 0 0 1""#),
    ] {
        assert_eq!(made(false, &attrs), None, "{attrs}");
    }
    // Short of the points Make keeps: it reads and writes past their end,
    // which C++ leaves undefined (registry `D-FLEX-TEXCOORD-UNDEFINED`).
    for attrs in [
        format!(r#"{FIRST_UNUSED} texcoord="9 9 0 0 1 0""#),
        format!(r#"{FIRST_UNUSED} texcoord="9 9""#),
        format!(r#"{LAST_UNUSED} texcoord="0 0""#),
        format!(r#"{FIRST_UNUSED} rigid="true" texcoord="9 9 0 0""#),
    ] {
        assert_eq!(made(false, &attrs), None, "{attrs}");
    }
}

/// Where a `<flexcomp>` writes no texture coordinates and names a material,
/// MuJoCo's Make gives its flex a pair for each point its type's maker makes
/// (`needtex`): a grid's or circle's above dim 1, a square's or disc's, and
/// a box's, cylinder's or ellipsoid's with one more pair, for a centre point
/// only dim 3 makes. A direct or mesh type makes none.
#[test]
fn a_flexcomps_material_gives_its_flex_the_texture_coordinates_mujocos_make_does() {
    for attrs in [
        shape("box", "3 3 3", 2),
        shape("cylinder", "3 3 3", 2),
        shape("ellipsoid", "3 3 3", 2),
        format!(r#"{} texcoord="0 0 1 0 0 1""#, shape("grid", "2 2 1", 2)),
        // A box's pair for a centre point, which only dim 3 makes.
        shape("box", "3 3 3", 1),
        // A pair for each point the maker makes, none for the one written.
        format!(r#"{} point="1 1 1""#, shape("grid", "2 2 1", 2)),
        format!(r#"{} point="1 1 1""#, shape("square", "3 3 1", 2)),
        format!(r#"{} point="1 1 1""#, shape("disc", "3 3 1", 2)),
    ] {
        let attrs = format!(r#"{attrs} material="m""#);
        let got = made(true, &attrs).unwrap_or_else(|| panic!("{attrs}: loads, MuJoCo refuses it"));
        assert!(got.contains(COUNT), "{attrs}: {got}");
    }
    for attrs in [
        shape("grid", "2 2 1", 2),
        shape("grid", "3 1 1", 1),
        shape("grid", "2 2 2", 3),
        shape("circle", "6 1 1", 1),
        shape("square", "3 3 1", 2),
        shape("disc", "3 3 1", 2),
        shape("box", "2 2 2", 3),
        shape("box", "3 3 3", 3),
        shape("cylinder", "3 3 3", 3),
        shape("ellipsoid", "3 3 3", 3),
        shape("circle", "3 3 1", 2),
        shape("circle", "2 2 2", 3),
        // A dim-1 grid makes no pair, for its points or the one it writes.
        format!(r#"{} point="1 1 1""#, shape("grid", "3 1 1", 1)),
        format!(r#"{} texcoord="""#, shape("grid", "2 2 1", 2)),
        DIRECT.to_string(),
        FIRST_UNUSED.to_string(),
    ] {
        let attrs = format!(r#"{attrs} material="m""#);
        assert_eq!(made(true, &attrs), None, "{attrs}");
    }
    // A material named empty names none: no pair is made.
    for attrs in [shape("grid", "2 2 1", 2), shape("box", "3 3 3", 2)] {
        let attrs = format!(r#"{attrs} material="""#);
        assert_eq!(made(false, &attrs), None, "{attrs}");
    }
}

/// The count is made before the material is looked up, as MuJoCo's
/// compiler makes it: a box's pairs, one too many in dim 2, are named
/// before its material, which no `<asset>` defines; a grid's, which fit,
/// leave the material named.
#[test]
fn of_a_flexcomps_count_and_its_material_mujocos_fault_is_named() {
    let got = made(
        false,
        &format!(r#"{} material="nope""#, shape("box", "3 3 3", 2)),
    )
    .unwrap();
    assert!(got.contains(COUNT), "{got}");
    let got = made(
        false,
        &format!(r#"{} material="nope""#, shape("grid", "2 2 1", 2)),
    )
    .unwrap();
    assert!(got.contains("unknown material 'nope'"), "{got}");
}

/// The count is made before this crate refuses a flexcomp form it does not
/// make (trilinear or quadratic nodes, a radial flexcomp's vertex bodies), so
/// such a flexcomp whose coordinates MuJoCo's compiler refuses is refused in
/// its words; written without the fault, it is refused as not supported.
#[test]
fn the_count_comes_before_a_flexcomp_form_this_crate_does_not_make() {
    let material = r#"<asset><material name="m"/></asset>"#;
    for (asset, flexcomp, fault) in [
        (
            "",
            r#"type="grid" count="3 3 3" spacing="0.1 0.1 0.1" dim="3" dof="trilinear""#,
            r#"texcoord="0 0""#,
        ),
        (
            material,
            r#"type="box" count="3 3 3" spacing="0.1 0.1 0.1" dim="2" dof="trilinear""#,
            r#"material="m""#,
        ),
        (
            material,
            r#"type="box" count="3 3 3" spacing="0.1 0.1 0.1" dim="2" dof="quadratic""#,
            r#"material="m""#,
        ),
        (
            material,
            r#"type="box" count="3 3 3" spacing="0.1 0.1 0.1" dim="2" dof="radial""#,
            r#"material="m""#,
        ),
        (
            "",
            r#"type="box" count="3 3 3" spacing="0.1 0.1 0.1" dim="3" dof="radial""#,
            r#"texcoord="0 0""#,
        ),
    ] {
        // As the measured documents (review round 1, RB's) write them.
        let contact = if flexcomp.contains("radial") {
            ""
        } else {
            r#"<contact selfcollide="none" internal="false"/>"#
        };
        let load = |asset: &str, fault: &str| {
            load_model(&format!(
                r#"<mujoco>{asset}<worldbody><body name="h" pos="0 0 1"><flexcomp name="fc" {flexcomp} {fault}>{contact}<edge equality="false"/></flexcomp></body></worldbody></mujoco>"#
            ))
            .err()
            .map(|e| e.to_string())
            .unwrap_or_default()
        };
        let got = load(asset, fault);
        assert!(
            got.contains("two texture coordinates per vertex expected"),
            "{flexcomp} {fault}: {got}"
        );
        let got = load("", "");
        assert!(got.contains("not supported"), "{flexcomp}: {got}");
    }
}

/// A square of four vertices, as an OBJ file writes them.
const SQUARE: &str = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";

/// A tetrahedron of four vertices, as an OBJ file writes them.
const TETRAHEDRON: &str = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n";

/// A mesh `<flexcomp>` reading `file`, one of the start set's OBJ files
/// written to a directory of its own, in `dim` with `attrs`, a material `m`
/// defined where `material`.
fn made_from(file: &str, dim: u8, material: bool, attrs: &str) -> Option<String> {
    let asset = if material {
        r#"<asset><material name="m"/></asset>"#
    } else {
        ""
    };
    let objs = [
        ("sq_novt.obj", format!("{SQUARE}f 1 2 3\nf 1 3 4\n")),
        (
            "sq_vt4.obj",
            format!("{SQUARE}vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nf 1/1 2/2 3/3\nf 1/1 3/3 4/4\n"),
        ),
        (
            "sq_vt_noidx.obj",
            format!("{SQUARE}vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nf 1 2 3\nf 1 3 4\n"),
        ),
        (
            "sq_unused_novt.obj",
            format!("v 9 9 9\n{SQUARE}f 2 3 4\nf 2 4 5\n"),
        ),
        (
            "sq_unused_vt5.obj",
            format!(
                "v 9 9 9\n{SQUARE}vt 0 0\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nf 2/2 3/3 4/4\nf 2/2 4/4 5/5\n"
            ),
        ),
        (
            "tet_novt.obj",
            format!("{TETRAHEDRON}f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"),
        ),
        (
            "tet_vt4.obj",
            format!(
                "{TETRAHEDRON}vt 0 0\nvt 1 0\nvt 0 1\nvt 1 1\nf 1/1 3/3 2/2\nf 1/1 2/2 4/4\nf 1/1 4/4 3/3\nf 2/2 3/3 4/4\n"
            ),
        ),
    ];
    let (_, obj) = objs.iter().find(|(name, _)| *name == file).unwrap();
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join(file), obj).unwrap();
    let path = dir.path().join("model.xml");
    std::fs::write(
        &path,
        format!(
            r#"<mujoco>{asset}<worldbody><body name="h" pos="0 0 1"><flexcomp name="fc" type="mesh" file="{file}" dim="{dim}" {attrs}><edge equality="false"/></flexcomp></body></worldbody></mujoco>"#
        ),
    )
    .unwrap();
    load_model_from_file(&path).err().map(|e| e.to_string())
}

/// A mesh file's texture coordinates (an OBJ's `vt`) take the place of the
/// ones its `<flexcomp>` writes, with its faces' texture coordinate ids, so
/// MuJoCo's compiler does not count them (`user_flexcomp.cc:1183-1186`); a
/// file without them leaves the written ones, counted on the points Make
/// keeps (ledger L430).
#[test]
fn a_mesh_files_texture_coordinates_take_the_written_ones_place() {
    const ORIGIN: &str = r#"origin="0.2 0.2 0.2""#;
    for (file, dim, attrs) in [
        ("sq_novt.obj", 2, r#"texcoord="0 0""#.to_string()),
        (
            "tet_novt.obj",
            3,
            format!(r#"{ORIGIN} texcoord="0 0 1 0 0 1 1 1""#),
        ),
    ] {
        let got = made_from(file, dim, false, &attrs)
            .unwrap_or_else(|| panic!("{file} {attrs}: loads, MuJoCo refuses it"));
        assert!(got.contains(COUNT), "{file} {attrs}: {got}");
    }
    for (file, dim, attrs) in [
        ("sq_vt4.obj", 2, String::new()),
        ("sq_vt4.obj", 2, r#"texcoord="0 0""#.to_string()),
        ("sq_vt_noidx.obj", 2, r#"texcoord="0 0""#.to_string()),
        ("sq_unused_vt5.obj", 2, String::new()),
        ("tet_vt4.obj", 3, ORIGIN.to_string()),
        ("tet_vt4.obj", 3, format!(r#"{ORIGIN} texcoord="0 0""#)),
        (
            "sq_novt.obj",
            2,
            r#"texcoord="0 0 1 0 1 1 0 1""#.to_string(),
        ),
        (
            "tet_novt.obj",
            3,
            format!(r#"{ORIGIN} texcoord="0 0 1 0 0 1 1 1 5 5""#),
        ),
        (
            "sq_unused_novt.obj",
            2,
            r#"texcoord="9 9 0 0 1 0 1 1 0 1""#.to_string(),
        ),
        (
            "sq_unused_novt.obj",
            2,
            r#"texcoord="9 9 0 0 1 0 1 1 0 1 7 7""#.to_string(),
        ),
        // Short of the points Make keeps (registry
        // `D-FLEX-TEXCOORD-UNDEFINED`).
        (
            "sq_unused_novt.obj",
            2,
            r#"texcoord="9 9 0 0 1 0 1 1""#.to_string(),
        ),
        // The file's face ids, three a face, past its elements' four a
        // tetrahedron kept: 2 of its 4 faces make one, and 1 (the same
        // registry row).
        ("tet_vt4.obj", 3, r#"origin="-0.5 -0.5 0.5""#.to_string()),
        ("tet_vt4.obj", 3, r#"origin="-1 -1 -1""#.to_string()),
    ] {
        assert_eq!(made_from(file, dim, false, &attrs), None, "{file} {attrs}");
    }
    // A mesh type makes no pair for a material, and a file's own take the
    // place of any made.
    for (file, dim, attrs) in [
        ("sq_novt.obj", 2, ""),
        ("sq_vt4.obj", 2, ""),
        ("tet_novt.obj", 3, ORIGIN),
    ] {
        let attrs = format!(r#"{attrs} material="m""#);
        assert_eq!(made_from(file, dim, true, &attrs), None, "{file} {attrs}");
    }
}
