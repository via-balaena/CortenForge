//! `<skin>`, read as MuJoCo 3.5.0's reader reads it (`OneSkin`,
//! `xml_native_reader.cc:1648-1735`, in `<asset>` and `<deformable>` alike;
//! a composite's in `OneComposite`, `:2578-2591`) and checked as its compiler
//! checks one written in the document (`mjCSkin::Compile`,
//! `user_mesh.cc:3157-3305`; book L47's accepted-with-no-effect kinds, ledgers
//! L315, L493, L497): this crate draws nothing (registry `D-SKIN`) and opens no
//! skin's file, so a fault in an `.skn` file is not met. Each document below
//! was measured on MuJoCo 3.5.0 (2026-12-01, the start catalog's `skn_*`
//! documents; 2026-12-02, `S51/l12a3/b/c3/mj_skn.out`, `mj_skn2.out`,
//! `mj_skn3.out`, `mj_comp.py`): it loads there, but
//! where a test says MuJoCo refuses it.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// `inner` in a `<mujoco>` with a body `b`; `None` where it loads, else the
/// refusal's words.
fn outcome(inner: &str) -> Option<String> {
    load_model(&format!(
        r#"<mujoco>{inner}<worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#
    ))
    .err()
    .map(|e| e.to_string())
}

/// A skin's vertices and faces, which make one triangle.
const MESH: &str = r#"vertex="0 0 0 1 0 0 0 1 0" face="0 1 2""#;

/// A bone on body `b` moving the triangle's three vertices.
const BONE: &str =
    r#"<bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/>"#;

/// An `<asset>` skin named `s` with `attrs` and `bones`.
fn skin(attrs: &str, bones: &str) -> String {
    format!(r#"<asset><skin name="s" {attrs}>{bones}</skin></asset>"#)
}

/// A skin of [`MESH`] with one bone of `bone_attrs` on body `b`.
fn bone(bone_attrs: &str) -> String {
    skin(MESH, &format!("<bone {bone_attrs}/>"))
}

#[test]
fn what_mujocos_reader_refuses_is_refused() {
    let cases = [
        // Its group, an integer from 0 to 5, read as `ReadAttrInt` reads it.
        (
            skin(&format!(r#"group="6" {MESH}"#), BONE),
            "skin group must be between 0 and 5",
        ),
        (
            skin(&format!(r#"group="-1" {MESH}"#), BONE),
            "skin group must be between 0 and 5",
        ),
        (skin(&format!(r#"group="1.5" {MESH}"#), BONE), "'group'"),
        (skin(&format!(r#"group="" {MESH}"#), BONE), "'group'"),
        (
            skin(r#"file="res/missing.skn" group="7""#, ""),
            "skin group must be between 0 and 5",
        ),
        // Counts and numbers.
        (skin(&format!(r#"rgba="1 1 1" {MESH}"#), BONE), "'rgba'"),
        (
            skin(r#"vertex="0 0 0 1 0 0 0 1 x" face="0 1 2""#, BONE),
            "'vertex'",
        ),
        (
            skin(r#"vertex="0 0 0 1 0 0 0 1 0" face="0 1 2.5""#, BONE),
            "'face'",
        ),
        // A bone's body, bind pose, vertices and weights, each required.
        (
            bone(r#"bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1""#),
            "'body'",
        ),
        (
            bone(r#"body="b" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1""#),
            "'bindpos'",
        ),
        (
            bone(r#"body="b" bindpos="0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1""#),
            "'bindpos'",
        ),
        (
            bone(r#"body="b" bindpos="0 0 0" vertid="0 1 2" vertweight="1 1 1""#),
            "'bindquat'",
        ),
        (
            bone(r#"body="b" bindpos="0 0 0" bindquat="1 0 0" vertid="0 1 2" vertweight="1 1 1""#),
            "'bindquat'",
        ),
        (
            bone(r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertweight="1 1 1""#),
            "'vertid'",
        ),
        (
            bone(r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="" vertweight="1 1 1""#),
            "'vertid'",
        ),
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2.5" vertweight="1 1 1""#,
            ),
            "'vertid'",
        ),
        (
            bone(r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2""#),
            "'vertweight'",
        ),
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 x 1""#,
            ),
            "'vertweight'",
        ),
        // A weight and a texture coordinate, each a `float`.
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1e39""#,
            ),
            "'vertweight'",
        ),
        (
            skin(&format!(r#"{MESH} texcoord="0 0 1 0 0 1e39""#), BONE),
            "'texcoord'",
        ),
        // A repeated name, an `<asset>` skin's and a `<deformable>` one's in
        // one list.
        (
            format!(
                r#"<asset><skin name="s" {MESH}>{BONE}</skin><skin name="s" {MESH}>{BONE}</skin></asset>"#
            ),
            "repeated name 's' in skin",
        ),
        (
            format!(
                r#"<asset><skin name="s" {MESH}>{BONE}</skin></asset><deformable><skin name="s" {MESH}>{BONE}</skin></deformable>"#
            ),
            "repeated name 's' in skin",
        ),
    ];
    for (inner, words) in cases {
        let error = outcome(&inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

/// The compiler's refusals of a skin's bones, with MuJoCo's words.
fn bone_refusals() -> Vec<(String, &'static str)> {
    vec![
        // Its bones: a body the model has, vertices and weights of one count,
        // each vertex one the skin has and weighted above 1e-15 in all (a
        // float sum, as MuJoCo's).
        (
            bone(
                r#"body="nope" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1""#,
            ),
            "unknown body 'nope' in skin",
        ),
        (
            bone(r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1""#),
            "vertid and vertweight must have same non-zero size in skin",
        ),
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 5" vertweight="1 1 1""#,
            ),
            "vertid 5 out of range in skin",
        ),
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 -1" vertweight="1 1 1""#,
            ),
            "vertid -1 out of range in skin",
        ),
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 0""#,
            ),
            "vertex 2 must have positive total weight in skin",
        ),
        (
            bone(r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1" vertweight="1 1""#),
            "vertex 2 must have positive total weight in skin",
        ),
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1e-16""#,
            ),
            "vertex 2 must have positive total weight in skin",
        ),
        (
            bone(
                r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 -1""#,
            ),
            "vertex 2 must have positive total weight in skin",
        ),
        (
            skin(
                MESH,
                r#"<bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1" vertweight="1 1"/><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="2 2" vertweight="0.5 -0.5"/>"#,
            ),
            "vertex 2 must have positive total weight in skin",
        ),
    ]
}

#[test]
fn what_mujocos_compiler_refuses_is_refused() {
    let cases = [
        // A file beside data, or not an `.skn` (its file is not opened).
        (
            skin(r#"file="res/ok.skn" vertex="0 0 0 1 0 0 0 1 0""#, ""),
            "Both skin data and file were specified: res/ok.skn",
        ),
        (
            skin(r#"file="res/ok.skn""#, BONE),
            "Both skin data and file were specified: res/ok.skn",
        ),
        (
            skin(r#"file="res/skin.txt""#, ""),
            "Unknown skin file type: res/skin.txt",
        ),
        (
            skin(r#"file="res/skin""#, ""),
            "Unknown skin file type: res/skin",
        ),
        (skin(r#"file="res""#, ""), "Unknown skin file type: res"),
        // Its data: present, in threes, its texture coordinates two a vertex.
        (skin(MESH, ""), "Missing data in skin"),
        (
            skin(r#"vertex="0 0 0 1 0 0 0 1 0""#, BONE),
            "Missing data in skin",
        ),
        (skin(r#"face="0 1 2""#, BONE), "Missing data in skin"),
        (
            skin(r#"vertex="0 0 0 1 0 0 0 1 0 1" face="0 1 2""#, BONE),
            "Vertex data must be multiple of 3",
        ),
        (
            skin(&format!(r#"{MESH} texcoord="0 0 1 1""#), BONE),
            "Vertex and texcoord data incompatible size",
        ),
        (
            skin(r#"vertex="0 0 0 1 0 0 0 1 0" face="0 1 2 0""#, BONE),
            "Face data must be multiple of 3",
        ),
        // Two unnamed skins of one file are named alike.
        (
            r#"<asset><skin file="res/ok.skn"/><skin file="res/ok.skn"/></asset>"#.to_owned(),
            "repeated name 'ok' in skin",
        ),
        (
            format!(
                r#"<asset><skin file="res/ok.skn"/><skin name="ok" {MESH}>{BONE}</skin></asset>"#
            ),
            "repeated name 'ok' in skin",
        ),
    ];
    for (inner, words) in cases.into_iter().chain(bone_refusals()) {
        let error = outcome(&inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

#[test]
fn what_mujoco_loads_loads() {
    let cases = [
        skin(MESH, BONE),
        format!(r#"<deformable><skin name="s" {MESH}>{BONE}</skin></deformable>"#),
        skin(&format!(r#"group="5" {MESH}"#), BONE),
        skin(&format!(r#"inflate="-1" {MESH}"#), BONE),
        skin(&format!(r#"{MESH} texcoord="0 0 1 0 0 1""#), BONE),
        // A face's vertex is not checked.
        skin(r#"vertex="0 0 0 1 0 0 0 1 0" face="0 1 9""#, BONE),
        skin(r#"vertex="0 0 0 1 0 0 0 1 0" face="0 1 -1""#, BONE),
        format!(
            r#"<deformable><skin name="s" vertex="0 0 0 1 0 0 0 1 0" face="0 1 -1">{BONE}</skin></deformable>"#
        ),
        // No name; the world body; a zero bind quaternion.
        format!("<asset><skin {MESH}>{BONE}</skin><skin {MESH}>{BONE}</skin></asset>"),
        bone(
            r#"body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1""#,
        ),
        bone(r#"body="b" bindpos="0 0 0" bindquat="0 0 0 0" vertid="0 1 2" vertweight="1 1 1""#),
        // Weights: a negative one with a positive total; a float of 1e-15,
        // which rounds above it.
        skin(
            MESH,
            r#"<bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/><bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0" vertweight="-0.5"/>"#,
        ),
        bone(
            r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1e-15""#,
        ),
        bone(
            r#"body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 2e-15""#,
        ),
        // Two bones covering the vertices between them.
        skin(
            MESH,
            r#"<bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1" vertweight="1 1"/><bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="2" vertweight="1"/>"#,
        ),
    ];
    for inner in cases {
        assert_eq!(outcome(&inner), None, "{inner}");
    }
}

#[test]
fn of_two_faults_mujocos_is_named() {
    for (inner, words) in [
        // In MuJoCo's reading order: the group before the colour, the
        // vertices before a bone.
        (
            skin(&format!(r#"{MESH} group="6" rgba="1 1""#), BONE),
            "skin group must be between 0 and 5",
        ),
        (
            skin(
                r#"vertex="0 x" face="0 1 2""#,
                r#"<bone bindpos="0 0 0" bindquat="1 0 0 0" vertid="0" vertweight="1"/>"#,
            ),
            "'vertex'",
        ),
        // In MuJoCo's compiling order: the vertices before the faces, a
        // bone's body before its vertices.
        (
            skin(r#"vertex="0 0 0 1 0 0 0 1" face="0 1""#, BONE),
            "Vertex data must be multiple of 3",
        ),
        (
            bone(
                r#"body="nope" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 9" vertweight="1 1 1""#,
            ),
            "unknown body 'nope' in skin",
        ),
        // MuJoCo's list holds the `<asset>` skins before the `<deformable>`
        // ones, whatever the document's order.
        (
            format!(
                r#"<deformable><skin name="d" vertex="0 0 0 1 0 0 0 1 0">{BONE}</skin></deformable><asset><skin name="a" {MESH}><bone body="nope" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset>"#
            ),
            "unknown body 'nope' in skin",
        ),
    ] {
        let error = outcome(&inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
    // A repeated name, which MuJoCo's reader meets, before a mesh with no
    // name, which its compiler meets.
    let inner = format!(
        r#"<asset><mesh vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><skin name="s" {MESH}>{BONE}</skin><skin name="s" {MESH}>{BONE}</skin></asset>"#
    );
    let error = outcome(&inner).unwrap_or_else(|| panic!("{inner} loads"));
    assert!(
        error.contains("repeated name 's' in skin"),
        "{inner}: {error}"
    );
    // A repeated name, which MuJoCo's reader meets in `<asset>`, before a
    // class it meets in `<worldbody>`.
    let doc = format!(
        r#"<mujoco><asset><skin name="s" {MESH}>{BONE}</skin><skin name="s" {MESH}>{BONE}</skin></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1" class="nope"/></body></worldbody></mujoco>"#
    );
    let error = load_model(&doc)
        .err()
        .unwrap_or_else(|| panic!("{doc} loads"))
        .to_string();
    assert!(
        error.contains("repeated name 's' in skin"),
        "{doc}: {error}"
    );
}

#[test]
fn a_composites_skin_is_read_as_mujocos_reader_reads_it() {
    // A cable's skin, which MuJoCo makes none of (measured: nskin 0), read as
    // `OneComposite` reads it (ledger L497): its group from 0 to 5, its
    // keyword, counts and integers; its material is not looked up.
    let cable = |skin: &str| {
        format!(
            r#"<mujoco><worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body><composite type="cable" count="5 1 1" curve="s 0 0" size="1"><geom type="capsule" size="0.01"/>{skin}</composite></worldbody></mujoco>"#
        )
    };
    for (skin, words) in [
        (r#"<skin group="9"/>"#, "skin group must be between 0 and 5"),
        (
            r#"<skin group="-1"/>"#,
            "skin group must be between 0 and 5",
        ),
        (r#"<skin texcoord="yes"/>"#, "'texcoord'"),
        (r#"<skin rgba="1 1"/>"#, "'rgba'"),
        (r#"<skin subgrid="1.5"/>"#, "'subgrid'"),
    ] {
        let doc = cable(skin);
        let error = load_model(&doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
    for skin in [
        r#"<skin material="nope"/>"#,
        r#"<skin texcoord="true" inflate="0.1" subgrid="2" group="5" rgba="1 0 0 1"/>"#,
    ] {
        let doc = cable(skin);
        assert!(load_model(&doc).is_ok(), "{doc}");
    }
}
