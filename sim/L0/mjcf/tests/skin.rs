//! `<skin>`, read as MuJoCo 3.5.0's reader reads it (`OneSkin`,
//! `xml_native_reader.cc:1648-1735`, in `<asset>` and `<deformable>` alike; a
//! composite's in `OneComposite`, `:2578-2591`) and checked as its compiler
//! checks one written in the document (`mjCSkin::Compile`,
//! `user_mesh.cc:3157-3305`; book L47's accepted-with-no-effect kinds, ledgers
//! L315, L493, L497): this crate draws nothing (registry `D-SKIN`). A document
//! here that names a file is refused before the file is opened; a skin's `.skn`
//! file is opened and read in `skin_files.rs`. Each document below was measured
//! on MuJoCo 3.5.0 (2026-12-01, the start catalog's `skn_*` documents; the
//! others 2026-12-02): it loads there, but where a test says MuJoCo refuses it.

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
        // A file beside data, or not an `.skn`, refused before the file is
        // opened.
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
    // A cable's first skin, read as `OneComposite` reads it (ledger L497):
    // its group from 0 to 5, its keyword, counts and integers. A cable of
    // capsules makes no skin (measured: nskin 0), so its material is not
    // looked up.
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

#[test]
fn a_cable_of_boxes_makes_a_skin_whose_name_and_material_are_checked() {
    // MuJoCo makes a skin for a cable of boxes, written or not
    // (`mjCComposite::MakeSkin2`): named the composite's prefix and `Skin`,
    // after the written skins, with its first `<skin>`'s material, looked up
    // with the other skins' (measured 2026-12-02). Only the first `<skin>`
    // is read; MuJoCo's schema refuses a second outside a frame.
    let cable = |skins: &str| {
        format!(
            r#"<composite type="cable" count="4 1 1" curve="s" size="1" initial="none"><geom type="box" size=".01 .01 .01"/>{skins}</composite>"#
        )
    };
    let written = r#"<skin name="s" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin>"#;
    let nope = r#"<skin material="nope"/>"#;
    for (doc, words) in [
        (
            format!("<mujoco><worldbody>{}</worldbody></mujoco>", cable(nope)),
            "unknown material 'nope'",
        ),
        (
            format!(
                "<mujoco><asset>{written}</asset><worldbody>{}</worldbody></mujoco>",
                cable(nope)
            ),
            "unknown material 'nope'",
        ),
        // A written skin's material before the cable's.
        (
            format!(
                "<mujoco><asset>{}</asset><worldbody>{}</worldbody></mujoco>",
                written.replace(r#"name="s""#, r#"name="s" material="x""#),
                cable(nope)
            ),
            "unknown material 'x'",
        ),
        // Before a body's fault, as the written skins' are.
        (
            format!(
                r#"<mujoco><worldbody>{}<body><geom type="box" size="1"/></body></worldbody></mujoco>"#,
                cable(nope)
            ),
            "unknown material 'nope'",
        ),
        // Its first `<skin>`'s material, in a frame.
        (
            format!(
                "<mujoco><worldbody><frame>{}</frame></worldbody></mujoco>",
                cable(r#"<skin material="nope"/><skin material="other"/>"#)
            ),
            "unknown material 'nope'",
        ),
        // Its name, another skin's.
        (
            format!(
                "<mujoco><asset>{}</asset><worldbody>{}</worldbody></mujoco>",
                written.replace(r#"name="s""#, r#"name="Skin""#),
                cable("")
            ),
            "repeated name 'Skin' in skin",
        ),
        // With `discardvisual`, looked up as the skins are compiled.
        (
            format!(
                r#"<mujoco><compiler discardvisual="true"/><worldbody>{}</worldbody></mujoco>"#,
                cable(nope)
            ),
            "unknown material 'nope' in skin",
        ),
    ] {
        let error = load_model(&doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
    for doc in [
        format!(
            r#"<mujoco><asset><material name="m"/></asset><worldbody><frame>{}</frame></worldbody></mujoco>"#,
            cable(r#"<skin material="m"/><skin material="nope"/>"#)
        ),
        // A second skin MuJoCo does not read, in a frame (its schema
        // checks nothing there).
        format!(
            "<mujoco><worldbody><frame>{}</frame></worldbody></mujoco>",
            cable(r#"<skin/><skin group="9"/>"#)
        ),
        format!(
            "<mujoco><worldbody><frame>{}</frame></worldbody></mujoco>",
            cable(r#"<skin/><skin rgba="1 1"/>"#)
        ),
        // One the document defines is taken where `discardvisual` deleted
        // it (registry `D-DISCARDVISUAL-REFERENCE`).
        format!(
            r#"<mujoco><compiler discardvisual="true"/><asset><material name="m"/></asset><worldbody>{}</worldbody></mujoco>"#,
            cable(r#"<skin material="m"/>"#)
        ),
    ] {
        assert!(load_model(&doc).is_ok(), "{doc}");
    }
}

#[test]
fn fusestatic_keeps_a_body_a_skins_bone_names() {
    // MuJoCo's `FuseStatic` keeps a body a skin's bone names, an `<asset>`
    // skin's as a `<deformable>` one's (measured 2026-12-02, review round 1's
    // RW documents: nbody 3, 3 and, with no skin, 2).
    for (doc, nbody) in [
        (
            r#"<mujoco><compiler fusestatic="true"/><asset><skin name="s" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="hold" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body name="hold" pos="0 0 1"><geom size="0.1"/></body><body pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
            3,
        ),
        (
            r#"<mujoco><compiler fusestatic="true"/><deformable><skin name="s" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="hold" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></deformable><worldbody><body name="hold" pos="0 0 1"><geom size="0.1"/></body><body pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
            3,
        ),
        (
            r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="hold" pos="0 0 1"><geom size="0.1"/></body><body pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
            2,
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!(model.nbody, nbody, "{doc}");
    }
}

#[test]
fn a_bones_empty_body_name_names_an_unnamed_body() {
    // MuJoCo's name map holds the empty name of an unnamed body, so a bone
    // naming "" takes one where the model has one, a frame's too (review
    // round 1's RA documents, measured 2026-12-02); after `fusestatic`, see
    // `a_bones_empty_body_name_after_fusestatic_is_refused`.
    for doc in [
        r#"<mujoco><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><frame><body><geom size="0.1"/></body></frame></worldbody></mujoco>"#,
    ] {
        assert!(load_model(doc).is_ok(), "{doc}");
    }
    for doc in [
        r#"<mujoco><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body name="b" pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset></mujoco>"#,
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains("unknown body '' in skin"), "{doc}: {error}");
    }
}

#[test]
fn the_review_documents_are_refused_for_mujocos_fault() {
    // Review round 1's RA documents (measured 2026-12-02): weights summed as
    // floats, 2e-15 lost beside 1, so vertex 0's total is 0; the vertices'
    // count before the texture coordinates'.
    for (doc, words) in [
        (
            r#"<mujoco><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0" vertweight="2e-15"/><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0" vertweight="-1"/></skin></asset></mujoco>"#,
            "vertex 0 must have positive total weight in skin",
        ),
        (
            r#"<mujoco><asset><skin name="k" vertex="0 0 0 1 0 0 0 1" face="0 1 2" texcoord="0 0"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset></mujoco>"#,
            "Vertex data must be multiple of 3",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_cable_skins_name_is_checked_after_the_tree() {
    // MuJoCo checks the name of the skin a cable makes among the elements it
    // made, after the bodies, geoms and sites, so a repeat of theirs is
    // named first (fix-diff review FA-3's documents, measured 2026-12-02).
    for (doc, words) in [
        (
            r#"<mujoco><asset><skin name="Skin" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body name="d"/><body name="d"/><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
            "repeated name 'd' in body",
        ),
        (
            r#"<mujoco><asset><skin name="Skin" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><geom name="G0" size="0.1"/><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
            "repeated name 'G0' in geom",
        ),
        (
            r#"<mujoco><asset><skin name="Skin" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><site name="S_first"/><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
            "repeated name 'S_first' in site",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_cable_of_boxes_of_one_body_names_a_body_it_does_not_make() {
    // A cable's skin's bones name `B_last` from the second-last point on, so
    // a cable of one body's names one it does not make; a cable of capsules
    // makes no skin (fix-diff review FA-5's documents, measured 2026-12-02).
    let capsules = r#"<mujoco><worldbody><composite prefix="" type="cable" count="2 1 1" curve="s 0 0" size="1" initial="none"><geom type="capsule" size=".01 .01 .01"/></composite></worldbody></mujoco>"#;
    assert!(load_model(capsules).is_ok(), "{capsules}");
    for (doc, words) in [
        (
            r#"<mujoco><worldbody><composite prefix="" type="cable" count="2 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
            "unknown body 'B_last' in skin",
        ),
        (
            r#"<mujoco><worldbody><composite prefix="" type="cable" count="2 1 1" curve="s 0 0" size="1" initial="ball"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
            "unknown body 'B_last' in skin",
        ),
        (
            r#"<mujoco><compiler fusestatic="true"/><worldbody><composite prefix="" type="cable" count="2 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
            "unknown body 'B_last' in skin",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_bones_empty_body_name_after_fusestatic_is_refused() {
    // MuJoCo rebuilds its body name map after `fusestatic` without clearing
    // it, so where every unnamed body was fused away, "" keeps the old index
    // and names the body now there; this crate refuses it (registry
    // `D-SKIN-BONE-FUSED-NAME`; fix-diff review FA-6's documents, which
    // MuJoCo 3.5.0 loads, measured 2026-12-02).
    for (doc, words) in [
        (
            r#"<mujoco><compiler fusestatic="true"/><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body pos="0 0 1"><geom size="0.1"/><body name="m"><joint/><geom size="0.1"/></body></body></worldbody></mujoco>"#,
            "unknown body '' in skin",
        ),
        (
            r#"<mujoco><compiler fusestatic="true"/><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body pos="0 0 1"><geom size="0.1"/></body><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1"><geom type="capsule" size=".01"/></composite></worldbody></mujoco>"#,
            "unknown body '' in skin",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn the_fix_diff_documents_name_mujocos_fault() {
    // Fix-diff review FA-7's documents (measured 2026-12-02): a bone naming a
    // body the model does not have beside an unnamed body; two cables' skins
    // in the order MuJoCo makes them, a body's cable before the world's after
    // it and the world's before a body's after it.
    for (doc, words) in [
        (
            r#"<mujoco><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="zz" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
            "unknown body 'zz' in skin",
        ),
        (
            r#"<mujoco><worldbody><body name="h" pos="0 1 0"><composite prefix="A" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/><skin material="na"/></composite></body><composite prefix="B" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/><skin material="nb"/></composite></worldbody></mujoco>"#,
            "unknown material 'na'",
        ),
        (
            r#"<mujoco><worldbody><composite prefix="B" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/><skin material="nb"/></composite><body name="h" pos="0 1 0"><composite prefix="A" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/><skin material="na"/></composite></body></worldbody></mujoco>"#,
            "unknown material 'nb'",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn the_second_fix_diff_documents_are_read_as_mujoco_reads_them() {
    // The second fix-diff review FX's documents (measured 2026-12-02). A
    // cable of boxes' skin's bones name its bodies, the prefix on each, and
    // are looked up before its material, which `discardvisual` leaves to the
    // skin's compile.
    for doc in [
        r#"<mujoco><worldbody><composite prefix="q" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><composite prefix="q" type="cable" count="5 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
    ] {
        assert!(load_model(doc).is_ok(), "{doc}");
    }
    // Of a repeat the reader meets, a frame's, and one MuJoCo meets in the
    // names it made, a cable's skin's: the frame's, written before or after.
    for (doc, words) in [
        (
            r#"<mujoco><compiler discardvisual="true"/><worldbody><composite prefix="" type="cable" count="2 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/><skin material="nope"/></composite></worldbody></mujoco>"#,
            "unknown body 'B_last' in skin",
        ),
        (
            r#"<mujoco><asset><skin name="Skin" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><frame name="f"/><frame name="f"/><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite></worldbody></mujoco>"#,
            "repeated name 'f' in frame",
        ),
        (
            r#"<mujoco><asset><skin name="Skin" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/></composite><frame name="f"/><frame name="f"/></worldbody></mujoco>"#,
            "repeated name 'f' in frame",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
    // `fusestatic` fuses a named static body beside a bone naming "", which
    // names the unnamed moving body MuJoCo's map holds: two bodies, the world
    // and that one, either written first.
    for doc in [
        r#"<mujoco><compiler fusestatic="true"/><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body name="s" pos="0 0 1"><geom size="0.1"/></body><body pos="1 0 0"><joint/><geom size="0.1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><compiler fusestatic="true"/><asset><skin name="k" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body pos="1 0 0"><joint/><geom size="0.1"/></body><body name="s" pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!(model.nbody, 2, "{doc}");
    }
}
