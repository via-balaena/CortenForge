//! `<texture>`, read as MuJoCo 3.5.0's reader reads it (`mjXReader::Asset`,
//! `xml_native_reader.cc:3304-3378`) and checked as its compiler checks one
//! (`mjCTexture::Compile`, `user_objects.cc:5339-5450`; book L47's
//! accepted-with-no-effect kinds, ledgers L376, L493): this crate draws nothing
//! (registry `D-TEXTURE`). A document here that names a file is refused before
//! the file is opened; a texture's files are opened and read in
//! `texture_files.rs`. Each document below was measured on MuJoCo 3.5.0
//! (2026-12-01, the start catalog's `tex_*` documents; the others 2026-12-02):
//! it loads there, but where a test says MuJoCo refuses it.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// `inner` in a `<mujoco>`; `None` where it loads, else the refusal's words.
fn outcome(inner: &str) -> Option<String> {
    load_model(&format!("<mujoco>{inner}</mujoco>"))
        .err()
        .map(|e| e.to_string())
}

/// A free body, so each document is a model with a degree of freedom.
const BODY: &str =
    r#"<worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody>"#;

/// Each document MuJoCo's reader refuses, with words of this crate's refusal.
const READER_REFUSES: &[(&str, &str)] = &[
    // Keywords, whole and case-sensitive.
    (
        r#"<asset><texture name="t" type="3d" builtin="flat" width="4" height="4"/></asset>"#,
        "'type'",
    ),
    (
        r#"<asset><texture name="t" type="2D" builtin="flat" width="4" height="4"/></asset>"#,
        "'type'",
    ),
    (
        r#"<asset><texture name="t" type="2d" colorspace="srgb" builtin="flat" width="4" height="4"/></asset>"#,
        "'colorspace'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="noise" width="4" height="4"/></asset>"#,
        "'builtin'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" mark="dots" width="4" height="4"/></asset>"#,
        "'mark'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" hflip="1" width="4" height="4"/></asset>"#,
        "'hflip'",
    ),
    // Integers as `ReadAttrInt` reads them; a number list's count.
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="1.5" height="4"/></asset>"#,
        "'width'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="" height="4"/></asset>"#,
        "'width'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="4" nchannel="3.0"/></asset>"#,
        "'nchannel'",
    ),
    (
        r#"<asset><texture name="t" builtin="flat" width="2" nchannel="3 4"/></asset>"#,
        "'nchannel'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="4" rgb1="1 0"/></asset>"#,
        "'rgb1'",
    ),
    (
        r#"<asset><texture name="t" builtin="flat" width="2" gridsize="1.5 2"/></asset>"#,
        "'gridsize'",
    ),
    (
        r#"<asset><texture name="t" file="res/t4x4.png" gridsize="2"/></asset>"#,
        "'gridsize'",
    ),
    // The grid's layout against its size, read first whatever the order.
    (
        r#"<asset><texture name="t" builtin="flat" width="4" gridsize="1 13" gridlayout="RLUDFB......."/></asset>"#,
        "gridlayout length cannot exceed 12 characters",
    ),
    (
        r#"<asset><texture name="t" file="res/t6x4.png" gridsize="2 3" gridlayout="RLU"/></asset>"#,
        "gridlayout length must match gridsize",
    ),
    (
        r#"<asset><texture name="t" builtin="flat" width="4" gridlayout=""/></asset>"#,
        "gridlayout length must match gridsize",
    ),
    // A repeated name.
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><texture name="t" type="2d" builtin="checker" width="4" height="4"/></asset>"#,
        "repeated name 't' in texture",
    ),
];

/// Each document MuJoCo's compiler refuses before it opens a file, with
/// MuJoCo's words.
const COMPILER_REFUSES: &[(&str, &str)] = &[
    // A name: a texture other than a skybox with none, a file's stem
    // included; two of one name once the stems are given.
    (
        r#"<asset><texture type="2d" builtin="flat" width="4" height="4"/></asset>"#,
        "empty name in texture",
    ),
    (
        r#"<asset><texture builtin="flat" width="4"/></asset>"#,
        "empty name in texture",
    ),
    (
        r#"<asset><texture type="cube" fileright="res/t4x4.png"/></asset>"#,
        "empty name in texture",
    ),
    (
        r#"<compiler discardvisual="true"/><asset><texture type="2d" builtin="flat" width="4" height="4"/></asset>"#,
        "empty name in texture",
    ),
    (
        r#"<asset><texture type="2d" file="res/t4x4.png"/><texture type="2d" file="res/t4x4.png"/></asset>"#,
        "repeated name 't4x4' in texture",
    ),
    (
        r#"<asset><texture name="t4x4" type="2d" builtin="flat" width="4" height="4"/><texture type="2d" file="res/t4x4.png"/></asset>"#,
        "repeated name 't4x4' in texture",
    ),
    (
        r#"<asset><texture type="2d" file="res/t4x4.png"/><texture name="t4x4" type="2d" builtin="flat" width="4" height="4"/></asset>"#,
        "repeated name 't4x4' in texture",
    ),
    // A builtin's size and channels.
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" height="4"/></asset>"#,
        "Invalid width of builtin texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="-4" height="4"/></asset>"#,
        "Invalid width of builtin texture",
    ),
    (
        r#"<asset><texture name="t" builtin="flat" width="357913942"/></asset>"#,
        "Invalid width of builtin texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="4"/></asset>"#,
        "Invalid height of builtin texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="-4"/></asset>"#,
        "Invalid height of builtin texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="0"/></asset>"#,
        "Invalid height of builtin texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="4" nchannel="-1"/></asset>"#,
        "Builtin texture too large",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="2" height="2" nchannel="0"/></asset>"#,
        "Builtin texture too large",
    ),
    // No source: a 2d texture with no builtin and no file (an empty one, or
    // cube files, counting as none), a cube or skybox with no cube file.
    (
        r#"<asset><texture name="t" type="2d"/></asset>"#,
        "Cannot load 2D texture from separate files, texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="none" width="4" height="4"/></asset>"#,
        "Cannot load 2D texture from separate files, texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" fileright="res/t4x4.png"/></asset>"#,
        "Cannot load 2D texture from separate files, texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" file=""/></asset>"#,
        "Cannot load 2D texture from separate files, texture",
    ),
    (
        r#"<asset><texture name="t" type="2d" file="" fileright="a.png"/></asset>"#,
        "Cannot load 2D texture from separate files, texture",
    ),
    (
        r#"<asset><texture name="t"/></asset>"#,
        "No cubefiles_ defined in cube or skybox texture",
    ),
    (
        r#"<asset><texture name="t" type="skybox"/></asset>"#,
        "No cubefiles_ defined in cube or skybox texture",
    ),
];

/// Each document MuJoCo loads.
const LOADS: &[&str] = &[
    r#"<asset><texture name="t" builtin="flat" width="4"/></asset>"#,
    r#"<asset><texture name="t" type="cube" builtin="flat" width="4" height="999"/></asset>"#,
    r#"<asset><texture name="t" type="cube" builtin="flat" width="4" height="-5"/></asset>"#,
    r#"<asset><texture name="t" builtin="flat" width="4" gridsize="0 0"/></asset>"#,
    r#"<asset><texture name="t" builtin="flat" width="4" gridsize="0 0" gridlayout=""/></asset>"#,
    r#"<asset><texture name="t" builtin="flat" width="2" gridsize="-1 0" gridlayout=""/></asset>"#,
    r#"<asset><texture name="t" builtin="flat" width="4" gridlayout="R"/></asset>"#,
    r#"<asset><texture name="t" builtin="flat" width="2" gridsize="3 4" gridlayout="RLUDFB......"/></asset>"#,
    r#"<asset><texture name="t" builtin="flat" width="2" gridsize="2 2" gridlayout="RLUD"/></asset>"#,
    r#"<asset><texture name="t" type="2d" colorspace="sRGB" builtin="flat" width="4" height="4"/></asset>"#,
    r#"<asset><texture name="t" type="2d" builtin="flat" width="2" height="2" nchannel="1"/></asset>"#,
    r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="4" nchannel="4"/></asset>"#,
    r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="4" content_type="image/jpeg"/></asset>"#,
    r#"<asset><texture name="t" builtin="checker" width="2" hflip="true" vflip="true"/></asset>"#,
    // No value is range-checked.
    r#"<asset><texture name="t" type="2d" builtin="checker" mark="random" width="4" height="4" rgb1="2 -1 0" rgb2="9 9 9" markrgb="-1 2 0" random="-5"/></asset>"#,
    r#"<asset><texture name="t" type="2d" builtin="flat" mark="random" random="2" width="4" height="4"/></asset>"#,
    r#"<asset><texture name="t0" type="2d" builtin="gradient" mark="none" random="0.5" width="4" height="4"/><texture name="t1" type="2d" builtin="checker" mark="edge" random="0.5" width="4" height="4"/><texture name="t2" type="2d" builtin="flat" mark="cross" random="0.5" width="4" height="4"/><texture name="t3" type="2d" builtin="flat" mark="random" random="0.5" width="4" height="4"/></asset>"#,
    // A skybox needs no name.
    r#"<asset><texture type="skybox" builtin="flat" width="4"/></asset>"#,
    r#"<asset><texture type="skybox" builtin="flat" width="4"/><texture type="skybox" builtin="checker" width="4"/></asset>"#,
    r#"<asset><texture name="" type="skybox" builtin="flat" width="2"/></asset>"#,
    // `discardvisual` deletes the textures before MuJoCo compiles them.
    r#"<compiler discardvisual="true"/><asset><texture name="t" builtin="flat"/></asset>"#,
    r#"<compiler discardvisual="true"/><asset><texture name="t" type="2d"/></asset>"#,
];

#[test]
fn what_mujocos_reader_refuses_is_refused() {
    for &(inner, words) in READER_REFUSES {
        for doc in [inner.to_owned(), format!("{inner}{BODY}")] {
            let error = outcome(&doc).unwrap_or_else(|| panic!("{doc} loads"));
            assert!(error.contains(words), "{doc}: {error}");
        }
    }
}

#[test]
fn what_mujocos_compiler_refuses_is_refused() {
    for &(inner, words) in COMPILER_REFUSES {
        for doc in [inner.to_owned(), format!("{inner}{BODY}")] {
            let error = outcome(&doc).unwrap_or_else(|| panic!("{doc} loads"));
            assert!(error.contains(words), "{doc}: {error}");
        }
    }
}

#[test]
fn what_mujoco_loads_loads() {
    for &inner in LOADS {
        for doc in [inner.to_owned(), format!("{inner}{BODY}")] {
            assert_eq!(outcome(&doc), None, "{doc}");
        }
    }
}

#[test]
fn of_two_faults_mujocos_is_named() {
    for (inner, words) in [
        // In MuJoCo's reading order: the type before the name, the width
        // before the builtin, the grid's size before its layout.
        (
            r#"<asset><texture name="t" builtin="flat" width="2"/><texture name="t" type="3d" builtin="flat" width="2"/></asset>"#,
            "'type'",
        ),
        (
            r#"<asset><texture name="t" width="1.5" builtin="noise"/></asset>"#,
            "'width'",
        ),
        (
            r#"<asset><texture name="t" gridsize="1" gridlayout="RRRRRRRRRRRRR" builtin="flat" width="2"/></asset>"#,
            "'gridsize'",
        ),
        // The reader's before the compiler's, and a texture's name before a
        // material's.
        (
            r#"<asset><texture name="a" builtin="flat"/><texture name="b" type="3d"/></asset>"#,
            "'type'",
        ),
        (
            r#"<asset><texture type="2d" builtin="flat" width="2" height="2"/><material rgba="1 1 1 1"/></asset>"#,
            "empty name in texture",
        ),
        // A texture compiles before the bodies.
        (
            r#"<asset><texture name="t" builtin="flat"/></asset><worldbody><body><geom type="box" size="1"/></body></worldbody>"#,
            "Invalid width of builtin texture",
        ),
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

#[test]
fn the_review_documents_are_refused_for_mujocos_fault() {
    // Review round 1's RA documents (measured 2026-12-02): an empty cube
    // file names none; a written repeat before an unnamed mesh; a pair's
    // unknown geom before a builtin's width.
    for (doc, words) in [
        (
            r#"<mujoco><asset><texture name="t" type="cube" fileright=""/></asset></mujoco>"#,
            "No cubefiles_ defined in cube or skybox texture",
        ),
        (
            r#"<mujoco><asset><mesh vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><texture name="t" type="2d" builtin="flat" width="2" height="2"/><texture name="t" type="2d" builtin="flat" width="2" height="2"/></asset></mujoco>"#,
            "repeated name 't' in texture",
        ),
        (
            r#"<mujoco><asset><texture name="t" type="2d" builtin="flat" width="0" height="2"/></asset><worldbody><geom name="g" size="0.1"/></worldbody><contact><pair geom1="g" geom2="nog"/></contact></mujoco>"#,
            "unknown geom 'nog'",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .unwrap_or_else(|| panic!("{doc} loads"))
            .to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
}
