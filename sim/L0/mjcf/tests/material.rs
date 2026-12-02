//! `<material>`, read as MuJoCo 3.5.0's reader reads it (`OneMaterial`,
//! `xml_native_reader.cc:1740-1785`; book L47's accepted-with-no-effect
//! kinds, ledgers L341, L376, L493): this crate draws nothing (registry
//! `D-MATERIAL`), and refuses a document where MuJoCo's reader refuses it,
//! in `<asset>` and in a class. Each document below was measured on MuJoCo
//! 3.5.0 (2026-12-01, the start catalog's `mat_*` and `gen_float_*`
//! documents; the others 2026-12-02): it loads there, but where a test says
//! MuJoCo refuses it.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// `inner` in a `<mujoco>`; `None` where it loads, else the refusal's words.
fn outcome(inner: &str) -> Option<String> {
    load_model(&format!("<mujoco>{inner}</mujoco>"))
        .err()
        .map(|e| e.to_string())
}

/// MuJoCo's words for a `<layer>` naming a role outside its map: its
/// `mjs_setInStringVec` stops the load (`user_api.cc:1772-1776`).
const ROLE: &str = "Requested index in mjs_setInStringVec is out of bounds";

/// MuJoCo's words for a `<layer>` beside a `texture` attribute.
const TEXTURE_AND_LAYER: &str =
    "A material with a texture attribute cannot have layer sub-elements";

/// Each document MuJoCo's reader refuses, with words of this crate's refusal.
const READER_REFUSES: &[(&str, &str)] = &[
    // A class.
    (
        r#"<asset><material name="m" class="nope"/></asset>"#,
        "unknown default class name 'nope'",
    ),
    (
        r#"<default><default class="a"><material/></default></default><asset><material name="m" class="b"/></asset>"#,
        "unknown default class name 'b'",
    ),
    // Repeated names, a class's material among them.
    (
        r#"<asset><material name="m"/><material name="m"/></asset>"#,
        "repeated name 'm' in material",
    ),
    (
        r#"<default><default class="a"><material/></default></default><asset><material name="m" class="a"/><material name="m"/></asset>"#,
        "repeated name 'm' in material",
    ),
    // A layer beside a `texture`, an empty one too, in a class too.
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m" texture="t"><layer texture="t" role="normal"/></material></asset>"#,
        TEXTURE_AND_LAYER,
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m" texture=""><layer texture="t" role="normal"/></material></asset>"#,
        TEXTURE_AND_LAYER,
    ),
    (
        r#"<default><material texture="t"><layer texture="t" role="rgb"/></material></default>"#,
        TEXTURE_AND_LAYER,
    ),
    // A layer's role and texture, each required; a role outside the map.
    (
        r#"<asset><material name="m"><layer/></material></asset>"#,
        "'role'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m"><layer texture="t"/></material></asset>"#,
        "'role'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m"><layer role="rgb"/></material></asset>"#,
        "'texture'",
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m"><layer texture="t" role="albedo"/></material></asset>"#,
        ROLE,
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m"><layer texture="t" role="RGB"/></material></asset>"#,
        ROLE,
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m"><layer texture="t" role=""/></material></asset>"#,
        ROLE,
    ),
    (
        r#"<asset><texture name="t" type="2d" builtin="flat" width="4" height="4"/><material name="m"><layer texture="t" role="user"/></material></asset>"#,
        ROLE,
    ),
    (
        r#"<asset><material name="m"><layer role="albedo" texture=""/></material></asset>"#,
        ROLE,
    ),
    (
        r#"<default><material><layer texture="t" role="albedo"/></material></default>"#,
        ROLE,
    ),
    // Values: a keyword, counts, a float's range.
    (
        r#"<asset><material name="m" texuniform="yes"/></asset>"#,
        "'texuniform'",
    ),
    (
        r#"<asset><material name="m" rgba="1 0 0"/></asset>"#,
        "'rgba'",
    ),
    (
        r#"<asset><material name="m" texrepeat="1"/></asset>"#,
        "'texrepeat'",
    ),
    (
        r#"<default><default class="a"><material rgba="1"/></default></default>"#,
        "'rgba'",
    ),
    (
        r#"<default><default class="a"><material rgba="1 2 3"/></default></default>"#,
        "'rgba'",
    ),
    (
        r#"<asset><material name="m" shininess="1e39"/></asset>"#,
        "'shininess'",
    ),
    (
        r#"<asset><material name="m" shininess="1e-40"/></asset>"#,
        "'shininess'",
    ),
    (
        r#"<asset><material name="m" texrepeat="1e39 1"/></asset>"#,
        "'texrepeat'",
    ),
];

/// Each document MuJoCo's compiler refuses: a material with no name, which
/// it checks before `discardvisual` deletes the materials.
const COMPILER_REFUSES: &[&str] = &[
    r#"<asset><material rgba="1 0 0 1"/></asset>"#,
    r#"<asset><material name=""/></asset>"#,
    r#"<asset><material name=""/><material name=""/></asset>"#,
    r#"<compiler discardvisual="true"/><asset><material rgba="1 0 0 1"/></asset>"#,
];

/// Each document MuJoCo loads.
const LOADS: &[&str] = &[
    r#"<asset><material name="m" rgba="1 0 0 1"/></asset>"#,
    r#"<default><default class="a"><material shininess="0.9"/></default></default><asset><material name="m" class="a"/></asset>"#,
    // No value is range-checked.
    r#"<asset><material name="m" rgba="2 -1 0 5" shininess="-3" emission="-1" specular="7" reflectance="-2" metallic="3" roughness="-4" texrepeat="-1 0"/></asset>"#,
    r#"<asset><material name="m" texuniform="true"/></asset>"#,
    // Every role; a role twice, the last kept; an empty texture, which names
    // none; text between layers.
    r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m"><layer texture="t" role="rgb"/><layer texture="t" role="occlusion"/><layer texture="t" role="roughness"/><layer texture="t" role="metallic"/><layer texture="t" role="normal"/><layer texture="t" role="opacity"/><layer texture="t" role="emissive"/><layer texture="t" role="rgba"/><layer texture="t" role="orm"/></material></asset>"#,
    r#"<asset><texture name="a" builtin="flat" width="2" height="2"/><material name="m"><layer role="rgb" texture="nope"/><layer role="rgb" texture="a"/></material></asset>"#,
    r#"<asset><material name="m"><layer texture="" role="normal"/></material></asset>"#,
    r#"<asset><material name="m" texture=""/></asset>"#,
    r#"<asset><material name="m"> <layer role="rgb" texture=""/> </material></asset>"#,
    // A class's texture and an instance's layer, or the reverse, combine:
    // the layer check reads one element.
    r#"<default><material texture="a"/></default><asset><texture name="a" builtin="flat" width="2" height="2"/><texture name="b" builtin="flat" width="2" height="2"/><material name="m"><layer role="normal" texture="b"/></material></asset>"#,
    r#"<default><material><layer role="normal" texture="a"/></material></default><asset><texture name="a" builtin="flat" width="2" height="2"/><material name="m" texture="a"/></asset>"#,
    // A material may share a texture's name.
    r#"<asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="t" texture="t"/></asset>"#,
];

/// A free body, so each document is a model with a degree of freedom.
const BODY: &str =
    r#"<worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody>"#;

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
fn a_material_with_no_name_is_refused() {
    for &inner in COMPILER_REFUSES {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains("empty name in material"), "{inner}: {error}");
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
        // The layer's missing texture, read after its role is looked up.
        (
            r#"<asset><material name="m"><layer role="albedo"/></material></asset>"#,
            "'texture'",
        ),
        // A layer before the values.
        (
            r#"<asset><material name="m" rgba="1 1"><layer role="albedo" texture="t"/></material></asset>"#,
            ROLE,
        ),
        (
            r#"<asset><material name="m" texture="t" texuniform="yes"><layer role="rgb" texture="t"/></material></asset>"#,
            TEXTURE_AND_LAYER,
        ),
        // A repeated name, which MuJoCo's reader refuses, before a material
        // with no name, which its compiler refuses.
        (
            r#"<asset><material/><material name="x"/><material name="x"/></asset>"#,
            "repeated name 'x' in material",
        ),
    ] {
        let doc = format!("{inner}{BODY}");
        let error = outcome(&doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

/// A rangefinder on a free body at the origin looking up (+Z) at a box
/// geom 1.9 to 2.1 above it written with `geom_attrs` (a mesh geom where
/// `mesh` is given), with a second box 3.9 to 4.1 above it; `assets` and
/// `compiler` written before, as measured on MuJoCo 3.5.0 (2026-12-02).
fn rangefinder_doc(geom_attrs: &str, assets: &str, compiler: &str, default: &str) -> String {
    format!(
        "<mujoco>{compiler}<default>{default}</default><asset>{assets}</asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 2\" {geom_attrs}/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>"
    )
}

#[test]
fn a_rangefinder_reads_a_geoms_materials_alpha_as_mujoco_does() {
    // MuJoCo 3.5.0's `ray_eliminate` (`engine_ray.c:76-83`): a geom with a
    // material is skipped where the material's alpha is 0, whatever its
    // own; one with none, where its own is. Measured (2026-12-02): the ray
    // stops at the near box (1.8) or passes to the far one (3.8).
    let mesh = r#"<mesh name="me" vertex="-1 -1 -0.1  1 -1 -0.1  1 1 -0.1  -1 1 -0.1  -1 -1 0.1  1 -1 0.1  1 1 0.1  -1 1 0.1" material="clear"/>"#;
    let clear = r#"<material name="clear" rgba="1 1 1 0"/>"#;
    let mesh_doc = |geom_attrs: &str, assets: &str| {
        format!(
            "<mujoco><asset>{assets}</asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"mesh\" mesh=\"me\" pos=\"0 0 2\" {geom_attrs}/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>"
        )
    };
    for (doc, mujoco) in [
        (rangefinder_doc("", "", "", ""), 1.8),
        (rangefinder_doc(r#"rgba="1 1 1 0""#, "", "", ""), 3.8),
        (rangefinder_doc(r#"material="clear""#, clear, "", ""), 3.8),
        (
            rangefinder_doc(
                r#"rgba="1 1 1 0" material="solid""#,
                r#"<material name="solid" rgba="1 1 1 1"/>"#,
                "",
                "",
            ),
            1.8,
        ),
        (
            rangefinder_doc(
                r#"rgba="1 1 1 0" material="m""#,
                r#"<material name="m"/>"#,
                "",
                "",
            ),
            1.8,
        ),
        (
            rangefinder_doc(
                r#"material="m""#,
                r#"<material name="m" class="c"/>"#,
                "",
                r#"<default class="c"><material rgba="0 0 0 0"/></default>"#,
            ),
            3.8,
        ),
        (
            rangefinder_doc(
                r#"material="clear""#,
                clear,
                r#"<compiler discardvisual="true"/>"#,
                "",
            ),
            1.8,
        ),
        (
            rangefinder_doc(
                r#"material="m""#,
                r#"<material name="m" rgba="1 1 1 1e-30"/>"#,
                "",
                "",
            ),
            1.8,
        ),
        (mesh_doc("", &format!("{clear}{mesh}")), 3.8),
        (
            mesh_doc(
                r#"material="solid""#,
                &format!(r#"{clear}<material name="solid"/>{mesh}"#),
            ),
            1.8,
        ),
    ] {
        let model = load_model(&doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        let mut data = model.make_data();
        data.forward(&model).unwrap();
        let range = data.sensordata[0];
        assert!(
            (range - mujoco).abs() < 1e-6,
            "{doc}: {range}, MuJoCo {mujoco}"
        );
    }
    // A geom `fusestatic` moves to the world body keeps its material
    // (measured: the ray passes the fused transparent box to the next, 2.8).
    let doc = "<mujoco><compiler fusestatic=\"true\"/><asset><material name=\"clear\" rgba=\"1 1 1 0\"/></asset><worldbody>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<body name=\"holder\" pos=\"0 0 2\"><geom name=\"target\" type=\"box\" size=\"1 1 0.1\" material=\"clear\"/></body>\n<geom name=\"near\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 3\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>";
    let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
    let mut data = model.make_data();
    data.forward(&model).unwrap();
    let range = data.sensordata[0];
    assert!((range - 2.8).abs() < 1e-6, "{doc}: {range}, MuJoCo 2.8");
    // A class's material over its parent's, or a class with none taking its
    // parent's (three levels, the main class), and a geom's empty material,
    // its own or its class's, taking its mesh's: each a transparent material
    // the ray passes (review round 1's RB documents, measured: 3.8).
    for doc in [
        "<mujoco><default><default class=\"p\"><material rgba=\"1 1 1 0\"/><default class=\"c\"><material emission=\"1\"/></default></default></default><asset><material name=\"m\" class=\"c\"/></asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 2\" material=\"m\"/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>",
        "<mujoco><default><default class=\"p\"><material rgba=\"1 1 1 0\"/><default class=\"c\"><geom size=\"1\"/></default></default></default><asset><material name=\"m\" class=\"c\"/></asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 2\" material=\"m\"/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>",
        "<mujoco><default><default class=\"p\"><material rgba=\"1 1 1 0\"/><default class=\"c\"><material emission=\"1\"/><default class=\"g\"><joint damping=\"1\"/></default></default></default></default><asset><material name=\"m\" class=\"g\"/></asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 2\" material=\"m\"/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>",
        "<mujoco><default><material rgba=\"1 1 1 0\"/><default class=\"c\"><geom size=\"1\"/></default></default><asset><material name=\"m\" class=\"c\"/></asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 2\" material=\"m\"/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>",
        "<mujoco><default></default><asset><material name=\"clear\" rgba=\"1 1 1 0\"/><mesh name=\"me\" vertex=\"-1 -1 -0.1  1 -1 -0.1  1 1 -0.1  -1 1 -0.1  -1 -1 0.1  1 -1 0.1  1 1 0.1  -1 1 0.1\" material=\"clear\"/></asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"mesh\" mesh=\"me\" pos=\"0 0 2\" material=\"\"/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>",
        "<mujoco><default><default class=\"c\"><geom material=\"\"/></default></default><asset><material name=\"clear\" rgba=\"1 1 1 0\"/><material name=\"solid\" rgba=\"1 1 1 1\"/><mesh name=\"me\" vertex=\"-1 -1 -0.1  1 -1 -0.1  1 1 -0.1  -1 1 -0.1  -1 -1 0.1  1 -1 0.1  1 1 0.1  -1 1 0.1\" material=\"clear\"/></asset><worldbody>\n<body name=\"s\" pos=\"0 0 0\"><freejoint/><geom size=\"0.05\" contype=\"0\" conaffinity=\"0\"/><site name=\"r\" pos=\"0 0 0.1\"/></body>\n<geom name=\"target\" type=\"mesh\" mesh=\"me\" pos=\"0 0 2\" class=\"c\"/>\n<geom name=\"far\" type=\"box\" size=\"1 1 0.1\" pos=\"0 0 4\"/>\n</worldbody><sensor><rangefinder site=\"r\"/></sensor></mujoco>",
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        let mut data = model.make_data();
        data.forward(&model).unwrap();
        let range = data.sensordata[0];
        assert!((range - 3.8).abs() < 1e-6, "{doc}: {range}, MuJoCo 3.8");
    }
}
