//! `<camera>` and `<light>`, read as MuJoCo 3.5.0's reader reads them
//! (`OneCamera`, `OneLight`, `xml_native_reader.cc:1949-2058`; book L47's
//! accepted-with-no-effect kinds, ledgers L311, L341, L376, L493): this crate
//! makes no camera or light (registries `D-CAMERA`, `D-LIGHT`), and refuses a
//! document where MuJoCo's reader refuses it, in a body, a frame, the world
//! body and a class. Each document below was measured on MuJoCo 3.5.0
//! (2026-12-01, the start catalog's `cam_*`, `lig_*` and `gen_*` documents):
//! it loads there, but where a test says MuJoCo refuses it. A hexadecimal
//! float and a `NaN` or an infinity, which MuJoCo reads, are refused here as
//! everywhere (`D-HEX-FLOAT`, `D-NONFINITE`).

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// `inner` in a `<mujoco>`; `None` where it loads, else the refusal's words.
fn outcome(inner: &str) -> Option<String> {
    load_model(&format!("<mujoco>{inner}</mujoco>"))
        .err()
        .map(|e| e.to_string())
}

/// Each document MuJoCo's reader refuses, with words of this crate's refusal.
const READER_REFUSES: &[(&str, &str)] = &[
    // Counts and numbers.
    (r#"<worldbody><camera pos="1 2"/></worldbody>"#, "'pos'"),
    (r#"<worldbody><camera fovy="45 46"/></worldbody>"#, "'fovy'"),
    (r#"<worldbody><camera fovy="abc"/></worldbody>"#, "'fovy'"),
    (r#"<worldbody><camera fovy="45abc"/></worldbody>"#, "'fovy'"),
    (r#"<worldbody><camera pos="1,2,3"/></worldbody>"#, "'pos'"),
    (r#"<worldbody><camera fovy="1e400"/></worldbody>"#, "'fovy'"),
    (
        r#"<worldbody><camera fovy="1e-400"/></worldbody>"#,
        "'fovy'",
    ),
    (
        r#"<worldbody><camera fovy="1e-310"/></worldbody>"#,
        "'fovy'",
    ),
    (r#"<worldbody><camera fovy="1.5d"/></worldbody>"#, "'fovy'"),
    (r#"<worldbody><camera fovy="1_0"/></worldbody>"#, "'fovy'"),
    (
        r#"<worldbody><camera resolution="1.5 2"/></worldbody>"#,
        "'resolution'",
    ),
    (
        r#"<worldbody><camera resolution="0x10 2"/></worldbody>"#,
        "'resolution'",
    ),
    (
        r#"<worldbody><camera resolution="99999999999 2"/></worldbody>"#,
        "'resolution'",
    ),
    (
        r#"<worldbody><camera resolution="1e2 2"/></worldbody>"#,
        "'resolution'",
    ),
    (
        r#"<worldbody><camera resolution="nan 2"/></worldbody>"#,
        "'resolution'",
    ),
    (
        r#"<worldbody><camera resolution="10"/></worldbody>"#,
        "'resolution'",
    ),
    (r#"<worldbody><camera user="1 x"/></worldbody>"#, "'user'"),
    (r#"<worldbody><light dir="0 -1"/></worldbody>"#, "'dir'"),
    (
        r#"<worldbody><light attenuation="1 0"/></worldbody>"#,
        "'attenuation'",
    ),
    (
        r#"<worldbody><light diffuse="1 1 1 1"/></worldbody>"#,
        "'diffuse'",
    ),
    // A light's colours, a camera's sensor values: each a `float`.
    (
        r#"<worldbody><light diffuse="1e39 0 0"/></worldbody>"#,
        "'diffuse'",
    ),
    (
        r#"<worldbody><camera sensorsize="1e-46 1" resolution="1 1"/></worldbody>"#,
        "'sensorsize'",
    ),
    // Keywords, whole and case-sensitive.
    (r#"<worldbody><camera mode="foo"/></worldbody>"#, "'mode'"),
    (r#"<worldbody><camera mode="Fixed"/></worldbody>"#, "'mode'"),
    (
        r#"<worldbody><camera mode=" fixed"/></worldbody>"#,
        "'mode'",
    ),
    (
        r#"<worldbody><camera mode="fixed "/></worldbody>"#,
        "'mode'",
    ),
    (r#"<worldbody><camera mode=""/></worldbody>"#, "'mode'"),
    (
        r#"<worldbody><camera mode="tracking"/></worldbody>"#,
        "'mode'",
    ),
    (
        r#"<worldbody><camera projection="ortho"/></worldbody>"#,
        "'projection'",
    ),
    (
        r#"<worldbody><light castshadow="1"/></worldbody>"#,
        "'castshadow'",
    ),
    (
        r#"<worldbody><light castshadow="True"/></worldbody>"#,
        "'castshadow'",
    ),
    (
        r#"<worldbody><light castshadow="no"/></worldbody>"#,
        "'castshadow'",
    ),
    (r#"<worldbody><light active="0"/></worldbody>"#, "'active'"),
    (r#"<worldbody><light type="area"/></worldbody>"#, "'type'"),
    (r#"<worldbody><light type="Spot"/></worldbody>"#, "'type'"),
    (
        r#"<worldbody><light directional="yes"/></worldbody>"#,
        "'directional'",
    ),
    (r#"<worldbody><light mode="orbit"/></worldbody>"#, "'mode'"),
    // `output`'s keywords, apart by spaces.
    (
        r#"<worldbody><camera output="rgb rgb"/></worldbody>"#,
        "duplicate keyword",
    ),
    (
        r#"<worldbody><camera output="rgb foo"/></worldbody>"#,
        "'output'",
    ),
    // Orientations (ledger L311).
    (
        r#"<worldbody><camera quat="0 0 0 0"/></worldbody>"#,
        "zero quaternion is not allowed",
    ),
    (
        r#"<worldbody><camera quat="-0 0 0 0"/></worldbody>"#,
        "zero quaternion is not allowed",
    ),
    (r#"<worldbody><camera quat="1 0 0"/></worldbody>"#, "'quat'"),
    (
        r#"<worldbody><camera quat="" euler="0 0 0"/></worldbody>"#,
        "euler",
    ),
    (
        r#"<worldbody><camera axisangle="0 0 1 0" euler="0 0 0"/></worldbody>"#,
        "euler",
    ),
    (
        r#"<worldbody><camera quat="1 0 0 0" xyaxes="1 0 0 0 1 0"/></worldbody>"#,
        "xyaxes",
    ),
    (
        r#"<worldbody><camera axisangle="0 0 1"/></worldbody>"#,
        "'axisangle'",
    ),
    // Two attributes MuJoCo's reader takes only alone.
    (
        r#"<worldbody><camera fovy="45" sensorsize="1 1" resolution="10 10"/></worldbody>"#,
        "either 'fovy' or 'sensorsize' attribute can be specified, not both",
    ),
    (
        r#"<worldbody><light directional="true" type="spot"/></worldbody>"#,
        "type and directional cannot both be defined",
    ),
    (
        r#"<worldbody><light directional="false" type="point"/></worldbody>"#,
        "type and directional cannot both be defined",
    ),
    // A class's camera and light are read when the class is, used or not.
    (
        r#"<default><camera fovy="60" sensorsize="1 1"/></default>"#,
        "either 'fovy' or 'sensorsize' attribute can be specified, not both",
    ),
    (r#"<default><camera mode="foo"/></default>"#, "'mode'"),
    (
        r#"<default><camera quat="0 0 0 0"/></default>"#,
        "zero quaternion is not allowed",
    ),
    (
        r#"<default><light directional="true" type="point"/></default>"#,
        "type and directional cannot both be defined",
    ),
    // In a frame, whose subtree MuJoCo's schema does not check, its
    // reader still reads them.
    (
        r#"<worldbody><frame><camera quat="0 0 0 0"/></frame></worldbody>"#,
        "zero quaternion is not allowed",
    ),
    (
        r#"<worldbody><frame><camera mode="foo"/></frame></worldbody>"#,
        "'mode'",
    ),
    (
        r#"<worldbody><frame><light type="area"/></frame></worldbody>"#,
        "'type'",
    ),
    (
        r#"<worldbody><frame><camera foo="1" mode="bad"/></frame></worldbody>"#,
        "'mode'",
    ),
    // A class no `<default>` makes (ledger L341).
    (r#"<worldbody><camera class="nope"/></worldbody>"#, "nope"),
    (r#"<worldbody><light class="nope"/></worldbody>"#, "nope"),
    (
        r#"<worldbody><body childclass="nope"><camera/></body></worldbody>"#,
        "nope",
    ),
    // A name another camera, or another light, has (ledger L376).
    (
        r#"<worldbody><camera name="c"/><camera name="c"/></worldbody>"#,
        "repeated name 'c' in camera",
    ),
    (
        r#"<worldbody><camera name="c"/><body name="b"><camera name="c"/></body></worldbody>"#,
        "repeated name 'c' in camera",
    ),
    (
        r#"<worldbody><camera name="c"/><frame><camera name="c"/></frame></worldbody>"#,
        "repeated name 'c' in camera",
    ),
    (
        r#"<worldbody><light name="l"/><light name="l"/></worldbody>"#,
        "repeated name 'l' in light",
    ),
    (
        r#"<worldbody><light name="l"/><frame><light name="l"/></frame></worldbody>"#,
        "repeated name 'l' in light",
    ),
];

#[test]
fn what_mujocos_reader_refuses_is_refused() {
    for &(inner, words) in READER_REFUSES {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

#[test]
fn what_mujoco_loads_loads() {
    for inner in [
        r#"<worldbody><camera fovy=""/></worldbody>"#,
        r#"<worldbody><camera fovy=" "/></worldbody>"#,
        r#"<worldbody><camera fovy=" 30 "/></worldbody>"#,
        r#"<worldbody><camera fovy="+30"/></worldbody>"#,
        r#"<worldbody><camera fovy="3e1"/></worldbody>"#,
        r#"<worldbody><camera fovy=".5"/></worldbody>"#,
        r#"<worldbody><camera fovy="5."/></worldbody>"#,
        "<worldbody><camera pos=\"1&#9;2&#10;3\"/></worldbody>",
        r#"<worldbody><camera resolution="+4 4"/></worldbody>"#,
        r#"<worldbody><camera output=""/></worldbody>"#,
        r#"<worldbody><camera output=" depth rgb "/></worldbody>"#,
        r#"<worldbody><camera output="rgb depth distance normal segmentation"/></worldbody>"#,
        "<worldbody><camera output=\"rgb&#9;depth\"/></worldbody>",
        r#"<worldbody><camera quat=""/></worldbody>"#,
        r#"<worldbody><camera quat="1e-300 0 0 0"/></worldbody>"#,
        r#"<worldbody><camera quat="2 0 0 0"/></worldbody>"#,
        r#"<worldbody><camera name=""/><camera name=""/></worldbody>"#,
        r#"<worldbody><camera name="c"/><camera name="C"/></worldbody>"#,
        r#"<worldbody><camera name="a b"/></worldbody>"#,
        // A camera, a light and a body may share a name.
        r#"<worldbody><camera name="x"/><light name="x"/></worldbody>"#,
        r#"<worldbody><body name="x"><camera name="x"/></body></worldbody>"#,
        // In a frame's subtree MuJoCo's schema checks nothing.
        r#"<worldbody><frame><camera foo="1" fovyy="200"/></frame></worldbody>"#,
        "<worldbody><frame><camera><foo/></camera></frame></worldbody>",
        r#"<worldbody><frame><body name="b"><camera foo="1"/></body></frame></worldbody>"#,
        r#"<worldbody><frame><body name="b"><light foo="1"/></body></frame></worldbody>"#,
        r#"<worldbody><frame><frame><camera foo="1"/></frame></frame></worldbody>"#,
        r#"<worldbody><frame><light foo="1"/></frame></worldbody>"#,
        r#"<worldbody><frame><light quat="0 0 0 0"/></frame></worldbody>"#,
        "<worldbody><camera>hello</camera></worldbody>",
        r#"<worldbody><body name="b" pos="0 0 1"><geom size=".1"/></body><camera mode="fixed" target="b"/><camera mode="track" target="b"/><camera mode="trackcom" target="b"/><camera mode="targetbody" target="b"/><camera mode="targetbodycom" target="b"/></worldbody>"#,
        r#"<worldbody><camera mode="targetbody" target="world"/></worldbody>"#,
        r#"<worldbody><camera mode="targetbody"/></worldbody>"#,
        r#"<worldbody><camera mode="targetbodycom" target=""/></worldbody>"#,
        r#"<worldbody><camera projection="orthographic"/></worldbody>"#,
        r#"<worldbody><camera fovy="" sensorsize="1 1" resolution="10 10"/></worldbody>"#,
        // fovy and sensorsize split between a class and its camera.
        r#"<default><camera fovy="60"/></default><worldbody><camera sensorsize="1 1" resolution="10 10"/></worldbody>"#,
        r#"<default><camera sensorsize="1 1" resolution="10 10"/></default><worldbody><camera fovy="30"/></worldbody>"#,
        r#"<worldbody><camera ipd="-1"/></worldbody>"#,
        r#"<default><default class="a"><camera fovy="30"/></default></default><worldbody><camera class="a"/></worldbody>"#,
        r#"<worldbody><camera class="main"/></worldbody>"#,
        r#"<default><camera output="depth"/></default><worldbody><camera/></worldbody>"#,
        r#"<default><default class="a"><camera fovy="30"/><light diffuse="0.1 0.2 0.3"/></default></default><worldbody><frame childclass="a"><camera/></frame></worldbody>"#,
        r#"<default><default class="a"><camera fovy="30"/><light diffuse="0.1 0.2 0.3"/></default></default><worldbody><body childclass="a"><camera/></body></worldbody>"#,
        r#"<compiler angle="degree"/><worldbody><frame pos="1 0 0" euler="0 0 90"><camera pos="1 0 0"/></frame></worldbody>"#,
        r#"<worldbody><body name="mb" mocap="true"><camera mode="track"/></body></worldbody>"#,
        r#"<worldbody><light type="spot"/><light type="directional"/><light type="point"/><light type="image"/></worldbody>"#,
        r#"<worldbody><light directional="true"/><light directional="false"/></worldbody>"#,
        // directional in the class, type on the light.
        r#"<default><light directional="true"/></default><worldbody><light type="point"/></worldbody>"#,
        r#"<default><light type="image"/></default><worldbody><light/></worldbody>"#,
        r#"<worldbody><light dir="0 0 -5"/></worldbody>"#,
        r#"<worldbody><light texture=""/></worldbody>"#,
        r#"<worldbody><light type="image"/></worldbody>"#,
        r#"<worldbody><body name="b" pos="0 0 1"><geom size=".1"/></body><light mode="targetbody" target="b"/></worldbody>"#,
        r#"<worldbody><light mode="targetbodycom"/></worldbody>"#,
        r#"<worldbody><light intensity="-1" range="-5" cutoff="-10" exponent="-2" bulbradius="-1" diffuse="2 -1 0" attenuation="-1 -1 -1"/></worldbody>"#,
        r#"<compiler angle="degree"/><worldbody><frame euler="0 90 0"><light dir="0 0 -1"/></frame></worldbody>"#,
        r#"<worldbody><body name="b"><geom size=".1"/><camera mode="targetbody" target="b"/></body></worldbody>"#,
    ] {
        assert_eq!(outcome(inner), None, "{inner}");
    }
}
