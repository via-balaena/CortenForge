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

/// Each document MuJoCo's compiler refuses, with words of this crate's refusal.
const COMPILER_REFUSES: &[(&str, &str)] = &[
    // The camera's user data, then its orientation, then its target,
    // then fovy, then its intrinsics: MuJoCo's order.
    (
        r#"<size nuser_cam="1"/><worldbody><camera user="1 2"/></worldbody>"#,
        "nuser_cam",
    ),
    (
        r#"<size nuser_cam="0"/><worldbody><camera user="1"/></worldbody>"#,
        "nuser_cam",
    ),
    (
        r#"<size nuser_cam="1"/><default><camera user="1"/></default><worldbody><camera user="1 2"/></worldbody>"#,
        "nuser_cam",
    ),
    (
        r#"<size nuser_cam="1"/><worldbody><camera zaxis="0 0 0" user="1 2"/></worldbody>"#,
        "nuser_cam",
    ),
    (
        r#"<worldbody><camera zaxis="0 0 0"/></worldbody>"#,
        "zaxis too small",
    ),
    (
        r#"<worldbody><camera zaxis="0 0 5e-8"/></worldbody>"#,
        "zaxis too small",
    ),
    (
        r#"<worldbody><camera axisangle="0 0 0 1"/></worldbody>"#,
        "axisangle too small",
    ),
    (
        r#"<worldbody><camera xyaxes="1 0 0 2 0 0"/></worldbody>"#,
        "yaxis too small",
    ),
    (
        r#"<worldbody><camera xyaxes="0 0 0 0 1 0"/></worldbody>"#,
        "xaxis too small",
    ),
    (
        r#"<worldbody><camera xyaxes="1 0 0 0 0 0"/></worldbody>"#,
        "yaxis too small",
    ),
    (
        r#"<default><default class="a"><camera zaxis="0 0 0"/></default></default><worldbody><camera class="a"/></worldbody>"#,
        "zaxis too small",
    ),
    (
        r#"<worldbody><camera target="nope"/></worldbody>"#,
        "unknown target body in camera",
    ),
    (
        r#"<worldbody><camera mode="fixed" target="nope"/></worldbody>"#,
        "unknown target body in camera",
    ),
    (
        r#"<worldbody><body name="b" pos="0 0 1"><geom size=".1"/></body><camera mode="targetbody" target="B"/></worldbody>"#,
        "unknown target body in camera",
    ),
    (
        r#"<worldbody><geom name="g" size=".1"/><camera mode="targetbody" target="g"/></worldbody>"#,
        "unknown target body in camera",
    ),
    (
        r#"<worldbody><frame><camera target="nope"/></frame></worldbody>"#,
        "unknown target body in camera",
    ),
    (
        r#"<worldbody><camera target="nope" fovy="180"/></worldbody>"#,
        "unknown target body in camera",
    ),
    (
        r#"<worldbody><camera target="nope" focal="1 1"/></worldbody>"#,
        "unknown target body in camera",
    ),
    (
        r#"<worldbody><camera name="c" fovy="180"/></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<worldbody><camera fovy="1e10"/></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<worldbody><frame><camera fovy="180"/></frame></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<default><default class="a"><camera fovy="180"/></default></default><worldbody><camera class="a"/></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<worldbody><camera focal="1 1"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera focalpixel="1 1"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera principal="1 0"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera principalpixel="0 1"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera sensorsize="0 1" focal="1 1" resolution="10 10"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera sensorsize="1 1" resolution="0 10"/></worldbody>"#,
        "sensorsize requires positive resolution",
    ),
    (
        r#"<worldbody><camera sensorsize="1 1" resolution="-1 10"/></worldbody>"#,
        "sensorsize requires positive resolution",
    ),
    (
        r#"<worldbody><camera sensorsize="1 1" resolution="10 0"/></worldbody>"#,
        "sensorsize requires positive resolution",
    ),
    // The light's direction, then its target.
    (
        r#"<worldbody><light dir="0 0 0"/></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<worldbody><light dir="1e-20 0 0"/></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<worldbody><light dir="1e-10 0 0"/></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<worldbody><light dir="1e-7 0 0"/></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<worldbody><light dir="9e-8 0 0"/></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<worldbody><frame><light dir="0 0 0"/></frame></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<default><default class="a"><light dir="0 0 0"/></default></default><worldbody><light class="a"/></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<worldbody><light target="nope"/></worldbody>"#,
        "unknown target body in light",
    ),
];

#[test]
fn what_mujocos_compiler_refuses_is_refused() {
    for &(inner, words) in COMPILER_REFUSES {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

#[test]
fn what_mujocos_compiler_takes_loads() {
    for inner in [
        r#"<worldbody><camera fovy="179.99"/></worldbody>"#,
        r#"<worldbody><camera fovy="-10"/></worldbody>"#,
        r#"<worldbody><camera fovy="0"/></worldbody>"#,
        r#"<worldbody><camera zaxis="0 0 2e-7"/></worldbody>"#,
        r#"<worldbody><light dir="2e-7 0 0"/></worldbody>"#,
        r#"<worldbody><light dir="1.1e-7 0 0"/></worldbody>"#,
        r#"<worldbody><camera sensorsize="1 1"/></worldbody>"#,
        r#"<worldbody><camera sensorsize="1 1" resolution="100 100" focal="1 1"/></worldbody>"#,
        r#"<worldbody><camera sensorsize="-1 1"/></worldbody>"#,
        r#"<worldbody><camera sensorsize="1 1" resolution="10 10" focal="0 0"/></worldbody>"#,
        r#"<worldbody><camera resolution="-5 -5"/></worldbody>"#,
        r#"<size nuser_cam="3"/><worldbody><camera user="1"/></worldbody>"#,
        r#"<worldbody><camera user="1 2 3"/><camera/></worldbody>"#,
        // A class's user data does not reach its camera.
        r#"<size nuser_cam="1"/><default><camera user="1 2 3"/></default><worldbody><camera/></worldbody>"#,
        r#"<size nuser_cam="1"/><default><default class="a"><camera user="1 2 3"/></default></default>"#,
        // A class's values are checked only on a camera or light it makes.
        r#"<default><default class="a"><camera zaxis="0 0 0"/></default></default>"#,
        r#"<default><default class="a"><camera fovy="180"/></default></default>"#,
        r#"<default><default class="a"><light dir="0 0 0"/></default></default>"#,
    ] {
        assert_eq!(outcome(inner), None, "{inner}");
    }
}

#[test]
fn a_bodys_cameras_and_lights_are_checked_in_the_order_written() {
    // MuJoCo adds each camera and light to its body's list where the
    // document writes it, a frame's among them, and checks the cameras in
    // that order, then the lights (`xml_native_reader.cc:3595-3608`,
    // `user_objects.cc:2555`, `:2558`; review RA-3's and RW-2's documents).
    for (inner, words) in [
        (
            r#"<worldbody><body name="b"><frame><camera fovy="200"/></frame><camera zaxis="0 0 0"/></body></worldbody>"#,
            "fovy too large",
        ),
        (
            r#"<worldbody><frame><light dir="0 0 0"/></frame><light target="nope"/></worldbody>"#,
            "zero direction in light",
        ),
        (
            r#"<worldbody><frame><camera fovy="200"/></frame><camera target="nope"/></worldbody>"#,
            "fovy too large",
        ),
        (
            r#"<worldbody><body name="b"><frame><frame><camera fovy="200"/></frame><camera zaxis="0 0 0"/></frame></body></worldbody>"#,
            "fovy too large",
        ),
        (
            r#"<worldbody><body name="b"><frame><camera fovy="200"/></frame><frame><camera zaxis="0 0 0"/></frame></body></worldbody>"#,
            "fovy too large",
        ),
        // A body's own camera written before its frame's: the own one.
        (
            r#"<worldbody><body name="b"><camera zaxis="0 0 0"/><frame><camera fovy="200"/></frame></body></worldbody>"#,
            "zaxis too small",
        ),
        (
            r#"<worldbody><camera zaxis="0 0 0"/><frame><camera fovy="200"/></frame></worldbody>"#,
            "zaxis too small",
        ),
        // The cameras before the lights, whatever the order written.
        (
            r#"<worldbody><body name="b"><light dir="0 0 0"/><camera fovy="200"/></body></worldbody>"#,
            "fovy too large",
        ),
        // The bodies in the tree's preorder.
        (
            r#"<worldbody><body name="a"><body name="a2"><camera fovy="200"/></body></body><body name="b"><camera zaxis="0 0 0"/></body></worldbody>"#,
            "fovy too large",
        ),
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

/// A class's camera and light values, reaching what MuJoCo 3.5.0's compiler
/// checks, in each way a class reaches one (review RA-6's documents, each
/// measured on MuJoCo 3.5.0), with words of this crate's refusal.
const CLASS_REFUSES: &[(&str, &str)] = &[
    // A class's resolution, focal length and principal point.
    (
        r#"<default><camera resolution="0 0"/></default><worldbody><camera sensorsize="1 1"/></worldbody>"#,
        "sensorsize requires positive resolution",
    ),
    (
        r#"<default><camera focal="1 0"/></default><worldbody><camera principal="0 0"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<default><default class="a"><camera resolution="0 1"/></default></default><worldbody><camera class="a" sensorsize="1 1"/></worldbody>"#,
        "sensorsize requires positive resolution",
    ),
    // A parent class's camera and light under a child class's.
    (
        r#"<default><camera fovy="200"/><default class="a"><camera sensorsize="1 1"/></default></default><worldbody><camera class="a"/></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<default><light dir="0 0 0"/><default class="a"><light diffuse="1 1 1"/></default></default><worldbody><light class="a"/></worldbody>"#,
        "zero direction in light",
    ),
    // A childclass, a frame's over a body's, a body's through a child body.
    (
        r#"<default><default class="a"><camera fovy="200"/><light dir="0 0 0"/></default><default class="b"><camera fovy="30"/><light dir="0 0 1"/></default></default><worldbody><body childclass="b"><frame childclass="a"><camera/></frame></body></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<default><default class="a"><camera fovy="200"/><light dir="0 0 0"/></default><default class="b"><camera fovy="30"/><light dir="0 0 1"/></default></default><worldbody><frame childclass="a"><body name="bb"><camera/></body></frame></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<default><default class="a"><camera fovy="200"/><light dir="0 0 0"/></default><default class="b"><camera fovy="30"/><light dir="0 0 1"/></default></default><worldbody><body childclass="a"><body name="inner"><camera/></body></body></worldbody>"#,
        "fovy too large",
    ),
    (
        r#"<default><default class="a"><camera fovy="200"/><light dir="0 0 0"/></default><default class="b"><camera fovy="30"/><light dir="0 0 1"/></default></default><worldbody><body childclass="a"><body name="inner"><light/></body></body></worldbody>"#,
        "zero direction in light",
    ),
    (
        r#"<default><default class="a"><camera fovy="200"/></default></default><worldbody><frame childclass="a"><camera/></frame></worldbody>"#,
        "fovy too large",
    ),
    // Each of a class's intrinsics, and its sensorsize (the fix-diff pass's
    // documents).
    (
        r#"<default><camera principal="1 0"/></default><worldbody><camera/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<default><camera principalpixel="1 0"/></default><worldbody><camera/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<default><camera focalpixel="1 0"/></default><worldbody><camera/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<default><camera sensorsize="1 1"/></default><worldbody><camera resolution="0 1"/></worldbody>"#,
        "sensorsize requires positive resolution",
    ),
    // A camera's own alternative replaces its class's whole.
    (
        r#"<default><camera euler="0 0 0"/></default><worldbody><camera zaxis="0 0 0"/></worldbody>"#,
        "zaxis too small",
    ),
    // An intrinsic of either sign counts, and a sensorsize needs both.
    (
        r#"<worldbody><camera focal="-1 0"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera focalpixel="0 -1"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera principalpixel="-2 0"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
    (
        r#"<worldbody><camera sensorsize="1 0" focal="1 1"/></worldbody>"#,
        "focal/principal require sensorsize",
    ),
];

#[test]
fn a_classs_values_reach_the_checks_as_mujocos() {
    for &(inner, words) in CLASS_REFUSES {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
    for inner in [
        r#"<default><camera focal="1 1"/></default><worldbody><camera sensorsize="1 1"/></worldbody>"#,
        // An empty target is none, for a light as for a camera.
        r#"<worldbody><light target=""/></worldbody>"#,
    ] {
        assert_eq!(outcome(inner), None, "{inner}");
    }
}

#[test]
fn each_float_is_read_as_a_float() {
    // MuJoCo reads these as `float`s (`mjsCamera`, `mjsLight`): one past a
    // float's range is refused (measured on each), where a camera's `fovy`
    // and a light's `pos`, doubles, take it.
    for (inner, name) in [
        (
            r#"<worldbody><light bulbradius="1e39"/></worldbody>"#,
            "bulbradius",
        ),
        (
            r#"<worldbody><light intensity="1e39"/></worldbody>"#,
            "intensity",
        ),
        (r#"<worldbody><light range="1e39"/></worldbody>"#, "range"),
        (
            r#"<worldbody><light attenuation="1e39 0 0"/></worldbody>"#,
            "attenuation",
        ),
        (r#"<worldbody><light cutoff="1e39"/></worldbody>"#, "cutoff"),
        (
            r#"<worldbody><light exponent="1e-40"/></worldbody>"#,
            "exponent",
        ),
        (
            r#"<worldbody><light ambient="1e39 0 0"/></worldbody>"#,
            "ambient",
        ),
        (
            r#"<worldbody><light specular="1e39 0 0"/></worldbody>"#,
            "specular",
        ),
        (
            r#"<worldbody><camera sensorsize="1e39 1"/></worldbody>"#,
            "sensorsize",
        ),
        (
            r#"<worldbody><camera focal="1e39 1" sensorsize="1 1"/></worldbody>"#,
            "focal",
        ),
        (
            r#"<worldbody><camera focalpixel="1e-40 1" sensorsize="1 1"/></worldbody>"#,
            "focalpixel",
        ),
        (
            r#"<worldbody><camera principal="1e-40 0" sensorsize="1 1"/></worldbody>"#,
            "principal",
        ),
        (
            r#"<worldbody><camera principalpixel="1e39 0" sensorsize="1 1"/></worldbody>"#,
            "principalpixel",
        ),
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(&format!("'{name}'")), "{inner}: {error}");
    }
    for inner in [
        r#"<worldbody><light pos="1e39 0 0"/></worldbody>"#,
        r#"<worldbody><camera fovy="1e-39"/></worldbody>"#,
    ] {
        assert_eq!(outcome(inner), None, "{inner}");
    }
}

#[test]
fn a_frame_sensor_of_a_camera_is_refused() {
    // MuJoCo 3.5.0 reads the camera's pose (measured: framepos [1, 2, 3] of
    // the camera beside a body of its name; [3, 3, 3] of a site in the
    // camera's frame). This crate keeps no camera: it refuses the sensor,
    // where it read the body of the camera's name, or dropped the frame
    // (review RW-4).
    for inner in [
        r#"<worldbody><camera name="c" pos="1 2 3"/><body name="c" pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="camera" objname="c"/></sensor>"#,
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s" pos="4 5 6"/><body pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/></sensor>"#,
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains("D-FRAME-SENSOR-CAMERA"), "{inner}: {error}");
    }
}

/// A rangefinder on a camera, which MuJoCo 3.5.0 makes a depth image of the
/// camera's pixels (`engine_sensor.c:483-549`), is refused: this crate keeps
/// no camera (registry D-RANGEFINDER-CAMERA; ledger L476, L496). A camera
/// the model does not hold is MuJoCo's fault, in its words, and another
/// fault comes first (each measured on MuJoCo 3.5.0, 2026-12-03).
#[test]
fn a_rangefinder_on_a_camera_is_refused() {
    for inner in [
        r#"<worldbody><camera name="c"/></worldbody><sensor><rangefinder camera="c"/></sensor>"#,
        r#"<worldbody><frame><camera name="c"/></frame></worldbody><sensor><rangefinder camera="c"/></sensor>"#,
        r#"<worldbody><body><freejoint/><geom size=".1"/><camera name="c"/></body></worldbody><sensor><rangefinder camera="c"/></sensor>"#,
        r#"<worldbody><camera name="c" resolution="4 3"/></worldbody><sensor><rangefinder camera="c"/></sensor>"#,
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains("D-RANGEFINDER-CAMERA"), "{inner}: {error}");
    }
    for (inner, words) in [
        (
            r#"<worldbody><camera name="c"/></worldbody><sensor><rangefinder camera="nope"/></sensor>"#,
            "unrecognized name 'nope' of sensorized object",
        ),
        (
            r#"<worldbody><camera name="c"/><site name="s"/></worldbody><sensor><rangefinder camera="c" site="s"/></sensor>"#,
            "rangefinder requires exactly one of 'site' or 'camera'",
        ),
        (
            r#"<worldbody><camera name="c"/><geom size="-1"/></worldbody><sensor><rangefinder camera="c"/></sensor>"#,
            "size",
        ),
        (
            r#"<worldbody><camera name="c"/><body><freejoint/><geom size=".1"/></body></worldbody><sensor><rangefinder camera="c"/></sensor><keyframe><key qpos="0 0 0 1 0 0 0 0"/></keyframe>"#,
            "qpos",
        ),
    ] {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(error.contains(words), "{inner}: {error}");
    }
}

/// A frame sensor of a camera beside another fault: MuJoCo's fault named, as
/// MuJoCo names it — a camera the model does not hold in its words, any other
/// fault before this crate's refusal, which comes after the keyframes (the
/// fix-diff pass's documents, each measured on MuJoCo 3.5.0).
const CAMERA_SENSOR_AND_ANOTHER: &[(&str, &str)] = &[
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s" pos="4 5 6"/><body name="b" pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="camera" objname="nope"/></sensor>"#,
        "unrecognized name 'nope' of sensorized object",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s" pos="4 5 6"/><body name="b" pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="nope"/></sensor>"#,
        "unrecognized name 'nope' of object",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s" pos="4 5 6"/><body name="b" pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/><framepos objtype="site" objname="s" noise="-1"/></sensor>"#,
        "noise",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s"/><body name="c" pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="camera" objname="c"/><framepos objtype="site" objname="s" noise="-1"/></sensor>"#,
        "noise",
    ),
    (
        r#"<size nuserdata="-1"/><worldbody><camera name="c" pos="1 2 3"/><site name="s" pos="4 5 6"/><body name="b" pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/></sensor>"#,
        "could not create mjData",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s" pos="4 5 6"/><body name="b" pos="0 0 1"><freejoint/><geom size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/></sensor><keyframe><key qpos="1 2 3 4 5 6 7 8"/></keyframe>"#,
        "qpos",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" limited="true" range="0 1"/><geom name="g" size=".1"/></body></worldbody><actuator><motor joint="j" ctrllimited="true" ctrlrange="1 0"/></actuator><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/></sensor>"#,
        "ctrlrange",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" limited="true" range="0 1"/><geom name="g" size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/><framequat objtype="site" objname="s" cutoff="1"/></sensor>"#,
        "cutoff",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" limited="true" range="0 1"/><geom name="g" size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/><tendonlimitfrc tendon="nope"/></sensor>"#,
        "nope",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" limited="true" range="0 1"/><geom name="g" size=".1"/></body></worldbody><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/></sensor><keyframe><key qpos="0 0"/></keyframe>"#,
        "qpos",
    ),
    (
        r#"<worldbody><camera name="c" pos="1 2 3"/><site name="s"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" limited="true" range="0 1"/><geom name="g" size=".1"/></body></worldbody><tendon><fixed name="t" limited="true" range="1 0"><joint joint="j" coef="1"/></fixed></tendon><sensor><framepos objtype="site" objname="s" reftype="camera" refname="c"/></sensor>"#,
        "invalid limits in tendon",
    ),
];

#[test]
fn of_a_camera_sensor_and_another_fault_mujocos_is_named() {
    for &(inner, words) in CAMERA_SENSOR_AND_ANOTHER {
        let error = outcome(inner).unwrap_or_else(|| panic!("{inner} loads"));
        assert!(
            error.contains(words) && !error.contains("D-FRAME-SENSOR-CAMERA"),
            "{inner}: {error}"
        );
    }
}
