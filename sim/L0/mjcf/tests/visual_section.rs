//! `<visual>`, read as MuJoCo 3.5.0's reader reads it (`mjXReader::Visual`,
//! `xml_native_reader.cc:3152-3283`; book L47's accepted-with-no-effect
//! kinds, ledger L315, L493): how a model is drawn, which this crate does not
//! draw (registry `D-VISUAL`). Each document below is refused where MuJoCo
//! refuses it and loads where MuJoCo loads it (measured on MuJoCo 3.5.0,
//! 2026-12-01, the start catalog's `vis_*` documents), but a `NaN` or an
//! infinity, which this crate refuses wherever it reads a number
//! (`D-NONFINITE`).

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// The document with `visual`'s children in one `<visual>`; `None` where it
/// loads, else the refusal's words.
fn outcome(visual: &str) -> Option<String> {
    load_model(&format!(
        r#"<mujoco><visual>{visual}</visual><worldbody><body><geom size="0.1"/></body></worldbody></mujoco>"#
    ))
    .err()
    .map(|e| e.to_string())
}

#[test]
fn what_mujoco_loads_loads() {
    for visual in [
        r#"<global cameraid="-1" orthographic="true" fovy="50" ipd="0.1" azimuth="10" elevation="-20" linewidth="2" glow="0.5" offwidth="64" offheight="48" realtime="0.5" ellipsoidinertia="true" bvactive="false"/>"#,
        "",
        "<global/><quality/><headlight/><map/><scale/><rgba/>",
        // No range is checked but realtime's and znear's.
        r#"<global cameraid="5"/>"#,
        r#"<global cameraid="-5"/>"#,
        r#"<global offwidth="-64" offheight="0"/>"#,
        r#"<global fovy="200"/>"#,
        r#"<global fovy="-10"/>"#,
        r#"<quality shadowsize="-1" offsamples="-1" numslices="0" numstacks="-3" numquads="0"/>"#,
        r#"<headlight active="2"/>"#,
        r#"<headlight active="-7"/>"#,
        r#"<map zfar="10"/>"#,
        r#"<map znear="1" zfar="0.5"/>"#,
        r#"<map zfar="-1"/>"#,
        r#"<map alpha="2" stiffness="-1" fogstart="5" fogend="1"/>"#,
        r#"<rgba fog="2 -1 0 9"/>"#,
        r#"<scale forcewidth="-1" framelength="0"/>"#,
    ] {
        assert_eq!(outcome(visual), None, "{visual}");
    }
    // Two sections, each read in turn.
    load_model(r#"<mujoco><visual><map znear="0.5"/></visual><visual><map znear="0.2"/></visual><worldbody/></mujoco>"#).unwrap();
}

#[test]
fn what_mujoco_refuses_is_refused() {
    for (visual, words) in [
        (
            r#"<global realtime="0"/>"#,
            "realtime must be greater than 0",
        ),
        (
            r#"<global realtime="-1"/>"#,
            "realtime must be greater than 0",
        ),
        (r#"<map znear="0"/>"#, "znear must be strictly positive"),
        (r#"<map znear="-0.1"/>"#, "znear must be strictly positive"),
        // znear is checked before zfar is read.
        (
            r#"<map znear="0" zfar="x"/>"#,
            "znear must be strictly positive",
        ),
        // `active` is an integer, not a keyword.
        (r#"<headlight active="true"/>"#, "'active'"),
        (r#"<headlight ambient="0.1 0.1"/>"#, "'ambient'"),
        (r#"<global orthographic="1"/>"#, "'orthographic'"),
        (r#"<global ellipsoidinertia="yes"/>"#, "'ellipsoidinertia'"),
        (r#"<global bvactive="on"/>"#, "'bvactive'"),
        (r#"<global offwidth="64.5"/>"#, "'offwidth'"),
        (r#"<quality shadowsize="1.5"/>"#, "'shadowsize'"),
        (r#"<quality shadowsize=""/>"#, "'shadowsize'"),
        (r#"<rgba fog="1 1 1"/>"#, "'fog'"),
        (r#"<map force="1 2"/>"#, "'force'"),
        (r#"<scale forcewidth="1 2"/>"#, "'forcewidth'"),
        // Each number a float: one past a float's range is refused.
        (r#"<map stiffness="1e39"/>"#, "'stiffness'"),
        (r#"<rgba fog="1e-46 0 0 1"/>"#, "'fog'"),
        (r#"<global fovy="1e39"/>"#, "'fovy'"),
        (r#"<headlight ambient="1e39 0 0"/>"#, "'ambient'"),
        (r#"<scale framewidth="1e-40"/>"#, "'framewidth'"),
        // `active` is an integer: no fraction; so are these.
        (r#"<headlight active="1.5"/>"#, "'active'"),
        (r#"<global cameraid="1.5"/>"#, "'cameraid'"),
        (r#"<global offheight="1.5"/>"#, "'offheight'"),
        (r#"<quality numquads="1.5"/>"#, "'numquads'"),
        // Each count.
        (r#"<rgba bvactive="1 1 1"/>"#, "'bvactive'"),
        (r#"<scale frustum="1 2"/>"#, "'frustum'"),
        (r#"<map actuatortendon="1 2"/>"#, "'actuatortendon'"),
    ] {
        let error = outcome(visual).unwrap_or_else(|| panic!("{visual} loads"));
        assert!(error.contains(words), "{visual}: {error}");
    }
    // Of two <visual> faults, the first written, in two sections or one.
    for doc in [
        r#"<mujoco><visual><map znear="0"/></visual><visual><global realtime="0"/></visual><worldbody/></mujoco>"#,
        r#"<mujoco><visual><map znear="0"/><global realtime="0"/></visual><worldbody/></mujoco>"#,
    ] {
        let error = load_model(doc).unwrap_err().to_string();
        assert!(
            error.contains("znear must be strictly positive"),
            "{doc}: {error}"
        );
    }
    // A later section's znear is checked too.
    let error = load_model(r#"<mujoco><visual><map znear="0.5"/></visual><visual><map znear="0"/></visual><worldbody/></mujoco>"#)
        .unwrap_err()
        .to_string();
    assert!(error.contains("znear must be strictly positive"), "{error}");
}

#[test]
fn a_section_mujoco_reads_before_visual_is_named_first() {
    // MuJoCo reads <compiler>, <option>, <size>, then <visual>, whatever the
    // order written (`xml_native_reader.cc:990-1010`): of a <visual> fault
    // and a later one in a section it reads first, it names the later
    // (review RB-1's documents).
    for (doc, words) in [
        (
            r#"<mujoco><visual><map znear="0"/></visual><size memory="lots"/><worldbody/></mujoco>"#,
            "unsigned integer with an optional suffix",
        ),
        (
            r#"<mujoco><visual><global realtime="0"/></visual><option integrator="bad"/><worldbody/></mujoco>"#,
            "'integrator'",
        ),
        (
            r#"<mujoco><visual><map znear="0"/></visual><compiler angle="bad"/><worldbody/></mujoco>"#,
            "'angle'",
        ),
        (
            r#"<mujoco><visual><map znear="0"/></visual><size nuser_cam="-2"/><worldbody/></mujoco>"#,
            "nuser_cam",
        ),
        // A <visual> fault, then a <size> fault, then a later section's: the
        // <size> fault (review C8's mutant O3).
        (
            r#"<mujoco><visual><map znear="0"/></visual><size nuser_cam="-2"/><default><geom type="bad"/></default><worldbody/></mujoco>"#,
            "nuser_cam",
        ),
        // A later section MuJoCo reads after <visual>: the <visual> fault.
        (
            r#"<mujoco><visual><map znear="0"/></visual><default><geom type="bad"/></default><worldbody/></mujoco>"#,
            "znear must be strictly positive",
        ),
    ] {
        let error = load_model(doc).unwrap_err().to_string();
        assert!(error.contains(words), "{doc}: {error}");
    }
}
