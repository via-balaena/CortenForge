//! `<custom>` tuples, read for the bodies `fusestatic` keeps
//! (`tests/fusestatic.rs`) and the geoms `discardvisual` keeps
//! (`tests/discard_visual.rs`), and refused where MuJoCo 3.5.0's reader
//! refuses one: each tuple's `name` and each element's `objtype` and
//! `objname` required, the name not repeated, the type one MuJoCo knows, the
//! `prm` one number. What an element names is not looked up (registry
//! `D-TUPLE-UNCHECKED`).

use sim_mjcf::load_model;

/// A tuple with no `name` and an element with no `objtype` or `objname` are
/// refused, as MuJoCo 3.5.0 refuses each (measured: "required attribute
/// missing: 'name'", "'objtype'", "'objname'").
#[test]
fn a_tuples_required_attributes_are_required() {
    for (doc, attribute) in [
        (
            r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple><element objtype="body" objname="f"/></tuple></custom></mujoco>"#,
            "name",
        ),
        (
            r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objname="f"/></tuple></custom></mujoco>"#,
            "objtype",
        ),
        (
            r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="body"/></tuple></custom></mujoco>"#,
            "objname",
        ),
    ] {
        let refused = load_model(doc).err();
        assert!(
            refused
                .as_ref()
                .is_some_and(|e| e.to_string().contains(&format!("'{attribute}'"))),
            "{refused:?}: {doc}"
        );
    }
}

/// What MuJoCo 3.5.0's reader refuses of a tuple (measured: "unknown object
/// type", "repeated name 't' in tuple", "bad format in attribute 'prm'",
/// "attribute 'prm' has too much data").
#[test]
fn a_tuples_reader_faults_are_refused() {
    for (doc, words) in [
        (
            r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="nosuchtype" objname="f"/></tuple></custom></mujoco>"#,
            "unknown object type",
        ),
        (
            r#"<mujoco><worldbody><body name="a b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><body name="b" pos="1 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="geom" objname="g"/></tuple><tuple name="t"><element objtype="geom" objname="g"/></tuple></custom></mujoco>"#,
            "repeated name 't' in tuple",
        ),
        (
            r#"<mujoco><worldbody><body name="a b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><body name="b" pos="1 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="geom" objname="g" prm="abc"/></tuple></custom></mujoco>"#,
            "attribute 'prm'",
        ),
        (
            r#"<mujoco><worldbody><body name="a b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><body name="b" pos="1 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="geom" objname="g" prm="1 2"/></tuple></custom></mujoco>"#,
            "attribute 'prm'",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .map(|e| e.to_string())
            .unwrap_or_default();
        assert!(error.contains(words), "{doc}: {error}");
    }
}

/// Each of the 25 object types MuJoCo 3.5.0's `mju_str2Type` knows is taken
/// as an element's, by its exact keyword, and no other: MuJoCo refuses an
/// element of each, naming an object the model lacks, only as it compiles
/// the tuple ("unrecognized object 'nope' in tuple 0"), and `Body` or
/// `frame` as it reads it ("unknown object type"; measured 2026-12-02).
#[test]
fn a_tuples_object_types_are_mujocos() {
    let doc = |objtype: &str| {
        format!(
            r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="{objtype}" objname="nope"/></tuple></custom></mujoco>"#
        )
    };
    let unknown = |objtype: &str| {
        load_model(&doc(objtype))
            .err()
            .is_some_and(|e| e.to_string().contains("unknown object type"))
    };
    for objtype in [
        "body", "xbody", "joint", "dof", "geom", "site", "camera", "light", "flex", "mesh", "skin",
        "hfield", "texture", "material", "pair", "exclude", "equality", "tendon", "actuator",
        "sensor", "numeric", "text", "tuple", "key", "plugin",
    ] {
        assert!(!unknown(objtype), "{objtype}");
    }
    for objtype in ["Body", "frame"] {
        assert!(unknown(objtype), "{objtype}");
    }
}

/// A tuple naming an object the model lacks, an empty tuple, and an
/// `objname` empty or holding a space, which MuJoCo 3.5.0's compiler refuses
/// (measured: "unrecognized object 'nosuch' in tuple 0", "tuple 't' (id = 0)
/// is empty", "object arrays with different sizes" for both names), load
/// here (registry `D-TUPLE-UNCHECKED`).
#[test]
fn a_tuples_elements_are_not_looked_up() {
    for doc in [
        r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="nosuch"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"/></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="a b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><body name="b" pos="1 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="geom" objname=""/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="a b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><body name="b" pos="1 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="a b"/></tuple></custom></mujoco>"#,
    ] {
        assert!(load_model(doc).is_ok(), "{doc}");
    }
}

/// A tuple's `xbody` element keeps no body from fusion: MuJoCo 3.5.0 makes no
/// map of `xbody` names, so it fuses the static body `s` the element names,
/// then refuses the tuple ("unrecognized object 's' in tuple 0", measured).
/// Here `s` is fused, and the tuple, whose elements are not checked
/// (registry `D-TUPLE-UNCHECKED`), loads.
#[test]
fn a_tuples_xbody_element_keeps_no_body() {
    let m = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="s" pos="0 0 0.5"><geom size="0.2"/></body><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="xbody" objname="s"/></tuple></custom></mujoco>"#,
    );
    assert_eq!(m.map(|m| m.nbody).ok(), Some(2), "s fused");
}
