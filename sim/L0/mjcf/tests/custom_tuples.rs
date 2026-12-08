//! `<custom>` tuples, refused where MuJoCo 3.5.0's reader refuses one (each
//! tuple's `name` and each element's `objtype` and `objname` required, the
//! name not repeated, the type one MuJoCo knows, the `prm` one number) and
//! where its compiler does (`mjCTuple::ResolveReferences`: an empty tuple,
//! names that do not fall one to an element, an object not found); and read
//! for the bodies `fusestatic` keeps (`tests/fusestatic.rs`) and the geoms
//! `discardvisual` keeps (`tests/discard_visual.rs`). Each document is
//! measured on MuJoCo 3.5.0.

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
/// as an element's, by its exact keyword, and no other: an element of each
/// naming an object the model lacks is refused as MuJoCo's compiler refuses
/// it ("unrecognized object 'nope' in tuple 0"), and `Body` or `frame` as its
/// reader does ("unknown object type"; measured 2026-12-02).
#[test]
fn a_tuples_object_types_are_mujocos() {
    let error = |objtype: &str| {
        load_model(&format!(
            r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="{objtype}" objname="nope"/></tuple></custom></mujoco>"#
        ))
        .err()
        .map(|e| e.to_string())
        .unwrap_or_default()
    };
    for objtype in [
        "body", "xbody", "joint", "dof", "geom", "site", "camera", "light", "flex", "mesh", "skin",
        "hfield", "texture", "material", "pair", "exclude", "equality", "tendon", "actuator",
        "sensor", "numeric", "text", "tuple", "key", "plugin",
    ] {
        let error = error(objtype);
        assert!(
            error.contains("unrecognized object 'nope' in tuple 0"),
            "{objtype}: {error}"
        );
    }
    for objtype in ["Body", "frame"] {
        let error = error(objtype);
        assert!(error.contains("unknown object type"), "{objtype}: {error}");
    }
}

/// What MuJoCo 3.5.0's compiler refuses of a tuple, each in its words
/// (`mjCTuple::ResolveReferences`; measured 2026-12-02): an empty tuple;
/// names that, joined and split again at white space, do not fall one to an
/// element (an empty name, one holding a space or a tab); an object its
/// kind's list does not hold (a body the model lacks; a `dof`, which has no
/// list); a later tuple's fault, named by its index, an unnamed tuple's too;
/// a name split at a carriage return, a form feed or a vertical tab, each
/// white space to C's `isspace` (review round 1 RA-6).
#[test]
fn a_tuples_compile_faults_are_refused_in_mujocos_words() {
    for (doc, words) in [
        (
            r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="nosuch"/></tuple></custom></mujoco>"#,
            "unrecognized object 'nosuch' in tuple 0",
        ),
        (
            r#"<mujoco><worldbody><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"/></custom></mujoco>"#,
            "tuple 't' (id = 0) is empty",
        ),
        (
            r#"<mujoco><worldbody><body name="a b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><body name="b" pos="1 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="geom" objname=""/></tuple></custom></mujoco>"#,
            "tuple 't' (id = 0) has object arrays with different sizes",
        ),
        (
            r#"<mujoco><worldbody><body name="a b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><body name="b" pos="1 0 1"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="a b"/></tuple></custom></mujoco>"#,
            "tuple 't' (id = 0) has object arrays with different sizes",
        ),
        (
            r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="s"><geom size=".1"/></body><body name="f"><joint name="j"/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="dof" objname="j"/></tuple></custom></mujoco>"#,
            "unrecognized object 'j' in tuple 0",
        ),
        (
            r#"<mujoco><worldbody><body name="a"/><body name="b"/></worldbody><custom><tuple name="t"><element objtype="body" objname="a&#9;b"/><element objtype="body" objname="a"/></tuple></custom></mujoco>"#,
            "tuple 't' (id = 0) has object arrays with different sizes",
        ),
        (
            r#"<mujoco><worldbody><body name="b"/></worldbody><custom><tuple name="t"><element objtype="body" objname="b"/></tuple><tuple name="u"><element objtype="body" objname="nope"/></tuple></custom></mujoco>"#,
            "unrecognized object 'nope' in tuple 1",
        ),
        (
            r#"<mujoco><worldbody><body name="b"/></worldbody><custom><tuple name="t"><element objtype="body" objname="b"/></tuple><tuple name=""><element objtype="body" objname="nope"/></tuple></custom></mujoco>"#,
            "unrecognized object 'nope' in tuple 1",
        ),
        (
            r#"<mujoco><worldbody><body name="fb" pos="0 0 2"><freejoint/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="fb&#13;fb"/></tuple></custom></mujoco>"#,
            "tuple 't' (id = 0) has object arrays with different sizes",
        ),
        (
            r#"<mujoco><worldbody><body name="fb" pos="0 0 2"><freejoint/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="fb&#12;fb"/></tuple></custom></mujoco>"#,
            "tuple 't' (id = 0) has object arrays with different sizes",
        ),
        (
            r#"<mujoco><worldbody><body name="fb" pos="0 0 2"><freejoint/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="fb&#11;fb"/></tuple></custom></mujoco>"#,
            "tuple 't' (id = 0) has object arrays with different sizes",
        ),
    ] {
        let error = load_model(doc)
            .err()
            .map(|e| e.to_string())
            .unwrap_or_default();
        assert!(error.contains(words), "{doc}: {error}");
    }
}

/// What MuJoCo 3.5.0's compiler finds, each document loading there (measured
/// 2026-12-02): an object of each kind with a list, named (an `xbody` and a
/// skin among twelve kinds in one tuple, a cable plugin's instance in another);
/// the world body; a body a flexcomp makes, and the text and body a cable
/// makes; a frame's geom; a body's camera, site and geom, and a fused body's
/// site and geom (a fused body's camera cannot be measured: MuJoCo stops on
/// fusing one, registry `D-FUSESTATIC-CAMERA`); a tuple written after the one
/// naming it; a name after a newline; and names that, joined and split again,
/// fall one to an element though not as written.
#[test]
fn each_kinds_object_is_found_as_mujoco_finds_it() {
    for doc in [
        r#"<mujoco><size nkey="1"/><asset><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><hfield name="h" nrow="2" ncol="2" size="1 1 1 1"/><texture name="tx" type="2d" builtin="checker" width="8" height="8"/><material name="ma"/></asset><worldbody><light name="li"/><body name="b"><joint name="j"/><geom name="g" size=".1"/><site name="s"/></body><body name="b2" pos="1 0 0"><joint/><geom name="g2" size=".1"/></body></worldbody><contact><pair name="p" geom1="g" geom2="g2"/><exclude name="e" body1="b" body2="b2"/></contact><equality><joint name="q" joint1="j"/></equality><tendon><fixed name="te"><joint joint="j" coef="1"/></fixed></tendon><actuator><motor name="ac" joint="j"/></actuator><sensor><jointpos name="se" joint="j"/></sensor><keyframe><key name="k"/></keyframe><custom><numeric name="n" data="1"/><text name="x" data="y"/><tuple name="t"><element objtype="mesh" objname="me"/><element objtype="hfield" objname="h"/><element objtype="texture" objname="tx"/><element objtype="material" objname="ma"/><element objtype="light" objname="li"/><element objtype="joint" objname="j"/><element objtype="site" objname="s"/><element objtype="pair" objname="p"/><element objtype="exclude" objname="e"/><element objtype="equality" objname="q"/><element objtype="tendon" objname="te"/><element objtype="actuator" objname="ac"/><element objtype="sensor" objname="se"/><element objtype="key" objname="k"/><element objtype="numeric" objname="n"/><element objtype="text" objname="x"/><element objtype="tuple" objname="t"/></tuple></custom></mujoco>"#,
        r#"<mujoco><custom><tuple name="t"><element objtype="body" objname="world"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" type="grid" count="2 2 1" spacing=".1 .1 .1" dim="2"><edge equality="false"/></flexcomp></worldbody><custom><tuple name="t"><element objtype="body" objname="f_0"/><element objtype="flex" objname="f"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><composite type="cable" prefix="c" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/></composite></worldbody><custom><tuple name="t"><element objtype="text" objname="composite_c"/><element objtype="body" objname="cB_first"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><frame name="fr"><geom name="fg" size="0.1"/></frame></worldbody><custom><tuple name="t"><element objtype="geom" objname="fg"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="s"><camera name="c"/><site name="ss"/><geom name="sg" size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="camera" objname="c"/><element objtype="site" objname="ss"/><element objtype="geom" objname="sg"/></tuple></custom></mujoco>"#,
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="s"><site name="ss"/><geom name="sg" size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="site" objname="ss"/><element objtype="geom" objname="sg"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="b"/></worldbody><custom><tuple name="t"><element objtype="tuple" objname="u"/></tuple><tuple name="u"><element objtype="body" objname="b"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="a"/></worldbody><custom><tuple name="t"><element objtype="body" objname="&#10;a"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="a"/></worldbody><custom><tuple name="t"><element objtype="body" objname="a a"/><element objtype="body" objname=""/></tuple></custom></mujoco>"#,
        r#"<mujoco><custom><tuple name="t"><element objtype="body" objname="b" prm="0"/><element objtype="xbody" objname="b" prm="1"/><element objtype="camera" objname="c" prm="2"/><element objtype="light" objname="l" prm="3"/><element objtype="material" objname="m" prm="4"/><element objtype="texture" objname="tx" prm="5"/><element objtype="numeric" objname="n" prm="6"/><element objtype="text" objname="x" prm="7"/><element objtype="site" objname="s" prm="8"/><element objtype="geom" objname="g" prm="9"/><element objtype="tuple" objname="t" prm="10"/><element objtype="skin" objname="s" prm="11"/></tuple><numeric name="n" data="1"/><text name="x" data="y"/></custom><asset><skin name="s" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin><material name="m"/><texture name="tx" type="2d" builtin="flat" width="4" height="4"/></asset><worldbody><body name="b"><geom name="g" size=".1"/><site name="s"/><camera name="c"/><light name="l"/></body></worldbody></mujoco>"#,
        r#"<mujoco><extension><plugin plugin="mujoco.elasticity.cable"><instance name="p"/></plugin></extension><worldbody><body name="b"><joint name="j"/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="plugin" objname="p"/></tuple></custom></mujoco>"#,
        r#"<mujoco><worldbody><body name="a" pos="0 0 1"><freejoint/><geom size=".1"/></body><body name="c" pos="1 0 1"><joint name="jc" type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><geom size=".1"/></body><body name="d" pos="2 0 1"><joint name="jd" type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><geom size=".1"/></body></worldbody><deformable><flex name="fx" dim="1" body="c d" vertex="0 0 0 0 0 0" element="0 1"/></deformable><tendon><fixed name="tf"><joint joint="jc" coef="1"/></fixed></tendon><equality><connect name="e1" body1="a" anchor="0 0 0"/><weld name="e2" body1="c"/><tendon name="e4" tendon1="tf"/><flex name="e5" flex="fx"/></equality><custom><tuple name="t"><element objtype="equality" objname="e1"/><element objtype="equality" objname="e2"/><element objtype="equality" objname="e4"/><element objtype="equality" objname="e5"/></tuple></custom></mujoco>"#,
    ] {
        assert!(load_model(doc).is_ok(), "{doc}");
    }
}

/// A tuple's `xbody` element keeps from fusion no body it names: MuJoCo 3.5.0
/// makes no map of `xbody` names, so it fuses the static body `s` the element
/// names, then refuses the tuple, as this crate does ("unrecognized object 's'
/// in tuple 0", measured).
#[test]
fn a_tuples_xbody_element_keeps_no_body() {
    let error = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="s" pos="0 0 0.5"><geom size="0.2"/></body><body name="f" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="xbody" objname="s"/></tuple></custom></mujoco>"#,
    )
    .err()
    .map(|e| e.to_string())
    .unwrap_or_default();
    assert!(
        error.contains("unrecognized object 's' in tuple 0"),
        "{error}"
    );
}

/// A tuple's names, joined and split again at white space, are what fusion
/// and `discardvisual` keep: the static body named `s` and a tab is kept
/// (nbody 3), and so is the visual geom named `v` and a tab (ngeom 2); a
/// moving body named `f` and a tab is found, so the static body beside it
/// fuses (nbody 2), as MuJoCo 3.5.0 does each (measured 2026-12-02).
#[test]
fn a_tuples_split_names_keep_their_body_and_geom() {
    let fused = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="s" pos="0 0 .5"><geom size=".1"/></body><body name="f" pos="0 0 2"><freejoint/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="s&#9;"/></tuple></custom></mujoco>"#,
    );
    assert_eq!(fused.map(|m| m.nbody).ok(), Some(3), "s kept");
    let found = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="s" pos="0 0 .5"><geom size=".1"/></body><body name="f" pos="0 0 2"><freejoint/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="body" objname="f&#9;"/></tuple></custom></mujoco>"#,
    );
    assert_eq!(found.map(|m| m.nbody).ok(), Some(2), "s fused");
    let discarded = load_model(
        r#"<mujoco><compiler discardvisual="true"/><worldbody><body name="b" pos="0 0 1"><freejoint/><geom size=".1"/><geom name="v" size=".1" contype="0" conaffinity="0"/></body></worldbody><custom><tuple name="t"><element objtype="geom" objname="v&#9;"/></tuple></custom></mujoco>"#,
    );
    assert_eq!(discarded.map(|m| m.ngeom).ok(), Some(2), "v kept");
}

/// With `discardvisual`, a tuple naming a material, a texture, or a mesh no
/// geom that is not visual takes (one a visual geom takes, or none), which
/// MuJoCo 3.5.0 refuses ("object not found" for the first two, "Invalid model:
/// invalid `tuple_objid`" for a mesh; measured 2026-12-02), loads here: each
/// names what the document defines (registry `D-DISCARDVISUAL-REFERENCE`). A
/// visual geom a tuple names is kept, as MuJoCo keeps it (ngeom 2).
#[test]
fn with_discardvisual_a_tuple_names_what_the_document_defines() {
    for doc in [
        r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset><worldbody><body name="fb" pos="0 0 2"><freejoint/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="mesh" objname="m"/></tuple></custom></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><asset><material name="m"/></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="material" objname="m"/></tuple></custom></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><asset><texture name="x" type="2d" builtin="checker" width="8" height="8"/></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body></worldbody><custom><tuple name="t"><element objtype="texture" objname="x"/></tuple></custom></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><geom type="mesh" mesh="m" contype="0" conaffinity="0"/></worldbody><custom><tuple name="t"><element objtype="mesh" objname="m"/></tuple></custom></mujoco>"#,
    ] {
        assert!(load_model(doc).is_ok(), "{doc}");
    }
    let kept = load_model(
        r#"<mujoco><compiler discardvisual="true"/><worldbody><body name="b" pos="0 0 1"><freejoint/><geom name="g" size="0.1"/></body><geom name="v" size="0.1" contype="0" conaffinity="0"/></worldbody><custom><tuple name="t"><element objtype="geom" objname="v"/></tuple></custom></mujoco>"#,
    );
    assert_eq!(kept.map(|m| m.ngeom).ok(), Some(2));
}

/// A tuple naming an unnamed joint by the name this crate once gave it
/// (`b_joint0`) is refused, as MuJoCo 3.5.0, whose unnamed joint has no
/// name, refuses it ("unrecognized object '`b_joint0`' in tuple 0", measured
/// 2026-12-02; ledger L377).
#[test]
fn a_tuple_cannot_name_an_unnamed_joint() {
    let error = load_model(r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint/><geom size=".1"/></body></worldbody><custom><tuple name="t"><element objtype="joint" objname="b_joint0"/></tuple></custom></mujoco>"#)
        .map_or_else(|e| e.to_string(), |_| String::new());
    assert!(
        error.starts_with("unrecognized object 'b_joint0' in tuple 0"),
        "{error}"
    );
}
