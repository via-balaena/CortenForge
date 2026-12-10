//! The read-tracking guard (book L47; 11-settled A4-Q4, here at run time):
//! every attribute MuJoCo 3.5.0's schema takes on an element this crate reads
//! is read, or passed over for a reason its reader gives, or the document is
//! refused (registry `D-UNREAD-ATTRIBUTE`), so no attribute the schema takes
//! is dropped without a word. An attribute the schema does not take reaches
//! the parser only in a frame's subtree, which MuJoCo's schema does not
//! check: a frame's or a body's `class`, and a composite's `limited` beside a
//! `<joint>`, which MuJoCo's reader reads there, are refused; any other is
//! passed over. Every document
//! below was loaded by MuJoCo 3.5.0 on the census's oracle (2026-11-30): each
//! loads there, but where a test says MuJoCo refuses it. The same for
//! elements (the `_` arms): a child the schema takes that no arm reads is
//! refused (`D-UNREAD-ELEMENT`), one accepted with no effect has its arm,
//! and in a frame's subtree an unknown child is refused where MuJoCo's
//! reader refuses it (a body's, a frame's) and passed over elsewhere.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{MjcfError, load_model};

/// Whether `error` is the guard's refusal of `attribute`.
fn is_unread(error: &MjcfError, attribute: &str) -> bool {
    matches!(error, MjcfError::Unsupported { .. })
        && error
            .to_string()
            .contains(&format!("attribute '{attribute}' on"))
        && error.to_string().contains("D-UNREAD-ATTRIBUTE")
}

#[test]
fn in_a_frames_subtree_what_mujocos_reader_reads_beyond_its_schema_is_refused() {
    // MuJoCo 3.5.0 loads each and reads the attribute (measured: the class's
    // geom mass 7 and friction 0.3, where this crate made 4.19 and 1; the
    // joints' range [0, 0.5], where this crate made [0, 0.0087]).
    for (xml, attribute) in [
        (
            r#"<mujoco><default><default class="c"><geom mass="7" friction="0.3"/><joint stiffness="5" damping="2"/></default></default><worldbody><body><freejoint/><frame class="c"><geom size=".1"/></frame></body></worldbody></mujoco>"#,
            "class",
        ),
        (
            r#"<mujoco><default><default class="c"><geom mass="7" friction="0.3"/><joint stiffness="5" damping="2"/></default></default><worldbody><frame><body class="c"><joint type="hinge"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
            "class",
        ),
        (
            r#"<mujoco><worldbody><frame><composite type="cable" curve="s" count="4 1 1" size="1" initial="none" limited="false"><joint kind="main" range="0 0.5"/><geom type="capsule" size=".01"/></composite></frame></worldbody></mujoco>"#,
            "limited",
        ),
    ] {
        let error = load_model(xml).unwrap_err();
        assert!(is_unread(&error, attribute), "{attribute}: {error}");
    }
}

#[test]
fn what_the_schema_does_not_take_in_a_frames_subtree_is_passed_over() {
    load_model(
        r#"<mujoco><worldbody><frame><body pos="0 0 1"><joint type="hinge" foo="1" align="true"/><geom size="0.1"/></body></frame></worldbody></mujoco>"#,
    )
    .unwrap();
    // A composite's `limited` with no `<joint>` child, which MuJoCo's reader
    // reads only for a joint (it loads this; review F-2).
    load_model(r#"<mujoco><worldbody><frame><composite type="cable" curve="s" count="4 1 1" size="1" initial="none" limited="false"><geom type="capsule" size=".01"/></composite></frame></worldbody></mujoco>"#).unwrap();
}

/// Each document loads: what it writes has no effect here, and is read and
/// checked and found good (`saveinertial`, a mesh's `smoothnormal`, a cable
/// joint's type, axis and fixed equality's; a mesh's, a flex's and a
/// flexcomp's material, which name a material the document defines; a
/// flex's colour, flat skin, texture coordinates and their ids; a skin's
/// group and texture coordinates), or passed over (a mesh's `params` without
/// `builtin`).
#[test]
fn what_has_no_effect_here_loads() {
    for xml in [
        // Saving a model, which this crate does not (`saveinertial` read).
        r#"<mujoco><compiler saveinertial="true"/><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
        // How a mesh is drawn (its `material` and `smoothnormal` read, a
        // material the document defines); `params` without `builtin`, which
        // MuJoCo does not read either.
        r#"<mujoco><asset><material name="m"/><mesh name="me" material="m" smoothnormal="true" params="1 2" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset><worldbody><body><geom type="mesh" mesh="me"/></body></worldbody></mujoco>"#,
        // How a flex, a flexcomp's flex and a skin are drawn (review RA-5;
        // their materials, a flex's colour, flat skin, texture coordinates
        // and their ids, a skin's group and texture coordinates are read).
        r#"<mujoco><asset><material name="m"/></asset><worldbody><body name="v0" pos="-0.5 -0.5 3"/><body name="v1" pos="0.5 -0.5 3"/><body name="v2" pos="0.5 0.5 3"/><body name="v3" pos="-0.5 0.5 3"/></worldbody><deformable><flex name="fx" dim="2" body="v0 v1 v2 v3" element="0 1 2 0 2 3" radius="0.01" material="m" rgba="1 0 0 1" flatskin="true"/></deformable></mujoco>"#,
        r#"<mujoco><worldbody><body name="v0" pos="-0.5 -0.5 3"/><body name="v1" pos="0.5 -0.5 3"/><body name="v2" pos="0.5 0.5 3"/><body name="v3" pos="-0.5 0.5 3"/></worldbody><deformable><flex name="fx" dim="2" body="v0 v1 v2 v3" element="0 1 2 0 2 3" radius="0.01" texcoord="0 0 1 0 1 1 0 1"/></deformable></mujoco>"#,
        r#"<mujoco><worldbody><body name="v0" pos="-0.5 -0.5 3"/><body name="v1" pos="0.5 -0.5 3"/><body name="v2" pos="0.5 0.5 3"/><body name="v3" pos="-0.5 0.5 3"/></worldbody><deformable><flex name="fx" dim="2" body="v0 v1 v2 v3" element="0 1 2 0 2 3" radius="0.01" elemtexcoord="1"/></deformable></mujoco>"#,
        r#"<mujoco><asset><material name="m"/></asset><worldbody><flexcomp name="fc" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2" material="m"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody><deformable><skin group="1" texcoord="1 0 0 0 1 0" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></deformable></mujoco>"#,
        // A cable's joint's type, axis and fixed-constraint parameters, read,
        // which change nothing in MuJoCo's cable (measured: every model
        // array) but, by the type, a short key's padding (fix-diff FA-1).
        r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" prefix="c"><joint kind="main" damping="0.1" type="hinge" axis="1 0 0" solreffix="0.05 2" solimpfix="0.8 0.9 0.01 0.5 2"/><geom type="capsule" size=".01" mass="0.1"/></composite></worldbody></mujoco>"#,
    ] {
        load_model(xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
    }
}

#[test]
fn size_nkey_adds_the_keyframes_mujoco_adds() {
    // MuJoCo 3.5.0 (measured): unnamed keys after the written ones until
    // there are `nkey`, the last <size> to write it deciding; a negative
    // or a smaller one adds none.
    let body = r#"<worldbody><body mocap="true" pos="0 0 2"><geom size="0.1" contype="0" conaffinity="0"/></body><body pos="0 0 1"><joint name="j" type="slide"/><geom size="0.1"/></body></worldbody><actuator><motor joint="j"/></actuator>"#;
    let key = r#"<keyframe><key name="a" qpos="0.5" time="2"/></keyframe>"#;
    for (size, keys, n) in [
        (r#"<size nkey="-3"/>"#, "", 0),
        (r#"<size nkey="1"/>"#, key, 1),
        (r#"<size nkey="3"/>"#, key, 3),
        (r#"<size nkey="2"/><size memory="1M"/>"#, "", 2),
        (r#"<size nkey="3"/><size nkey="1"/>"#, "", 1),
    ] {
        let model = load_model(&format!("<mujoco>{size}{body}{keys}</mujoco>")).unwrap();
        assert_eq!(model.nkeyframe, n, "{size}{keys}");
    }
    // MuJoCo's keys for <size nkey="3"/> beside key `a`: `a`, then two
    // unnamed, each qpos 0, time 0, ctrl 0, the mocap body at (0, 0, 2)
    // with the identity quaternion.
    let model = load_model(&format!("<mujoco><size nkey=\"3\"/>{body}{key}</mujoco>")).unwrap();
    assert_eq!(
        (model.keyframes[0].name.as_str(), model.keyframes[0].time),
        ("a", 2.0)
    );
    assert_eq!(model.keyframes[0].qpos.as_slice(), [0.5]);
    for k in &model.keyframes[1..] {
        assert_eq!((k.name.as_str(), k.time), ("", 0.0));
        assert_eq!(k.qpos.as_slice(), [0.0]);
        assert_eq!(k.ctrl.as_slice(), [0.0]);
        assert_eq!(k.mpos[0].as_slice(), [0.0, 0.0, 2.0]);
        assert_eq!(
            (k.mquat[0].w, k.mquat[0].i, k.mquat[0].j, k.mquat[0].k),
            (1.0, 0.0, 0.0, 0.0)
        );
    }
    assert!(!model.keyframe_name_to_id.contains_key(""));
}

#[test]
fn a_cables_joints_take_the_composite_joints_margin_and_solver_parameters() {
    // MuJoCo 3.5.0: three ball joints, each jnt_margin 0.01, jnt_solref
    // [0.05, 2], jnt_solimp [0.8, 0.9, 0.01, 0.5, 2], and each dof
    // dof_solref [0.03, 1.5], dof_solimp [0.7, 0.85, 0.02, 0.4, 3].
    let model = load_model(
        r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" prefix="c"><joint kind="main" damping="0.1" margin="0.01" solreflimit="0.05 2" solimplimit="0.8 0.9 0.01 0.5 2" solreffriction="0.03 1.5" solimpfriction="0.7 0.85 0.02 0.4 3"/><geom type="capsule" size=".01" mass="0.1"/></composite></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.jnt_margin, vec![0.01; 3]);
    assert_eq!(model.jnt_solref, vec![[0.05, 2.0]; 3]);
    assert_eq!(model.jnt_solimp, vec![[0.8, 0.9, 0.01, 0.5, 2.0]; 3]);
    assert_eq!(model.dof_solref, vec![[0.03, 1.5]; 9]);
    assert_eq!(model.dof_solimp, vec![[0.7, 0.85, 0.02, 0.4, 3.0]; 9]);
    // A free first joint takes them too (MuJoCo 3.5.0: jnt_margin 0.01,
    // jnt_solref [0.03, 1.1], jnt_solimp [0.8, 0.9, 0.002, 0.4, 3], its dofs'
    // dof_solref [0.04, 0.9] and dof_solimp [0.7, 0.8, 0.003, 0.6, 2]).
    let model = load_model(
        r#"<mujoco><worldbody><geom type="plane" size="2 2 0.1"/><composite type="cable" curve="s" count="5 1 1" size="1" initial="free" ><joint kind="main" margin="0.01" solreflimit="0.03 1.1" solimplimit="0.8 0.9 0.002 0.4 3" solreffriction="0.04 0.9" solimpfriction="0.7 0.8 0.003 0.6 2" frictionloss="0.1" damping="0.2" armature="0.01" stiffness="0.5"/><geom type="capsule" size=".02" density="300"/></composite></worldbody></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.jnt_type[0], sim_core::MjJointType::Free);
    assert_eq!(
        (model.jnt_margin[0], model.jnt_solref[0]),
        (0.01, [0.03, 1.1])
    );
    assert_eq!(model.dof_solref[..6], [[0.04, 0.9]; 6]);
    assert_eq!(model.jnt_solimp[..1], [[0.8, 0.9, 0.002, 0.4, 3.0]]);
    assert_eq!(model.dof_solimp[..6], [[0.7, 0.8, 0.003, 0.6, 2.0]; 6]);
}

// ── Elements (book L47's `_` arms) ─────────────────────────────────────────

/// Whether `error` is the refusal of an element this crate does not read.
fn is_unread_element(error: &MjcfError, element: &str) -> bool {
    matches!(error, MjcfError::Unsupported { .. })
        && error.to_string().contains(&format!("<{element}> in"))
        && error.to_string().contains("D-UNREAD-ELEMENT")
}

#[test]
fn an_element_this_crate_does_not_read_is_refused() {
    // MuJoCo 3.5.0 loads each but the model asset: a plugin actuator (nu 1;
    // ledger L492), a composite's, the world body's and a frame's plugin
    // (nbody 4, 2, 2; review RA-3). It loads a model asset whose file holds
    // a model (measured: no body until an <attach> names it, D-ATTACH);
    // this one's file is absent, and this crate refuses the element
    // before any file is opened (review RW-2).
    for (xml, element) in [
        (
            r#"<mujoco><extension><plugin plugin="mujoco.pid"><instance name="p"><config key="kp" value="1"/></instance></plugin></extension><worldbody><body><joint name="j" type="hinge"/><geom size="0.1"/></body></worldbody><actuator><plugin joint="j" instance="p"/></actuator></mujoco>"#,
            "plugin",
        ),
        (
            r#"<mujoco><asset><model name="m" file="sub.xml"/></asset><worldbody/></mujoco>"#,
            "model",
        ),
        (
            r#"<mujoco><extension><plugin plugin="mujoco.elasticity.cable"/></extension><worldbody><composite type="cable" curve="s" count="4 1 1" size="1" initial="none"><plugin plugin="mujoco.elasticity.cable"><config key="twist" value="1e6"/><config key="bend" value="1e9"/></plugin><geom type="capsule" size=".01"/></composite></worldbody></mujoco>"#,
            "plugin",
        ),
        (
            r#"<mujoco><extension><plugin plugin="mujoco.elasticity.cable"/></extension><worldbody><plugin plugin="mujoco.elasticity.cable"><config key="twist" value="1e6"/><config key="bend" value="1e9"/></plugin><body><freejoint/><geom size=".1"/></body></worldbody></mujoco>"#,
            "plugin",
        ),
        (
            r#"<mujoco><extension><plugin plugin="mujoco.elasticity.cable"/></extension><worldbody><body><freejoint/><frame><plugin plugin="mujoco.elasticity.cable"><config key="twist" value="1e6"/><config key="bend" value="1e9"/></plugin></frame><geom size=".1"/></body></worldbody></mujoco>"#,
            "plugin",
        ),
    ] {
        let error = load_model(xml).unwrap_err();
        assert!(is_unread_element(&error, element), "{element}: {error}");
        if xml.contains("<worldbody><plugin") {
            assert!(error.to_string().contains("in <worldbody>"), "{error}");
        }
    }
}

#[test]
fn the_world_body_is_refused_what_mujoco_refuses_it() {
    // MuJoCo 3.5.0's words, measured on each.
    for (xml, words) in [
        (
            r#"<mujoco><worldbody><joint type="hinge"/><body pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
            "World body cannot have joints",
        ),
        (
            r#"<mujoco><worldbody><freejoint/><body pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
            "World body cannot have joints",
        ),
        (
            r#"<mujoco><worldbody><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><body pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
            "World body cannot have inertia",
        ),
        (
            r#"<mujoco><worldbody pos="0 0 1"><body pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
            "World body cannot have attributes",
        ),
        (
            r#"<mujoco><default><default class="c"/></default><worldbody childclass="c"><body pos="0 0 1"><geom size="0.1"/></body></worldbody></mujoco>"#,
            "World body cannot have attributes",
        ),
        // Through its frames, nested or not, in the document's order (ledger
        // L497; measured 2026-12-01 by RL-12a2's review and 2026-12-03).
        (
            r"<mujoco><worldbody><frame><joint/></frame></worldbody></mujoco>",
            "World body cannot have joints",
        ),
        (
            r"<mujoco><worldbody><frame><freejoint/></frame></worldbody></mujoco>",
            "World body cannot have joints",
        ),
        (
            r#"<mujoco><worldbody><frame><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></frame></worldbody></mujoco>"#,
            "World body cannot have inertia",
        ),
        (
            r"<mujoco><worldbody><frame><frame><joint/></frame></frame></worldbody></mujoco>",
            "World body cannot have joints",
        ),
        (
            r#"<mujoco><worldbody><frame><joint/></frame><body><geom size="-1"/></body></worldbody></mujoco>"#,
            "World body cannot have joints",
        ),
    ] {
        let error = load_model(xml).unwrap_err().to_string();
        assert!(error.contains(words), "{xml}: {error}");
    }
    // In a body's frame MuJoCo loads it, placed by the frame; this crate
    // refuses it (registry D-FRAME-JOINT).
    let error = load_model(
        r#"<mujoco><worldbody><body><frame><joint/></frame><geom size=".1"/></body></worldbody></mujoco>"#,
    )
    .unwrap_err()
    .to_string();
    assert!(error.contains("<joint> inside <frame>"), "{error}");
}

#[test]
fn in_a_frames_subtree_an_unknown_child_is_refused_where_mujoco_refuses_it() {
    // MuJoCo 3.5.0: "unrecognized model element 'bogus'" in a frame and in
    // a body below one; it loads one in a composite, a flexcomp, a geom, a
    // site or a joint below a frame.
    for xml in [
        "<mujoco><worldbody><frame><bogus/></frame></worldbody></mujoco>",
        r#"<mujoco><worldbody><frame><body><geom size="0.1"/><bogus/></body></frame></worldbody></mujoco>"#,
    ] {
        let error = load_model(xml).unwrap_err();
        assert!(
            matches!(&error, MjcfError::UnknownElement { element, .. } if element == "bogus"),
            "{xml}: {error}"
        );
    }
    for xml in [
        r#"<mujoco><worldbody><frame><composite type="cable" count="4 1 1" curve="s" size="1" prefix="c"><joint kind="main" damping="0.1"/><geom type="capsule" size=".01" mass="0.1"/><bogus/></composite></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><flexcomp name="fc" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2"><bogus/></flexcomp></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body><geom size="0.1"><bogus/></geom></body></frame></worldbody></mujoco>"#,
    ] {
        load_model(xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
    }
}

#[test]
fn what_is_accepted_with_no_effect_loads() {
    // MuJoCo 3.5.0 loads each; a <body> or a <frame> at the top is read by
    // neither (no body, no geom); a numeric and a text are user data
    // (registry D-CUSTOM-NUMERIC-TEXT).
    for xml in [
        r#"<mujoco><visual><global fovy="45"/><quality shadowsize="1024"/></visual><worldbody/></mujoco>"#,
        r#"<mujoco><asset><texture name="t" type="2d" builtin="checker" width="8" height="8"/><material name="m" texture="t"/></asset><worldbody><geom size="0.1" material="m"/></worldbody></mujoco>"#,
        r#"<mujoco><default><camera fovy="30"/><light diffuse="1 1 1"/><material shininess="0.5"/></default><worldbody/></mujoco>"#,
        r#"<mujoco><body name="b"><geom size="0.1"/></body></mujoco>"#,
        r#"<mujoco><frame name="f"><geom size="0.1"/></frame></mujoco>"#,
        r#"<mujoco><custom><numeric name="n" data="1 2"/><text name="t" data="hi"/></custom><worldbody/></mujoco>"#,
        // A skin among the assets and a cable's skin (review RA-5).
        r#"<mujoco><asset><skin name="sk" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" prefix="cx"><joint kind="main" damping="0.1"/><geom type="capsule" size=".01" mass="0.1"/><skin group="1"/></composite></worldbody></mujoco>"#,
    ] {
        load_model(xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
    }
    let model = load_model(r#"<mujoco><body name="b"><geom size="0.1"/></body></mujoco>"#).unwrap();
    assert_eq!((model.nbody, model.ngeom), (1, 0));
}
