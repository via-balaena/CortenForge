//! The names that refer to a material or a texture, each looked up where
//! MuJoCo 3.5.0 looks it up (book L47's accepted-with-no-effect kinds,
//! ledgers L346, L410, L452): a geom's material, its mesh's where it names
//! none, a skin's, the material a site's and a tendon's class names (a
//! composite's site's own) and the textures a material's class names before
//! any body is compiled (`IndexAssets`, `user_model.cc:1883-1985`, called at
//! `:4899`); a light's texture as its body is compiled
//! (`mjCLight::ResolveReferences`); a flex's material as the flexes are
//! (`user_mesh.cc:4178-4184`); a site's and a tendon's own material and a
//! material's own textures once every element is compiled (at `:4976`). With `discardvisual`, which deletes the materials and the
//! textures first, a geom's own material is no longer named, a material's
//! textures are not looked up, and a name the document defines is taken
//! where MuJoCo refuses it ("object not found", registry
//! `D-DISCARDVISUAL-REFERENCE`). Each document below was measured on MuJoCo
//! 3.5.0 (2026-12-01, the start catalog's `ref_*`, `lig_texture_*`, `mat_*`
//! and `skn_material_*` documents; the others 2026-12-02): it loads there,
//! but where a test says MuJoCo refuses it.

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

/// `doc`'s refusal's words; `None` where it loads.
fn outcome(doc: &str) -> Option<String> {
    load_model(doc).err().map(|e| e.to_string())
}

/// A skin of one triangle on body `b`, with `attrs`.
fn skin(attrs: &str) -> String {
    format!(
        r#"<skin name="s" {attrs} vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin>"#
    )
}

/// Each document MuJoCo refuses for a name no material or texture has, with
/// the name and the kind this crate's refusal names.
fn refused() -> Vec<(String, &'static str)> {
    vec![
        // A geom's: its own, its class's, a composite's, its mesh's where it
        // names none; case-sensitive; a texture's name is not a material's.
        (
            r#"<mujoco><worldbody><geom size=".1" material="nope"/></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><asset><material name="m"/></asset><worldbody><geom size=".1" material="M"/></worldbody></mujoco>"#.to_owned(),
            "unknown material 'M'",
        ),
        (
            r#"<mujoco><asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/></asset><worldbody><geom size=".1" material="t"/></worldbody></mujoco>"#.to_owned(),
            "unknown material 't'",
        ),
        (
            r#"<mujoco><default><default class="a"><geom material="nope"/></default></default><worldbody><geom class="a" size=".1"/></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" initial="none"><geom type="capsule" size=".01" material="nope"/></composite></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><asset><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1" material="nope"/></asset><worldbody><geom type="mesh" mesh="me"/></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        // A skin's, in `<asset>` and in `<deformable>`.
        (
            format!(
                r#"<mujoco><asset>{}</asset><worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#,
                skin(r#"material="nope""#)
            ),
            "unknown material 'nope'",
        ),
        (
            format!(
                r#"<mujoco><deformable>{}</deformable><worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#,
                skin(r#"material="nope""#)
            ),
            "unknown material 'nope'",
        ),
        // A site's, a composite's site's, a tendon's.
        (
            r#"<mujoco><worldbody><site material="nope"/></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" initial="none"><geom type="capsule" size=".01"/><site material="nope"/></composite></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><worldbody><site name="a"/><site name="b" pos="1 0 0"/></worldbody><tendon><spatial material="nope"><site site="a"/><site site="b"/></spatial></tendon></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        // A flex's, a flexcomp's.
        (
            r#"<mujoco><worldbody><body name="b1"><geom size=".1"/></body><body name="b2" pos="1 0 0"><geom size=".1"/></body></worldbody><deformable><flex name="f" dim="1" body="b1 b2" vertex="0 0 0 0 0 0" element="0 1" material="nope"/></deformable></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><worldbody><body name="fb"><flexcomp name="fc" type="grid" count="3 3 1" spacing=".1 .1 .1" dim="2" material="nope"/></body></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        // A material's textures: its own, a layer's, its class's; a
        // material's name is not a texture's, nor a file's name with its
        // extension.
        (
            r#"<mujoco><asset><material name="m" texture="nope"/></asset></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><asset><material name="m"><layer texture="nope" role="normal"/></material></asset></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><asset><material name="a"/><material name="m" texture="a"/></asset></mujoco>"#.to_owned(),
            "unknown texture 'a'",
        ),
        (
            r#"<mujoco><default><default class="a"><material><layer texture="nope" role="rgb"/></material></default></default><asset><material name="m" class="a"/></asset></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><default><default class="a"><material texture="nope"/></default></default><asset><material name="m" class="a"/></asset></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><asset><material name="m" texture="nope"/></asset><worldbody><geom size=".1"/></worldbody></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><asset><texture type="2d" file="res/t4x4.png"/><material name="m" texture="t4x4.png"/></asset></mujoco>"#.to_owned(),
            "unknown texture 't4x4.png'",
        ),
        // A light's; a material's name is not a texture's.
        (
            r#"<mujoco><worldbody><light texture="nope"/></worldbody></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><asset><material name="m"/></asset><worldbody><light texture="m"/></worldbody></mujoco>"#.to_owned(),
            "unknown texture 'm'",
        ),
    ]
}

#[test]
fn a_name_no_material_or_texture_has_is_refused() {
    for (doc, words) in refused() {
        let error = outcome(&doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_name_that_names_one_or_nothing_loads() {
    for doc in [
        r#"<mujoco><worldbody><geom size=".1" material=""/></worldbody></mujoco>"#,
        r#"<mujoco><default><default class="a"><geom material="nope"/></default></default></mujoco>"#,
        // A mesh's material: unused, or under a geom's own.
        r#"<mujoco><asset><material name="m"/><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1" material="m"/></asset><worldbody><geom type="mesh" mesh="me"/></worldbody></mujoco>"#,
        r#"<mujoco><asset><material name="m"/><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1" material="nope"/></asset><worldbody><geom type="mesh" mesh="me" material="m"/></worldbody></mujoco>"#,
        r#"<mujoco><asset><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1" material="nope"/></asset><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        // A cable of capsules makes no skin, so its skin's material is not
        // looked up.
        r#"<mujoco><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" initial="none"><geom type="capsule" size=".01"/><skin material="nope"/></composite></worldbody></mujoco>"#,
        r#"<mujoco><asset><material name="m"/></asset><worldbody><body name="fb"><flexcomp name="fc" type="grid" count="3 3 1" spacing=".1 .1 .1" dim="2" material="m"/></body></worldbody></mujoco>"#,
        // A material's texture: a skybox; an unused class's.
        r#"<mujoco><asset><texture name="s" type="skybox" builtin="gradient" width="4"/><material name="m" texture="s"/></asset></mujoco>"#,
        r#"<mujoco><default><default class="a"><material><layer texture="nope" role="rgb"/></material></default></default></mujoco>"#,
        // A light's.
        r#"<mujoco><asset><texture name="c" builtin="flat" width="4"/></asset><worldbody><light texture="c"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><light texture=""/></worldbody></mujoco>"#,
        r#"<mujoco><asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/></asset><worldbody><light type="image" texture="t"/></worldbody></mujoco>"#,
        // A site's that names one.
        r#"<mujoco><asset><material name="m"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><site material="m"/></body></worldbody></mujoco>"#,
    ] {
        assert_eq!(outcome(doc), None, "{doc}");
    }
}

#[test]
fn with_discardvisual_a_name_is_looked_up_as_mujoco_looks_it_up() {
    let dv = r#"<compiler discardvisual="true"/>"#;
    // Refused: a site's, a tendon's, a skin's (as the skin is compiled), a
    // light's name no material or texture has; a geom's mesh's.
    for (doc, words) in [
        (
            format!(r#"<mujoco>{dv}<worldbody><site material="nope"/></worldbody></mujoco>"#),
            "unknown material 'nope'",
        ),
        (
            format!(
                r#"<mujoco>{dv}<worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><site name="a"/><site name="b" pos="0 0 1"/></body></worldbody><tendon><spatial material="nope"><site site="a"/><site site="b"/></spatial></tendon></mujoco>"#
            ),
            "unknown material 'nope'",
        ),
        (
            format!(
                r#"<mujoco>{dv}<asset>{}</asset><worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#,
                skin(r#"material="nope""#)
            ),
            "unknown material 'nope' in skin",
        ),
        (
            format!(r#"<mujoco>{dv}<worldbody><light texture="nope"/></worldbody></mujoco>"#),
            "unknown texture 'nope'",
        ),
        (
            format!(
                r#"<mujoco>{dv}<asset><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1" material="nope"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom type="mesh" mesh="me"/></body></worldbody></mujoco>"#
            ),
            "unknown material 'nope'",
        ),
    ] {
        let error = outcome(&doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
    // Loaded: a geom's own name, a material's texture; and a name the
    // document defines, which MuJoCo refuses ("object not found").
    for doc in [
        format!(r#"<mujoco>{dv}<worldbody><geom size=".1" material="nope"/></worldbody></mujoco>"#),
        format!(
            r#"<mujoco>{dv}<asset><material name="m" texture="nope"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#
        ),
        format!(
            r#"<mujoco>{dv}<asset><material name="m"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1" material="m"/></body></worldbody></mujoco>"#
        ),
        format!(
            r#"<mujoco>{dv}<asset><material name="m"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><site material="m"/></body></worldbody></mujoco>"#
        ),
        format!(
            r#"<mujoco>{dv}<asset><material name="m"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><site name="a"/><site name="b" pos="0 0 1"/></body></worldbody><tendon><spatial material="m"><site site="a"/><site site="b"/></spatial></tendon></mujoco>"#
        ),
        format!(
            r#"<mujoco>{dv}<asset><texture name="t" builtin="flat" width="2"/></asset><worldbody><light texture="t"/><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#
        ),
        format!(
            r#"<mujoco>{dv}<asset><material name="m"/>{}</asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
            skin(r#"material="m""#)
        ),
        format!(
            r#"<mujoco>{dv}<asset><material name="m"/></asset><worldbody><body name="fb"><flexcomp name="fc" type="grid" count="3 3 1" spacing=".1 .1 .1" dim="2" material="m"/></body></worldbody></mujoco>"#
        ),
        // A geom taking its mesh's material (review round 1's RW document).
        r#"<mujoco><compiler discardvisual="true"/><asset><material name="m"/><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1" material="m"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom type="mesh" mesh="me"/></body></worldbody></mujoco>"#.to_owned(),
    ] {
        assert_eq!(outcome(&doc), None, "{doc}");
    }
}

#[test]
fn of_two_faults_mujocos_is_named() {
    // A body's fault: a geom's size, which MuJoCo meets compiling the
    // bodies.
    let geom_fault = r#"<geom type="box" size="1"/>"#;
    let body = format!(
        r#"<worldbody><body pos="0 0 1"><freejoint/>{geom_fault}<site name="a"/><site name="b" pos="0 0 1"/></body></worldbody>"#
    );
    for (doc, words) in [
        // A geom's, a mesh's and a skin's material, before the bodies.
        (
            format!(
                r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1" material="nope"/>{geom_fault}</body></worldbody></mujoco>"#
            ),
            "unknown material 'nope'",
        ),
        (
            format!(
                r#"<mujoco><asset><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1" material="nope"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom type="mesh" mesh="me"/>{geom_fault}</body></worldbody></mujoco>"#
            ),
            "unknown material 'nope'",
        ),
        (
            format!(
                r#"<mujoco><asset><skin name="s" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2" material="nope"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset>{body}</mujoco>"#
            ),
            "unknown material 'nope'",
        ),
        // A material's texture, a tendon's and a flex's material, after
        // them.
        (
            format!(r#"<mujoco><asset><material name="m" texture="nope"/></asset>{body}</mujoco>"#),
            "size 1 must be positive",
        ),
        (
            format!(
                r#"<mujoco>{body}<tendon><spatial material="nope"><site site="a"/><site site="b"/></spatial></tendon></mujoco>"#
            ),
            "size 1 must be positive",
        ),
        (
            format!(
                r#"<mujoco><deformable><flex name="f" dim="1" body="world world" vertex="0 0 0 1 0 0" element="0 1" material="nope"/></deformable>{body}</mujoco>"#
            ),
            "size 1 must be positive",
        ),
        // A geom's material before a builtin texture's size, which MuJoCo
        // compiles next; a material's texture after it.
        (
            r#"<mujoco><asset><texture name="t" builtin="flat"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1" material="nope"/></body></worldbody></mujoco>"#.to_owned(),
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><asset><texture name="t" builtin="flat"/><material name="m" texture="nope"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#.to_owned(),
            "Invalid width of builtin texture",
        ),
        // A geom's before a skin's; a site's before a tendon's and a
        // material's texture; a light's before a site's.
        (
            r#"<mujoco><asset><skin name="s" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2" material="sk"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1" material="gx"/></body></worldbody></mujoco>"#.to_owned(),
            "unknown material 'gx'",
        ),
        (
            r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><site name="a" material="x"/><site name="b" pos="0 0 1"/></body></worldbody><tendon><spatial material="y"><site site="a"/><site site="b"/></spatial></tendon></mujoco>"#.to_owned(),
            "unknown material 'x'",
        ),
        (
            r#"<mujoco><asset><material name="m" texture="tx"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><site material="sx"/></body></worldbody></mujoco>"#.to_owned(),
            "unknown material 'sx'",
        ),
        (
            r#"<mujoco><worldbody><light texture="lx"/><body pos="0 0 1"><freejoint/><geom size="0.1"/><site material="sx"/></body></worldbody></mujoco>"#.to_owned(),
            "unknown texture 'lx'",
        ),
        // A sensor's, which MuJoCo compiles before the late look-up.
        (
            r#"<mujoco><asset><material name="m" texture="tx"/></asset><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody><sensor><jointpos joint="nope"/></sensor></mujoco>"#.to_owned(),
            "'nope'",
        ),
    ] {
        let error = outcome(&doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_class_value_is_looked_up_before_the_bodies() {
    // MuJoCo makes a site, a tendon and a material from its class's and
    // looks up what it took before the bodies, before the element's own
    // value is read: a class's name no material or texture has is refused
    // even where the element writes another; `discardvisual` clears what
    // it took (review round 1's RA documents, measured 2026-12-02).
    for (doc, words) in [
        (
            r#"<mujoco><default><material texture="nope"/></default><asset><material name="m"><layer role="rgb" texture=""/></material></asset></mujoco>"#,
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><default><default class="c"><material texture="nope"/></default></default><asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m" class="c" texture="t"/></asset></mujoco>"#,
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><default><material><layer role="normal" texture="nope"/></material></default><asset><material name="m"><layer role="normal" texture=""/></material></asset></mujoco>"#,
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><default><default class="cm"><material texture="mclass"/></default></default><asset><texture name="t" builtin="flat" width="2"/><material name="m" class="cm"><layer role="rgb" texture="t"/></material></asset></mujoco>"#,
            "unknown texture 'mclass'",
        ),
        (
            r#"<mujoco><default><default class="c"><site material="nope"/></default></default><worldbody><site class="c" material=""/></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><default class="c"><site material="nope"/></default></default><asset><material name="m"/></asset><worldbody><site class="c" material="m"/></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><default class="cs"><site material="sclass"/></default></default><asset><material name="m"/></asset><worldbody><body childclass="cs"><site material="m"/><geom size="0.1"/></body></worldbody></mujoco>"#,
            "unknown material 'sclass'",
        ),
        (
            r#"<mujoco><default><default class="c"><tendon material="nope"/></default></default><worldbody><site name="s1"/><body pos="0 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><tendon><spatial class="c" material=""><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><default class="c"><tendon material="nope"/></default></default><asset><material name="m"/></asset><worldbody><site name="s1"/><body pos="0 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><tendon><spatial class="c" material="m"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
            "unknown material 'nope'",
        ),
    ] {
        let error = outcome(doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
    for doc in [
        r#"<mujoco><default><default class="cm"><material texture="mclass"/></default></default><asset><material name="m"/></asset></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><default><default class="c"><site material="m"/></default></default><asset><material name="m"/></asset><worldbody><site class="c" material=""/></worldbody></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><default><default class="cs"><site material="sclass"/></default></default><asset><texture name="bad" type="2d" builtin="flat" width="0" height="2"/></asset><worldbody><site class="cs" material=""/></worldbody></mujoco>"#,
        r#"<mujoco><default><default class="p"><material><layer role="occlusion" texture="nope"/></material><default class="c"><material><layer role="occlusion" texture=""/></material></default></default></default><asset><material name="m" class="c"/></asset></mujoco>"#,
        r#"<mujoco><default><default class="p"><material texture="nope"/><default class="c"><material texture=""/></default></default></default><asset><material name="m" class="c"/></asset></mujoco>"#,
        r#"<mujoco><default><default class="p"><material><layer role="rgb" texture="nope"/></material><default class="c"><material texture="t"/></default></default></default><asset><texture name="t" type="2d" builtin="checker" width="4" height="4"/><material name="m" class="c"/></asset></mujoco>"#,
    ] {
        assert_eq!(outcome(doc), None, "{doc}");
    }
    // Of two faults: the class's before a builtin texture's, a height
    // field's and a light's; then in MuJoCo's order, geoms, skins, sites,
    // tendons, materials; a site's class's before its own.
    for (doc, words) in [
        (
            r#"<mujoco><default><default class="c"><material texture="nope"/></default></default><asset><texture name="bad" type="2d" builtin="checker" width="0" height="4"/><material name="m" class="c"/></asset></mujoco>"#,
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><default><default class="c"><site material="nope"/></default></default><asset><texture name="bad" type="2d" builtin="checker" width="0" height="4"/></asset><worldbody><site class="c"/></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><site material="nope"/></default><asset><texture name="bad" type="2d" builtin="checker" width="0" height="4"/></asset><worldbody><site/></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><default class="c"><tendon material="nope"/></default></default><asset><texture name="bad" type="2d" builtin="checker" width="0" height="4"/></asset><worldbody><site name="s1"/><body pos="0 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><tendon><spatial class="c"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><default class="c"><material texture="nope"/></default></default><asset><material name="m" class="c"/><hfield name="h" nrow="2" ncol="2" size="1 1 1 0"/></asset></mujoco>"#,
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><default><default class="c"><site material="nope"/></default></default><worldbody><light texture="zz"/><site class="c"/></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><default class="cs"><site material="sclass"/></default></default><worldbody><site class="cs" material="sown"/></worldbody></mujoco>"#,
            "unknown material 'sclass'",
        ),
        (
            r#"<mujoco><default><default class="cs"><site material="sclass"/></default></default><asset><skin material="skx" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="world" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></asset><worldbody><site class="cs"/></worldbody></mujoco>"#,
            "unknown material 'skx'",
        ),
        (
            r#"<mujoco><default><default class="cs"><site material="sclass"/></default><default class="ct"><tendon material="tclass"/></default></default><worldbody><site name="s1" class="cs"/><body pos="0 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><tendon><spatial class="ct"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
            "unknown material 'sclass'",
        ),
        (
            r#"<mujoco><default><default class="ct"><tendon material="tclass"/></default><default class="cm"><material texture="mclass"/></default></default><asset><material name="m" class="cm"/></asset><worldbody><site name="s1"/><body pos="0 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><tendon><spatial class="ct"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
            "unknown material 'tclass'",
        ),
        (
            r#"<mujoco><default><default class="cs"><site material="sclass"/></default></default><worldbody><site class="cs"/><geom size="0.1" material="gx"/></worldbody></mujoco>"#,
            "unknown material 'gx'",
        ),
    ] {
        let error = outcome(doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_flexs_material_gives_way_to_a_bodys_fault() {
    // MuJoCo compiles the bodies, a world light among them, before the flexes
    // (review round 1's RA documents, measured 2026-12-02).
    for (doc, words) in [
        (
            r#"<mujoco><worldbody><light texture="lx"/><body name="b1" pos="0 0 1"><joint/><geom size="0.1"/><site name="s1"/></body><body name="b2" pos="1 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><deformable><flex name="f" dim="1" body="b1 b2" vertex="0 0 0 0 0 0" element="0 1" material="nope"/></deformable></mujoco>"#,
            "unknown texture 'lx'",
        ),
        (
            r#"<mujoco><worldbody><light mode="targetbody" target="nobody"/><body name="b1" pos="0 0 1"><joint/><geom size="0.1"/><site name="s1"/></body><body name="b2" pos="1 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><deformable><flex name="f" dim="1" body="b1 b2" vertex="0 0 0 0 0 0" element="0 1" material="nope"/></deformable></mujoco>"#,
            "unknown target body in light",
        ),
    ] {
        let error = outcome(doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn the_review_documents_are_refused_for_mujocos_fault() {
    // Review round 1's RA documents (measured 2026-12-02): a class's layer
    // under a child class; a geom's material before its height field; a
    // light's target before its texture; a flex's elements before its
    // material; a sensor's fault before, and a moving body's mass after, the
    // late look-up.
    for (doc, words) in [
        (
            r#"<mujoco><default><default class="p"><material><layer role="occlusion" texture="nope"/></material><default class="c"><material rgba="1 0 0 1"/></default></default></default><asset><material name="m" class="c"/></asset></mujoco>"#,
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><worldbody><geom size="0.1" material="nope" type="hfield" hfield="noh"/></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><worldbody><light mode="targetbody" target="nobody" texture="nope"/></worldbody></mujoco>"#,
            "unknown target body in light",
        ),
        (
            r#"<mujoco><worldbody><body name="b1"><geom size=".1"/></body><body name="b2" pos="1 0 0"><geom size=".1"/></body></worldbody><deformable><flex name="f" dim="1" body="b1 b2" vertex="0 0 0 0 0 0" element="0 5" material="nope"/></deformable></mujoco>"#,
            "elem vertex id out of range",
        ),
        (
            r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j"/><geom size="0.1"/><site material="sx"/></body></worldbody><sensor><jointlimitfrc joint="j"/></sensor></mujoco>"#,
            "joint must be limited",
        ),
        (
            r#"<mujoco><worldbody><body pos="0 0 1"><joint/><site material="sx"/></body></worldbody></mujoco>"#,
            "unknown material 'sx'",
        ),
    ] {
        let error = outcome(doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_class_texture_under_another_class_is_looked_up() {
    // A texture the main class's or a parent class's material names, under a
    // class with none or with another value (review round 1's RB documents,
    // measured 2026-12-02).
    for (doc, words) in [
        (
            r#"<mujoco><default><material texture="nope"/><default class="c"><geom size="1"/></default></default><asset><material name="m" class="c"/></asset><worldbody><geom size="0.1" material="m"/></worldbody></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
        (
            r#"<mujoco><default><default class="p"><material texture="nope"/><default class="c"><material rgba="1 1 1 1"/></default></default></default><asset><material name="m" class="c"/></asset><worldbody><geom size="0.1" material="m"/></worldbody></mujoco>"#.to_owned(),
            "unknown texture 'nope'",
        ),
    ] {
        let error = outcome(&doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_site_a_composite_makes_takes_no_class_value() {
    // MuJoCo makes a composite's sites from the composite's own `<site>`, not
    // from a class, and its look-up before the bodies reads what each took:
    // the main class's site material does not reach a made site, a made
    // site's own is named before a texture's, a light's or a tendon's
    // fault, and a site written beside the composite is the one named,
    // its class's value looked up though it writes another (fix-diff
    // review FW-1's and FA-4's documents, measured 2026-12-02).
    for doc in [
        r#"<mujoco><default><site material="nope"/></default><worldbody><composite type="cable" count="4 1 1" curve="s" size="1" prefix="c"><geom type="capsule" size=".01"/></composite></worldbody></mujoco>"#,
        r#"<mujoco><default><site material="nope"/></default><worldbody><composite type="cable" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/><site size="0.01"/></composite></worldbody></mujoco>"#,
        r#"<mujoco><default><site material="nope"/></default><worldbody><frame pos="0 0 1"><composite type="cable" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/></composite></frame></worldbody></mujoco>"#,
    ] {
        assert!(outcome(doc).is_none(), "{doc}");
    }
    for (doc, words) in [
        (
            r#"<mujoco><asset><texture name="t" type="2d" builtin="flat" width="0" height="2"/></asset><worldbody><composite type="cable" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/><site material="nope"/></composite></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><site material="nope"/></default><worldbody><composite type="cable" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/></composite><body pos="0 0 2"><geom size=".1"/><site/></body></worldbody></mujoco>"#,
            "site #2",
        ),
        (
            r#"<mujoco><asset><material name="m"/></asset><default><site material="nope"/></default><worldbody><body><geom size=".1"/><site material="m"/></body></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><worldbody><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="capsule" size=".01 .01 .01"/><site material="nope"/></composite><light texture="lx"/></worldbody></mujoco>"#,
            "unknown material 'nope'",
        ),
        (
            r#"<mujoco><default><default class="ct"><tendon material="tclass"/></default></default><worldbody><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="capsule" size=".01 .01 .01"/><site material="nope"/></composite><site name="s1"/><body name="tb" pos="0 0 1"><joint/><geom size="0.1"/><site name="s2"/></body></worldbody><tendon><spatial class="ct"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
            "unknown material 'nope'",
        ),
    ] {
        let error = outcome(doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}

#[test]
fn a_composite_reads_its_first_geom_and_site() {
    // In a frame, where MuJoCo's schema takes a composite's second `<geom>`
    // or `<site>`, its reader reads the first and not the second: a first
    // capsule makes no skin, a first box does (fix-diff review FA-2's
    // documents, measured 2026-12-02).
    for doc in [
        r#"<mujoco><worldbody><frame><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="capsule" size=".01 .01 .01"/><geom type="box" size=".01 .01 .01"/><skin material="nope"/></composite></frame></worldbody></mujoco>"#,
        r#"<mujoco><asset><material name="m"/></asset><worldbody><frame><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="capsule" size=".01 .01 .01"/><site material="m"/><site material="nope"/></composite></frame></worldbody></mujoco>"#,
        r#"<mujoco><asset><material name="m"/></asset><worldbody><frame><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="capsule" size=".01 .01 .01" material="m"/><geom type="capsule" size=".01 .01 .01" material="nope"/></composite></frame></worldbody></mujoco>"#,
    ] {
        assert!(outcome(doc).is_none(), "{doc}");
    }
    let box_first = r#"<mujoco><worldbody><frame><composite prefix="" type="cable" count="4 1 1" curve="s 0 0" size="1" initial="none"><geom type="box" size=".01 .01 .01"/><geom type="capsule" size=".01 .01 .01"/><skin material="nope"/></composite></frame></worldbody></mujoco>"#;
    let error = outcome(box_first).unwrap_or_else(|| panic!("{box_first} loads"));
    assert!(
        error.contains("unknown material 'nope'"),
        "{box_first}: {error}"
    );
}

#[test]
fn the_fix_diff_documents_are_looked_up_as_mujoco_looks_them_up() {
    // Fix-diff review FA-7's documents (measured 2026-12-02): a child class's
    // empty site material over its parent's names none; a body's user data
    // before a flex's material; a material's class's layers role by role, in
    // MuJoCo's role order.
    let empty_over_parent = r#"<mujoco><default><default class="c1"><site material="nope"/><default class="c2"><site material=""/></default></default></default><worldbody><site class="c2"/></worldbody></mujoco>"#;
    assert_eq!(outcome(empty_over_parent), None, "{empty_over_parent}");
    for (doc, words) in [
        (
            r#"<mujoco><size nuser_body="1"/><worldbody><body name="u" user="1 2"><geom size="0.1"/></body><body name="b1" pos="0 0 1"><joint/><geom size="0.1"/></body><body name="b2" pos="1 0 1"><joint/><geom size="0.1"/></body></worldbody><deformable><flex name="f" dim="1" body="b1 b2" vertex="0 0 0 0 0 0" element="0 1" material="nope"/></deformable></mujoco>"#,
            "user data exceeds nuser_body",
        ),
        (
            r#"<mujoco><default><material><layer role="normal" texture="n1"/><layer role="rgb" texture="r1"/></material></default><asset><material name="m"/></asset></mujoco>"#,
            "unknown texture 'r1'",
        ),
    ] {
        let error = outcome(doc).unwrap_or_else(|| panic!("{doc} loads"));
        assert!(error.contains(words), "{doc}: {error}");
    }
}
