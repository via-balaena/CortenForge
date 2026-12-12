//! A reference written "" names the last unnamed object of its kind, as
//! MuJoCo 3.5.0's compiler finds it (`FindObject`: its map files every
//! object under its name, an unnamed one under "", the later over the
//! earlier; ledger L518), and none where the kind has none: an equality's
//! first body, site, joint, tendon or flex (its tests in `flex_equality.rs`),
//! an exclude's bodies, a spatial
//! tendon's sites and geoms, a fixed tendon's joints, a contact pair's geoms
//! (written "" or not written). An equality's second name "" is none, as an
//! unwritten one is: a body's the world, a joint's or a tendon's left out.
//! Every document was measured on MuJoCo 3.5.0 (2026-12-07; the mesh
//! flexcomp's, 2026-12-10). The first tests'
//! trees hold bodies `b1`, `b2` and an unnamed body (3), sites `s1`, an
//! unnamed one, `s2` and an unnamed one (3), geoms `g1`, `g2` and an unnamed
//! one (2), joints `j1`, `j2` and an unnamed one (2), tendons `t1` and an
//! unnamed one (1); the pair, `fusestatic` and `discardvisual` documents
//! hold their own, each said at its test.

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_mjcf::{load_model, load_model_from_file};

/// Each equality's two objects as MuJoCo 3.5.0 binds them (`eq_obj1id`,
/// `eq_obj2id`; `usize::MAX` where MuJoCo's is -1, none).
#[test]
fn an_equalitys_empty_name_names_the_last_unnamed_object() {
    for (doc, obj1, obj2) in [
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><connect body1="" body2="b1" anchor="0 0 0"/></equality></mujoco>"#,
            3,
            1,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><connect body1="b2" body2="" anchor="0 0 0"/></equality></mujoco>"#,
            2,
            0,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><connect site1="" site2="s2"/></equality></mujoco>"#,
            3,
            2,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><weld body1="" body2="b2"/></equality></mujoco>"#,
            3,
            2,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><weld body1="b2" body2=""/></equality></mujoco>"#,
            2,
            0,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><weld site1="" site2="s1"/></equality></mujoco>"#,
            3,
            0,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><joint joint1="" joint2="j1"/></equality></mujoco>"#,
            2,
            0,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><joint joint1="j1" joint2=""/></equality></mujoco>"#,
            0,
            usize::MAX,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><tendon tendon1="" tendon2="t1"/></equality></mujoco>"#,
            1,
            0,
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><tendon tendon1="t1" tendon2=""/></equality></mujoco>"#,
            0,
            usize::MAX,
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!(
            (model.eq_obj1id[0], model.eq_obj2id[0]),
            (obj1, obj2),
            "{doc}"
        );
    }
}

/// An exclude's body "" is the last unnamed body (MuJoCo: the pair 1, 3).
#[test]
fn an_excludes_empty_body_is_the_last_unnamed_body() {
    let model = load_model(
        r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><contact><exclude body1="" body2="b1"/></contact></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.contact_excludes, [(1, 3)]);
}

/// The last tendon's wraps as MuJoCo 3.5.0 binds them: a spatial tendon's
/// site "" (3) and geom "" (2), a fixed tendon's joint "" (2).
#[test]
fn a_tendons_empty_name_names_the_last_unnamed_object() {
    for (doc, wraps) in [
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed><spatial><site site="s1"/><site site=""/></spatial></tendon></mujoco>"#,
            &[0, 3][..],
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed><spatial><site site="s1"/><geom geom=""/><site site="s2"/></spatial></tendon></mujoco>"#,
            &[0, 2, 2][..],
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed><fixed><joint joint="" coef="1"/></fixed></tendon></mujoco>"#,
            &[2][..],
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        let t = model.ntendon - 1;
        let adr = model.tendon_adr[t];
        let ids = &model.wrap_objid[adr..adr + model.tendon_num[t]];
        assert_eq!(ids, wraps, "{doc}");
    }
}

/// "" where MuJoCo 3.5.0 binds none is refused where MuJoCo refuses it: a
/// connect's or a weld's second site (none, which its model check refuses)
/// and a reference of a kind the model has no unnamed object of. The second column
/// is MuJoCo's words, the third this crate's (ledger L516). A guard: this
/// crate refused each before RL-12c4 too, in the same words.
#[test]
fn an_empty_name_that_names_none_is_refused() {
    for (doc, _mujoco, words) in [
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><connect site1="s1" site2=""/></equality></mujoco>"#,
            "Invalid model: eq_obj2id out of bounds.",
            "unknown site '' (equality #0)",
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed></tendon><equality><weld site1="s1" site2=""/></equality></mujoco>"#,
            "Invalid model: eq_obj2id out of bounds.",
            "unknown site '' (equality #0)",
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></worldbody><contact><exclude body1="" body2="b1"/></contact></mujoco>"#,
            "body '' not found in bodypair 0",
            "unknown body '' (exclude #0)",
        ),
        (
            r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></worldbody><tendon><fixed><joint joint="" coef="1"/></fixed></tendon></mujoco>"#,
            "joint '' not found in tendon 0, wrap 0",
            "unknown joint '' (tendon #0)",
        ),
    ] {
        let Err(err) = load_model(doc) else {
            panic!("{doc}: loaded");
        };
        assert_eq!(err.to_string(), words, "{doc}");
    }
}

/// Under `fusestatic`, "" names the last unnamed body left once the static
/// bodies are fused, as MuJoCo 3.5.0's body map, made again after fusing,
/// holds it (MuJoCo: the exclude's pair 2, 3, the unnamed hinged body and
/// `b`).
#[test]
fn under_fusestatic_an_empty_body_is_the_last_unnamed_body_left() {
    let model = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/><body pos="0 .5 0"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size=".04"/></body><body pos=".2 0 0"><geom type="sphere" size=".03"/></body></body><body name="b" pos="0 -.5 1"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></worldbody><contact><exclude body1="" body2="b"/></contact></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.nbody, 4);
    assert_eq!(model.contact_excludes, [(2, 3)]);
}

/// Where `fusestatic` fuses every unnamed body, MuJoCo 3.5.0's "" keeps the
/// last unnamed body's index from before the fusion and names the body now
/// there (measured: the exclude's pair 2, 2, `b` with itself); this crate
/// refuses it, as naming no body (registry `D-FUSED-EMPTY-BODY`).
#[test]
fn under_fusestatic_an_empty_body_with_no_unnamed_body_left_is_refused() {
    let Err(err) = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/><body pos=".2 0 0"><geom type="sphere" size=".03"/></body></body><body name="b" pos="0 -.5 1"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size=".05"/></body></worldbody><contact><exclude body1="" body2="b"/></contact></mujoco>"#,
    ) else {
        panic!("loaded");
    };
    assert_eq!(err.to_string(), "unknown body '' (exclude #0)");
}

/// Under `discardvisual`, a wrap's geom "" is the last unnamed geom before
/// the discard, a visual one here, which is kept as a geom a name finds is
/// (MuJoCo 3.5.0: four geoms, the wrap's geom 2).
#[test]
fn under_discardvisual_an_empty_geom_keeps_the_geom_it_names() {
    let model = load_model(
        r#"<mujoco><compiler discardvisual="true"/><worldbody><body name="a" pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom name="ga" type="sphere" size=".05"/><site name="sa" pos="0 0 .1"/><geom type="sphere" size=".02" pos="0 0 .3"/><geom type="sphere" size=".02" pos="0 0 .2" contype="0" conaffinity="0"/></body><body name="b" pos="0 -.5 1"><joint type="hinge" axis="0 1 0"/><geom name="gb" type="sphere" size=".05"/><site name="sb" pos="0 0 .1"/></body></worldbody><tendon><spatial><site site="sa"/><geom geom=""/><site site="sb"/></spatial></tendon></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.ngeom, 4);
    assert_eq!(model.wrap_objid[1], 2);
}

/// Under `fusestatic`, a spatial tendon's site or geom, named or "", is the
/// one that name finds once the static bodies are fused, "" the last unnamed
/// one left: wrap 1 here, the fused body's. MuJoCo 3.5.0 binds each by its
/// index from before the fusion, which the fusion renumbered, so its wrap
/// holds the object now at that index, 2 (measured; registry
/// `D-FUSESTATIC-SITE-INDEX`, `D-FUSESTATIC-PAIR-GEOM`).
#[test]
fn under_fusestatic_a_wrap_holds_what_its_name_finds_after_the_fusion() {
    for doc in [
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="a" pos="0 0 1"><joint name="ja" type="hinge" axis="0 1 0"/><geom name="ga" type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><site name="sa" pos="0 0 .1"/><body pos="0 .5 1"><joint type="hinge" axis="0 1 0"/><geom name="gj" type="sphere" size=".04"/><site name="sj" pos="0 0 .05"/></body><body pos=".2 0 0"><geom  type="sphere" size=".03"/><site  pos="0 0 .04"/></body></body><body name="b" pos="0 -.5 1"><joint name="jb" type="hinge" axis="0 1 0"/><geom name="gb" type="sphere" size=".05"/><site name="sb" pos="0 0 .1"/></body></worldbody><tendon><spatial><site site="sb"/><site site=""/></spatial></tendon></mujoco>"#,
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="a" pos="0 0 1"><joint name="ja" type="hinge" axis="0 1 0"/><geom name="ga" type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><site name="sa" pos="0 0 .1"/><body pos="0 .5 1"><joint type="hinge" axis="0 1 0"/><geom  type="sphere" size=".04"/><site  pos="0 0 .05"/></body><body pos=".2 0 0"><geom name="gs" type="sphere" size=".03"/><site name="ss" pos="0 0 .04"/></body></body><body name="b" pos="0 -.5 1"><joint name="jb" type="hinge" axis="0 1 0"/><geom name="gb" type="sphere" size=".05"/><site name="sb" pos="0 0 .1"/></body></worldbody><tendon><spatial><site site="sb"/><site site="ss"/></spatial></tendon></mujoco>"#,
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="a" pos="0 0 1"><joint name="ja" type="hinge" axis="0 1 0"/><geom name="ga" type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><site name="sa" pos="0 0 .1"/><body pos="0 .5 1"><joint type="hinge" axis="0 1 0"/><geom name="gj" type="sphere" size=".04"/><site name="sj" pos="0 0 .05"/></body><body pos=".2 0 0"><geom  type="sphere" size=".03"/><site  pos="0 0 .04"/></body></body><body name="b" pos="0 -.5 1"><joint name="jb" type="hinge" axis="0 1 0"/><geom name="gb" type="sphere" size=".05"/><site name="sb" pos="0 0 .1"/></body></worldbody><tendon><spatial><site site="sa"/><geom geom=""/><site site="sb"/></spatial></tendon></mujoco>"#,
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="a" pos="0 0 1"><joint name="ja" type="hinge" axis="0 1 0"/><geom name="ga" type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><site name="sa" pos="0 0 .1"/><body pos="0 .5 1"><joint type="hinge" axis="0 1 0"/><geom  type="sphere" size=".04"/><site  pos="0 0 .05"/></body><body pos=".2 0 0"><geom name="gs" type="sphere" size=".03"/><site name="ss" pos="0 0 .04"/></body></body><body name="b" pos="0 -.5 1"><joint name="jb" type="hinge" axis="0 1 0"/><geom name="gb" type="sphere" size=".05"/><site name="sb" pos="0 0 .1"/></body></worldbody><tendon><spatial><site site="sa"/><geom geom="gs"/><site site="sb"/></spatial></tendon></mujoco>"#,
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!(model.wrap_objid[1], 1, "{doc}");
    }
}

/// Under `fusestatic`, an equality's second body written "" is none, which
/// MuJoCo 3.5.0 does not look up as it tries to fuse a named body, so it
/// keeps no body: `n` is fused (measured: bodies `world`, `m`).
#[test]
fn under_fusestatic_an_equalitys_empty_second_body_keeps_no_body() {
    for doc in [
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body pos="0 0 1"><geom size="0.1"/></body>
<body name="m" pos="1 0 1"><freejoint/><geom size="0.1"/></body>
<body pos="0 0 2"><geom size="0.1"/></body>
<body name="n" pos="0 1 1"><geom size="0.1"/></body></worldbody><equality><weld body1="m" body2=""/></equality></mujoco>"#,
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body pos="0 0 1"><geom size="0.1"/></body>
<body name="m" pos="1 0 1"><freejoint/><geom size="0.1"/></body>
<body pos="0 0 2"><geom size="0.1"/></body>
<body name="n" pos="0 1 1"><geom size="0.1"/></body></worldbody><equality><connect body1="m" body2="" anchor="0 0 0"/></equality></mujoco>"#,
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!(model.nbody, 2, "{doc}");
        assert_eq!(model.eq_obj2id[0], 0, "{doc}");
    }
}

/// A geom written `name=""` is unnamed, so "" names it (MuJoCo 3.5.0: the
/// wrap's geom 2, the one written so).
#[test]
fn a_geom_written_with_an_empty_name_is_unnamed() {
    let model = load_model(
        r#"<mujoco><worldbody><body name="b1" pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom name="g1" type="sphere" size=".05"/><site name="s1" pos="0 0 .1"/><site pos=".1 0 .1"/><body name="b2" pos=".3 0 0"><joint name="j2" type="hinge" axis="0 1 0"/><geom name="g2" type="sphere" size=".05"/><site name="s2" pos="0 0 .1"/></body></body><body pos="0 1 1"><joint type="slide" axis="0 0 1"/><geom name="" type="sphere" size=".04"/><site pos="0 0 .05"/></body></worldbody><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed><joint joint="j2" coef="1"/></fixed><spatial><site site="s1"/><geom geom=""/><site site="s2"/></spatial></tendon></mujoco>"#,
    )
    .unwrap();
    let t = model.ntendon - 1;
    assert_eq!(model.wrap_objid[model.tendon_adr[t] + 1], 2);
}

/// A pair's geom written "" or not written is the last unnamed geom, as
/// MuJoCo 3.5.0 binds it (geoms `floor` 0, `g` 1, two unnamed 2 and 3, `h`
/// 4; measured: the pair's geoms, the lower body's first), the two the same
/// geom where both are "".
#[test]
fn a_pairs_empty_or_unwritten_geom_is_the_last_unnamed_geom() {
    for (doc, geoms) in [
        (
            r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair geom1="" geom2="g"/></contact></mujoco>"#,
            (1, 3),
        ),
        (
            r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair geom1="floor" geom2=""/></contact></mujoco>"#,
            (0, 3),
        ),
        (
            r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair geom2="g"/></contact></mujoco>"#,
            (1, 3),
        ),
        (
            r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair geom1="floor"/></contact></mujoco>"#,
            (0, 3),
        ),
        (
            r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair/></contact></mujoco>"#,
            (3, 3),
        ),
        (
            r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair geom1="" geom2=""/></contact></mujoco>"#,
            (3, 3),
        ),
        (
            r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom name="" size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair geom1="" geom2="g"/></contact></mujoco>"#,
            (1, 3),
        ),
        (
            r#"<mujoco><default><default class="k"><pair condim="1"/></default></default><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom size=".05" pos=".1 0 0"/></body><body name="c" pos="1 0 1"><freejoint/><geom size=".05"/><geom name="h" size=".1" pos=".1 0 0"/></body></worldbody><contact><pair class="k" geom2="g"/></contact></mujoco>"#,
            (1, 3),
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        let pair = &model.contact_pairs[0];
        assert_eq!((pair.geom1, pair.geom2), geoms, "{doc}");
    }
}

/// Where every geom is named, a pair's geom "", written or not, names none:
/// refused where MuJoCo 3.5.0 refuses it ("geom '' not found in collision
/// 0"), in this crate's words for a geom that names nothing (ledger L516).
#[test]
fn a_pairs_empty_geom_with_every_geom_named_is_refused() {
    for doc in [
        r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/></body><body name="c" pos="1 0 1"><freejoint/><geom name="h" size=".1"/></body></worldbody><contact><pair geom2="g"/></contact></mujoco>"#,
        r#"<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/></body><body name="c" pos="1 0 1"><freejoint/><geom name="h" size=".1"/></body></worldbody><contact><pair geom1="" geom2="g"/></contact></mujoco>"#,
    ] {
        let Err(err) = load_model(doc) else {
            panic!("{doc}: loaded");
        };
        assert_eq!(err.to_string(), "unknown geom '' (pair #0)", "{doc}");
    }
}

/// Under `discardvisual`, the visual mesh geom a pair's "" names is kept,
/// with its mesh, as MuJoCo 3.5.0 keeps it (measured: three geoms, one
/// mesh, the geom's); and so is a visual sphere fitted to the mesh, which
/// holds the mesh, as MuJoCo's `geom_dataid` 0 does (measured 2026-12-12).
#[test]
fn under_discardvisual_a_pairs_empty_geom_keeps_the_geom_and_its_mesh() {
    for doc in [
        r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m" vertex="0 0 0 .1 0 0 0 .1 0 0 0 .1"/></asset><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom type="mesh" mesh="m" contype="0" conaffinity="0" group="1"/></body></worldbody><contact><pair geom1="" geom2="floor"/></contact></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m" vertex="0 0 0 .1 0 0 0 .1 0 0 0 .1"/></asset><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom type="mesh" mesh="m" contype="0" conaffinity="0" group="1"/></body></worldbody><contact><pair geom2="floor"/></contact></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m" vertex="0 0 0 .1 0 0 0 .1 0 0 0 .1"/></asset><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom type="sphere" mesh="m" contype="0" conaffinity="0" group="1"/></body></worldbody><contact><pair geom1="" geom2="floor"/></contact></mujoco>"#,
        r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m" vertex="0 0 0 .1 0 0 0 .1 0 0 0 .1"/></asset><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom type="sphere" mesh="m" contype="0" conaffinity="0" group="1"/></body></worldbody><contact><pair geom2="floor"/></contact></mujoco>"#,
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!((model.ngeom, model.nmesh), (3, 1), "{doc}");
        assert_eq!(model.geom_mesh[2], Some(0), "{doc}");
        let pair = &model.contact_pairs[0];
        assert_eq!((pair.geom1, pair.geom2), (0, 2), "{doc}");
    }
}

/// Under `fusestatic`, a wrap's geom "" is found in the geom map MuJoCo
/// 3.5.0 tries each fusion against, which files "" as its compiler's does, so
/// a named static body is fused (measured: bodies `world`, `m`). The wrap
/// holds the unnamed geom, 1 once `gn` moves to the world; MuJoCo's holds its
/// index from before the fusion, 0 (registry `D-FUSESTATIC-PAIR-GEOM`).
#[test]
fn under_fusestatic_a_wraps_empty_geom_keeps_no_body() {
    let model = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="m" pos="0 0 1"><freejoint/><geom type="sphere" size=".05"/><site name="sa" pos="0 0 .1"/><site name="sb" pos="0 .1 0"/></body><body name="n" pos="1 0 1"><geom name="gn" type="sphere" size=".1"/></body></worldbody><tendon><spatial><site site="sa"/><geom geom=""/><site site="sb"/></spatial></tendon></mujoco>"#,
    )
    .unwrap();
    assert_eq!(model.nbody, 2);
    assert_eq!(model.wrap_objid[1], 1);
}

/// Under `fusestatic`, a pair's geom "" is the last unnamed geom left once
/// the static bodies are fused: 1 here, the fused body's sphere. MuJoCo 3.5.0
/// binds the last unnamed geom's index from before the fusion, which the
/// fusion renumbered, so its pair holds `gj`, now at 2 (measured; registry
/// `D-FUSESTATIC-PAIR-GEOM`).
#[test]
fn under_fusestatic_a_pairs_empty_geom_is_the_last_unnamed_geom_left() {
    let model = load_model(
        r#"<mujoco><compiler fusestatic="true"/><worldbody><body name="a" pos="0 0 1"><joint name="ja" type="hinge" axis="0 1 0"/><geom name="ga" type="capsule" size=".05" fromto="0 0 0 .3 0 0"/><site name="sa" pos="0 0 .1"/><body pos="0 .5 1"><joint type="hinge" axis="0 1 0"/><geom name="gj" type="sphere" size=".04"/><site name="sj" pos="0 0 .05"/></body><body pos=".2 0 0"><geom  type="sphere" size=".03"/><site  pos="0 0 .04"/></body></body><body name="b" pos="0 -.5 1"><joint name="jb" type="hinge" axis="0 1 0"/><geom name="gb" type="sphere" size=".05"/><site name="sb" pos="0 0 .1"/></body></worldbody><contact><pair geom1="" geom2="gb"/></contact></mujoco>"#,
    )
    .unwrap();
    let pair = &model.contact_pairs[0];
    assert_eq!((pair.geom1, pair.geom2), (1, 3));
}

/// Under `discardvisual`, a pair's "" keeps the last unnamed geom and its
/// mesh alone, from the tree in the model's order: a later body's
/// (`m2`), or the later of one body's two where no later body has one
/// (`m3`); MuJoCo 3.5.0 keeps those (measured: four geoms, one mesh).
#[test]
fn under_discardvisual_a_pairs_empty_geom_is_the_last_unnamed_one() {
    for (doc, geom) in [
        (
            r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m1" vertex="0 0 0 .1 0 0 0 .1 0 0 0 .1"/><mesh name="m2" vertex="0 0 0 .2 0 0 0 .2 0 0 0 .2"/><mesh name="m3" vertex="0 0 0 .3 0 0 0 .3 0 0 0 .3"/></asset><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom type="mesh" mesh="m1" contype="0" conaffinity="0" group="1"/></body><body name="c" pos="1 0 1"><freejoint/><geom name="h" size=".1"/><geom type="mesh" mesh="m2" contype="0" conaffinity="0" group="1"/></body></worldbody><contact><pair geom1="" geom2="floor"/></contact></mujoco>"#,
            3,
        ),
        (
            r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="m1" vertex="0 0 0 .1 0 0 0 .1 0 0 0 .1"/><mesh name="m2" vertex="0 0 0 .2 0 0 0 .2 0 0 0 .2"/><mesh name="m3" vertex="0 0 0 .3 0 0 0 .3 0 0 0 .3"/></asset><worldbody><geom name="floor" type="plane" size="1 1 .1"/><body name="b" pos="0 0 1"><freejoint/><geom name="g" size=".1"/><geom type="mesh" mesh="m1" contype="0" conaffinity="0" group="1"/><geom type="mesh" mesh="m3" contype="0" conaffinity="0" group="1"/><body name="d" pos="0 0 .5"><joint type="hinge"/><geom name="k" size=".05"/></body></body></worldbody><contact><pair geom1="" geom2="floor"/></contact></mujoco>"#,
            2,
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!((model.ngeom, model.nmesh), (4, 1), "{doc}");
        assert_eq!(model.geom_mesh[geom], Some(0), "{doc}");
        let pair = &model.contact_pairs[0];
        assert_eq!((pair.geom1, pair.geom2), (0, geom), "{doc}");
    }
}

/// Under `discardvisual`, a reference written "" keeps only the geom it
/// binds: a visual geom written `name=""` is unnamed, and is deleted where ""
/// binds another (measured on MuJoCo 3.5.0: two geoms kept, the second
/// written `name=""`, of size 0.2, the one bound; review RL-12c4 RB-1). A
/// pair's geom "", a pair's geom not written, a spatial tendon's geom "".
#[test]
fn under_discardvisual_a_geom_written_empty_is_kept_only_where_it_is_bound() {
    for (doc, pair) in [
        (
            r#"<mujoco><compiler discardvisual="true"/><worldbody><body name="a"><joint/><geom name="" contype="0" conaffinity="0" size="0.1"/><geom name="" contype="0" conaffinity="0" size="0.2"/></body><body name="b" pos="1 0 1"><joint name="jb"/><geom name="gb" size="0.1"/><site name="sb"/></body></worldbody><contact><pair geom1="" geom2="gb"/></contact></mujoco>"#,
            true,
        ),
        (
            r#"<mujoco><compiler discardvisual="true"/><worldbody><body name="a"><joint/><geom name="" contype="0" conaffinity="0" size="0.1"/><geom name="" contype="0" conaffinity="0" size="0.2"/></body><body name="b" pos="1 0 1"><joint name="jb"/><geom name="gb" size="0.1"/><site name="sb"/></body></worldbody><contact><pair geom2="gb"/></contact></mujoco>"#,
            true,
        ),
        (
            r#"<mujoco><compiler discardvisual="true"/><worldbody><body name="a"><joint/><site name="sa"/><geom name="" contype="0" conaffinity="0" size="0.1"/><geom name="" contype="0" conaffinity="0" size="0.2"/></body><body name="b" pos="1 0 1"><joint name="jb"/><geom name="gb" size="0.1"/><site name="sb"/></body></worldbody><tendon><spatial><site site="sa"/><geom geom=""/><site site="sb"/></spatial></tendon></mujoco>"#,
            false,
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!(model.ngeom, 2, "{doc}");
        // The written size, parsed exactly on every platform.
        assert_eq!(model.geom_size[0].x.to_bits(), 0.2_f64.to_bits(), "{doc}");
        if pair {
            let pair = &model.contact_pairs[0];
            assert_eq!((pair.geom1, pair.geom2), (0, 1), "{doc}");
        } else {
            assert_eq!(model.wrap_objid, [0, 0, 1], "{doc}");
        }
    }
}

/// Under `fusestatic` and `discardvisual`, the geom a pair's "" binds once
/// fusion has moved the geoms is kept with its own mesh: `m1`'s geom, in the
/// moving body, where the last unnamed geom before fusion is `m2`'s, in a
/// static body fused into the world (measured on MuJoCo 3.5.0: one mesh,
/// `m1`, geom 0's, and a contact at the first step; review RL-12c4 RB-2).
/// With `discardvisual` alone "" binds `m2`'s geom, kept with `m2`.
#[test]
fn under_fusestatic_and_discardvisual_the_bound_geom_keeps_its_own_mesh() {
    for (doc, mesh) in [
        (
            r#"<mujoco><compiler fusestatic="true" discardvisual="true"/><option gravity="0 0 0"/><asset><mesh name="m1" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><mesh name="m2" vertex="0 0 0 2 0 0 0 2 0 0 0 2"/></asset><worldbody><body pos="0 1 1"><joint/><geom type="mesh" mesh="m1" contype="0" conaffinity="0"/></body><body pos="0 5 5"><geom type="mesh" mesh="m2" contype="0" conaffinity="0"/></body><body name="b" pos="0.1 1.1 1.1"><joint name="jb"/><geom name="gb" size="0.05" contype="0" conaffinity="0"/></body></worldbody><contact><pair geom1="" geom2="gb"/></contact></mujoco>"#,
            "m1",
        ),
        (
            r#"<mujoco><compiler discardvisual="true"/><option gravity="0 0 0"/><asset><mesh name="m1" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><mesh name="m2" vertex="0 0 0 2 0 0 0 2 0 0 0 2"/></asset><worldbody><body pos="0 1 1"><joint/><geom type="mesh" mesh="m1" contype="0" conaffinity="0"/></body><body pos="0 5 5"><geom type="mesh" mesh="m2" contype="0" conaffinity="0"/></body><body name="b" pos="0.1 1.1 1.1"><joint name="jb"/><geom name="gb" size="0.05" contype="0" conaffinity="0"/></body></worldbody><contact><pair geom1="" geom2="gb"/></contact></mujoco>"#,
            "m2",
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!((model.ngeom, model.nmesh), (2, 1), "{doc}");
        assert_eq!(model.mesh_name, [mesh], "{doc}");
        assert_eq!(model.geom_mesh[0], Some(0), "{doc}");
        let pair = &model.contact_pairs[0];
        assert_eq!((pair.geom1, pair.geom2), (0, 1), "{doc}");
    }
}

/// Under `discardvisual`, a geom of type `sdf` with a `<plugin>` that a
/// pair's "" binds is kept, as MuJoCo 3.5.0 keeps it (measured: three
/// geoms), and so refused, as every kept one is (registry
/// D-GEOM-SDF-PLUGIN); where "" binds a later geom it is deleted, and the
/// model loads (measured: two geoms).
#[test]
fn under_discardvisual_an_sdf_plugin_geom_an_empty_name_binds_is_refused() {
    let doc = r#"<mujoco><compiler discardvisual="true"/><extension><plugin plugin="mujoco.sdf.torus"><instance name="torus"><config key="radius1" value="0.35"/><config key="radius2" value="0.15"/></instance></plugin></extension><asset><mesh name="cube" vertex="-0.1 -0.1 -0.1 0.1 -0.1 -0.1 0.1 0.1 -0.1 -0.1 0.1 -0.1 -0.1 -0.1 0.1 0.1 -0.1 0.1 0.1 0.1 0.1 -0.1 0.1 0.1"/></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom name="gs" type="sphere" size="0.1"/><geom type="sdf" mesh="cube" contype="0" conaffinity="0"><plugin instance="torus"/></geom></body><body name="o" pos="2 0 1"><joint/><geom name="go" size="0.1"/></body></worldbody><contact><pair geom1="" geom2="go"/></contact></mujoco>"#;
    let Err(err) = load_model(doc) else {
        panic!("{doc}: loaded");
    };
    assert_eq!(
        err.to_string(),
        "not supported by sim-mjcf (valid in MuJoCo 3.5.0): a <plugin> on a geom of type sdf (registry D-GEOM-SDF-PLUGIN) (geom)",
        "{doc}"
    );
    let doc = r#"<mujoco><compiler discardvisual="true"/><extension><plugin plugin="mujoco.sdf.torus"><instance name="torus"><config key="radius1" value="0.35"/><config key="radius2" value="0.15"/></instance></plugin></extension><asset><mesh name="cube" vertex="-0.1 -0.1 -0.1 0.1 -0.1 -0.1 0.1 0.1 -0.1 -0.1 0.1 -0.1 -0.1 -0.1 0.1 0.1 -0.1 0.1 0.1 0.1 0.1 -0.1 0.1 0.1"/></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom type="sdf" mesh="cube" contype="0" conaffinity="0"><plugin instance="torus"/></geom><geom type="sphere" size="0.1" contype="0" conaffinity="0"/></body><body name="o" pos="2 0 1"><joint/><geom name="go" size="0.1"/></body></worldbody><contact><pair geom1="" geom2="go"/></contact></mujoco>"#;
    let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
    assert_eq!(model.ngeom, 2, "{doc}");
}

/// Under `fusestatic` and `discardvisual`, the geom a pair's "" binds is the
/// last unnamed one fusion leaves: here the `sdf` geom with a `<plugin>`,
/// moved past the fused body's `gx`, which is kept and so refused (registry
/// D-GEOM-SDF-PLUGIN). MuJoCo 3.5.0 binds by its index from before the
/// fusion, `gs`, and deletes the `sdf` geom (measured: three geoms, the pair
/// 1 and 2; registry D-FUSESTATIC-PAIR-GEOM).
#[test]
fn under_fusestatic_an_sdf_plugin_geom_an_empty_name_binds_is_refused() {
    let doc = r#"<mujoco><compiler fusestatic="true" discardvisual="true"/><extension><plugin plugin="mujoco.sdf.torus"><instance name="torus"><config key="radius1" value="0.35"/><config key="radius2" value="0.15"/></instance></plugin></extension><asset><mesh name="cube" vertex="-0.1 -0.1 -0.1 0.1 -0.1 -0.1 0.1 0.1 -0.1 -0.1 0.1 -0.1 -0.1 -0.1 0.1 0.1 -0.1 0.1 0.1 0.1 0.1 -0.1 0.1 0.1"/></asset><worldbody><body name="a" pos="0 0 1"><freejoint/><geom name="gs" type="sphere" size="0.1"/><geom type="sdf" mesh="cube" contype="0" conaffinity="0"><plugin instance="torus"/></geom></body><body pos="3 0 0"><geom name="gx" size="0.1"/></body><body name="o" pos="2 0 1"><joint/><geom name="go" size="0.1"/></body></worldbody><contact><pair geom1="" geom2="go"/></contact></mujoco>"#;
    let Err(err) = load_model(doc) else {
        panic!("{doc}: loaded");
    };
    assert_eq!(
        err.to_string(),
        "not supported by sim-mjcf (valid in MuJoCo 3.5.0): a <plugin> on a geom of type sdf (registry D-GEOM-SDF-PLUGIN) (geom)",
        "{doc}"
    );
}

/// Under `discardvisual`, a primitive fitted to a mesh that a pair's ""
/// binds is kept with that mesh, as MuJoCo 3.5.0 keeps the mesh of each geom
/// it marks not visual, of any type (`IndexAssets`,
/// `user_model.cc:1890-1895`; measured: one mesh, `t1`, and under
/// `fusestatic` `m1`, held by the box in both (`geom_dataid` 0, the sphere's
/// −1); the pair 0 and 1; review RL-12c4 FA-1).
#[test]
fn under_discardvisual_a_fitted_primitive_an_empty_name_binds_keeps_its_mesh() {
    for (doc, mesh) in [
        (
            r#"<mujoco><compiler discardvisual="true"/><asset><mesh name="t1" scale="1 1 1" vertex="0 0 0 1 0 0 0 1 0 0 0 1" face="0 2 1 0 1 3 0 3 2 1 2 3"/><mesh name="t2" scale="2 2 2" vertex="0 0 0 1 0 0 0 1 0 0 0 1" face="0 2 1 0 1 3 0 3 2 1 2 3"/><mesh name="t3" scale="3 3 3" vertex="0 0 0 1 0 0 0 1 0 0 0 1" face="0 2 1 0 1 3 0 3 2 1 2 3"/></asset><worldbody><geom type="box" mesh="t1" contype="0" conaffinity="0"/><body name="b" pos="1 0 1"><joint name="jb"/><geom name="gb" size="0.1"/><site name="sb"/></body></worldbody><contact><pair geom1="" geom2="gb"/></contact></mujoco>"#,
            "t1",
        ),
        (
            r#"<mujoco><compiler discardvisual="true" fusestatic="true"/><asset><mesh name="m1" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><mesh name="m2" vertex="0 0 0 2 0 0 0 2 0 0 0 2"/><mesh name="m3" vertex="0 0 0 3 0 0 0 3 0 0 0 3"/></asset><worldbody><body pos="0 1 1"><joint/><geom type="box" mesh="m1" contype="0" conaffinity="0"/></body><body pos="0 5 5"><geom type="mesh" mesh="m2" contype="0" conaffinity="0"/></body><body name="b" pos="1 0 1"><joint name="jb"/><geom name="gb" size="0.1"/><site name="sb"/></body></worldbody><contact><pair geom1="" geom2="gb"/></contact></mujoco>"#,
            "m1",
        ),
    ] {
        let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
        assert_eq!((model.ngeom, model.nmesh), (2, 1), "{doc}");
        assert_eq!(model.mesh_name, [mesh], "{doc}");
        assert_eq!(model.geom_mesh, [Some(0), None], "{doc}");
        let pair = &model.contact_pairs[0];
        assert_eq!((pair.geom1, pair.geom2), (0, 1), "{doc}");
    }
}

/// A pair's "" binds a flexcomp's vertex sphere where it is the last unnamed
/// geom, so the flat mesh `m` of the unnamed geom before it is not given a
/// hull, which MuJoCo 3.5.0 and this crate refuse to make (measured: six
/// geoms, the pair 0 and 5); with the flexcomp written first, "" binds `m`'s
/// geom and both refuse (review RL-12c4 FW SF1).
#[test]
fn a_pairs_empty_geom_can_bind_a_flexcomps_vertex_sphere() {
    let doc = r#"<mujoco><asset><mesh name="m" vertex="0 0 0  2 0 0  0 1 0  2 1 0" face="0 1 3  0 3 2" inertia="shell"/></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom name="s" type="sphere" size="0.1" pos="0 0 2" contype="0" conaffinity="0"/><geom type="mesh" mesh="m" contype="0" conaffinity="0"/></body><flexcomp name="f" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" pos="0 0 3" radius="0.01" dim="2"><contact vertcollide="true"/><edge equality="false"/></flexcomp></worldbody><contact><pair geom1="" geom2="s"/></contact></mujoco>"#;
    let model = load_model(doc).unwrap_or_else(|e| panic!("{doc}: {e}"));
    assert_eq!(model.ngeom, 6, "{doc}");
    let pair = &model.contact_pairs[0];
    assert_eq!((pair.geom1, pair.geom2), (0, 5), "{doc}");
    let doc = r#"<mujoco><asset><mesh name="m" vertex="0 0 0  2 0 0  0 1 0  2 1 0" face="0 1 3  0 3 2" inertia="shell"/></asset><worldbody><flexcomp name="f" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" pos="0 0 3" radius="0.01" dim="2"><contact vertcollide="true"/><edge equality="false"/></flexcomp><body name="b" pos="0 0 1"><freejoint/><geom name="s" type="sphere" size="0.1" pos="0 0 2" contype="0" conaffinity="0"/><geom type="mesh" mesh="m" contype="0" conaffinity="0"/></body></worldbody><contact><pair geom1="" geom2="s"/></contact></mujoco>"#;
    let Err(err) = load_model(doc) else {
        panic!("{doc}: loaded");
    };
    assert_eq!(err.to_string(), "mesh 'm': qhull error", "{doc}");
}

/// As [`a_pairs_empty_geom_can_bind_a_flexcomps_vertex_sphere`], the
/// flexcomp made from a mesh file, a square of two triangles (ledger L524;
/// measured on MuJoCo 3.5.0, 2026-12-10: six geoms, the pair 0 and 5; the
/// flexcomp first, "qhull error").
#[test]
fn a_pairs_empty_geom_can_bind_a_mesh_flexcomps_vertex_sphere() {
    let body = r#"<body name="b" pos="0 0 1"><freejoint/><geom name="s" type="sphere" size="0.1" pos="0 0 2" contype="0" conaffinity="0"/><geom type="mesh" mesh="m" contype="0" conaffinity="0"/></body>"#;
    let flexcomp = r#"<flexcomp name="f" type="mesh" file="sq.obj" pos="0 0 3" radius="0.01" dim="2"><contact vertcollide="true"/><edge equality="false"/></flexcomp>"#;
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("sq.obj"),
        "v 0 0 0\nv 0.1 0 0\nv 0 0.1 0\nv 0.1 0.1 0\nf 1 2 4\nf 1 4 3\n",
    )
    .unwrap();
    let load = |world: &str| {
        let path = dir.path().join("model.xml");
        std::fs::write(
            &path,
            format!(
                r#"<mujoco><asset><mesh name="m" vertex="0 0 0  2 0 0  0 1 0  2 1 0" face="0 1 3  0 3 2" inertia="shell"/></asset><worldbody>{world}</worldbody><contact><pair geom1="" geom2="s"/></contact></mujoco>"#
            ),
        )
        .unwrap();
        load_model_from_file(&path)
    };
    let model = load(&format!("{body}{flexcomp}")).unwrap();
    assert_eq!(model.ngeom, 6);
    let pair = &model.contact_pairs[0];
    assert_eq!((pair.geom1, pair.geom2), (0, 5));
    let Err(err) = load(&format!("{flexcomp}{body}")) else {
        panic!("loaded with the flexcomp first");
    };
    assert_eq!(err.to_string(), "mesh 'm': qhull error");
}
