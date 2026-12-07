//! A reference written "" names the last unnamed object of its kind, as
//! MuJoCo 3.5.0's compiler finds it (`FindObject`: its map files every
//! object under its name, an unnamed one under "", the later over the
//! earlier; ledger L518), and none where the kind has none: an equality's
//! first body, site, joint or tendon, an exclude's bodies, a spatial
//! tendon's sites and geoms, a fixed tendon's joints. An equality's second
//! name "" is none, as an unwritten one is: a body's the world, a joint's or
//! a tendon's left out. Every document was measured on MuJoCo 3.5.0
//! (2026-12-07): its tree holds bodies `b1`, `b2` and an unnamed body (3),
//! sites `s1`, an unnamed one, `s2` and an unnamed one (3), geoms `g1`, `g2`
//! and an unnamed one (2), joints `j1`, `j2` and an unnamed one (2), tendons
//! `t1` and an unnamed one (1).

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_mjcf::load_model;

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
/// is MuJoCo's words, the third this crate's (ledger L516).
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
