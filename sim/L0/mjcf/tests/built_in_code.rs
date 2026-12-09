//! A model built in code, or read from `.mjb`, reaches the builder without the
//! reader: each test here parses a document both MuJoCo 3.5.0 and this crate
//! load, sets in code a value the reader refuses when it is written, and
//! builds the model (ledger L505). Where MuJoCo's compiler refuses the value
//! in a spec (`MjSpec` + `compile()`, measured 2026-12-08), the builder
//! refuses it in its compiler's words.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{
    MjcfJoint, MjcfModel, MjcfNumeric, MjcfText, MjcfTuple, MjcfTupleElement, SpatialPathElement,
    model_from_mjcf, parse_mjcf_str,
};

/// A body `b` with a hinge `j`, a geom `g` and a site `s`, beside a body `b2`
/// with a hinge `j2` and a site `s2`; a spatial tendon `ts` through `s` and
/// `s2`, and a fixed tendon `tf` of `j`.
const FIXTURE: &str = r#"<mujoco><worldbody><body name="b2" pos="0 0 2"><joint name="j2" type="hinge"/><geom size="0.1"/><site name="s2"/></body><body name="b" pos="0 0 1"><joint name="j" type="hinge"/><geom name="g" size="0.1"/><site name="s" pos="0 0 0.1"/></body></worldbody><tendon><spatial name="ts"><site site="s"/><site site="s2"/></spatial><fixed name="tf"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#;

/// The fixture's model with `set` applied, built: its refusal's words.
fn refusal(set: impl FnOnce(&mut MjcfModel)) -> String {
    let mut mjcf = parse_mjcf_str(FIXTURE).expect("the fixture parses");
    model_from_mjcf(&mjcf, None).expect("the fixture builds");
    set(&mut mjcf);
    model_from_mjcf(&mjcf, None)
        .expect_err("the value set in code is refused")
        .to_string()
}

fn numeric(name: &str, data: Vec<f64>) -> MjcfNumeric {
    MjcfNumeric {
        name: name.into(),
        data,
    }
}

fn text(name: &str, data: &str) -> MjcfText {
    MjcfText {
        name: name.into(),
        data: data.into(),
    }
}

fn tuple(name: &str, elements: usize) -> MjcfTuple {
    let element = MjcfTupleElement {
        objtype: "body".into(),
        objname: "b".into(),
    };
    MjcfTuple {
        name: name.into(),
        elements: vec![element; elements],
    }
}

/// Two numerics, or two tuples, of one name: MuJoCo's compiler refuses the
/// repeat ("Error: repeated name 'n' in numeric"); of two empty tuples of
/// one name it names the repeat before the empty tuple.
#[test]
fn a_repeated_numeric_or_tuple_name_is_refused() {
    let numerics = refusal(|m| m.numerics = vec![numeric("n", vec![1.0]), numeric("n", vec![2.0])]);
    assert_eq!(numerics, "repeated name 'n' in numeric");
    let tuples = refusal(|m| m.tuples = vec![tuple("t", 1), tuple("t", 1)]);
    assert_eq!(tuples, "repeated name 't' in tuple");
    let empty_tuples = refusal(|m| m.tuples = vec![tuple("t", 0), tuple("t", 0)]);
    assert_eq!(empty_tuples, "repeated name 't' in tuple");
}

/// A numeric with no data and an empty text, in MuJoCo's compiler's words
/// ("Error: numeric 'n' (id = 0): size cannot be zero").
#[test]
fn a_numeric_or_text_with_no_data_is_refused() {
    let numerics = refusal(|m| m.numerics = vec![numeric("n", vec![])]);
    assert_eq!(
        numerics,
        "numeric 'n' (id = 0): size cannot be zero (numeric 'n')"
    );
    let texts = refusal(|m| m.texts = vec![text("t", "")]);
    assert_eq!(texts, "text 't' (id = 0): size cannot be zero (text 't')");
}

/// A joint in the world body ("Error: joint found in world body").
#[test]
fn a_joint_in_the_world_body_is_refused() {
    let words = refusal(|m| {
        m.worldbody.joints.push(MjcfJoint {
            name: "wj".into(),
            ..MjcfJoint::default()
        });
    });
    assert_eq!(words, "joint found in world body");
}

/// A spatial tendon holding a joint and a fixed tendon holding a site: each
/// a wrap after the tendon's own, checked with them as MuJoCo's compiler
/// checks one path (measured on its spec, 2026-12-08: "Error: tendon 'ts (id
/// = 0)': joint wrap found in spatial path at pos 2", "Error: tendon 'tf' (id
/// = 1): spatial object found in fixed path at pos 1"; after one site, "at
/// pos 1"; a joint it does not hold, "Error: joint 'nope' not found in tendon
/// 0, wrap 2").
#[test]
fn a_tendon_holding_the_other_kinds_path_is_refused() {
    let refused = |set: fn(&mut MjcfModel), words: &str| assert_eq!(refusal(set), words);
    refused(
        |m| m.tendons[0].joints.push(("j".into(), 1.0)),
        "tendon 'ts (id = 0)': joint wrap found in spatial path at pos 2 (tendon 'ts')",
    );
    refused(
        |m| {
            m.tendons[0].path_elements.pop();
            m.tendons[0].joints.push(("j".into(), 1.0));
        },
        "tendon 'ts (id = 0)': joint wrap found in spatial path at pos 1 (tendon 'ts')",
    );
    refused(
        |m| m.tendons[0].joints.push(("nope".into(), 1.0)),
        "joint 'nope' not found in tendon 0, wrap 2 (tendon 'ts')",
    );
    refused(
        |m| {
            m.tendons[1]
                .path_elements
                .push(SpatialPathElement::Site { site: "s".into() });
        },
        "tendon 'tf' (id = 1): spatial object found in fixed path at pos 1 (tendon 'tf')",
    );
}

/// A tendon holding only the other kind's wraps, which MuJoCo's spec takes as
/// a tendon of that kind (its compiler takes a tendon's kind from its first
/// wrap, `user_objects.cc:6313`; measured 2026-12-08: two sites in a fixed
/// tendon, two joints in a spatial one, load; one site, "Error: tendon 'tf'
/// (id = 0): spatial path must contain at least two objects"), refused by
/// the kind it was given (registry D-CODE-BUILT).
#[test]
fn a_tendon_holding_only_the_other_kinds_path_is_refused() {
    let refused = |set: fn(&mut MjcfModel), words: &str| assert_eq!(refusal(set), words);
    refused(
        |m| {
            m.tendons[0].path_elements.clear();
            m.tendons[0].joints = vec![("j".into(), 1.0), ("j2".into(), 1.0)];
        },
        "tendon 'ts (id = 0)': joint wrap found in spatial path at pos 0 (tendon 'ts')",
    );
    refused(
        |m| {
            m.tendons[0].path_elements.clear();
            m.tendons[0].joints = vec![("j".into(), 1.0)];
        },
        "tendon 'ts' (id = 0): spatial path must contain at least two objects (tendon 'ts')",
    );
    refused(
        |m| {
            m.tendons[1].joints.clear();
            m.tendons[1].path_elements = vec![
                SpatialPathElement::Site { site: "s".into() },
                SpatialPathElement::Site { site: "s2".into() },
            ];
        },
        "tendon 'tf' (id = 1): spatial object found in fixed path at pos 0 (tendon 'tf')",
    );
}

/// A model read from `.mjb` meets the same check as one built in code.
#[cfg(feature = "mjb")]
#[test]
fn a_model_read_from_mjb_is_checked_as_one_built_in_code() {
    let mut mjcf = parse_mjcf_str(FIXTURE).expect("the fixture parses");
    mjcf.numerics = vec![numeric("n", vec![1.0]), numeric("n", vec![2.0])];
    let bytes = sim_mjcf::save_mjb_bytes(&mjcf).expect("saves");
    let read = sim_mjcf::load_mjb_bytes(&bytes).expect("loads");
    let words = model_from_mjcf(&read, None)
        .expect_err("refused")
        .to_string();
    assert_eq!(words, "repeated name 'n' in numeric");
}
