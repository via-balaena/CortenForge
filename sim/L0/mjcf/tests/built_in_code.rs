//! A model built in code, or read from `.mjb`, reaches the builder without the
//! reader: each test here parses a document both MuJoCo 3.5.0 and this crate
//! load, sets in code a value the reader refuses when it is written, and
//! builds the model (ledger L505). Where MuJoCo's compiler checks the value
//! itself and refuses it in a spec (`MjSpec` + `compile()`, measured
//! 2026-12-08 and 2026-12-09), the builder refuses it in its compiler's words;
//! any other, one its compile goes on to fail on another check included (a
//! mass, its test step's "Nan, Inf or huge value in QACC"), in the reader's
//! words, located by its element and its body (registry D-CODE-BUILT names
//! what MuJoCo's spec loads).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Vector3, Vector4};
use sim_core::FlexBendingType;
use sim_mjcf::{
    FlexcompType, MjcfActuator, MjcfActuatorType, MjcfBody, MjcfCamera, MjcfDefault, MjcfFlexcomp,
    MjcfFrame, MjcfGeom, MjcfGeomDefaults, MjcfInertial, MjcfJoint, MjcfJointType, MjcfLight,
    MjcfMaterial, MjcfModel, MjcfNumeric, MjcfSite, MjcfSiteDefaults, MjcfText, MjcfTuple,
    MjcfTupleElement, SpatialPathElement, TfAuto, model_from_mjcf, parse_mjcf_str,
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

/// `set`'s refusal is `words`.
fn refused(set: fn(&mut MjcfModel), words: &str) {
    assert_eq!(refusal(set), words);
}

/// The fixture's body `b`.
fn b(m: &mut MjcfModel) -> &mut MjcfBody {
    &mut m.worldbody.children[1]
}

const ZERO: Vector4<f64> = Vector4::new(0.0, 0.0, 0.0, 0.0);
const TURN: Vector4<f64> = Vector4::new(0.0, 1.0, 0.0, 0.0);

const EULER: Option<Vector3<f64>> = Some(Vector3::new(0.0, 0.0, 90.0));
const AXISANGLE: Option<Vector4<f64>> = Some(Vector4::new(1.0, 0.0, 0.0, 90.0));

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

/// A joint in the world body ("Error: joint found in world body"), before
/// the names, as MuJoCo's compiler checks it first (measured on its spec,
/// review round 1: beside a repeated mesh name, that joint's words; without
/// the joint, "Error: repeated name 'm' in mesh").
#[test]
fn a_joint_in_the_world_body_is_refused() {
    let world_joint = |m: &mut MjcfModel| {
        m.worldbody.joints.push(MjcfJoint {
            name: "wj".into(),
            ..MjcfJoint::default()
        });
    };
    assert_eq!(refusal(world_joint), "joint found in world body");
    // Its numbers are not checked: the reader refuses the joint before
    // reading one (`parser::body`).
    let words = refusal(|m| {
        world_joint(m);
        m.worldbody.joints[0].damping = Some(f64::NAN);
    });
    assert_eq!(words, "joint found in world body");
    let words = refusal_in(MORE, |m| {
        let mesh = m.meshes[0].clone();
        m.meshes.push(mesh);
        world_joint(m);
    });
    assert_eq!(words, "joint found in world body");
}

/// A spatial tendon holding a joint and a fixed tendon holding a site: each
/// a wrap after the tendon's own, checked with them as MuJoCo's compiler
/// checks one path (measured on its spec, 2026-12-08: "Error: tendon 'ts (id
/// = 0)': joint wrap found in spatial path at pos 2", "Error: tendon 'tf' (id
/// = 1): spatial object found in fixed path at pos 1"; after one site, "at
/// pos 1"; a joint it does not hold, "Error: joint 'nope' not found in tendon
/// 0, wrap 2"). A fixed tendon's path element is looked up first, as
/// MuJoCo's compiler looks up every wrap before it checks the kind (measured
/// on its spec, review round 1: "Error: site 'nope' not found in wrap 1",
/// "Error: geom 'nope' not found in tendon 1, wrap 1", "Error: pulley has
/// negative divisor in tendon 1, wrap 1"; a pulley of divisor 1, "spatial
/// object found in fixed path at pos 1").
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
    let fixed =
        |element: SpatialPathElement| refusal(move |m| m.tendons[1].path_elements.push(element));
    assert_eq!(
        fixed(SpatialPathElement::Site {
            site: "nope".into()
        }),
        "site 'nope' not found in wrap 1 (tendon 'tf')",
    );
    assert_eq!(
        fixed(SpatialPathElement::Geom {
            geom: "nope".into(),
            sidesite: None
        }),
        "geom 'nope' not found in tendon 1, wrap 1 (tendon 'tf')",
    );
    assert_eq!(
        fixed(SpatialPathElement::Pulley { divisor: -1.0 }),
        "pulley has negative divisor in tendon 1, wrap 1 (tendon 'tf')",
    );
    assert_eq!(
        fixed(SpatialPathElement::Pulley { divisor: 1.0 }),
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

/// A zero `quat`, or more than one orientation, on a body, geom, site,
/// inertial, frame (and what it holds), camera or flexcomp, as the reader
/// refuses it written: a zero `quat` first, then the orientations in its
/// order (`quat`, `axisangle`, `xyaxes`, `zaxis`, `euler`). A `quat` a model
/// holds as a value is written where it is not the identity, which the reader
/// leaves unwritten; an inertial's is counted only where zero
/// ([`one_orientation_is_taken`]).
#[test]
fn an_orientation_the_reader_refuses_is_refused() {
    refused(
        |m| b(m).quat = ZERO,
        "invalid quat on <body>: zero quaternion is not allowed (body 'b')",
    );
    refused(
        |m| (b(m).quat, b(m).euler) = (TURN, EULER),
        "<body> may set only one of: quat, euler (body 'b')",
    );
    refused(
        |m| b(m).geoms[0].quat = Some(ZERO),
        "invalid quat on <geom>: zero quaternion is not allowed (geom 'g' in body 'b')",
    );
    refused(
        |m| {
            (b(m).geoms[0].quat, b(m).geoms[0].euler) =
                (Some(Vector4::new(1.0, 0.0, 0.0, 0.0)), EULER);
        },
        "<geom> may set only one of: quat, euler (geom 'g' in body 'b')",
    );
    refused(
        |m| (b(m).sites[0].axisangle, b(m).sites[0].euler) = (AXISANGLE, EULER),
        "<site> may set only one of: axisangle, euler (site 's' in body 'b')",
    );
    refused(
        |m| {
            b(m).inertial = Some(MjcfInertial {
                quat: ZERO,
                mass: 1.0,
                diaginertia: Some(Vector3::new(1.0, 1.0, 1.0)),
                ..MjcfInertial::default()
            });
        },
        "invalid quat on <inertial>: zero quaternion is not allowed (inertial in body 'b')",
    );
    refused(
        |m| {
            let frame = MjcfFrame {
                name: Some("f".into()),
                quat: ZERO,
                ..MjcfFrame::default()
            };
            b(m).frames.push(frame);
        },
        "invalid quat on <frame>: zero quaternion is not allowed (frame 'f' in body 'b')",
    );
    refused(
        |m| {
            let geom = MjcfGeom {
                name: Some("fg".into()),
                quat: Some(ZERO),
                ..MjcfGeom::default()
            };
            let frame = MjcfFrame {
                geoms: vec![geom],
                ..MjcfFrame::default()
            };
            b(m).frames.push(frame);
        },
        "invalid quat on <geom>: zero quaternion is not allowed (geom 'fg' in body 'b')",
    );
    refused(
        |m| {
            let camera = MjcfCamera {
                name: "c".into(),
                xyaxes: Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
                euler: EULER,
                ..MjcfCamera::default()
            };
            b(m).cameras.push(camera);
        },
        "<camera> may set only one of: xyaxes, euler (camera 'c' in body 'b')",
    );
    refused(
        |m| {
            let flexcomp = MjcfFlexcomp {
                name: "fc".into(),
                axisangle: AXISANGLE,
                euler: EULER,
                ..MjcfFlexcomp::default()
            };
            m.worldbody.flexcomps.push(flexcomp);
        },
        "<flexcomp> may set only one of: axisangle, euler (flex 'fc' in body 'world')",
    );
}

/// The same on a class's geom, site and camera (the top-level class, `main`).
#[test]
fn a_classs_orientation_the_reader_refuses_is_refused() {
    refused(
        |m| {
            let geom = MjcfGeomDefaults {
                quat: Some(ZERO),
                ..MjcfGeomDefaults::default()
            };
            m.defaults.push(MjcfDefault {
                class: "main".into(),
                geom: Some(geom),
                ..MjcfDefault::default()
            });
        },
        "invalid quat on <geom>: zero quaternion is not allowed (default 'main')",
    );
    refused(
        |m| {
            let site = MjcfSiteDefaults {
                quat: Some(TURN),
                zaxis: Some(Vector3::z()),
                ..MjcfSiteDefaults::default()
            };
            m.defaults.push(MjcfDefault {
                class: "main".into(),
                site: Some(site),
                ..MjcfDefault::default()
            });
        },
        "<site> may set only one of: quat, zaxis (default 'main')",
    );
    refused(
        |m| {
            let camera = MjcfCamera {
                axisangle: AXISANGLE,
                zaxis: Some(Vector3::z()),
                ..MjcfCamera::default()
            };
            m.defaults.push(MjcfDefault {
                class: "main".into(),
                camera: Some(camera),
                ..MjcfDefault::default()
            });
        },
        "<camera> may set only one of: axisangle, zaxis (default 'main')",
    );
}

/// One orientation is taken: a body's `quat` left the identity beside an
/// `euler`, as the reader leaves it beside a written `euler`; an inertial's
/// `quat` beside an alternative or a `fullinertia`, which a body's second
/// `<inertial>`, read onto its first, can leave in a read model
/// (`repeated_sections.rs`).
#[test]
fn one_orientation_is_taken() {
    let mut mjcf = parse_mjcf_str(FIXTURE).expect("the fixture parses");
    b(&mut mjcf).euler = EULER;
    model_from_mjcf(&mjcf, None).expect("a body's euler beside its identity quat loads");
    for (euler, fullinertia, diaginertia) in [
        (EULER, None, Some(Vector3::new(1.0, 1.0, 1.0))),
        (None, Some([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]), None),
    ] {
        let mut mjcf = parse_mjcf_str(FIXTURE).expect("the fixture parses");
        b(&mut mjcf).inertial = Some(MjcfInertial {
            quat: TURN,
            euler,
            mass: 1.0,
            diaginertia,
            fullinertia,
            ..MjcfInertial::default()
        });
        model_from_mjcf(&mjcf, None)
            .expect("an inertial's quat beside an alternative or a fullinertia loads");
    }
}

/// The world body takes no attribute and no inertial, as MuJoCo's reader
/// takes none, and no `<plugin>`, which this crate's reader does not read
/// (its words for one written); its joints:
/// [`a_joint_in_the_world_body_is_refused`]. A number no attribute writes is
/// checked on it as on every body.
#[test]
#[expect(
    clippy::default_trait_access,
    reason = "sim-mjcf does not export MjcfPluginRef"
)]
fn the_world_body_takes_no_attribute_or_inertial() {
    let sets: [fn(&mut MjcfModel); 15] = [
        // A number the reader refuses: the attribute is refused first, as
        // the reader refuses it before reading a number.
        |m| m.worldbody.pos = Vector3::new(f64::NAN, 0.0, 0.0),
        |m| m.worldbody.gravcomp = Some(f64::INFINITY),
        |m| m.worldbody.name = "w".into(),
        |m| m.worldbody.name = String::new(),
        |m| m.worldbody.pos = Vector3::new(1.0, 0.0, 0.0),
        |m| m.worldbody.quat = TURN,
        |m| m.worldbody.axisangle = AXISANGLE,
        |m| m.worldbody.xyaxes = Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
        |m| m.worldbody.zaxis = Some(Vector3::z()),
        |m| m.worldbody.euler = EULER,
        |m| m.worldbody.childclass = Some("main".into()),
        |m| m.worldbody.mocap = true,
        |m| m.worldbody.sleep = Some("never".into()),
        |m| m.worldbody.gravcomp = Some(1.0),
        |m| m.worldbody.user = vec![1.0],
    ];
    for set in sets {
        refused(set, "World body cannot have attributes");
    }
    for mass in [1.0, f64::NAN] {
        let words = refusal(|m| {
            m.worldbody.inertial = Some(MjcfInertial {
                mass,
                diaginertia: Some(Vector3::new(1.0, 1.0, 1.0)),
                ..MjcfInertial::default()
            });
        });
        assert_eq!(words, "World body cannot have inertia", "mass {mass}");
    }
    let words = refusal(|m| m.worldbody.plugin = Some(Default::default()));
    assert_eq!(
        words,
        "not supported by sim-mjcf (valid in MuJoCo 3.5.0): <plugin> in <worldbody> \
         (registry D-UNREAD-ELEMENT)"
    );
    let written = FIXTURE.replace(
        "<worldbody>",
        r#"<worldbody><plugin plugin="mujoco.elasticity.cable"/>"#,
    );
    let read = parse_mjcf_str(&written).expect_err("the reader refuses it");
    assert!(read.to_string().starts_with(&words), "{read}");
    refused(
        |m| m.worldbody.pose_as_written = Some((Vector3::new(f64::NAN, 0.0, 0.0), TURN)),
        "pose_as_written on <body> is not finite (NaN) (body 'world')",
    );
    refused(
        |m| m.worldbody.quat_as_written = Some(Vector4::new(f64::NAN, 0.0, 0.0, 0.0)),
        "quat_as_written on <body> is not finite (NaN) (body 'world')",
    );
}

/// A body `b` with hinges `j1` and `j2`, a geom and a camera `c`; a grid
/// flexcomp `f` with an edge equality in the world body and one `g` with a
/// stretch elasticity in a body `h`; a cable flex `cable` of three bodies;
/// fixed tendons `t1` of `j1` and `t2` of `j2` and a joint and a tendon
/// equality between each pair; a motor on `j1`; a frame sensor; a mesh `m`
/// and a texture `t`; a cable plugin's instance `i` with one config key; and
/// the main class's mesh, motor and camera.
const MORE: &str = r#"<mujoco><extension><plugin plugin="mujoco.elasticity.cable"><instance name="i"><config key="twist" value="1"/></instance></plugin></extension><default><mesh scale="1 1 1"/><motor ctrlrange="-1 1"/><camera fovy="45"/></default><asset><mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><texture name="t" type="2d" builtin="checker" width="8" height="8"/></asset><worldbody><body name="b" pos="0 0 1"><joint name="j1" type="hinge"/><joint name="j2" type="hinge" axis="1 0 0"/><geom size="0.1"/><camera name="c"/></body><flexcomp name="f" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2"><edge equality="true"/></flexcomp><body name="h" pos="0 0 4"><flexcomp name="g" type="grid" count="3 3 1" spacing="0.1 0.1 0.1" dim="2"><elasticity young="100" elastic2d="stretch"/></flexcomp></body><body name="v0" pos="0 0 3"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body><body name="v1" pos="0.5 0 3"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body><body name="v2" pos="1 0 3"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body></worldbody><deformable><flex name="cable" dim="1" body="v0 v1 v2" element="0 1 1 2"/></deformable><tendon><fixed name="t1"><joint joint="j1" coef="1"/></fixed><fixed name="t2"><joint joint="j2" coef="1"/></fixed></tendon><equality><joint joint1="j1" joint2="j2"/><tendon tendon1="t1" tendon2="t2"/></equality><actuator><motor joint="j1"/></actuator><sensor><framepos objtype="body" objname="b"/></sensor></mujoco>"#;

/// [`MORE`]'s model with `set` applied, built: its refusal's words.
fn more_refusal(set: impl FnOnce(&mut MjcfModel)) -> String {
    refusal_in(MORE, set)
}

/// `fixture`'s model, which builds, with `set` applied, built: its refusal's
/// words.
fn refusal_in(fixture: &str, set: impl FnOnce(&mut MjcfModel)) -> String {
    let mut mjcf = parse_mjcf_str(fixture).expect("the fixture parses");
    model_from_mjcf(&mjcf, None).expect("the fixture builds");
    set(&mut mjcf);
    model_from_mjcf(&mjcf, None)
        .expect_err("the value set in code is refused")
        .to_string()
}

/// `set`'s refusal of [`MORE`] is `words`.
fn more_refused(set: fn(&mut MjcfModel), words: &str) {
    assert_eq!(more_refusal(set), words);
}

/// `set` on `fixture` loads: a value the reader takes.
fn taken(fixture: &str, set: fn(&mut MjcfModel)) {
    let mut mjcf = parse_mjcf_str(fixture).expect("the fixture parses");
    set(&mut mjcf);
    if let Err(e) = model_from_mjcf(&mjcf, None) {
        panic!("a value the reader takes is refused: {e}");
    }
}

/// The compiler's, option's, size's and statistic's values the reader
/// refuses, and a numeric's size; a bounded one beside the nearest value
/// the reader takes.
#[test]
fn a_setting_the_reader_refuses_is_refused() {
    refused(
        |m| m.compiler.eulerseq = "xy".into(),
        "invalid eulerseq on <compiler>: euler format must have length 3",
    );
    refused(
        |m| m.option.actuatorgroupdisable = 1 << 31,
        "invalid actuatorgroupdisable on <option>: group 31 is not in 0..=30",
    );
    taken(FIXTURE, |m| m.option.actuatorgroupdisable = 1 << 30);
    refused(
        |m| m.statistic.extent = Some(0.0),
        "invalid extent on <statistic>: extent must be strictly positive",
    );
    taken(FIXTURE, |m| m.statistic.extent = Some(1e-3));
    refused(
        |m| m.nuser_cam = -2,
        "invalid nuser_cam on <size>: must be >= -1, got -2",
    );
    refused(
        |m| m.numerics = vec![numeric("n", vec![0.0; 501])],
        "invalid size on <numeric>: custom field size must be between 1 and 500 (numeric 'n')",
    );
    taken(FIXTURE, |m| m.numerics = vec![numeric("n", vec![0.0; 500])]);
}

/// A class's values the reader refuses: its mesh's `maxhullvert`, its
/// camera's `fovy` beside a `sensorsize`, an actuator element twice.
#[test]
fn a_classs_value_the_reader_refuses_is_refused() {
    more_refused(
        |m| m.defaults[0].mesh.as_mut().unwrap().maxhullvert = Some(3),
        "invalid maxhullvert on <mesh>: maxhullvert must be larger than 3 (default 'main')",
    );
    more_refused(
        |m| m.defaults[0].camera.as_mut().unwrap().sensorsize = Some([0.01, 0.01]),
        "invalid fovy on <camera>: either 'fovy' or 'sensorsize' attribute can be specified, not both (default 'main')",
    );
    more_refused(
        |m| {
            let motor = m.defaults[0].actuators[0].clone();
            m.defaults[0].actuators.push(motor);
        },
        "element <motor> written more than once in <default> (default 'main')",
    );
}

/// An asset's value the reader refuses: a mesh's `maxhullvert` 0 to 3 or
/// below -1, a texture's `gridlayout` past 12 letters or not of `gridsize`'s
/// count.
#[test]
fn an_assets_value_the_reader_refuses_is_refused() {
    for maxhullvert in [3, 0, -2] {
        assert_eq!(
            more_refusal(|m| m.meshes[0].maxhullvert = Some(maxhullvert)),
            "invalid maxhullvert on <mesh>: maxhullvert must be larger than 3 (mesh 'm')",
        );
    }
    taken(MORE, |m| m.meshes[0].maxhullvert = Some(4));
    taken(MORE, |m| m.meshes[0].maxhullvert = Some(-1));
    more_refused(
        |m| m.textures[0].gridlayout = "RLUDFBRLUDFB.".into(),
        "invalid gridlayout on <texture>: gridlayout length cannot exceed 12 characters (texture 't')",
    );
    more_refused(
        |m| m.textures[0].gridlayout = "RL".into(),
        "invalid gridlayout on <texture>: gridlayout length must match gridsize (texture 't')",
    );
}

/// A camera's `fovy` beside its `sensorsize`, a flexcomp's stretch beside
/// an edge equality and a dim-3 mesh flexcomp with no `origin`, a body's
/// plugin's config, a flex's bending model with no bending `elastic2d`.
#[test]
fn a_bodys_element_the_reader_refuses_is_refused() {
    more_refused(
        |m| {
            let camera = &mut m.worldbody.children[0].cameras[0];
            (camera.fovy, camera.sensorsize) = (Some(45.0), Some([0.01, 0.01]));
        },
        "invalid fovy on <camera>: either 'fovy' or 'sensorsize' attribute can be specified, not both (camera 'c' in body 'b')",
    );
    more_refused(
        |m| {
            let stretch = m.worldbody.children[1].flexcomps[0].flex.elastic2d;
            m.worldbody.flexcomps[0].flex.elastic2d = stretch;
        },
        "invalid elastic2d on <flexcomp>: elasticity and edge constraints cannot both be present (flex 'f' in body 'world')",
    );
    more_refused(
        |m| {
            let f = &mut m.worldbody.flexcomps[0];
            (f.kind, f.dim, f.origin) = (FlexcompType::Mesh, 3, None);
        },
        "invalid origin on <flexcomp>: origin must be specified for mesh flexcomps if dim=3 (flex 'f' in body 'world')",
    );
    more_refused(
        |m| m.flex[0].bending_model = sim_core::FlexBendingType::Bridson,
        "invalid bending_model on <elasticity>: a bending model needs elastic2d bend or both (flex 'cable')",
    );
}

/// A plugin's config the reader refuses: a key written twice, in an
/// extension's instance or a body's plugin, and a body's config beside the
/// instance it names.
#[test]
#[expect(
    clippy::default_trait_access,
    reason = "sim-mjcf does not export MjcfPluginRef"
)]
fn a_plugins_config_the_reader_refuses_is_refused() {
    more_refused(
        |m| {
            let config = &mut m.extensions[0].plugins[0].instances[0].config;
            config.push(config[0].clone());
        },
        "invalid key on <config>: duplicate config key: twist (plugin 'i')",
    );
    for (instance, twice, words) in [
        (
            Some("i"),
            false,
            "plugin configuration attributes cannot be used in an element that references a predefined plugin instance (plugin in body 'b')",
        ),
        (
            None,
            true,
            "invalid key on <config>: duplicate config key: twist (plugin in body 'b')",
        ),
    ] {
        let refusal = more_refusal(|m| {
            let mut config = m.extensions[0].plugins[0].instances[0].config.clone();
            if twice {
                config.push(config[0].clone());
            }
            let body = &mut m.worldbody.children[0];
            body.plugin = Some(Default::default());
            let plugin = body.plugin.as_mut().unwrap();
            plugin.plugin = "mujoco.elasticity.cable".into();
            plugin.instance = instance.map(Into::into);
            plugin.config = config;
        });
        assert_eq!(refusal, words);
    }
}

/// A joint equality's `polycoef` past 11 coefficients, a tendon equality's
/// past 5, each beside the longest the reader takes.
#[test]
fn an_equalitys_polycoef_the_reader_refuses_is_refused() {
    more_refused(
        |m| m.equality.joints[0].polycoef = vec![0.0; 12],
        "expected at most 11 values, found 12 in attribute 'polycoef' on <joint> (equality)",
    );
    taken(MORE, |m| m.equality.joints[0].polycoef = vec![0.0; 11]);
    more_refused(
        |m| m.equality.tendons[0].polycoef = vec![0.0; 6],
        "expected at most 5 values, found 6 in attribute 'polycoef' on <tendon> (equality)",
    );
    taken(MORE, |m| m.equality.tendons[0].polycoef = vec![0.0; 5]);
}

/// An actuator's `cranklength` or `slidersite` without a slider-crank, its
/// `refsite` without a site target, and two targets, as the reader checks
/// each actuator's targets as it reads it: before a later check of an
/// earlier actuator's (an empty target, refused as MuJoCo's compiler
/// refuses it).
#[test]
fn an_actuators_targets_the_reader_refuses_are_refused() {
    more_refused(
        |m| m.actuators[0].cranklength = Some(1.0),
        "cranklength and slidersite can only be used in slidercrank transmission (actuator #0)",
    );
    more_refused(
        |m| m.actuators[0].slidersite = Some("s".into()),
        "cranklength and slidersite can only be used in slidercrank transmission (actuator #0)",
    );
    more_refused(
        |m| m.actuators[0].refsite = Some("s".into()),
        "refsite can only be used with site transmission (actuator #0)",
    );
    more_refused(
        |m| m.actuators[0].tendon = Some("t1".into()),
        "actuator can have at most one of transmission target (actuator #0)",
    );
    more_refused(
        |m| {
            let mut second = m.actuators[0].clone();
            second.cranklength = Some(1.0);
            m.actuators[0].joint = Some(String::new());
            m.actuators.push(second);
        },
        "cranklength and slidersite can only be used in slidercrank transmission (actuator #1)",
    );
}

/// A sensor's `reftype` of a type MuJoCo does not know with no `refname`,
/// refused as the reader refuses any `reftype` with none, in its words (the
/// document written so, read, gives the same); one MuJoCo knows its compiler
/// refuses in its words.
#[test]
fn a_sensors_unknown_reftype_with_no_refname_is_refused() {
    let words = "required attribute missing: 'refname' on <sensor> (sensor #0)";
    more_refused(|m| m.sensors[0].reftype = Some("nothing".into()), words);
    let written = MORE.replace(r#"objname="b"/>"#, r#"objname="b" reftype="nothing"/>"#);
    assert_ne!(written, MORE);
    let read = sim_mjcf::load_model(&written).expect_err("the reader refuses it");
    assert_eq!(read.to_string(), words);
    more_refused(
        |m| m.sensors[0].reftype = Some("body".into()),
        "missing name of reference frame object in sensor (sensor #0)",
    );
}

/// An attribute an actuator's kind does not take, set in code on an element
/// or a class's, refused as MuJoCo 3.5.0's schema refuses it written (with
/// this crate's extensions); beside them, what the kind takes loads.
#[test]
fn an_actuators_attribute_its_kind_does_not_take_is_refused() {
    more_refused(
        |m| m.actuators[0].actlimited = Some(TfAuto::False),
        "unrecognized attribute 'actlimited' on <motor> (actuator #0)",
    );
    more_refused(
        |m| m.actuators[0].kp = Some(1.0),
        "unrecognized attribute 'kp' on <motor> (actuator #0)",
    );
    more_refused(
        |m| {
            let a = &mut m.actuators[0];
            a.actuator_type = MjcfActuatorType::IntVelocity;
            a.actrange = Some((-1.0, 1.0));
            a.actlimited = Some(TfAuto::True);
        },
        "unrecognized attribute 'actlimited' on <intvelocity> (actuator #0)",
    );
    more_refused(
        |m| {
            m.actuators[0].actuator_type = MjcfActuatorType::Damper;
            m.actuators[0].ctrllimited = Some(TfAuto::True);
        },
        "unrecognized attribute 'ctrllimited' on <damper> (actuator #0)",
    );
    more_refused(
        |m| {
            m.actuators[0].actuator_type = MjcfActuatorType::Muscle;
            m.actuators[0].timeconst = Some(0.1);
        },
        "expected exactly 2 values, found 1 in attribute 'timeconst' on <muscle> (actuator #0)",
    );
    more_refused(
        |m| {
            m.actuators[0].actuator_type = MjcfActuatorType::Position;
            m.actuators[0].muscle_timeconst = Some((0.01, 0.04));
        },
        "expected exactly 1 values, found 2 in attribute 'timeconst' on <position> (actuator #0)",
    );
    more_refused(
        |m| {
            m.actuators[0].actuator_type = MjcfActuatorType::Cylinder;
            m.actuators[0].muscle_timeconst = Some((0.01, 0.04));
        },
        "expected exactly 1 values, found 2 in attribute 'timeconst' on <cylinder> (actuator #0)",
    );
    // On a kind whose schema takes no `timeconst`, either form is an attribute
    // it does not take (the fix-diff review).
    more_refused(
        |m| m.actuators[0].muscle_timeconst = Some((0.01, 0.04)),
        "unrecognized attribute 'timeconst' on <motor> (actuator #0)",
    );
    more_refused(
        |m| m.defaults[0].actuators[0].muscle_timeconst = Some((0.01, 0.04)),
        "unrecognized attribute 'timeconst' on <motor> (default 'main')",
    );
    // The reader's words for the same written (review round 1, RA-5).
    for (written, words) in [
        (
            r#"<muscle joint="j1" timeconst="0.1"/>"#,
            "expected exactly 2 values, found 1 in attribute 'timeconst' on <muscle>",
        ),
        (
            r#"<position joint="j1" timeconst="0.01 0.04"/>"#,
            "expected exactly 1 values, found 2 in attribute 'timeconst' on <position>",
        ),
        (
            r#"<cylinder joint="j1" timeconst="0.01 0.04"/>"#,
            "expected exactly 1 values, found 2 in attribute 'timeconst' on <cylinder>",
        ),
        (
            r#"<motor joint="j1" timeconst="0.01 0.04"/>"#,
            "unrecognized attribute 'timeconst' on <motor>",
        ),
    ] {
        let read = parse_mjcf_str(&MORE.replace(r#"<motor joint="j1"/>"#, written))
            .expect_err("the reader refuses it");
        assert!(read.to_string().starts_with(words), "{read}");
    }
    more_refused(
        |m| m.defaults[0].actuators[0].joint = Some("j1".into()),
        "unrecognized attribute 'joint' on <motor> (default 'main')",
    );
    more_refused(
        |m| m.defaults[0].actuators[0].name = "a".into(),
        "unrecognized attribute 'name' on <motor> (default 'main')",
    );
    taken(MORE, |m| m.actuators[0].ctrllimited = Some(TfAuto::True));
    taken(MORE, |m| {
        let a = &mut m.actuators[0];
        a.actuator_type = MjcfActuatorType::IntVelocity;
        a.actrange = Some((-1.0, 1.0));
    });
    taken(MORE, |m| m.defaults[0].actuators[0].group = Some(1));
}

/// A joint's attribute its element does not take, set in code, refused as
/// MuJoCo 3.5.0's schema refuses it written (review round 1, RA-1): a
/// `<freejoint>` takes only `name`, `group` and `align`, its type free, and a
/// `<joint>` no `align`. MuJoCo's spec compiles a free joint's damping, kept,
/// and its `align`, which moves the body (registry D-CODE-BUILT). Beside
/// them, what each takes loads, a `<freejoint>` holding no type among them.
#[test]
fn a_joints_attribute_its_element_does_not_take_is_refused() {
    /// The fixture's hinge `j` made a `<freejoint>`'s.
    fn free(m: &mut MjcfModel) -> &mut MjcfJoint {
        let joint = &mut b(m).joints[0];
        joint.freejoint = true;
        joint.joint_type = Some(MjcfJointType::Free);
        joint
    }
    let at = "(joint 'j' in body 'b')";
    let words = |attribute: &str, element: &str| {
        format!("unrecognized attribute '{attribute}' on <{element}> {at}")
    };
    assert_eq!(
        refusal(|m| free(m).damping = Some(1.0)),
        words("damping", "freejoint")
    );
    assert_eq!(
        refusal(|m| free(m).armature = Some(0.5)),
        words("armature", "freejoint")
    );
    assert_eq!(
        refusal(|m| free(m).class = Some("nope".into())),
        words("class", "freejoint")
    );
    assert_eq!(
        refusal(|m| free(m).pos = Some(Vector3::x())),
        words("pos", "freejoint")
    );
    assert_eq!(
        refusal(|m| free(m).user = vec![1.0]),
        words("user", "freejoint")
    );
    assert_eq!(
        refusal(|m| free(m).joint_type = Some(MjcfJointType::Hinge)),
        words("type", "freejoint")
    );
    assert_eq!(
        refusal(|m| {
            let joint = &mut b(m).joints[0];
            joint.joint_type = Some(MjcfJointType::Free);
            joint.align = Some(TfAuto::True);
        }),
        words("align", "joint")
    );
    taken(FIXTURE, |m| {
        let joint = free(m);
        joint.align = Some(TfAuto::True);
        joint.group = Some(1);
    });
    taken(FIXTURE, |m| free(m).joint_type = None);
    taken(FIXTURE, |m| b(m).joints[0].damping = Some(1.0));
}

/// A `<general>` of a class `u` that no element takes: a class keeps one
/// actuator default, which an element of any kind taking the class reads
/// (`MjcfDefault::actuators`), so the main class's would be [`MORE`]'s
/// `<motor>`'s.
fn unused_general(m: &mut MjcfModel) -> &mut MjcfActuator {
    m.defaults.push(MjcfDefault {
        class: "u".into(),
        parent_class: Some(String::new()),
        actuators: vec![MjcfActuator {
            actuator_type: MjcfActuatorType::General,
            ..MjcfActuator::default()
        }],
        ..MjcfDefault::default()
    });
    &mut m.defaults.last_mut().unwrap().actuators[0]
}

/// A keyword the reader reads as text and does not know, set in code on an
/// element or a class's (review round 1, RV-S1, RK-a), refused in the
/// reader's words for it written: an actuator's `interp` and a `<general>`'s
/// types, a sensor's `interp`, a site's `type`, a body's `sleep`, a flex's and
/// a flexcomp's `selfcollide` (on its `<contact>`); a class's where no element
/// takes it too. Beside them, a keyword the reader knows loads.
#[test]
fn a_keyword_the_reader_does_not_know_is_refused() {
    let bogus = |element: &str, attribute: &str, at: &str| {
        format!("invalid keyword \"bogus\" in attribute '{attribute}' on <{element}> {at}")
    };
    let class = "(default 'main')";
    assert_eq!(
        more_refusal(|m| unused_general(m).interp = Some("bogus".into())),
        bogus("general", "interp", "(default 'u')")
    );
    assert_eq!(
        more_refusal(|m| unused_general(m).gaintype = Some("bogus".into())),
        bogus("general", "gaintype", "(default 'u')")
    );
    assert_eq!(
        more_refusal(|m| {
            m.defaults[0].site = Some(MjcfSiteDefaults {
                site_type: Some("bogus".into()),
                ..MjcfSiteDefaults::default()
            });
        }),
        bogus("site", "type", class)
    );
    assert_eq!(
        more_refusal(|m| m.actuators[0].interp = Some("bogus".into())),
        bogus("motor", "interp", "(actuator #0)")
    );
    assert_eq!(
        more_refusal(|m| m.sensors[0].interp = Some("bogus".into())),
        bogus("framepos", "interp", "(sensor #0)")
    );
    assert_eq!(
        refusal(|m| b(m).sites[0].site_type = Some("bogus".into())),
        bogus("site", "type", "(site 's' in body 'b')")
    );
    assert_eq!(
        refusal(|m| b(m).sleep = Some("bogus".into())),
        bogus("body", "sleep", "(body 'b')")
    );
    assert_eq!(
        more_refusal(|m| m.flex[0].selfcollide = Some("bogus".into())),
        bogus("contact", "selfcollide", "(flex 'cable')")
    );
    assert_eq!(
        more_refusal(|m| g(m).flex.selfcollide = Some("bogus".into())),
        bogus("contact", "selfcollide", "(flex 'g' in body 'h')")
    );
    // Of a `<general>`'s types MuJoCo's reader reads `dyntype` first
    // (`xml_native_reader.cc:2375-2381`; the fix-diff review), and so does
    // this crate's, written.
    assert_eq!(
        more_refusal(|m| {
            let a = &mut m.actuators[0];
            a.actuator_type = MjcfActuatorType::General;
            a.gaintype = Some("bogus".into());
            a.dyntype = Some("bogus".into());
        }),
        bogus("general", "dyntype", "(actuator #0)")
    );
    let read = parse_mjcf_str(&MORE.replace(
        r#"<motor joint="j1"/>"#,
        r#"<general joint="j1" gaintype="bogus" dyntype="bogus"/>"#,
    ))
    .expect_err("the reader refuses it")
    .to_string();
    assert!(
        read.starts_with(bogus("general", "dyntype", "").trim_end()),
        "{read}"
    );
    // A nested class without a name, which only code makes (the builder
    // refuses it later), is located by its place among the classes.
    assert_eq!(
        more_refusal(|m| {
            m.defaults.push(MjcfDefault {
                parent_class: Some(String::new()),
                site: Some(MjcfSiteDefaults {
                    site_type: Some("bogus".into()),
                    ..MjcfSiteDefaults::default()
                }),
                ..MjcfDefault::default()
            });
        }),
        bogus("site", "type", "(default #1)")
    );
    taken(MORE, |m| m.actuators[0].interp = Some("linear".into()));
    taken(MORE, |m| m.sensors[0].interp = Some("linear".into()));
}

/// A keyword the builder refuses in the reader's words further on as well —
/// a `<general>`'s types (a class's `gaintype`, an element's each), a body's
/// `sleep`, a site's `type` — is refused before a repeated mesh name, which
/// the builder checks before it, as this crate refuses the same written: its
/// reader refuses a keyword as it reads the element (`Attrs::keyword_text`),
/// and a repeated mesh name is the builder's (`mesh::check_written_names`).
/// MuJoCo 3.5.0's reader checks a name as it sets it (`mjs_setName`,
/// `user_api.cc:1734-1747`): measured on four of these written, it names the
/// class's `gaintype` first, and the mesh's name beside the element's
/// `gaintype`, the `sleep` and the site's `type` (ledger L353).
#[test]
fn a_keyword_is_refused_before_a_repeated_mesh_name() {
    const MESH: &str = r#"<mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset>"#;
    fn site(m: &mut MjcfModel) {
        m.worldbody.children[0].sites.push(MjcfSite {
            name: "s".into(),
            site_type: Some("bogus".into()),
            ..MjcfSite::default()
        });
    }
    /// [`MORE`]'s `<motor>` made a `<general>`.
    fn general(m: &mut MjcfModel) -> &mut MjcfActuator {
        m.actuators[0].actuator_type = MjcfActuatorType::General;
        &mut m.actuators[0]
    }
    type Set = fn(&mut MjcfModel);
    let cases: [(Set, &str, &str, &str, (&str, &str)); 6] = [
        (
            |m| unused_general(m).gaintype = Some("bogus".into()),
            "general",
            "gaintype",
            "(default 'u')",
            (
                r#"<camera fovy="45"/></default>"#,
                r#"<camera fovy="45"/><default class="u"><general gaintype="bogus"/></default></default>"#,
            ),
        ),
        (
            |m| general(m).gaintype = Some("bogus".into()),
            "general",
            "gaintype",
            "(actuator #0)",
            (
                r#"<motor joint="j1"/>"#,
                r#"<general joint="j1" gaintype="bogus"/>"#,
            ),
        ),
        (
            |m| general(m).biastype = Some("bogus".into()),
            "general",
            "biastype",
            "(actuator #0)",
            (
                r#"<motor joint="j1"/>"#,
                r#"<general joint="j1" biastype="bogus"/>"#,
            ),
        ),
        (
            |m| general(m).dyntype = Some("bogus".into()),
            "general",
            "dyntype",
            "(actuator #0)",
            (
                r#"<motor joint="j1"/>"#,
                r#"<general joint="j1" dyntype="bogus"/>"#,
            ),
        ),
        (
            |m| m.worldbody.children[0].sleep = Some("bogus".into()),
            "body",
            "sleep",
            "(body 'b')",
            (
                r#"<body name="b" pos="0 0 1">"#,
                r#"<body name="b" pos="0 0 1" sleep="bogus">"#,
            ),
        ),
        (
            site,
            "site",
            "type",
            "(site 's' in body 'b')",
            (
                r#"<camera name="c"/>"#,
                r#"<camera name="c"/><site name="s" type="bogus"/>"#,
            ),
        ),
    ];
    let twice = MORE.replace("</asset>", MESH);
    assert_eq!(
        sim_mjcf::load_model(&twice)
            .expect_err("a repeated mesh name")
            .to_string(),
        "repeated name 'm' in mesh"
    );
    for (set, element, attribute, at, (from, to)) in cases {
        let words = format!("invalid keyword \"bogus\" in attribute '{attribute}' on <{element}>");
        assert_eq!(
            more_refusal(|m| {
                let mesh = m.meshes[0].clone();
                m.meshes.push(mesh);
                set(m);
            }),
            format!("{words} {at}")
        );
        assert_eq!(twice.matches(from).count(), 1, "{from}");
        let read =
            sim_mjcf::load_model(&twice.replace(from, to)).expect_err("the reader refuses it");
        assert!(read.to_string().starts_with(&words), "{read}");
    }
}

/// A material's texture in role 0, `user`, which no document can give it
/// (the reader refuses that `<layer>` role in MuJoCo's words, and `texture`
/// gives role 1; review round 1, RA-2, RV-N4), refused in those words, on an
/// asset's material and a class's; role 1 loads.
#[test]
fn a_materials_texture_in_the_user_role_is_refused() {
    /// A material `mat` holding texture `t` in role `role`.
    fn material(role: usize) -> MjcfMaterial {
        let mut material = MjcfMaterial {
            name: "mat".into(),
            ..MjcfMaterial::default()
        };
        material.textures[role] = Some("t".into());
        material
    }
    let words = "invalid role on <layer>: 'user' is no texture role: Requested index in \
                 mjs_setInStringVec is out of bounds";
    assert_eq!(
        more_refusal(|m| m.materials.push(material(0))),
        format!("{words} (material 'mat')")
    );
    assert_eq!(
        more_refusal(|m| {
            let mut class = material(0);
            class.name = String::new();
            m.defaults[0].material = Some(class);
        }),
        format!("{words} (default 'main')")
    );
    let written = MORE.replace(
        "</asset>",
        r#"<material name="mat"><layer role="user" texture="t"/></material></asset>"#,
    );
    let read = parse_mjcf_str(&written).expect_err("the reader refuses it");
    assert!(read.to_string().starts_with(words), "{read}");
    taken(MORE, |m| m.materials.push(material(1)));
}

/// An attribute a sensor's kind does not take, set in code, refused as the
/// schema refuses it written; its object's name counts only where the kind
/// takes no object. Beside them, what the kind takes loads.
#[test]
fn a_sensors_attribute_its_kind_does_not_take_is_refused() {
    let sensors = MORE.replace(
        r#"<sensor><framepos objtype="body" objname="b"/></sensor>"#,
        r#"<sensor><framepos objtype="body" objname="b"/><clock/><framelinacc objtype="body" objname="b"/><jointpos joint="j1"/></sensor>"#,
    );
    assert_ne!(sensors, MORE);
    let cases: [(fn(&mut MjcfModel), &str); 4] = [
        (
            |m| m.sensors[0].geom1 = Some("g".into()),
            "unrecognized attribute 'geom1' on <framepos> (sensor #0)",
        ),
        (
            |m| m.sensors[1].objname = Some("b".into()),
            "unrecognized attribute 'objname' on <clock> (sensor #1)",
        ),
        (
            |m| {
                m.sensors[2].reftype = Some("body".into());
                m.sensors[2].refname = Some("b".into());
            },
            "unrecognized attribute 'reftype' on <framelinacc> (sensor #2)",
        ),
        (
            |m| m.sensors[3].objtype = Some("joint".into()),
            "unrecognized attribute 'objtype' on <jointpos> (sensor #3)",
        ),
    ];
    for (set, words) in cases {
        assert_eq!(refusal_in(&sensors, set), words);
    }
    taken(&sensors, |m| {
        m.sensors[0].reftype = Some("body".into());
        m.sensors[0].refname = Some("b".into());
    });
    taken(&sensors, |m| m.sensors[3].nsample = Some(2));
}

/// An attribute a tendon's kind does not take, set in code: a fixed tendon
/// takes no `width` or `material`; it takes a `stiffness`.
#[test]
fn a_tendons_attribute_its_kind_does_not_take_is_refused() {
    more_refused(
        |m| m.tendons[0].width = Some(0.01),
        "unrecognized attribute 'width' on <fixed> (tendon 't1')",
    );
    more_refused(
        |m| m.tendons[0].material = Some("x".into()),
        "unrecognized attribute 'material' on <fixed> (tendon 't1')",
    );
    taken(MORE, |m| m.tendons[0].stiffness = Some(1.0));
}

/// A class's camera, light and material, set in code with what MuJoCo's
/// default schema does not take (a `name`, `class` or `target`; a light's
/// `texture`); beside them, what a class's element takes loads.
#[test]
fn a_classs_camera_light_or_material_holds_only_what_a_class_takes() {
    let cases: [(fn(&mut MjcfModel), &str); 4] = [
        (
            |m| set_class_camera(m, |c| c.name = "x".into()),
            "unrecognized attribute 'name' on <camera> (default 'main')",
        ),
        (
            |m| set_class_camera(m, |c| c.target = Some("b".into())),
            "unrecognized attribute 'target' on <camera> (default 'main')",
        ),
        (
            |m| {
                m.defaults[0].light = Some(MjcfLight {
                    texture: Some("t".into()),
                    ..MjcfLight::default()
                });
            },
            "unrecognized attribute 'texture' on <light> (default 'main')",
        ),
        (
            |m| {
                m.defaults[0].material = Some(MjcfMaterial {
                    class: Some("main".into()),
                    ..MjcfMaterial::default()
                });
            },
            "unrecognized attribute 'class' on <material> (default 'main')",
        ),
    ];
    for (set, words) in cases {
        more_refused(set, words);
    }
    taken(MORE, |m| {
        m.defaults[0].light = Some(MjcfLight {
            dir: Some(Vector3::new(0.0, 0.0, -1.0)),
            ..MjcfLight::default()
        });
        m.defaults[0].material = Some(MjcfMaterial {
            rgba: Some([1.0, 0.0, 0.0, 1.0]),
            ..MjcfMaterial::default()
        });
    });
}

/// [`MORE`]'s main class's camera, with `set` applied.
fn set_class_camera(m: &mut MjcfModel, set: impl FnOnce(&mut MjcfCamera)) {
    set(m.defaults[0]
        .camera
        .as_mut()
        .expect("the main class has a camera"));
}

/// A flexcomp's flex holds what its elements write: set in code, a `body`,
/// `node` or `vertex` (which a flexcomp does not take), a `bending_model` on
/// its elasticity, or a `name`, `dim` or `element` (the builder makes them
/// from the flexcomp's) is refused; a `<flex>`'s, an edge `equality`; and
/// no flex holds a flexcomp holder. Beside them, a flexcomp's radius loads.
#[test]
fn a_flexcomps_flex_holds_only_what_its_elements_write() {
    let at = "(flex 'g' in body 'h')";
    let cases: [(fn(&mut MjcfModel), String); 10] = [
        (
            |m| g(m).flex.body = vec!["v0".into()],
            format!("unrecognized attribute 'body' on <flexcomp> {at}"),
        ),
        (
            |m| g(m).flex.node = vec!["b".into()],
            format!("unrecognized attribute 'node' on <flexcomp> {at}"),
        ),
        (
            |m| g(m).flex.vertices = vec![Vector3::zeros()],
            format!("unrecognized attribute 'vertex' on <flexcomp> {at}"),
        ),
        (
            |m| g(m).flex.elemtexcoord = Some(vec![0, 1, 2]),
            format!("unrecognized attribute 'elemtexcoord' on <flexcomp> {at}"),
        ),
        (
            |m| g(m).flex.bending_model = FlexBendingType::Bridson,
            format!("unrecognized attribute 'bending_model' on <elasticity> {at}"),
        ),
        (
            |m| g(m).flex.name = "other".into(),
            format!(
                "invalid name on <flexcomp>: a flexcomp's flex takes its name from the flexcomp {at}"
            ),
        ),
        (
            |m| g(m).flex.dim = 3,
            format!(
                "invalid dim on <flexcomp>: a flexcomp's flex takes its dim from the flexcomp {at}"
            ),
        ),
        (
            |m| g(m).flex.elements = vec![vec![0, 1, 2]],
            format!(
                "invalid element on <flexcomp>: a flexcomp's flex takes its element from the flexcomp {at}"
            ),
        ),
        (
            |m| g(m).flex.texcoord = Some(vec![0.0; 18]),
            format!(
                "invalid texcoord on <flexcomp>: a flexcomp's flex takes its texcoord from the flexcomp {at}"
            ),
        ),
        (
            |m| g(m).flex.flexcomp_holder = Some("h".into()),
            format!(
                "a flex's flexcomp holder is set by the builder, on the flex it makes of a flexcomp {at}"
            ),
        ),
    ];
    for (set, words) in cases {
        more_refused(set, &words);
    }
    more_refused(
        #[expect(
            clippy::default_trait_access,
            reason = "the edge equality's type is not exported"
        )]
        |m| m.flex[0].edge_equality = Some(Default::default()),
        "unrecognized attribute 'equality' on <edge> (flex 'cable')",
    );
    more_refused(
        |m| m.flex[0].flexcomp_holder = Some("v0".into()),
        "a flex's flexcomp holder is set by the builder, on the flex it makes of a flexcomp (flex 'cable')",
    );
    // A flexcomp a frame holds is checked where the frame is held.
    more_refused(
        |m| {
            let mut flexcomp = g(m).clone();
            flexcomp.flex.node = vec!["b".into()];
            m.worldbody.frames.push(MjcfFrame {
                flexcomps: vec![flexcomp],
                ..MjcfFrame::default()
            });
        },
        "unrecognized attribute 'node' on <flexcomp> (flex 'g' in body 'world')",
    );
    taken(MORE, |m| g(m).flex.radius = 0.01);
}

/// A flex's and a flexcomp's drawing (registry `D-FLEX-VISUAL`) set in code:
/// a number refused as the reader refuses it written, the colours and
/// coordinates as floats; the rest taken.
#[test]
fn a_flexs_drawing_number_the_reader_refuses_is_refused() {
    let cases: [(fn(&mut MjcfModel), &str); 5] = [
        (
            |m| m.flex[0].texcoord = Some(vec![f64::NAN, 0.0, 1.0, 0.0, 0.0, 1.0]),
            "texcoord on <flex> is not finite (NaN) (flex 'cable')",
        ),
        (
            |m| m.flex[0].rgba = Vector4::new(1e39, 0.0, 0.0, 1.0),
            r#"number "1e39" is out of range in attribute 'rgba' on <flex> (flex 'cable')"#,
        ),
        (
            |m| g(m).texcoord = Some(vec![1e-40; 18]),
            r#"number "1e-40" is out of range in attribute 'texcoord' on <flexcomp> (flex 'g' in body 'h')"#,
        ),
        (
            |m| g(m).flex.rgba = Vector4::new(f64::NAN, 0.0, 0.0, 1.0),
            "rgba on <flexcomp> is not finite (NaN) (flex 'g' in body 'h')",
        ),
        // A flexcomp's `rgba` before its `origin`, as the reader reads them.
        (
            |m| {
                g(m).flex.rgba = Vector4::new(1e39, 0.0, 0.0, 1.0);
                g(m).origin = Some([f64::NAN, 0.0, 0.0]);
            },
            r#"number "1e39" is out of range in attribute 'rgba' on <flexcomp> (flex 'g' in body 'h')"#,
        ),
    ];
    for (set, words) in cases {
        more_refused(set, words);
    }
    taken(MORE, |m| {
        m.flex[0].texcoord = Some(vec![0.5; 6]);
        m.flex[0].elemtexcoord = Some(vec![-1, 9]);
        m.flex[0].flatskin = true;
    });
    taken(MORE, |m| g(m).texcoord = Some(vec![3.4e38; 18]));
}

/// A flex's texture coordinates set in code are counted as a document's are:
/// two a vertex, where its elements' texture coordinate ids are none.
#[test]
fn a_flexs_texture_coordinates_set_in_code_are_counted() {
    more_refused(
        |m| m.flex[0].texcoord = Some(vec![0.0; 2]),
        "invalid texcoord on <flex>: two texture coordinates per vertex expected (flex 'cable')",
    );
    taken(MORE, |m| m.flex[0].texcoord = Some(vec![0.0; 6]));
    taken(MORE, |m| {
        m.flex[0].texcoord = Some(vec![0.0; 2]);
        m.flex[0].elemtexcoord = Some(vec![0, 0]);
    });
}

/// [`MORE`]'s flexcomp `g`, in body `h`.
fn g(m: &mut MjcfModel) -> &mut MjcfFlexcomp {
    &mut m.worldbody.children[1].flexcomps[0]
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

/// A number the reader refuses written, held by a model built in code, is
/// refused in the reader's words (ledger L531): not a number or infinite
/// (registry `D-NONFINITE`); other than zero below the smallest normal
/// double; and on an attribute MuJoCo 3.5.0 reads as a `float`, past a
/// float's range or, other than zero, below its smallest normal float.
#[test]
fn a_number_the_reader_refuses_is_refused_in_its_words() {
    refused(
        |m| b(m).joints[0].damping = Some(f64::NAN),
        "damping on <joint> is not finite (NaN) (joint 'j' in body 'b')",
    );
    refused(
        |m| b(m).pos = Vector3::new(0.0, f64::INFINITY, 1.0),
        "pos on <body> is not finite (inf) (body 'b')",
    );
    refused(
        |m| b(m).joints[0].armature = Some(-1e-310),
        r#"number "-1e-310" is out of range in attribute 'armature' on <joint> (joint 'j' in body 'b')"#,
    );
    refused(
        |m| b(m).geoms[0].rgba = Some(Vector4::new(1.0, 1e39, 0.0, 1.0)),
        r#"number "1e39" is out of range in attribute 'rgba' on <geom> (geom 'g' in body 'b')"#,
    );
    refused(
        |m| b(m).geoms[0].rgba = Some(Vector4::new(1.0, 1e-40, 0.0, 1.0)),
        r#"number "1e-40" is out of range in attribute 'rgba' on <geom> (geom 'g' in body 'b')"#,
    );
    // A double takes what a float cannot hold; zero of either sign is taken.
    taken(FIXTURE, |m| b(m).joints[0].damping = Some(1e39));
    taken(FIXTURE, |m| b(m).joints[0].armature = Some(1e-40));
    taken(FIXTURE, |m| {
        b(m).geoms[0].rgba = Some(Vector4::new(1.0, -0.0, 0.0, 1.0));
    });
}

/// Each number is located as the reader's checks of a model built in code
/// locate their faults: a setting by its element alone, a class by its
/// name, an asset, a body's element in its body, a tendon's joint in its
/// tendon, an equality, a flex, an actuator, a sensor and a numeric by their
/// names or places; and the numbers this crate keeps that no attribute writes
/// by their fields.
#[test]
fn a_number_the_reader_refuses_is_located_as_the_readers_checks_locate() {
    refused(
        |m| m.option.timestep = f64::NAN,
        "timestep on <option> is not finite (NaN)",
    );
    refused(
        |m| m.option.regularization = f64::INFINITY,
        "regularization on <option> is not finite (inf)",
    );
    refused(
        |m| b(m).geoms[0].frame = Some((Vector3::new(0.0, f64::NAN, 0.0), TURN)),
        "frame on <geom> is not finite (NaN) (geom 'g' in body 'b')",
    );
    refused(
        |m| m.tendons[1].joints[0].1 = f64::NAN,
        "coef on <joint> is not finite (NaN) (joint 'j' in tendon 'tf')",
    );
    refused(
        |m| {
            let path = &mut m.tendons[0].path_elements;
            path.insert(
                1,
                SpatialPathElement::Pulley {
                    divisor: f64::INFINITY,
                },
            );
        },
        "divisor on <pulley> is not finite (inf) (tendon 'ts')",
    );
    more_refused(
        |m| m.defaults[0].camera.as_mut().unwrap().fovy = Some(f64::NAN),
        "fovy on <camera> is not finite (NaN) (default 'main')",
    );
    more_refused(
        |m| m.meshes[0].scale = Some(Vector3::new(1.0, f64::NAN, 1.0)),
        "scale on <mesh> is not finite (NaN) (mesh 'm')",
    );
    more_refused(
        |m| m.equality.joints[0].solref = sim_mjcf::Prefix::new(&[f64::NAN, 1.0]),
        "solref on <joint> is not finite (NaN) (equality)",
    );
    more_refused(
        |m| m.flex[0].young = f64::INFINITY,
        "young on <elasticity> is not finite (inf) (flex 'cable')",
    );
    more_refused(
        |m| m.actuators[0].gear = sim_mjcf::Prefix::new(&[f64::NAN]),
        "gear on <motor> is not finite (NaN) (actuator #0)",
    );
    more_refused(
        |m| m.sensors[0].noise = Some(f64::NAN),
        "noise on <framepos> is not finite (NaN) (sensor #0)",
    );
    refused(
        |m| m.numerics.push(numeric("n", vec![f64::NAN])),
        "data on <numeric> is not finite (NaN) (numeric 'n')",
    );
}

/// A keyframe's, a contact pair's, a material's, a light's, a frame's and a
/// composite's number, each element added to the fixture's document, is
/// located as the reader's checks and the builder locate another fault of
/// its element.
#[test]
fn a_number_of_an_element_the_fixture_lacks_is_located_as_its_other_faults() {
    let in_b = |element: &str| {
        FIXTURE.replace(
            r#"<site name="s" pos="0 0 0.1"/>"#,
            &format!(r#"<site name="s" pos="0 0 0.1"/>{element}"#),
        )
    };
    let cases: [(String, fn(&mut MjcfModel), &str); 6] = [
        (
            FIXTURE.replace("</mujoco>", r#"<keyframe><key name="k"/></keyframe></mujoco>"#),
            |m| m.keyframes[0].time = f64::NAN,
            "time on <key> is not finite (NaN) (key 'k')",
        ),
        (
            FIXTURE
                .replace(r#"<geom size="0.1"/><site name="s2"/>"#, r#"<geom name="g2" size="0.1"/><site name="s2"/>"#)
                .replace("</mujoco>", r#"<contact><pair name="p" geom1="g" geom2="g2"/></contact></mujoco>"#),
            |m| m.contact.pairs[0].margin = Some(f64::NAN),
            "margin on <pair> is not finite (NaN) (pair 'p')",
        ),
        (
            FIXTURE.replace("<worldbody>", r#"<asset><material name="m"/></asset><worldbody>"#),
            |m| m.materials[0].rgba = Some([f64::NAN, 1.0, 1.0, 1.0]),
            "rgba on <material> is not finite (NaN) (material 'm')",
        ),
        (
            in_b(r#"<light name="l"/>"#),
            |m| b(m).lights[0].dir = Some(Vector3::new(f64::NAN, 0.0, -1.0)),
            "dir on <light> is not finite (NaN) (light 'l' in body 'b')",
        ),
        (
            in_b(r#"<frame name="f"/>"#),
            |m| b(m).frames[0].pos = Vector3::new(f64::NAN, 0.0, 0.0),
            "pos on <frame> is not finite (NaN) (frame 'f' in body 'b')",
        ),
        (
            FIXTURE.replace(
                "</worldbody>",
                r#"<composite type="cable" count="4 1 1" curve="s" size="1"><geom type="capsule" size=".01"/></composite></worldbody>"#,
            ),
            |m| m.worldbody.composites[0].size[0] = f64::NAN,
            "size on <composite> is not finite (NaN) (composite in body 'world')",
        ),
    ];
    for (document, set, words) in cases {
        assert_eq!(refusal_in(&document, set), words, "{document}");
    }
}

/// MuJoCo 3.5.0's compiler checks a geom's size for a number itself, once
/// the geom's `fromto`, fit or asset has set the places its type sets
/// (`user_objects.cc:3677-3776`): one the geom keeps is refused in its words;
/// one in a place set first, which its compiler never meets and its spec
/// compiles, in the reader's (registry `D-NONFINITE`), as an infinite one.
/// Each case's MuJoCo outcome measured on its spec, the size set in code.
#[test]
fn a_geoms_size_that_is_not_a_number_is_refused_where_mujocos_compiler_meets_it() {
    use sim_mjcf::MjcfGeomType as T;
    const NAN: f64 = f64::NAN;
    let kept = "nan size in geom (geom 'g' in body 'b')";
    let set = "size on <geom> is not finite (NaN) (geom 'g' in body 'b')";
    let fromto = Some([0.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
    let cases: [(T, Option<[f64; 6]>, &[f64], &str); 7] = [
        (T::Sphere, None, &[NAN], kept),
        // A sphere's second size, which it does not use.
        (T::Sphere, None, &[0.1, NAN], kept),
        // A `fromto` sets a capsule's second size, and a box's second and
        // third from its first and the length.
        (T::Capsule, fromto, &[0.1, NAN], set),
        (T::Capsule, fromto, &[NAN, 0.2], kept),
        (T::Box, fromto, &[0.1, 0.1, NAN], set),
        (T::Box, fromto, &[NAN, 0.1, 0.1], kept),
        (
            T::Sphere,
            None,
            &[f64::INFINITY],
            "size on <geom> is not finite (inf) (geom 'g' in body 'b')",
        ),
    ];
    for (kind, fromto, size, words) in cases {
        let refusal = refusal(|m| {
            let geom = &mut b(m).geoms[0];
            geom.geom_type = Some(kind);
            geom.fromto = fromto;
            geom.size = sim_mjcf::Prefix::new(size);
        });
        assert_eq!(refusal, words, "{kind:?} {fromto:?} {size:?}");
    }
}

/// A fitted geom's or a mesh geom's size that is not a number, as
/// [`a_geoms_size_that_is_not_a_number_is_refused_where_mujocos_compiler_meets_it`]:
/// a fit sets a sphere's first size, a capsule's or a cylinder's first two
/// and a box's or an ellipsoid's three; a mesh sets a mesh geom's three. Each
/// on both sides of where the set places end (MuJoCo 3.5.0's spec, measured:
/// it compiles each set place and refuses each kept one).
#[test]
fn a_fitted_or_mesh_geoms_size_that_is_not_a_number_is_refused_where_mujocos_compiler_meets_it() {
    use sim_mjcf::MjcfGeomType as T;
    const NAN: f64 = f64::NAN;
    let kept = "nan size in geom (geom 'g' in body 'b')";
    let set = "size on <geom> is not finite (NaN) (geom 'g' in body 'b')";
    let cases: [(T, &[f64], &str); 10] = [
        (T::Sphere, &[NAN], set),
        (T::Sphere, &[0.1, NAN], kept),
        (T::Capsule, &[0.1, NAN], set),
        (T::Capsule, &[0.1, 0.1, NAN], kept),
        (T::Cylinder, &[0.1, NAN], set),
        (T::Cylinder, &[0.1, 0.1, NAN], kept),
        (T::Box, &[NAN, 0.1, 0.1], set),
        (T::Ellipsoid, &[0.1, 0.1, NAN], set),
        (T::Mesh, &[NAN], set),
        (T::Mesh, &[0.1, 0.1, NAN], set),
    ];
    for (kind, size, words) in cases {
        let refusal = more_refusal(|m| {
            let geom = &mut m.worldbody.children[0].geoms[0];
            geom.name = Some("g".into());
            geom.geom_type = Some(kind);
            geom.mesh = Some("m".into());
            geom.size = sim_mjcf::Prefix::new(size);
        });
        assert_eq!(refusal, words, "{kind:?} {size:?}");
    }
    // A plane naming a mesh is refused as the fit refuses it, before its size
    // (as MuJoCo's spec refuses it, on a static body: "invalid geom type in
    // fitting mesh m", measured).
    let mut mjcf = parse_mjcf_str(MORE).expect("the fixture parses");
    mjcf.worldbody.geoms.push(MjcfGeom {
        name: Some("g".into()),
        geom_type: Some(T::Plane),
        mesh: Some("m".into()),
        size: sim_mjcf::Prefix::new(&[NAN, 1.0, 1.0]),
        ..MjcfGeom::default()
    });
    let err = model_from_mjcf(&mjcf, None).expect_err("refused");
    assert!(
        matches!(&err, sim_mjcf::MjcfError::InvalidValue { element, attribute, reason, .. }
            if element == "geom" && attribute == "type" && reason == "invalid geom type in fitting mesh"),
        "{err}"
    );
}

/// A class's geom size that is not a number is a geom's that takes it,
/// refused as [`a_geoms_size_that_is_not_a_number_is_refused_where_mujocos_compiler_meets_it`]
/// (as MuJoCo 3.5.0's spec refuses a geom made from the class once it holds
/// one, measured); one no geom takes, which MuJoCo compiles, in the reader's
/// words, at the class (registry `D-NONFINITE`).
#[test]
fn a_classs_geom_size_that_is_not_a_number_is_refused() {
    /// The fixture with a class `c` whose geom size is not a number.
    fn class(m: &mut MjcfModel) {
        m.defaults.push(MjcfDefault {
            class: "c".into(),
            parent_class: Some("main".into()),
            geom: Some(MjcfGeomDefaults {
                size: sim_mjcf::Prefix::new(&[f64::NAN]),
                ..MjcfGeomDefaults::default()
            }),
            ..MjcfDefault::default()
        });
    }
    refused(class, "size on <geom> is not finite (NaN) (default 'c')");
    refused(
        |m| {
            class(m);
            let geom = &mut b(m).geoms[0];
            geom.class = Some("c".into());
            geom.size = None;
        },
        "nan size in geom (geom 'g' in body 'b')",
    );
}

/// Of two numbers the reader refuses on one element, the one it reads first
/// is named, as in a document holding both: a camera's, a general
/// actuator's and a flexcomp's, which it reads in an order of their own; a
/// flex's vertices before its texture coordinates, and a flexcomp's points
/// before its, as MuJoCo's reader reads them; and of a flex's and a contact
/// pair's, the flex's, as in a document holding both in MuJoCo's schema's
/// order (this crate's reader reads the sections in the order they are
/// written).
#[test]
fn of_two_numbers_the_one_the_reader_reads_first_is_named() {
    let attribute = |words: &str| words.split(" on <").next().unwrap_or_default().to_owned();
    let read = |doc: &str| {
        let err = parse_mjcf_str(doc).expect_err("the reader refuses it");
        attribute(&err.to_string())
    };
    let camera = more_refusal(|m| {
        let camera = &mut m.worldbody.children[0].cameras[0];
        camera.fovy = Some(f64::NAN);
        camera.principalpixel = Some([f64::NAN, 0.0]);
    });
    assert_eq!(attribute(&camera), "principalpixel", "{camera}");
    let written = MORE.replace(
        r#"<camera name="c"/>"#,
        r#"<camera name="c" fovy="nan" principalpixel="nan 0"/>"#,
    );
    assert_eq!(read(&written), "principalpixel");
    let flexcomp = more_refusal(|m| {
        let flexcomp = &mut m.worldbody.flexcomps[0];
        flexcomp.flex.radius = f64::NAN;
        flexcomp.origin = Some([f64::NAN, 0.0, 0.0]);
    });
    assert_eq!(attribute(&flexcomp), "radius", "{flexcomp}");
    let written = MORE.replace(
        r#"<flexcomp name="f""#,
        r#"<flexcomp name="f" origin="nan 0 0" radius="nan""#,
    );
    assert_eq!(read(&written), "radius");
    let flex = more_refusal(|m| {
        m.flex[0].vertices = vec![Vector3::new(f64::NAN, 0.0, 0.0); 3];
        m.flex[0].texcoord = Some(vec![f64::NAN; 6]);
    });
    assert_eq!(attribute(&flex), "vertex", "{flex}");
    let written = MORE.replace(
        r#"element="0 1 1 2"/>"#,
        r#"element="0 1 1 2" texcoord="nan 0 0 0 0 0" vertex="nan 0 0 0 0 0 0 0 0"/>"#,
    );
    assert_eq!(read(&written), "vertex");
    let points = more_refusal(|m| {
        let flexcomp = &mut m.worldbody.flexcomps[0];
        flexcomp.point = vec![f64::NAN, 0.0, 0.0];
        flexcomp.texcoord = Some(vec![f64::NAN, 0.0]);
    });
    assert_eq!(attribute(&points), "point", "{points}");
    let written = MORE.replace(
        r#"<flexcomp name="f""#,
        r#"<flexcomp name="f" texcoord="nan 0" point="nan 0 0""#,
    );
    assert_eq!(read(&written), "point");
    let general = refusal(|m| {
        m.actuators.push(MjcfActuator {
            actuator_type: MjcfActuatorType::General,
            joint: Some("j".into()),
            dynprm: sim_mjcf::Prefix::new(&[f64::NAN]),
            gainprm: sim_mjcf::Prefix::new(&[f64::NAN]),
            ..MjcfActuator::default()
        });
    });
    assert_eq!(attribute(&general), "gainprm", "{general}");
    let written = FIXTURE.replace(
        "</mujoco>",
        r#"<actuator><general joint="j" dynprm="nan" gainprm="nan"/></actuator></mujoco>"#,
    );
    assert_eq!(read(&written), "gainprm");
    let element = |words: &str| words.split('>').next().unwrap_or_default().to_owned();
    let paired = MORE
        .replace(
            r#"<geom size="0.1"/><camera name="c"/>"#,
            r#"<geom name="g1" size="0.1"/><camera name="c"/>"#,
        )
        .replace(
            "</worldbody>",
            r#"<geom name="g2" size="0.1"/></worldbody>"#,
        )
        .replace(
            "</deformable>",
            r#"</deformable><contact><pair name="p" geom1="g1" geom2="g2"/></contact>"#,
        );
    let flex = refusal_in(&paired, |m| {
        m.flex[0].margin = f64::NAN;
        m.contact.pairs[0].margin = Some(f64::NAN);
    });
    assert_eq!(element(&flex), "margin on <contact", "{flex}");
    let written = paired
        .replace(
            r#"element="0 1 1 2"/>"#,
            r#"element="0 1 1 2"><contact margin="nan"/></flex>"#,
        )
        .replace(r#"geom2="g2"/>"#, r#"geom2="g2" margin="nan"/>"#);
    let err = parse_mjcf_str(&written).expect_err("the reader refuses it");
    assert_eq!(element(&err.to_string()), "margin on <contact", "{err}");
}

/// Of an actuator's `gear` and `cranklength`, the `gear` is named, as the
/// reader reads the values every actuator holds before its transmission's
/// (`parser::actuator`), in a model built in code as in a document.
#[test]
fn of_an_actuators_gear_and_cranklength_the_gear_is_named() {
    let built = refusal(|m| {
        m.actuators.push(MjcfActuator {
            actuator_type: MjcfActuatorType::General,
            joint: Some("j".into()),
            cranklength: Some(f64::NAN),
            gear: sim_mjcf::Prefix::new(&[f64::NAN]),
            ..MjcfActuator::default()
        });
    });
    assert_eq!(
        built, "gear on <general> is not finite (NaN) (actuator #0)",
        "{built}"
    );
    let written = FIXTURE.replace(
        "</mujoco>",
        r#"<actuator><general joint="j" cranklength="nan" gear="nan"/></actuator></mujoco>"#,
    );
    let read = parse_mjcf_str(&written).expect_err("the reader refuses it");
    assert!(read.to_string().starts_with("gear on <general>"), "{read}");
}

/// The numbers are checked before any other value the reader checks: a
/// number the reader refuses is named before a setting it refuses, though
/// the setting is written first (ledger L353).
#[test]
fn a_number_is_refused_before_a_setting() {
    refused(
        |m| {
            m.option.actuatorgroupdisable = 1 << 31;
            b(m).joints[0].damping = Some(f64::NAN);
        },
        "damping on <joint> is not finite (NaN) (joint 'j' in body 'b')",
    );
}

/// A model read from `.mjb` holding a number the reader refuses is refused
/// as one built in code.
#[cfg(feature = "mjb")]
#[test]
fn a_number_read_from_mjb_is_checked_as_one_built_in_code() {
    let mut mjcf = parse_mjcf_str(FIXTURE).expect("the fixture parses");
    b(&mut mjcf).joints[0].damping = Some(f64::NAN);
    let bytes = sim_mjcf::save_mjb_bytes(&mjcf).expect("saves");
    let read = sim_mjcf::load_mjb_bytes(&bytes).expect("loads");
    let words = model_from_mjcf(&read, None)
        .expect_err("refused")
        .to_string();
    assert_eq!(
        words,
        "damping on <joint> is not finite (NaN) (joint 'j' in body 'b')"
    );
}
