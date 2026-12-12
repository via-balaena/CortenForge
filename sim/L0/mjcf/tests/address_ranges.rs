//! A body's joints, dofs and geoms and an actuator's activations, against
//! MuJoCo 3.5.0's address and count for each (ledger L536): each address
//! held, `None` where MuJoCo's is −1, and each as a range
//! ([`Model::body_jnt_range`], [`Model::body_dof_range`],
//! [`Model::body_geom_range`], [`Model::actuator_act_range`]), the address's
//! elements, none where MuJoCo's address is −1.
//!
//! Every expected value was printed by MuJoCo 3.5.0 (`from_xml_path`) on
//! [`DOC`] (2026-12-12): a world with a geom, a static body with a geom, a
//! body with two joints and no geom, a body with a ball joint and no geom,
//! an empty body, a free body with two geoms, and actuators with no
//! activation and with one.
//!
//! And what [`Model::check_references`] refuses, against what MuJoCo 3.5.0's
//! `mj_validateReferences` refuses: each case a field of [`DOC`]'s or
//! [`WRAPS`]' compiled model edited, saved as `.mjb` and loaded
//! (`mj_loadModel` runs the check), MuJoCo's outcome printed (2026-12-12).

// The expected values are MuJoCo's, compared exactly; a refusal's words are
// this crate's.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_core::{MakeDataError, Model, ModelError, ReferenceError, WrapType};
use sim_mjcf::load_model;

const DOC: &str = r#"<mujoco>
  <worldbody>
    <geom type="plane" size="1 1 0.1"/>
    <body name="static" pos="0 0 1"><geom type="box" size="0.1 0.1 0.1"/>
      <body name="arm"><joint name="h" type="hinge"/><joint name="s" type="slide"/><inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
        <body name="bare"><joint name="b" type="ball"/><inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/></body>
      </body>
    </body>
    <body name="empty" pos="1 0 0"/>
    <body name="free" pos="0 1 1"><freejoint/><geom type="sphere" size="0.1"/><geom type="sphere" size="0.05" pos="0.1 0 0"/></body>
  </worldbody>
  <actuator>
    <motor joint="h"/>
    <general joint="s" dyntype="filter" dynprm="0.1"/>
    <general joint="h" dyntype="integrator"/>
    <motor joint="h"/>
  </actuator>
</mujoco>"#;

/// Two hinges with a geom and a site each, a site in the world, a fixed
/// tendon over the two hinges, a spatial tendon through the sites, around the
/// sphere and over a pulley, and a motor on the first hinge.
const WRAPS: &str = r#"<mujoco>
  <worldbody>
    <site name="s0" pos="0 0 2"/>
    <body name="a" pos="0 0 1"><joint name="h" type="hinge"/><geom name="g" type="sphere" size="0.1"/><site name="s1"/>
      <body name="b" pos="0 0 -0.5"><joint name="j2" type="hinge"/><geom name="c" type="cylinder" size="0.05 0.1"/><site name="s2" pos="0.1 0 0"/></body>
    </body>
  </worldbody>
  <tendon>
    <fixed name="f"><joint joint="h" coef="1"/><joint joint="j2" coef="-1"/></fixed>
    <spatial name="sp"><site site="s0"/><geom geom="g"/><site site="s1"/><pulley divisor="2"/><site site="s1"/><site site="s2"/></spatial>
  </tendon>
  <actuator><motor joint="h"/></actuator>
</mujoco>"#;

/// MuJoCo's address as the model holds it: `None` for −1.
fn address(adr: i64) -> Option<usize> {
    usize::try_from(adr).ok()
}

/// MuJoCo's elements from an address and a count: none where the address is
/// −1.
fn elements(adr: i64, num: usize) -> Vec<usize> {
    usize::try_from(adr).map_or_else(|_| Vec::new(), |adr| (adr..adr + num).collect())
}

#[test]
fn each_range_is_mujocos_address_and_count() {
    let model: Model = load_model(DOC).expect("loads");
    // MuJoCo 3.5.0's body_jntadr/num, body_dofadr/num, body_geomadr/num.
    let joints = [(-1, 0), (-1, 0), (0, 2), (2, 1), (-1, 0), (3, 1)];
    let dofs = [(-1, 0), (-1, 0), (0, 2), (2, 3), (-1, 0), (5, 6)];
    let geoms = [(0, 1), (1, 1), (-1, 0), (-1, 0), (-1, 0), (2, 2)];
    assert_eq!(model.nbody, joints.len());
    for b in 0..model.nbody {
        assert_eq!(
            (model.body_jnt_adr[b], model.body_jnt_num[b]),
            (address(joints[b].0), joints[b].1),
            "body {b}'s joint address and count"
        );
        assert_eq!(
            (model.body_dof_adr[b], model.body_dof_num[b]),
            (address(dofs[b].0), dofs[b].1),
            "body {b}'s dof address and count"
        );
        assert_eq!(
            (model.body_geom_adr[b], model.body_geom_num[b]),
            (address(geoms[b].0), geoms[b].1),
            "body {b}'s geom address and count"
        );
        let got = |r: std::ops::Range<usize>| r.collect::<Vec<_>>();
        assert_eq!(
            got(model.body_jnt_range(b)),
            elements(joints[b].0, joints[b].1),
            "body {b}'s joints"
        );
        assert_eq!(
            got(model.body_dof_range(b)),
            elements(dofs[b].0, dofs[b].1),
            "body {b}'s dofs"
        );
        assert_eq!(
            got(model.body_geom_range(b)),
            elements(geoms[b].0, geoms[b].1),
            "body {b}'s geoms"
        );
    }
    // MuJoCo 3.5.0's actuator_actadr/num.
    let acts = [(-1, 0), (0, 1), (1, 1), (-1, 0)];
    assert_eq!(model.nu, acts.len());
    for (a, &(adr, num)) in acts.iter().enumerate() {
        assert_eq!(
            (model.actuator_act_adr[a], model.actuator_act_num[a]),
            (address(adr), num),
            "actuator {a}'s activation address and count"
        );
        assert_eq!(
            model.actuator_act_range(a).collect::<Vec<_>>(),
            elements(adr, num),
            "actuator {a}'s activations"
        );
    }
}

/// A model edited, and what `check_references` refuses of it. A refusal is
/// also what `try_make_data` and `recompute_derived` return, before any other
/// check, and `recompute_derived` leaves the refused model as it was.
fn checked(doc: &str, edit: fn(&mut Model)) -> Option<ReferenceError> {
    let mut model = load_model(doc).expect("loads");
    edit(&mut model);
    let refused = model.check_references().err();
    if let Some(e) = refused {
        assert_eq!(
            model.try_make_data().err(),
            Some(MakeDataError::References(e)),
            "try_make_data"
        );
        let before = format!("{model:#?}");
        assert_eq!(
            model.recompute_derived(),
            Err(ModelError::References(e)),
            "recompute_derived"
        );
        assert_eq!(format!("{model:#?}"), before, "a refused model unchanged");
    }
    refused
}

/// Element `index` of `field` from `adr`, `num` of them, past `total`.
const fn past(
    field: &'static str,
    index: usize,
    adr: usize,
    num: usize,
    total: usize,
) -> ReferenceError {
    ReferenceError::PastEnd {
        field,
        index,
        adr,
        num,
        total,
    }
}

/// Each address MuJoCo 3.5.0 loads and refuses on [`DOC`] (njnt 4, nv 11,
/// ngeom 4, na 2), checked alike: an address equal to its total with a count
/// of 0 loads, one past it is refused, and a range ending at the total loads
/// and one past it is refused. MuJoCo loads each case's −1 with its count;
/// this crate refuses `None` with a count (`D-ADR-NONE-WITH-COUNT`).
/// MuJoCo's −2, which it refuses, has no `Option` to hold it.
#[test]
fn each_address_is_checked_as_mujoco_checks_it() {
    type Edit = fn(&mut Model);
    let none = |field, index, num| Some(ReferenceError::NoAddress { field, index, num });
    let cases: [(&str, Edit, Option<ReferenceError>); 18] = [
        ("as loaded", |_| {}, None),
        (
            "body_jntadr[1] = njnt, count 0",
            |m| m.body_jnt_adr[1] = Some(4),
            None,
        ),
        (
            "body_jntadr[1] past njnt",
            |m| m.body_jnt_adr[1] = Some(5),
            Some(past("body_jntadr", 1, 5, 0, 4)),
        ),
        (
            "body_jntadr[2] none, count 2",
            |m| m.body_jnt_adr[2] = None,
            none("body_jntadr", 2, 2),
        ),
        (
            "body_jntadr[2] 3 + 2 past njnt",
            |m| m.body_jnt_adr[2] = Some(3),
            Some(past("body_jntadr", 2, 3, 2, 4)),
        ),
        (
            "body_jntadr[2] 2 + 2 = njnt",
            |m| m.body_jnt_adr[2] = Some(2),
            None,
        ),
        (
            "body_dofadr[4] = nv, count 0",
            |m| m.body_dof_adr[4] = Some(11),
            None,
        ),
        (
            "body_dofadr[4] past nv",
            |m| m.body_dof_adr[4] = Some(12),
            Some(past("body_dofadr", 4, 12, 0, 11)),
        ),
        (
            "body_dofadr[3] none, count 3",
            |m| m.body_dof_adr[3] = None,
            none("body_dofadr", 3, 3),
        ),
        (
            "body_dofadr[5] 6 + 6 past nv",
            |m| m.body_dof_adr[5] = Some(6),
            Some(past("body_dofadr", 5, 6, 6, 11)),
        ),
        (
            "body_geomadr[2] = ngeom, count 0",
            |m| m.body_geom_adr[2] = Some(4),
            None,
        ),
        (
            "body_geomadr[2] past ngeom",
            |m| m.body_geom_adr[2] = Some(5),
            Some(past("body_geomadr", 2, 5, 0, 4)),
        ),
        (
            "body_geomadr[5] none, count 2",
            |m| m.body_geom_adr[5] = None,
            none("body_geomadr", 5, 2),
        ),
        (
            "body_geomadr[5] 3 + 2 past ngeom",
            |m| m.body_geom_adr[5] = Some(3),
            Some(past("body_geomadr", 5, 3, 2, 4)),
        ),
        (
            "actuator_actadr[0] = na, count 0",
            |m| m.actuator_act_adr[0] = Some(2),
            None,
        ),
        (
            "actuator_actadr[0] past na",
            |m| m.actuator_act_adr[0] = Some(3),
            Some(past("actuator_actadr", 0, 3, 0, 2)),
        ),
        (
            "actuator_actadr[1] none, count 1",
            |m| m.actuator_act_adr[1] = None,
            none("actuator_actadr", 1, 1),
        ),
        (
            "actuator_actadr[1] 2 + 1 past na",
            |m| m.actuator_act_adr[1] = Some(2),
            Some(past("actuator_actadr", 1, 2, 1, 2)),
        ),
    ];
    for (name, edit, want) in cases {
        assert_eq!(checked(DOC, edit), want, "{name}");
    }
}

/// Each check made in MuJoCo 3.5.0's order, which names the first field of
/// `mj_validateReferences`' list a fault is in, whichever element holds it
/// (`engine_io.c:1740-1742`, `:1794-1795`, then the wraps at `:1982-2002`;
/// measured, each model saved as `.mjb` and loaded by MuJoCo): the bodies'
/// joint, dof and geom addresses, each actuator's plugin (one past the
/// model's: [`DOC`] and [`WRAPS`] hold none), the actuators' activation
/// addresses, then the wraps.
#[test]
fn each_check_is_made_in_mujocos_order() {
    type Edit = fn(&mut Model);
    let plugin = |index| {
        Some(ReferenceError::Object {
            field: "actuator_plugin",
            index,
            id: 0,
            total: 0,
        })
    };
    let cases: [(&str, &str, Edit, Option<ReferenceError>); 8] = [
        (
            "actuator 0's plugin 0",
            DOC,
            |m| m.actuator_plugin[0] = Some(0),
            plugin(0),
        ),
        (
            "body_dofadr[2] and body_jntadr[3] past",
            DOC,
            |m| {
                m.body_dof_adr[2] = Some(99);
                m.body_jnt_adr[3] = Some(99);
            },
            Some(past("body_jntadr", 3, 99, 1, 4)),
        ),
        (
            "body_geomadr[0] and body_dofadr[2] past",
            DOC,
            |m| {
                m.body_geom_adr[0] = Some(99);
                m.body_dof_adr[2] = Some(99);
            },
            Some(past("body_dofadr", 2, 99, 2, 11)),
        ),
        (
            "actuator 0's plugin 0 and body_geomadr[5] past",
            DOC,
            |m| {
                m.actuator_plugin[0] = Some(0);
                m.body_geom_adr[5] = Some(99);
            },
            Some(past("body_geomadr", 5, 99, 2, 4)),
        ),
        (
            "actuator 1's plugin 0 and actuator 0's actadr past",
            DOC,
            |m| {
                m.actuator_plugin[1] = Some(0);
                m.actuator_act_adr[0] = Some(3);
            },
            plugin(1),
        ),
        (
            "actuator 0's plugin 0 and actuator 1's actadr 2 + 1 past",
            DOC,
            |m| {
                m.actuator_plugin[0] = Some(0);
                m.actuator_act_adr[1] = Some(2);
            },
            plugin(0),
        ),
        (
            "actuator 0's actadr and wrap 0's joint past",
            WRAPS,
            |m| {
                m.actuator_act_adr[0] = Some(1);
                m.wrap_objid[0] = 2;
            },
            Some(past("actuator_actadr", 0, 1, 0, 0)),
        ),
        (
            "actuator 0's plugin 0 and wrap 0's joint past",
            WRAPS,
            |m| {
                m.actuator_plugin[0] = Some(0);
                m.wrap_objid[0] = 2;
            },
            plugin(0),
        ),
    ];
    for (name, doc, edit, want) in cases {
        assert_eq!(checked(doc, edit), want, "{name}");
    }
}

/// Each refusal's words, this crate's, begin with MuJoCo's name for the
/// field it refuses, which MuJoCo's own name ("Invalid model: `field` out of
/// bounds.", `engine_io.c:1843`, `:1982-2002`); a wrap's −1 is written as
/// MuJoCo holds it.
#[test]
fn each_refusal_names_mujocos_field() {
    let words = |doc: &str, edit: fn(&mut Model)| checked(doc, edit).expect("refused").to_string();
    assert_eq!(
        words(DOC, |m| m.body_jnt_adr[1] = Some(5)),
        "body_jntadr 1: address 5 + count 0 is past the model's 4"
    );
    assert_eq!(
        words(DOC, |m| m.body_jnt_adr[2] = None),
        "body_jntadr 2: 2 with no address"
    );
    assert_eq!(
        words(DOC, |m| m.actuator_plugin[0] = Some(0)),
        "actuator_plugin 0: 0, past the model's 0"
    );
    assert_eq!(
        words(WRAPS, |m| m.wrap_objid[0] = 2),
        "wrap_objid 0: Joint 2, not one of the model's 2"
    );
    assert_eq!(
        words(WRAPS, |m| m.wrap_objid[3] = usize::MAX),
        "wrap_objid 3: Geom -1, not one of the model's 2"
    );
}

/// Each wrap id MuJoCo 3.5.0 loads and refuses on [`WRAPS`] (njnt 2, nsite
/// 3, ngeom 2), checked alike: a joint's id at njnt or −1, a site's at
/// nsite, a sphere's at ngeom or −1 refused; a pulley's id, which MuJoCo
/// does not read, loads at 99. Of an address and a wrap id both past their
/// totals, MuJoCo names the address (`body_jntadr`), and so does this crate.
#[test]
fn each_wrap_id_is_checked_as_mujoco_checks_it() {
    use WrapType::{Geom, Joint, Pulley, Site};
    type Edit = fn(&mut Model);
    let model = load_model(WRAPS).expect("loads");
    // MuJoCo 3.5.0's wrap_type and wrap_objid, the pulley's -1 as usize::MAX.
    assert_eq!(
        model.wrap_type,
        [Joint, Joint, Site, Geom, Site, Pulley, Site, Site]
    );
    assert_eq!(model.wrap_objid, [0, 1, 0, 0, 1, usize::MAX, 1, 2]);
    let wrap = |wrap, kind, objid, total| {
        Some(ReferenceError::WrapObject {
            wrap,
            kind,
            objid,
            total,
        })
    };
    let cases: [(&str, Edit, Option<ReferenceError>); 7] = [
        ("as loaded", |_| {}, None),
        (
            "joint wrap at njnt",
            |m| m.wrap_objid[0] = 2,
            wrap(0, Joint, 2, 2),
        ),
        (
            "joint wrap at -1",
            |m| m.wrap_objid[0] = usize::MAX,
            wrap(0, Joint, usize::MAX, 2),
        ),
        (
            "site wrap at nsite",
            |m| m.wrap_objid[2] = 3,
            wrap(2, Site, 3, 3),
        ),
        (
            "sphere wrap at ngeom",
            |m| m.wrap_objid[3] = 2,
            wrap(3, Geom, 2, 2),
        ),
        (
            "sphere wrap at -1",
            |m| m.wrap_objid[3] = usize::MAX,
            wrap(3, Geom, usize::MAX, 2),
        ),
        ("pulley at 99", |m| m.wrap_objid[5] = 99, None),
    ];
    for (name, edit, want) in cases {
        assert_eq!(checked(WRAPS, edit), want, "{name}");
    }
    let both = checked(WRAPS, |m| {
        m.body_jnt_adr[1] = Some(9);
        m.wrap_objid[0] = 2;
    });
    assert_eq!(
        both,
        Some(past("body_jntadr", 1, 9, 1, 2)),
        "the address named first"
    );
}
