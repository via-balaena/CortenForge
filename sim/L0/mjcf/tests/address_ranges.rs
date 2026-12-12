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

// The expected values are MuJoCo's, compared exactly.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_core::Model;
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
