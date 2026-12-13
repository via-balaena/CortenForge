//! A flex against a flex and against itself, against MuJoCo 3.5.0.
//!
//! MuJoCo pairs two flexes in its broadphase, descends their hierarchies
//! together, each pair of leaves to `mj_collideElems`, and sorts the pair's
//! contacts by element; without the midphase, every element of the first
//! against every element of the second. After every pair, each flex's
//! internal collisions, then its active elements against each other,
//! through its hierarchy, by sweep and prune, or each pair in turn. Two
//! cables' elements meet as capsules, any other two through the convex route
//! (`engine_collision_driver.c:264-482`, `:622-847`, `:1714-1806`,
//! `:1809-1861`, `:2002-2180`). The golden is
//! `assets/golden/flex/flex_self.json`, from the unfused MuJoCo 3.5.0
//! oracle (`scripts/gen_flex_self_reference.py`, which describes its
//! cases).

use nalgebra::Vector3;
use serde_json::Value;
use sim_core::{Contact, SolverType, StepError};
use sim_mjcf::load_model;

use super::flex_golden::{differences, floats};
use super::flex_test_utils::{triples, uniform, vertex_bodies};

fn golden() -> Value {
    serde_json::from_str(include_str!("../assets/golden/flex/flex_self.json"))
        .expect("flex self golden parses")
}

/// The golden of a body's geoms against a flex (`flex_rigid_parity.rs`'s).
fn rigid_golden() -> Value {
    serde_json::from_str(include_str!("../assets/golden/flex/flex_rigid.json"))
        .expect("flex rigid golden parses")
}

/// The case `name` of `golden`.
fn case<'a>(golden: &'a Value, name: &str) -> &'a Value {
    golden["cases"]
        .as_array()
        .expect("cases")
        .iter()
        .find(|c| c["name"] == name)
        .unwrap_or_else(|| panic!("the golden's {name}"))
}

/// Each case of the golden as [`differences`] compares it.
#[test]
fn flexes_collide_with_each_other_as_mujoco() {
    let off = differences(&golden());
    assert!(
        off.is_empty(),
        "{} values differ:\n{}",
        off.len(),
        off.join("\n")
    );
}

/// A rigid flex does not collide with itself (`engine_collision_driver.c:
/// 439`): the golden's folded strip, its elements within reach of each other,
/// collides with itself as a flex of bodies with three slides, and not once
/// it is rigid. A flex of jointless bodies is not rigid (MuJoCo's rigid flex
/// is one on a single body, which sim-mjcf refuses), so the jointless strip
/// is set rigid on the loaded model.
#[test]
fn a_rigid_flex_does_not_collide_with_itself() {
    let strip = |pinned: &[usize]| {
        let (bodies, names) = vertex_bodies(
            "s",
            &triples(
                "0 0 0  0 0.05 0  0.05 0 0  0.05 0.05 0  0.1 0 0  0.1 0.05 0  0.15 0 0
                 0.15 0.05 0  0.2 0 0  0.2 0.05 0  0.212 0.012 0.012  0.212 0.062 0.012
                 0.162 0.012 0.012  0.162 0.062 0.012  0.112 0.012 0.012
                 0.112 0.062 0.012  0.062 0.012 0.012  0.062 0.062 0.012
                 0.012 0.012 0.012  0.012 0.062 0.012",
            ),
            &uniform(2.0, 20),
            pinned,
            None,
        );
        format!(
            r#"<mujoco><option gravity="0 0 0"><flag equality="disable"/></option><worldbody>{bodies}</worldbody>
              <deformable><flex name="s" dim="2" radius="0.01" body="{names}"
                  element="0 2 1  2 3 1  2 4 3  4 5 3  4 6 5  6 7 5  6 8 7  8 9 7  8 10 9
                           10 11 9  10 12 11  12 13 11  12 14 13  14 15 13  14 16 15
                           16 17 15  16 18 17  18 19 17">
                <contact selfcollide="narrow" internal="false"/>
              </flex></deformable></mujoco>"#
        )
    };
    let contacts = |xml: &str, rigid: bool| {
        let mut model = load_model(xml).expect("load");
        assert!(!model.flex_rigid[0], "loaded: no rigid flex");
        model.flex_rigid[0] = rigid;
        let mut data = model.make_data();
        data.forward(&model).expect("forward");
        data.ncon
    };
    let ncon = contacts(&strip(&[]), false);
    assert!(ncon > 0, "three slides each: {ncon} contacts with itself");
    let all: Vec<usize> = (0..20).collect();
    assert_eq!(
        contacts(&strip(&all), true),
        0,
        "a rigid flex: no contact with itself"
    );
}

/// An elliptic cone of condim 4, 5 or 6 on a flex's contacts at the dense
/// size with islands (registry `D-FLEX-NO-TREE`): where neither side turns,
/// the torsional and rolling rows reach no tree, and MuJoCo 3.5.0 stops
/// (`gen_flex_self_reference.py`'s `mujoco_cone_stops`,
/// `gen_flex_rigid_reference.py`'s `mujoco_stops`). sim-core puts those rows
/// in their contact's island and steps on: each golden case recorded without
/// islands (a flex's own contacts, two flexes', two such pairs apart, and a
/// world plane's under a cloth), run with them, keeps every contact's rows
/// in one island, and its acceleration within 1e-8 of MuJoCo's without
/// islands.
#[test]
fn an_elliptic_cone_s_rows_stay_in_their_contact_s_island() {
    let (golden, rigid) = (golden(), rigid_golden());
    let cases: Vec<&Value> = golden["cases"]
        .as_array()
        .expect("cases")
        .iter()
        .filter(|c| c["name"].as_str().expect("name").ends_with("_no_islands"))
        .chain([case(&rigid, "plane_cloth_elliptic_condim4_no_islands")])
        .collect();
    assert_eq!(cases.len(), 6, "the goldens' cases without islands");
    for case in cases {
        let name = case["name"].as_str().expect("name");
        let ours = case["ours"].as_str().expect("ours");
        let with_islands = ours.replace(r#" island="disable""#, "");
        assert_ne!(with_islands, ours, "{name}: the island flag");
        let model = load_model(&with_islands).expect("load");
        let mut data = model.make_data();
        data.forward(&model).expect("forward");
        let islands = match name {
            "two_pairs_elliptic_condim4_no_islands" => 2,
            "plane_cloth_elliptic_condim4_no_islands" => 9,
            _ => 1,
        };
        assert_eq!(data.nisland, islands, "{name}: islands");
        for row in 0..data.efc_type.len() {
            assert!(data.efc_island[row] >= 0, "{name}: row {row} in an island");
            let same = row > 0
                && (data.efc_type[row], data.efc_id[row])
                    == (data.efc_type[row - 1], data.efc_id[row - 1]);
            if same {
                assert_eq!(
                    data.efc_island[row],
                    data.efc_island[row - 1],
                    "{name}: row {row} with its contact"
                );
            }
        }
        let want = floats(&case["qacc"]);
        for (i, (a, b)) in data.qacc.iter().zip(&want).enumerate() {
            assert!(
                (a - b).abs() <= 1e-8 * b.abs().max(1.0),
                "{name}: qacc[{i}] {a:e}, MuJoCo without islands {b:e}"
            );
        }
    }
}

/// A pinned vertex is on its parent body in MuJoCo's document; sim-mjcf
/// refuses that form, so its document gives each pinned vertex a jointless
/// body of its own (registry `D-FLEX-PINNED-BODY`): two elements each holding
/// a pinned vertex, or a world geom and such an element, collide here, where
/// MuJoCo's same-body skip drops them. On each of the golden's pinned scenes
/// sim-core lists every contact MuJoCo lists, and adds some, each between two
/// such sides.
#[test]
fn pinned_vertices_are_their_own_bodies() {
    let golden = golden();
    let scenes = golden["pinned"].as_array().expect("pinned scenes");
    assert_eq!(scenes.len(), 3, "the golden's pinned scenes");
    for scene in scenes {
        let name = scene["name"].as_str().expect("name");
        let model = load_model(scene["ours"].as_str().expect("ours")).expect("load");
        let mut data = model.make_data();
        data.forward(&model).expect("forward");
        let id = |o: Option<usize>| o.map_or(-1, |x| i64::try_from(x).expect("fits"));
        let ours: Vec<Vec<i64>> = data
            .contacts
            .iter()
            .map(|c| {
                [c.geom, c.flex, c.elem, c.vert]
                    .iter()
                    .flat_map(|s| s.map(id))
                    .collect()
            })
            .collect();
        let mujoco: Vec<Vec<i64>> = scene["contacts"]
            .as_array()
            .expect("contacts")
            .iter()
            .map(|c| {
                c.as_array()
                    .expect("sides")
                    .iter()
                    .map(|x| x.as_i64().expect("id"))
                    .collect()
            })
            .collect();
        for c in &mujoco {
            assert!(ours.contains(c), "{name}: MuJoCo's contact {c:?}");
        }
        let pinned = |f: usize, v: usize| {
            scene["pins"][f.to_string()]
                .as_array()
                .is_some_and(|p| p.iter().any(|x| x.as_u64() == u64::try_from(v).ok()))
        };
        let pinned_side = |c: &sim_core::Contact, k: usize| match (c.geom[k], c.flex[k], c.elem[k])
        {
            (Some(g), _, _) => model.geom_body[g] == 0,
            (None, Some(f), Some(e)) => {
                let global = model.flex_elemadr[f] + e;
                let adr = model.flexelem_dataadr[global];
                model.flexelem_data[adr..adr + model.flexelem_datanum[global]]
                    .iter()
                    .any(|&v| pinned(f, v - model.flex_vertadr[f]))
            }
            _ => false,
        };
        let added: Vec<&sim_core::Contact> = data
            .contacts
            .iter()
            .zip(&ours)
            .filter(|(_, sides)| !mujoco.contains(sides))
            .map(|(c, _)| c)
            .collect();
        assert!(!added.is_empty(), "{name}: contacts MuJoCo skips");
        for c in added {
            assert!(
                pinned_side(c, 0) && pinned_side(c, 1),
                "{name}: an added contact between two pinned sides, {c:?}"
            );
        }
    }
}

/// Compare `got` against MuJoCo 3.5.0 IEEE-754 `expected_bits`: bit-for-bit on
/// macOS arm64, and finite within `tol` on every target (never passing `NaN`).
fn assert_oracle_f64_slice(label: &str, got: &[f64], expected_bits: &[u64], tol: f64) {
    assert_eq!(got.len(), expected_bits.len(), "{label}: length");
    for (i, (&v, &bits)) in got.iter().zip(expected_bits).enumerate() {
        let exp = f64::from_bits(bits);
        assert!(
            v.is_finite(),
            "{label}[{i}]: non-finite {v} (expected {exp})"
        );
        if cfg!(all(target_os = "macos", target_arch = "aarch64")) {
            assert_eq!(
                v.to_bits(),
                bits,
                "{label}[{i}]: got {v} ({:#018x}), expected {exp} ({bits:#018x})",
                v.to_bits()
            );
        } else {
            assert!(
                (v - exp).abs() <= tol,
                "{label}[{i}]: got {v}, expected {exp} (diff {})",
                (v - exp).abs()
            );
        }
    }
}

/// A flex's condim of 2 produces contacts of dimension 2 (closing
/// `D-FLEX-CONDIM`, ledger L385; `gen_flex_self_reference.py`'s
/// `mujoco_condim_kept`): the bent cable's internal contacts, a sphere of
/// condim 1 on a cloth, and a sphere of condim 3 on a cloth of priority 1;
/// under elliptic cones with nonzero `qvel`, Newton, CG and PGS converge to
/// one solution without `PrimalPrepare`'s buffer overrun (`D-ELLIPTIC-CONDIM2`).
#[test]
fn a_flex_condim_of_2_has_dimension_2() {
    let (golden, rigid) = (golden(), rigid_golden());
    let cable = case(&golden, "cable_v_internal")["ours"]
        .as_str()
        .expect("ours");
    let sphere = case(&rigid, "sphere_cloth")["ours"].as_str().expect("ours");
    let flex = r#"selfcollide="none" internal="#;
    let geom = r#"<geom type="sphere" size="0.03"/>"#;
    assert_eq!(cable.matches(flex).count(), 1, "the cable's contact");
    assert_eq!(sphere.matches(flex).count(), 1, "the cloth's contact");
    assert_eq!(sphere.matches(geom).count(), 1, "the sphere");

    let cable_xml = cable.replace(flex, &format!(r#"condim="2" {flex}"#));
    let sphere_xml = sphere
        .replace(flex, &format!(r#"condim="2" {flex}"#))
        .replace(geom, r#"<geom type="sphere" size="0.03" condim="1"/>"#);
    let sphere_prio_xml = sphere.replace(flex, &format!(r#"condim="2" priority="1" {flex}"#));

    for (name, xml, expected_ncon, expected_nefc, expected_qacc) in [
        (
            "the cable",
            &cable_xml,
            2usize,
            4usize,
            Some([
                0x0000_0000_0000_0000u64,
                0x0000_0000_0000_0000,
                0xc023_9eb8_51eb_851f,
                0x0000_0000_0000_0000,
                0x0000_0000_0000_0000,
                0xc023_9eb8_51eb_851f,
            ]),
        ),
        (
            "the sphere",
            &sphere_xml,
            1,
            2,
            Some([
                0x0000_0000_0000_0000,
                0x0000_0000_0000_0000,
                0xbff0_90c1_74c1_3378,
                0x0000_0000_0000_0000,
                0x0000_0000_0000_0000,
                0x0000_0000_0000_0000,
            ]),
        ),
        ("the higher-priority cloth", &sphere_prio_xml, 1, 2, None),
    ] {
        let model = load_model(xml).expect("load");
        let mut data = model.make_data();
        data.forward(&model).expect("forward");
        assert_eq!(data.ncon, expected_ncon, "{name}: ncon");
        assert!(
            data.contacts.iter().all(|c| c.dim == 2),
            "{name}: dimension 2"
        );
        assert_eq!(data.efc_type.len(), expected_nefc, "{name}: nefc");
        if let Some(qacc_bits) = expected_qacc {
            assert_oracle_f64_slice(name, &data.qacc.as_slice()[..6], &qacc_bits, 1e-12);
        }
    }

    // D-ELLIPTIC-CONDIM2: multi-contact elliptic dim=2 cable with nonzero qvel
    // neither panics nor aliases row i + 2's quad slot / search.
    let mut pgs_force = Vec::new();
    for (solver_attr, tol_force) in [("PGS", 0.0), ("Newton", 1e-2), ("CG", 1e-2)] {
        let xml = cable_xml.replace(
            "<option ",
            &format!(
                r#"<option cone="elliptic" solver="{solver_attr}" iterations="200" tolerance="1e-12" "#
            ),
        );
        let model = load_model(&xml).expect("load elliptic cable");
        let mut data = model.make_data();
        for i in 0..model.nv {
            let v = [-0.4, -0.2, 0.0, 0.2, 0.4][i % 5];
            data.qvel[i] = v;
        }
        data.step(&model).expect("step elliptic cable");
        assert_eq!(data.efc_type.len(), 4);
        assert!(data.efc_force.iter().all(|f| f.is_finite()));
        assert!(data.qacc.iter().all(|a| a.is_finite()));
        if solver_attr == "PGS" {
            pgs_force = data.efc_force.as_slice().to_vec();
            assert!(pgs_force[0] > 1.0 && pgs_force[1] < -1.0, "{pgs_force:?}");
        } else {
            for (k, (&got, &ref_f)) in data.efc_force.iter().zip(&pgs_force).enumerate() {
                assert!(
                    (got - ref_f).abs() <= tol_force,
                    "{solver_attr} efc_force[{k}] = {got}, PGS = {ref_f}"
                );
            }
        }
    }
}

/// Code-built / mutated `condim` 2 and 5 across geom contacts, `<pair>`
/// contacts, and `Contact::with_condim` match MuJoCo 3.5.0 for pyramidal and
/// elliptic cones (ledger L385; `D-ELLIPTIC-CONDIM2` for primal elliptic
/// `condim = 2`).
#[test]
fn condim_2_and_5_pyramidal_and_elliptic_match_mujoco() {
    for cd in 1..=6 {
        let c = Contact::with_condim(
            Vector3::zeros(),
            Vector3::z(),
            0.01,
            0,
            1,
            0.8,
            0.2,
            0.05,
            cd,
            [0.02, 1.0],
            [0.9, 0.95, 0.001, 0.5, 2.0],
        );
        assert_eq!(c.dim, usize::try_from(cd).unwrap());
    }

    let geom_pyramidal_xml = r#"<mujoco>
  <option cone="pyramidal" timestep="0.002"/>
  <worldbody>
    <geom name="g1" type="plane" size="2 2 0.1" friction="0.8 0.2 0.05"/>
    <body name="b" pos="0 0 0.08">
      <freejoint/>
      <geom name="g2" type="sphere" size="0.1" mass="1" friction="0.8 0.2 0.05"/>
    </body>
  </worldbody>
</mujoco>"#;

    let geom_elliptic_xml = r#"<mujoco>
  <option cone="elliptic" timestep="0.002"/>
  <worldbody>
    <geom name="g1" type="plane" size="2 2 0.1" friction="0.8 0.2 0.05"/>
    <body name="b" pos="0 0 0.08">
      <freejoint/>
      <geom name="g2" type="sphere" size="0.1" mass="1" friction="0.8 0.2 0.05"/>
    </body>
  </worldbody>
</mujoco>"#;

    let qvel0 = [0.3, -0.2, -0.1, 0.4, -0.5, 0.25];

    // 1. Broadphase geom contacts under Newton: pyramidal cd=2, pyramidal cd=5, elliptic cd=5.
    for (label, xml, cd, exp_nefc, exp_r, exp_force, exp_qvel) in [
        (
            "geom Newton pyramidal cd=2",
            geom_pyramidal_xml,
            2i32,
            2usize,
            &[0x3fbc_48b1_76ef_55fcu64; 2][..],
            &[0x4043_055a_785d_f4fdu64, 0x403f_1b2f_3c20_f7b8][..],
            [
                0x3fd3_3333_3333_3333u64,
                0xbfc8_2df9_18dc_949e,
                0x3f93_1fce_e114_bad4,
                0x3fe4_ca33_a0f4_08ea,
                0xbfe0_0000_0000_0000,
                0x3fd0_0000_0000_0000,
            ],
        ),
        (
            "geom Newton pyramidal cd=5",
            geom_pyramidal_xml,
            5,
            8,
            &[0x3fbc_48b1_76ef_55fc; 8][..],
            &[
                0x401b_aacc_8fb4_0e15,
                0x0000_0000_0000_0000,
                0x403c_2446_c171_5482,
                0x0000_0000_0000_0000,
                0x4006_db7c_cf06_65d6,
                0x400b_0b75_e124_2e78,
                0x0000_0000_0000_0000,
                0x403f_53b8_d636_d8d4,
            ][..],
            [
                0x3fd0_517b_6ac2_03a2,
                0xbfc8_2ef5_efa1_959b,
                0x3f9a_3ddc_ff45_2068,
                0x3fe4_c4a5_68df_e348,
                0xbfd1_48e7_0598_4651,
                0x3fc9_4cd7_e303_8bca,
            ],
        ),
        (
            "geom Newton elliptic cd=5",
            geom_elliptic_xml,
            5,
            5,
            &[
                0x3faa_f286_bca1_af30,
                0x3faa_f286_bca1_af30,
                0x3faa_f286_bca1_af30,
                0x3fea_f286_bca1_af30,
                0x402a_f286_bca1_af30,
            ][..],
            &[
                0x4051_5472_b020_c4b6,
                0x4016_6fdb_39ad_ea12,
                0x403b_85c3_9046_61d1,
                0xbfba_db5d_ffc9_0109,
                0xc001_346a_cefa_cbef,
            ][..],
            [
                0x3fcf_5aaf_3739_c226,
                0xbfc8_29fe_41f0_c609,
                0x3f93_79b7_7c02_afd4,
                0x3fe4_e096_99e2_72f3,
                0xbfd5_8dde_6934_f7ed,
                0x3fc9_4928_800d_c030,
            ],
        ),
    ] {
        let mut model = load_model(xml).expect("load");
        model.geom_condim.fill(cd);
        let mut data = model.make_data();
        data.qvel.as_mut_slice().copy_from_slice(&qvel0);
        data.step(&model).expect("step");
        assert_eq!(data.contacts[0].dim, usize::try_from(cd).unwrap());
        assert_eq!(data.efc_type.len(), exp_nefc);
        assert_oracle_f64_slice(&format!("{label} efc_R"), &data.efc_R, exp_r, 1e-12);
        assert_oracle_f64_slice(
            &format!("{label} efc_force"),
            data.efc_force.as_slice(),
            exp_force,
            1e-10,
        );
        assert_oracle_f64_slice(
            &format!("{label} qvel"),
            data.qvel.as_slice(),
            &exp_qvel,
            1e-11,
        );
    }

    // 2. Explicit <pair> contacts under PGS: pyramidal & elliptic cd=2 and cd=5.
    let pair_pyramidal_pgs_xml = r#"<mujoco>
  <option cone="pyramidal" solver="PGS" timestep="0.002"/>
  <worldbody>
    <geom name="g1" type="plane" size="2 2 0.1" friction="0.8 0.2 0.05"/>
    <body name="b" pos="0 0 0.08">
      <freejoint/>
      <geom name="g2" type="sphere" size="0.1" mass="1" friction="0.8 0.2 0.05"/>
    </body>
  </worldbody>
  <contact>
    <pair geom1="g1" geom2="g2" condim="3" friction="0.8 0.8 0.2 0.05 0.05"/>
  </contact>
</mujoco>"#;

    let pair_elliptic_pgs_xml = r#"<mujoco>
  <option cone="elliptic" solver="PGS" timestep="0.002"/>
  <worldbody>
    <geom name="g1" type="plane" size="2 2 0.1" friction="0.8 0.2 0.05"/>
    <body name="b" pos="0 0 0.08">
      <freejoint/>
      <geom name="g2" type="sphere" size="0.1" mass="1" friction="0.8 0.2 0.05"/>
    </body>
  </worldbody>
  <contact>
    <pair geom1="g1" geom2="g2" condim="3" friction="0.8 0.8 0.2 0.05 0.05"/>
  </contact>
</mujoco>"#;

    for (label, xml, cd, exp_nefc, exp_force, exp_qvel) in [
        (
            "pair PGS pyramidal cd=2",
            pair_pyramidal_pgs_xml,
            2i32,
            2usize,
            &[0x4043_055a_3fa5_9f94u64, 0x403f_1b2f_1946_87b4][..],
            [
                0x3fd3_3333_3333_3333u64,
                0xbfc8_2df9_28f4_cb46,
                0x3f93_1fcd_b160_4a54,
                0x3fe4_ca33_466b_d562,
                0xbfe0_0000_0000_0000,
                0x3fd0_0000_0000_0000,
            ],
        ),
        (
            "pair PGS pyramidal cd=5",
            pair_pyramidal_pgs_xml,
            5,
            8,
            &[
                0x401b_b752_f620_0851,
                0x0000_0000_0000_0000,
                0x403c_3495_fb4d_bb23,
                0x0000_0000_0000_0000,
                0x4006_06a8_5698_3d8a,
                0x400a_3c39_c6b9_9c71,
                0x0000_0000_0000_0000,
                0x403f_6f3b_cc72_6475,
            ][..],
            [
                0x3fd0_4fcf_dfb6_811c,
                0xbfc8_2e51_c4b4_38eb,
                0x3f9a_327c_28ee_cd88,
                0x3fe4_c840_da57_0ca2,
                0xbfd1_4f58_0a41_602b,
                0x3fc9_43e4_1964_34f6,
            ],
        ),
        (
            "pair PGS elliptic cd=2",
            pair_elliptic_pgs_xml,
            2,
            2,
            &[0x4051_5472_b020_c49b, 0x4016_6fdb_39ad_e9e5][..],
            [
                0x3fd3_3333_3333_3333,
                0xbfc8_29fe_41f0_c606,
                0x3f93_79b7_7c02_afd8,
                0x3fe4_e096_99e2_72ec,
                0xbfe0_0000_0000_0000,
                0x3fd0_0000_0000_0000,
            ],
        ),
        (
            "pair PGS elliptic cd=5",
            pair_elliptic_pgs_xml,
            5,
            5,
            &[
                0x4051_5472_b020_c49b,
                0x4016_6fdb_39ad_e9e5,
                0x403b_85c3_9046_619c,
                0xbfba_db5d_ffc8_ff40,
                0xc001_346a_cefa_cbf1,
            ][..],
            [
                0x3fcf_5aaf_3739_c226,
                0xbfc8_29fe_41f0_c606,
                0x3f93_79b7_7c02_afd8,
                0x3fe4_e096_99e2_72ec,
                0xbfd5_8dde_6934_f7f0,
                0x3fc9_4928_800d_c030,
            ],
        ),
    ] {
        let mut model = load_model(xml).expect("load");
        model.contact_pairs[0].condim = cd;
        let mut data = model.make_data();
        data.qvel.as_mut_slice().copy_from_slice(&qvel0);
        data.step(&model).expect("step");
        assert_eq!(data.contacts[0].dim, usize::try_from(cd).unwrap());
        assert_eq!(data.efc_type.len(), exp_nefc);
        assert_oracle_f64_slice(
            &format!("{label} efc_force"),
            data.efc_force.as_slice(),
            exp_force,
            1e-10,
        );
        assert_oracle_f64_slice(
            &format!("{label} qvel"),
            data.qvel.as_slice(),
            &exp_qvel,
            1e-11,
        );
    }

    // 3. D-ELLIPTIC-CONDIM2: Newton and CG on elliptic cd=2 leave x-velocity
    // untouched (J[:, 0] == 0) and match PGS to solver tolerance.
    let pgs_qvel_cd2 = [
        f64::from_bits(0x3fd3_3333_3333_3333),
        f64::from_bits(0xbfc8_29fe_41f0_c606),
        f64::from_bits(0x3f93_79b7_7c02_afd8),
        f64::from_bits(0x3fe4_e096_99e2_72ec),
        f64::from_bits(0xbfe0_0000_0000_0000),
        f64::from_bits(0x3fd0_0000_0000_0000),
    ];
    for solver in [SolverType::Newton, SolverType::CG] {
        let mut model = load_model(geom_elliptic_xml).expect("load");
        model.solver_type = solver;
        model.solver_iterations = 200;
        model.solver_tolerance = 1e-12;
        model.geom_condim.fill(2);
        let mut data = model.make_data();
        data.qvel.as_mut_slice().copy_from_slice(&qvel0);
        data.step(&model).expect("step");
        assert_oracle_f64_slice(
            &format!("{solver:?} elliptic cd=2 efc_R"),
            data.efc_R.as_slice(),
            &[0x3faa_f286_bca1_af30; 2],
            1e-12,
        );
        for (i, (&got, &exp)) in data.qvel.iter().zip(&pgs_qvel_cd2).enumerate() {
            assert!(
                got.is_finite() && (got - exp).abs() <= 1e-11,
                "{solver:?} qvel[{i}] = {got}, expected {exp}"
            );
        }
    }
}

/// Resolved `condim` outside `1..=6` returns `StepError::InvalidCondim` across
/// broadphase geom, explicit `<pair>`, geom–flex, and flex–self contacts
/// (ledger L385).
#[test]
fn condim_outside_1_to_6_returns_invalid_condim() {
    let geom_xml = r#"<mujoco>
  <worldbody>
    <geom name="g1" type="plane" size="2 2 0.1"/>
    <body name="b" pos="0 0 0.08">
      <freejoint/>
      <geom name="g2" type="sphere" size="0.1" mass="1"/>
    </body>
  </worldbody>
</mujoco>"#;

    for bad in [-1, 0, 7] {
        let mut model = load_model(geom_xml).expect("load");
        model.geom_condim[1] = bad;
        model.geom_priority[1] = 1;
        let mut data = model.make_data();
        let expected = StepError::InvalidCondim {
            contact: 0,
            condim: bad,
        };
        assert_eq!(data.forward(&model), Err(expected));
        assert_eq!(data.step(&model), Err(expected));
        assert_eq!(data.inverse(&model), Err(expected));
    }

    // An explicit <pair> takes pair.condim, ignoring out-of-range geom_condim
    // (as MuJoCo's ipair >= 0), and refuses an out-of-range pair.condim.
    let pair_xml = r#"<mujoco>
  <worldbody>
    <geom name="g1" type="plane" size="2 2 0.1"/>
    <body name="b" pos="0 0 0.08">
      <freejoint/>
      <geom name="g2" type="sphere" size="0.1" mass="1"/>
    </body>
  </worldbody>
  <contact>
    <pair geom1="g1" geom2="g2" condim="3"/>
  </contact>
</mujoco>"#;

    let mut valid_pair = load_model(pair_xml).expect("load");
    valid_pair.geom_condim = vec![-5, 99];
    let mut data = valid_pair.make_data();
    data.forward(&valid_pair)
        .expect("explicit pair overrides geom_condim");
    assert_eq!(data.contacts[0].dim, 3);

    for bad in [-2, 0, 8] {
        let mut model = load_model(pair_xml).expect("load");
        model.contact_pairs[0].condim = bad;
        let mut data = model.make_data();
        assert_eq!(
            data.forward(&model),
            Err(StepError::InvalidCondim {
                contact: 0,
                condim: bad,
            })
        );
    }

    // Geom-flex and flex-self contacts check resolved condim (priority-gated).
    let (golden, rigid) = (golden(), rigid_golden());
    let sphere = case(&rigid, "sphere_cloth")["ours"].as_str().expect("ours");
    for bad in [-1, 0, 7] {
        let mut model = load_model(sphere).expect("load sphere_cloth");
        model.flex_condim.fill(bad);
        model.flex_priority.fill(1);
        let mut data = model.make_data();
        assert_eq!(
            data.forward(&model),
            Err(StepError::InvalidCondim {
                contact: 0,
                condim: bad,
            })
        );

        // When the sphere's priority is higher, its condim=3 wins and runs.
        model.geom_priority.fill(2);
        let mut ok_data = model.make_data();
        ok_data.forward(&model).expect("higher-priority geom wins");
        assert_eq!(ok_data.contacts[0].dim, 3);
    }

    let cable = case(&golden, "cable_v_internal")["ours"]
        .as_str()
        .expect("ours");
    for bad in [-3, 0, 9] {
        let mut model = load_model(cable).expect("load cable");
        model.flex_condim.fill(bad);
        let mut data = model.make_data();
        assert_eq!(
            data.forward(&model),
            Err(StepError::InvalidCondim {
                contact: 0,
                condim: bad,
            })
        );
    }
}
