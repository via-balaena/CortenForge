//! A document's `<compiler>` and `<option>`, written more than once, the one `<flag>` each
//! `<option>` may hold, and a body's `<inertial>` written twice in a frame's subtree, as MuJoCo
//! 3.5.0 reads them (`xml_native_reader.cc`, the Compiler and Option loops, `Body`): each reads
//! onto the same settings and sets only what it writes. Each expected value was measured on
//! MuJoCo 3.5.0.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::float_cmp
)]

use sim_core::{DISABLE_CONTACT, DISABLE_GRAVITY, ENABLE_ENERGY, ENABLE_SLEEP, Model};
use sim_mjcf::load_model;

fn load(xml: &str) -> Model {
    load_model(xml).unwrap_or_else(|e| panic!("refused: {e}"))
}

/// A hinge with a range, under `sections`.
fn with(sections: &str) -> String {
    format!(
        r#"<mujoco>{sections}<worldbody><body><joint type="hinge" range="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#
    )
}

#[test]
fn a_later_compiler_keeps_an_earlier_ones_settings() {
    // Before: a later <compiler> reset every setting it did not write, so
    // `angle="radian"` was lost and the range read in degrees.
    let m = load(&with(
        r#"<compiler angle="radian"/><compiler autolimits="true"/>"#,
    ));
    assert_eq!(m.jnt_range[0], (-1.0, 1.0));
    // Ledger L248 (dm_control's rodent): `angle`, then `meshdir`. MuJoCo:
    // the body's quat is (0.9848134698792882, 0.17361575258114187, 0, 0).
    let m = load(
        r#"<mujoco><compiler angle="radian"/><compiler meshdir="./"/>
        <worldbody><body euler="0.349 0 0"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
    );
    let q = m.body_quat[1];
    assert!((q.w - 0.984_813_469_879_288_2).abs() < 1e-15, "{q}");
    assert!((q.i - 0.173_615_752_581_141_87).abs() < 1e-15, "{q}");
}

#[test]
fn a_later_option_keeps_an_earlier_ones_settings_and_flags() {
    let m = load(&with(
        r#"<option timestep="0.001"/><option><flag energy="enable"/></option>"#,
    ));
    assert_eq!(m.timestep, 0.001);
    assert_ne!(m.enableflags & ENABLE_ENERGY, 0);
    // Ledger L75: a second <option> kept the sleep flag (before: cleared it).
    let m = load(&with(
        r#"<option><flag sleep="enable"/></option><option timestep="0.001"/>"#,
    ));
    assert_eq!(m.timestep, 0.001);
    assert_ne!(m.enableflags & ENABLE_SLEEP, 0);
    let m = load(&with(r#"<option gravity="0 0 -1"/><option wind="1 0 0"/>"#));
    assert_eq!(m.gravity.z, -1.0);
    assert_eq!(m.wind.x, 1.0);
}

#[test]
fn a_flag_in_each_of_two_options_merges() {
    let m = load(&with(
        r#"<option><flag gravity="disable"/></option><option><flag contact="disable"/></option>"#,
    ));
    assert_eq!(m.disableflags, DISABLE_GRAVITY | DISABLE_CONTACT);
    let m = load(&with(
        r#"<option><flag gravity="disable"/></option><option><flag gravity="enable"/></option>"#,
    ));
    assert_eq!(m.disableflags, 0);
}

#[test]
fn a_later_options_prefix_lies_over_an_earlier_ones() {
    // Book L09's Also line: o_solref 0.05 0.5, then 0.07, is 0.07 0.5; an
    // o_friction of three, then one, keeps the second and third.
    let m = load(&with(
        r#"<option o_solref="0.05 0.5" o_friction="0.7 0.8 0.1"/><option o_solref="0.07" o_friction="0.3"/>"#,
    ));
    assert_eq!(m.o_solref, [0.07, 0.5]);
    assert_eq!(m.o_friction, [0.3, 0.8, 0.1, 0.0001, 0.0001]);
    // o_solimp likewise (MuJoCo: 0.5 0.9 0.01 0.4 3, measured).
    let m = load(&with(
        r#"<option o_solimp="0.8 0.9 0.01 0.4 3"/><option o_solimp="0.5"/>"#,
    ));
    assert_eq!(m.o_solimp, [0.5, 0.9, 0.01, 0.4, 3.0]);
}

#[test]
fn a_later_options_disabled_actuator_groups_add_to_an_earlier_ones() {
    // MuJoCo ORs each group into the same mask: 1 2, then 3, is 0b1110.
    let m = load(&with(
        r#"<option actuatorgroupdisable="1 2"/><option actuatorgroupdisable="3"/>"#,
    ));
    assert_eq!(m.disableactuator, 0b1110);
    let m = load(&with(
        r#"<option actuatorgroupdisable="1 2"/><option timestep="0.001"/>"#,
    ));
    assert_eq!(m.disableactuator, 0b0110);
}

#[test]
fn a_compiler_with_a_closing_tag_keeps_an_earlier_ones_settings() {
    // Found untested by 0a1d7075's mutants: `<compiler>…</compiler>` takes
    // its own path through the parser. MuJoCo (measured): range -1 1.
    let m = load(&with(
        r#"<compiler angle="radian"></compiler><compiler autolimits="true"></compiler>"#,
    ));
    assert_eq!(m.jnt_range[0], (-1.0, 1.0));
}

/// Loads `compilers` over a unit tetrahedron mesh, `tet.obj`, found only in `b/`.
fn tetrahedron_found_in_b(compilers: &str) -> Result<Model, sim_mjcf::MjcfError> {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir(dir.path().join("a")).unwrap();
    std::fs::create_dir(dir.path().join("b")).unwrap();
    std::fs::write(
        dir.path().join("b/tet.obj"),
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n",
    )
    .unwrap();
    let main = dir.path().join("main.xml");
    std::fs::write(
        &main,
        format!(
            r#"<mujoco>{compilers}<asset><mesh name="t" file="tet.obj"/></asset>
            <worldbody><body><freejoint/><geom type="mesh" mesh="t"/></body></worldbody></mujoco>"#
        ),
    )
    .unwrap();
    sim_mjcf::load_model_from_file(&main)
}

#[test]
fn a_later_compilers_assetdir_lies_over_an_earlier_meshdir() {
    // MuJoCo writes assetdir into meshdir and texturedir as it reads it, then
    // reads meshdir over it (`xml_native_reader.cc`, Compiler). Measured:
    // meshdir a, then assetdir b, finds the mesh in b (body mass
    // 166.66666666666666); assetdir b then meshdir a, in two elements or in
    // one, looks in a ("Error opening file 'a/tet.obj'"). Before: a later
    // assetdir lost to an earlier meshdir.
    let m = tetrahedron_found_in_b(r#"<compiler meshdir="a"/><compiler assetdir="b"/>"#)
        .unwrap_or_else(|e| panic!("refused: {e}"));
    assert!(
        (m.body_mass[1] - 166.666_666_666_666_66).abs() < 1e-9,
        "{}",
        m.body_mass[1]
    );
    assert!(tetrahedron_found_in_b(r#"<compiler assetdir="b"/><compiler meshdir="a"/>"#).is_err());
    assert!(tetrahedron_found_in_b(r#"<compiler assetdir="b" meshdir="a"/>"#).is_err());
}

/// Every unnamed top-level `<default>` is MuJoCo 3.5.0's one main class
/// (`mjXReader::Default` takes `mjs_getSpecDefault` for each): each reads onto
/// it, the later over the earlier, and an empty one changes nothing. (A block
/// named `main` is not read onto it here: ledger L239.)
#[test]
fn every_top_level_default_reads_onto_the_main_class() {
    for empty in [
        r#"<mujoco><default><geom contype="2"/></default><default/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        r#"<mujoco><default><geom contype="2"/></default><default></default><worldbody><geom size=".1"/></worldbody></mujoco>"#,
    ] {
        assert_eq!(load(empty).geom_contype[0], 2);
    }
    let m = load(
        r#"<mujoco><default><geom contype="2"/></default><default><joint damping="3"/></default><worldbody><body><joint/><geom size=".1"/></body></worldbody></mujoco>"#,
    );
    assert_eq!(m.geom_contype[0], 2);
    assert_eq!(m.dof_damping[0], 3.0);
    let m = load(
        r#"<mujoco><default><geom contype="2" conaffinity="5"/></default><default><geom contype="4"/></default><worldbody><geom size=".1"/></worldbody></mujoco>"#,
    );
    assert_eq!(m.geom_contype[0], 4);
    assert_eq!(m.geom_conaffinity[0], 5);
}

/// MuJoCo 3.5.0 keeps one actuator default per class, which each actuator
/// element (`<position>`, `<motor>`, …) writes in place, top-level blocks in
/// order: a later block's `<motor>` resets the gain to 1 and keeps its gear
/// (measured: a `<position>`'s gain 1, bias −1, gear 5).
#[test]
fn a_later_top_level_blocks_actuator_element_writes_the_one_default() {
    let m = load(
        r#"<mujoco><default><position kp="10"/></default><default><motor gear="5"/></default><worldbody><body><joint name="j"/><geom size=".1"/></body></worldbody><actuator><position joint="j"/><motor joint="j"/></actuator></mujoco>"#,
    );
    assert_eq!(m.actuator_gainprm[0][0], 1.0);
    assert_eq!(m.actuator_biasprm[0][1], -1.0);
    assert_eq!(m.actuator_gear[0][0], 5.0);
}

/// A body in a frame, with a hinge, `inertials` and a massless geom.
fn framed_body(inertials: &str) -> String {
    format!(
        r#"<mujoco><worldbody><frame><body><joint/>{inertials}<geom size=".1" mass="0"/></body></frame></worldbody></mujoco>"#
    )
}

/// A body's `<inertial>` written twice in a frame's subtree, where MuJoCo's
/// schema does not refuse the repeat, as MuJoCo 3.5.0's reader reads each
/// onto the body (ledger L495): what the second writes replaces the first's
/// (its `pos` and `mass`, which each must write; its inertia; an orientation
/// alternative, whichever the first wrote), and what it does not write stays
/// (a later `quat` leaves an earlier alternative). Measured on MuJoCo 3.5.0
/// (2026-12-03): mass, principal moments, position and orientation.
#[test]
fn a_bodys_second_inertial_reads_onto_its_first() {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    for (inertials, mass, moments, ipos, iquat) in [
        (
            r#"<inertial pos="0 0 0" mass="1" diaginertia="2 3 4"/><inertial pos="0 0 0" mass="3"/>"#,
            3.0,
            [2.0, 3.0, 4.0],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
        ),
        (
            r#"<inertial pos="0 0 0" mass="1" diaginertia="2 3 4" euler="0 0 90"/><inertial pos="0 0 0" mass="1" axisangle="1 0 0 90"/>"#,
            1.0,
            [2.0, 3.0, 4.0],
            [0.0, 0.0, 0.0],
            [h, h, 0.0, 0.0],
        ),
        (
            r#"<inertial pos="0 0 0" mass="1" diaginertia="2 3 4" euler="0 0 90"/><inertial pos="0 0 0" mass="1" quat="0 1 0 0"/>"#,
            1.0,
            [2.0, 3.0, 4.0],
            [0.0, 0.0, 0.0],
            [h, 0.0, 0.0, h],
        ),
        (
            r#"<inertial pos="0 0 0" mass="1" diaginertia="2 3 4" quat="0 0 1 0"/><inertial pos="1 0 0" mass="2"/>"#,
            2.0,
            [2.0, 3.0, 4.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ),
        (
            r#"<inertial pos="0 0 1" mass="1" diaginertia="2 3 4"/><inertial pos="0 1 0" mass="1"/>"#,
            1.0,
            [2.0, 3.0, 4.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
        ),
        // The first's `quat` beside the second's `fullinertia`: MuJoCo
        // composes the quat with the full inertia's principal axes.
        (
            r#"<inertial pos="0 0 0" mass="1" quat="0 1 0 0"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/>"#,
            1.0,
            [4.0, 3.0, 2.0],
            [0.0, 0.0, 0.0],
            [0.0, h, 0.0, h],
        ),
        // The other way round: the reader's refusal of a `fullinertia`
        // beside an orientation is of one element's.
        (
            r#"<inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><inertial pos="0 0 0" mass="1" quat="0 1 0 0"/>"#,
            1.0,
            [4.0, 3.0, 2.0],
            [0.0, 0.0, 0.0],
            [0.0, h, 0.0, h],
        ),
    ] {
        let xml = framed_body(inertials);
        let m = load(&xml);
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-12;
        assert!(close(m.body_mass[1], mass), "{xml}: {}", m.body_mass[1]);
        let inertia = m.body_inertia[1];
        assert!(
            moments
                .iter()
                .zip(inertia.iter())
                .all(|(a, b)| close(*a, *b)),
            "{xml}: {inertia:?}"
        );
        let p = m.body_ipos[1];
        assert!(
            ipos.iter().zip(p.iter()).all(|(a, b)| close(*a, *b)),
            "{xml}: {p:?}"
        );
        let q = m.body_iquat[1];
        let q = [q.w, q.i, q.j, q.k];
        assert!(
            iquat.iter().zip(q).all(|(a, b)| close(*a, b)),
            "{xml}: {q:?}"
        );
    }
}

/// Each `<inertial>` must write `pos` and `mass` (MuJoCo 3.5.0's reader);
/// a diagonal inertia or an orientation alternative from one beside the
/// other's `fullinertia`, either way round, is refused as MuJoCo's compiler
/// refuses it, the orientation first (`user_objects.cc:2405-2409`; measured
/// 2026-12-03, review round 1 RA-9's documents; ledger L495).
#[test]
fn a_bodys_two_inertials_are_refused_where_mujoco_refuses_them() {
    for (inertials, words) in [
        (
            r#"<inertial pos="0 0 0" mass="1" diaginertia="2 2 2"/><inertial pos="1 0 0"/>"#,
            "required attribute missing: 'mass'",
        ),
        (
            r#"<inertial pos="0 0 0" mass="1" diaginertia="2 2 2"/><inertial mass="1"/>"#,
            "required attribute missing: 'pos'",
        ),
        (
            r#"<inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><inertial pos="0 0 0" mass="1" euler="0 0 90"/>"#,
            "fullinertia and inertial orientation cannot both be specified",
        ),
        (
            r#"<inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>"#,
            "fullinertia and diagonal inertia cannot both be specified",
        ),
        (
            r#"<inertial pos="0 0 0" mass="1" diaginertia="2 2 2"/><inertial pos="0 0 0" mass="1" fullinertia="1 1 1 0 0 0"/>"#,
            "fullinertia and diagonal inertia cannot both be specified",
        ),
        // The first's alternative beside the second's `fullinertia`, which
        // MuJoCo's compiler refuses; a first's `quat` it does not.
        (
            r#"<inertial pos="0 0 0" mass="1" euler="0 0 90"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/>"#,
            "fullinertia and inertial orientation cannot both be specified",
        ),
    ] {
        let xml = framed_body(inertials);
        let error = load_model(&xml).expect_err(&xml).to_string();
        assert!(error.contains(words), "{xml}: {error}");
    }
}

/// Each orientation alternative from one `<inertial>` beside the other's
/// `fullinertia`, with and without a diagonal inertia: the orientation is
/// refused first, as MuJoCo 3.5.0's compiler checks it first (review round 1
/// RA-9's documents, M01-M04, measured 2026-12-03).
#[test]
fn each_alternative_beside_a_fullinertia_is_refused_before_a_diagonal() {
    for xml in [
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" euler="0 0 30"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" axisangle="0 0 1 30"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" xyaxes="0 1 0 -1 0 0"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" zaxis="0 1 0"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1" euler="0 0 30"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1" axisangle="0 0 1 30"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1" xyaxes="0 1 0 -1 0 0"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><frame><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1" zaxis="0 1 0"/><inertial pos="0 0 0" mass="1" fullinertia="2 3 4 0 0 0"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
    ] {
        let error = load_model(xml).expect_err(xml).to_string();
        assert!(
            error.contains("fullinertia and inertial orientation cannot both be specified"),
            "{xml}: {error}"
        );
    }
}
