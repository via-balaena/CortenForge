//! `<statistic>` as MuJoCo 3.5.0's reader reads it (`mjXReader::Statistic`):
//! `meaninertia`, `meanmass`, `meansize`, `extent`, then `center`, an `extent`
//! not above zero refused, each `<statistic>` (the schema takes any number)
//! writing only what it writes. MuJoCo's compiler puts each written value in
//! place of the one it computes (`user_model.cc:5142-5146`); of them only
//! `meaninertia` reaches the physics (the solvers' scale), and sim-core
//! computes its own, so a written `meaninertia` is refused after the keyframes,
//! with this crate's other refusals of what MuJoCo loads
//! (`D-STATISTIC-MEANINERTIA`); the others load and have no effect. Every
//! document was loaded by MuJoCo 3.5.0 on the census's oracle (2026-11-30):
//! each refusal expects MuJoCo's words, or this crate's for the count and
//! format faults the attribute reader names (`attribute_reader.rs`).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]

use nalgebra::Vector3;
use sim_mjcf::{MjcfError, load_model, parse_mjcf_str};

/// A free body under `head`.
fn doc(head: &str) -> String {
    format!(
        r#"<mujoco>{head}<worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#
    )
}

#[test]
fn the_values_are_read_and_have_no_effect() {
    let xml = doc(r#"<statistic meanmass="5" meansize="3" extent="7" center="1 2 3"/>"#);
    let statistic = parse_mjcf_str(&xml).unwrap().statistic;
    assert_eq!(statistic.meanmass, Some(5.0));
    assert_eq!(statistic.meansize, Some(3.0));
    assert_eq!(statistic.extent, Some(7.0));
    assert_eq!(statistic.center, Some(Vector3::new(1.0, 2.0, 3.0)));
    assert_eq!(statistic.meaninertia, None);
    let plain = load_model(&doc("")).unwrap();
    let written = load_model(&xml).unwrap();
    assert_eq!(written.stat_meaninertia, plain.stat_meaninertia);
}

#[test]
fn each_statistic_writes_only_what_it_writes() {
    // MuJoCo 3.5.0: extent 2, and the earlier section's meanmass kept.
    let statistic = parse_mjcf_str(&doc(
        r#"<statistic meanmass="5" extent="1"/><statistic extent="2"/>"#,
    ))
    .unwrap()
    .statistic;
    assert_eq!(statistic.extent, Some(2.0));
    assert_eq!(statistic.meanmass, Some(5.0));
}

#[test]
fn a_written_meaninertia_is_refused() {
    // MuJoCo 3.5.0 loads it with stat.meaninertia 2, and 0 with 0.
    for value in ["2", "0"] {
        let xml = doc(&format!(r#"<statistic meaninertia="{value}"/>"#));
        let error = load_model(&xml).unwrap_err();
        assert!(
            matches!(&error, MjcfError::Unsupported { .. })
                && error.to_string().contains("D-STATISTIC-MEANINERTIA"),
            "{value}: {error}"
        );
    }
    // In an earlier section than the last, it is still written.
    let error = load_model(&doc(
        r#"<statistic meaninertia="2"/><statistic extent="1"/>"#,
    ))
    .unwrap_err();
    assert!(
        error.to_string().contains("D-STATISTIC-MEANINERTIA"),
        "{error}"
    );
}

#[test]
fn an_extent_not_above_zero_is_refused() {
    // MuJoCo 3.5.0: "extent must be strictly positive", for 0 and -1.
    for value in ["0", "-1"] {
        let error = load_model(&doc(&format!(r#"<statistic extent="{value}"/>"#))).unwrap_err();
        assert!(
            matches!(&error, MjcfError::InvalidValue { .. })
                && error
                    .to_string()
                    .contains("extent must be strictly positive"),
            "{value}: {error}"
        );
    }
}

#[test]
fn the_values_are_read_in_mujocos_order() {
    // MuJoCo 3.5.0: "bad format in attribute 'meaninertia'" before the
    // extent, written after it; the extent before a short center.
    let error = load_model(&doc(r#"<statistic extent="0" meaninertia="x"/>"#)).unwrap_err();
    assert!(
        matches!(&error, MjcfError::BadNumber { attribute, .. } if attribute == "meaninertia"),
        "{error}"
    );
    let error = load_model(&doc(r#"<statistic center="0" extent="0"/>"#)).unwrap_err();
    assert!(
        error
            .to_string()
            .contains("extent must be strictly positive"),
        "{error}"
    );
    // MuJoCo 3.5.0: "does not have enough data", "has too much data".
    for center in ["0 0", "0 0 0 0"] {
        let error = load_model(&doc(&format!(r#"<statistic center="{center}"/>"#))).unwrap_err();
        assert!(
            matches!(&error, MjcfError::WrongValueCount { attribute, .. } if attribute == "center"),
            "{center}: {error}"
        );
    }
}
