//! `<size>`, read as MuJoCo 3.5.0's reader reads it (`mjXReader::Size`,
//! `xml_native_reader.cc:1279-1431`; book L47's accepted-with-no-effect
//! kinds, ledger L315): its values have no effect here (registries `D-ARENA`,
//! `D-USERDATA`). Each document below was measured on MuJoCo 3.5.0
//! (2026-12-01): refused here where MuJoCo's reader refuses it, and loaded
//! where MuJoCo loads it but for the two `memory` sizes MuJoCo's engine
//! cannot make an arena of, which load here (`D-ARENA`).

// A test's unwrap, expect and panic are its assertions.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

const BODY: &str =
    r#"<worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody>"#;

/// The document with `size` before the body; `None` where it loads, else
/// the refusal's words.
fn outcome(size: &str) -> Option<String> {
    load_model(&format!("<mujoco>{size}{BODY}</mujoco>"))
        .err()
        .map(|e| e.to_string())
}

/// MuJoCo's words for a `memory` it cannot read.
const MEMORY: &str = "unsigned integer with an optional suffix {K,M,G,T,P,E} is expected in attribute 'memory' (or the size specified is too big)";

#[test]
fn memory_is_read_as_mujocos_reader_reads_it() {
    // Refused by MuJoCo, each with MEMORY's words.
    for memory in [
        "1Z",
        "abc",
        "-5",
        "-0",
        "1.5M",
        "1MB",
        "1 M",
        "",
        "K",
        "1M 2",
        "0x10",
        "1e3",
        "16E",
        "18446744073709551616",
        "+",
    ] {
        let error = outcome(&format!(r#"<size memory="{memory}"/>"#))
            .unwrap_or_else(|| panic!("memory={memory:?} loads"));
        assert!(error.contains(MEMORY), "memory={memory:?}: {error}");
    }
    // Loaded by MuJoCo (`-1` is the default written out).
    for memory in ["+1M", " 1M ", "\t2M\t", "-1", "1k", "+2k", "1024", "1m"] {
        assert_eq!(
            outcome(&format!(r#"<size memory="{memory}"/>"#)),
            None,
            "memory={memory:?}"
        );
    }
    // Read by MuJoCo's reader, then refused by its engine, which cannot make
    // an arena of that size: too small for the model ("mj_stackAlloc: out of
    // memory"), too large to allocate ("Could not allocate memory"; a suffix
    // in either case). This crate has no arena (D-ARENA) and loads them.
    for memory in ["0", "15E", "1p"] {
        assert_eq!(
            outcome(&format!(r#"<size memory="{memory}"/>"#)),
            None,
            "memory={memory:?}"
        );
    }
}

#[test]
fn nstack_and_njmax_are_refused_beside_a_written_memory() {
    for (size, refused) in [
        (r#"<size memory="1M" nstack="100"/>"#, Some("nstack")),
        (r#"<size nstack="100" memory="1M"/>"#, Some("nstack")),
        (r#"<size memory="1M" njmax="10"/>"#, Some("njmax")),
        (r#"<size memory="0" nstack="5"/>"#, Some("nstack")),
        // A memory an earlier <size> wrote counts; a later one does not.
        (r#"<size memory="1M"/><size nstack="100"/>"#, Some("nstack")),
        (r#"<size memory="1M"/><size njmax="10"/>"#, Some("njmax")),
        (r#"<size nstack="100"/><size memory="1M"/>"#, None),
        // -1 on either side is the default written out.
        (r#"<size memory="-1" nstack="5"/>"#, None),
        (r#"<size memory="1M" nstack="-1"/>"#, None),
        (r#"<size memory="1M"/><size nstack="-1"/>"#, None),
        (r#"<size memory="1M" njmax="-1"/>"#, None),
        // nconmax is not checked against memory.
        (r#"<size memory="1M" nconmax="10"/>"#, None),
        // A later `-1` leaves the memory held; 2^64 - 1, MuJoCo's default as
        // the int64 it keeps, clears it, as written or after `+0`.
        (
            r#"<size memory="1K"/><size memory="-1" nstack="5"/>"#,
            Some("nstack"),
        ),
        (
            r#"<size memory="1K"/><size memory="-1"/><size nstack="5"/>"#,
            Some("nstack"),
        ),
        (
            r#"<size memory="18446744073709551615" nstack="1000"/>"#,
            None,
        ),
        (
            r#"<size memory="1K"/><size memory="18446744073709551615" nstack="5"/>"#,
            None,
        ),
        (r#"<size memory="+018446744073709551615" njmax="5"/>"#, None),
    ] {
        match (outcome(size), refused) {
            (None, None) => {}
            (Some(error), Some(name)) => assert!(
                error.contains(&format!(
                    "either 'memory' and '{name}' attribute can be specified, not both"
                )),
                "{size}: {error}"
            ),
            (got, want) => panic!("{size}: got {got:?}, want a refusal naming {want:?}"),
        }
    }
}

#[test]
fn each_integer_is_read_as_read_attr_int_reads_one() {
    for name in ["nuserdata", "nkey", "nconmax", "nstack", "njmax"] {
        for bad in ["1.5", "x", ""] {
            let size = format!(r#"<size {name}="{bad}"/>"#);
            let error = outcome(&size).unwrap_or_else(|| panic!("{size} loads"));
            assert!(
                error.contains(&format!("attribute '{name}'")),
                "{size}: {error}"
            );
        }
    }
    // nconmax below -1 is refused; nstack and njmax below -1 are not, as
    // MuJoCo tests their values before it reads them.
    let error = outcome(r#"<size nconmax="-2"/>"#).unwrap();
    assert!(error.contains("must be >= -1"), "{error}");
    for size in [
        r#"<size nconmax="-1"/>"#,
        r#"<size nconmax="10"/>"#,
        r#"<size nstack="-5"/>"#,
        r#"<size njmax="-5"/>"#,
        r#"<size nstack="100" njmax="10"/>"#,
        // The other one, or a memory, after one below -1.
        r#"<size nstack="-5"/><size njmax="3"/>"#,
        r#"<size njmax="-5"/><size nstack="10"/>"#,
        r#"<size nstack="-5"/><size memory="1K"/>"#,
    ] {
        assert_eq!(outcome(size), None, "{size}");
    }
    // An nstack or njmax a later <size> writes again, after one below -1:
    // MuJoCo tests the value it holds (review RA-1's documents).
    for (size, name) in [
        (r#"<size nstack="-5"/><size nstack="10"/>"#, "nstack"),
        (r#"<size njmax="-5"/><size njmax="10"/>"#, "njmax"),
        (r#"<size nstack="-5"/><size nstack="-1"/>"#, "nstack"),
        (r#"<size nstack="-2"/><size nstack="-2"/>"#, "nstack"),
        (
            r#"<size nstack="-5"/><size memory="1K" nstack="-1"/>"#,
            "nstack",
        ),
        (
            r#"<size njmax="-5"/><size memory="1K" njmax="-1"/>"#,
            "njmax",
        ),
    ] {
        let error = outcome(size).unwrap_or_else(|| panic!("{size} loads"));
        assert!(
            error.contains(&format!("{name} must be >= -1")),
            "{size}: {error}"
        );
    }
    // Two faults in one <size>: MuJoCo reads memory first.
    let error = outcome(r#"<size nconmax="-2" memory="abc"/>"#).unwrap();
    assert!(error.contains(MEMORY), "{error}");
}

#[test]
fn a_negative_nuserdata_is_refused_where_mujoco_makes_its_data() {
    // MuJoCo 3.5.0: "could not create mjData".
    let error = outcome(r#"<size nuserdata="-1"/>"#).unwrap();
    assert!(error.contains("could not create mjData"), "{error}");
    assert_eq!(outcome(r#"<size nuserdata="100"/>"#), None);
    assert_eq!(
        outcome(r#"<size nuserdata="-1"/><size nuserdata="0"/>"#),
        None
    );
    // Refused where MuJoCo makes its mjData: before `mj_setConst`'s checks (a
    // damped tendon coupling a tree that may sleep; MuJoCo names the data,
    // review RW-1's document) ...
    let error = load_model(
        r#"<mujoco><size nuserdata="-1"/><option timestep="0.002"><flag sleep="enable"/></option><worldbody><body name="a" pos="0 0 1"><joint name="ja" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="sa"/></body><body name="b" pos="1 0 1" sleep="allowed"><joint name="jb" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="sb"/></body></worldbody><tendon><fixed name="t" damping="1"><joint joint="ja" coef="1"/><joint joint="jb" coef="1"/></fixed></tendon></mujoco>"#,
    )
    .unwrap_err()
    .to_string();
    assert!(error.contains("could not create mjData"), "{error}");
    // ... and after the model's own (a geom's fault is named first).
    let error = load_model(
        r#"<mujoco><size nuserdata="-1"/><worldbody><body><geom type="box" size="1"/></body></worldbody></mujoco>"#,
    )
    .unwrap_err()
    .to_string();
    assert!(!error.contains("mjData"), "{error}");
}
