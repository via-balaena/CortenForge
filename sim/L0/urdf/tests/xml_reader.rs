//! MuJoCo 3.5.0's XML reader (tinyxml2, as MuJoCo 3.5.0 builds it; sim-mjcf's
//! [`sim_mjcf::xml`]) and its loader's root rule, as this crate reads a URDF:
//! each document of RL-12a4a's sim-urdf start set (ledger L463; the root
//! rules) loads or is refused as MuJoCo 3.5.0 loads or refuses it (measured,
//! each in its own process), in MuJoCo's words where its XML reader or loader
//! refuses it.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_urdf::{load_urdf_model, load_urdf_model_from_file};

/// What MuJoCo 3.5.0 makes of a document.
enum Want {
    /// It loads: the model's name, bodies and geoms.
    Loads(&'static str, usize, usize),
    /// It is refused, in these words.
    Refused(&'static str),
}

const CASES: &[(&str, &str, Want)] = &[
    (
        "u_a06_doctype_subset_gt_after_root",
        "<robot name=\"r\"><link name=\"a\"/></robot><!DOCTYPE x [ <!ELEMENT x ANY> ]>",
        Want::Refused(
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1",
        ),
    ),
    (
        "u_a10_element_decl_after_root",
        "<robot name=\"r\"><link name=\"a\"/></robot><!ELEMENT x ANY>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a11_bang_foo_in_root",
        "<robot name=\"r\"><!foo><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a15_stray_end_after_root",
        "<robot name=\"r\"><link name=\"a\"/></robot></foo>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a16_stray_end_garbage_after_root",
        "<robot name=\"r\"><link name=\"a\"/></robot></foo>garbage",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a17_stray_end_decl_after_root",
        "<robot name=\"r\"><link name=\"a\"/></robot></foo><?xml version=\"1.0\"?>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a27_digit_element",
        "<robot name=\"r\"><1x/><link name=\"a\"/></robot>",
        Want::Refused("XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=1"),
    ),
    (
        "u_a28_digit_attribute",
        "<robot name=\"r\" 1a=\"2\"><link name=\"a\"/></robot>",
        Want::Refused(
            "XML parse error 6: Error=XML_ERROR_PARSING_ELEMENT ErrorID=6 (0x6) Line number=1",
        ),
    ),
    (
        "u_a30_space_name_after_root",
        "<robot name=\"r\"><link name=\"a\"/></robot>< x/>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a30b_space_name_in_root",
        "<robot name=\"r\">< x/><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a31_attribute_on_end_tag",
        "<robot name=\"r\"><link name=\"a\"/></robot a=\"1\">",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_a32_doctype_subset_gt_after_root_2",
        "<robot name=\"r\"><link name=\"a\"/></robot><!DOCTYPE robot [ <!ATTLIST robot name CDATA \"r\"> ]>",
        Want::Refused(
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1",
        ),
    ),
    (
        "u_amp_in_text",
        "<robot name=\"r\">a & b<link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_control",
        "<robot name=\"r\"><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_decl_first",
        "<?xml version=\"1.0\"?><robot name=\"r\"><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_h06_doctype_subset_before_root",
        "<!DOCTYPE robot [ <!ELEMENT robot ANY> ]><robot name=\"r\"><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_h09_subset_holds_robot",
        "<!DOCTYPE x [ <robot name=\"evil\"/> ]><robot name=\"good\"><link name=\"a\"/></robot>",
        Want::Loads("good", 1, 0),
    ),
    (
        "u_h10_doctype_subset_gt_text_after",
        "<robot name=\"r\"><link name=\"a\"/></robot><!DOCTYPE x [ > ]>",
        Want::Refused(
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1",
        ),
    ),
    (
        "u_mismatched",
        "<robot name=\"r\"><link name=\"a\"/></robo>",
        Want::Refused(
            "XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=robot",
        ),
    ),
    (
        "u_nul_in_root",
        "<robot name=\"r\">\0<link name=\"a\"/></robot>",
        Want::Refused(
            "XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=robot",
        ),
    ),
    (
        "u_pi_in_root",
        "<robot name=\"r\"><?pi x?><link name=\"a\"/></robot>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=pi x",
        ),
    ),
    (
        "u_root_comment_only",
        "<!-- c -->",
        Want::Refused("XML root element not found"),
    ),
    (
        "u_root_foo",
        "<foo/>",
        Want::Refused("Unrecognized XML model type: 'foo'"),
    ),
    (
        "u_root_foo_then_robot",
        "<foo/><robot name=\"r\"><link name=\"a\"/></robot>",
        Want::Refused("Unrecognized XML model type: 'foo'"),
    ),
    (
        // MuJoCo 3.5.0 loads it; registry D-URDF-MJCF-ROOT.
        "u_root_mujoco",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "an MJCF document (root <mujoco>), which MuJoCo 3.5.0 reads as MJCF: sim-mjcf reads it",
        ),
    ),
    (
        "u_root_text_after",
        "<robot name=\"r\"><link name=\"a\"/></robot>junk",
        Want::Refused(
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1",
        ),
    ),
    (
        "u_root_text_before",
        "junk<robot name=\"r\"><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_root_upper",
        "<ROBOT name=\"r\"><link name=\"a\"/></ROBOT>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_unclosed",
        "<robot name=\"r\"><link name=\"a\"/>",
        Want::Refused("XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=1"),
    ),
    (
        "u_w01_vt_in_root_tag",
        "<robot\u{b}name=\"r\"><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_w02_ff_in_root_tag",
        "<robot\u{c}name=\"r\"><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_w03_vt_in_link_tag",
        "<robot name=\"r\"><link\u{b}name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_w04_ff_before_close",
        "<robot name=\"r\"><link name=\"a\"\u{c}/></robot>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_w05_vt_in_end_tag",
        "<robot name=\"r\"><link name=\"a\"/></robot\u{b}>",
        Want::Loads("r", 1, 0),
    ),
    (
        "u_w06_ff_around_eq",
        "<robot name\u{c}=\u{c}\"r\"><link name=\"a\"/></robot>",
        Want::Loads("r", 1, 0),
    ),
];

#[test]
fn each_urdf_is_read_as_mujocos_xml_reader_reads_it() {
    let mut wrong = Vec::new();
    for (name, xml, want) in CASES {
        match (load_urdf_model(xml), want) {
            (Ok(m), Want::Loads(model, nbody, ngeom))
                if (m.name.as_str(), m.nbody, m.ngeom) == (*model, *nbody, *ngeom) => {}
            (Err(e), Want::Refused(words)) if e.to_string() == *words => {}
            (Ok(m), _) => wrong.push(format!(
                "{name}: loads ({}, {}, {})",
                m.name, m.nbody, m.ngeom
            )),
            (Err(e), _) => wrong.push(format!("{name}: {e}")),
        }
    }
    assert!(
        wrong.is_empty(),
        "{} of {}:\n{}",
        wrong.len(),
        CASES.len(),
        wrong.join("\n")
    );
}

/// A file of no bytes, in MuJoCo 3.5.0's words for it (measured).
#[test]
fn an_empty_file_is_refused_in_mujocos_words() {
    let path = std::env::temp_dir().join(format!("rl12a4_empty_{}.urdf", std::process::id()));
    std::fs::write(&path, "").unwrap();
    let err = load_urdf_model_from_file(&path).unwrap_err().to_string();
    std::fs::remove_file(&path).unwrap();
    assert_eq!(err, format!("ParseXML: empty file '{}'", path.display()));
}

/// MuJoCo 3.5.0 cuts its loader's words at 499 bytes (measured: a 600-byte
/// root name's "XML Error: Unrecognized XML model type" is 510 characters
/// with its prefix; round 1 RA-5).
#[test]
fn the_loaders_words_are_cut_as_mujoco_cuts_them() {
    let name = "b".repeat(600);
    let err = load_urdf_model(&format!(r#"<{name}><link name="x"/></{name}>"#))
        .unwrap_err()
        .to_string();
    assert_eq!(err.len(), 499, "{err}");
    assert!(
        err.starts_with("Unrecognized XML model type: 'bbb"),
        "{err}"
    );
}
