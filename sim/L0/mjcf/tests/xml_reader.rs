//! MuJoCo 3.5.0's XML reader (tinyxml2, as MuJoCo 3.5.0 builds it) and its
//! loader's root rule, as this crate reads a document ([`sim_mjcf::xml`]):
//! each document of RL-12a4a's start set (ledger L297, L340, L463, L487, L488)
//! loads or is refused as MuJoCo 3.5.0 loads or refuses it (measured, each in
//! its own process), in MuJoCo's words where its XML reader or loader refuses
//! it; where MuJoCo refuses it later, this crate's words, MuJoCo's beside them.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{load_model, load_model_from_file, parse_mjcf_str};

/// What MuJoCo 3.5.0 makes of a document.
enum Want {
    /// It loads: the model's name, bodies and geoms.
    Loads(&'static str, usize, usize),
    /// It is refused, in these words.
    Refused(&'static str),
}

const CASES: &[(&str, &str, Want)] = &[
    (
        "l297_decl_after_comment",
        "<!-- c --><?xml version=\"1.0\"?><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=xml version=\"1.0\"",
        ),
    ),
    (
        "l297_decl_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco><?xml version=\"1.0\"?>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=xml version=\"1.0\"",
        ),
    ),
    (
        "l297_decl_first",
        "<?xml version=\"1.0\"?><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l297_decl_in_root",
        "<mujoco><?xml version=\"1.0\"?><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=xml version=\"1.0\"",
        ),
    ),
    (
        "l297_pi_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco><?pi x?>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=pi x",
        ),
    ),
    (
        "l297_pi_before_root",
        "<?pi x?><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l297_pi_in_body",
        "<mujoco><worldbody><body><?pi x?><geom size=\".1\"/></body></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=pi x",
        ),
    ),
    (
        "l297_pi_in_geom_text",
        "<mujoco><worldbody><geom size=\".1\"><?pi x?></geom></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=pi x",
        ),
    ),
    (
        "l297_pi_in_root",
        "<mujoco><?pi x?><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=pi x",
        ),
    ),
    (
        "l297_two_decls",
        "<?xml version=\"1.0\"?><?xml version=\"1.0\"?><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l340_comment_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco><!-- c -->",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l340_comment_only",
        "<!-- c -->",
        Want::Refused("XML root element not found"),
    ),
    (
        "l340_foo_around",
        "<foo><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco></foo>",
        Want::Refused("Unrecognized XML model type: 'foo'"),
    ),
    (
        "l340_foo_then_mujoco",
        "<foo/><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused("Unrecognized XML model type: 'foo'"),
    ),
    (
        "l340_mujoco_then_foo",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco><foo/>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l340_ref_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>&amp;",
        Want::Refused(
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1",
        ),
    ),
    (
        "l340_text_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>junk",
        Want::Refused(
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1",
        ),
    ),
    (
        "l340_text_before_root",
        "junk<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l340_two_mujoco",
        "<mujoco model=\"a\"><worldbody><geom size=\".1\"/></worldbody></mujoco><mujoco model=\"b\"/>",
        Want::Loads("a", 1, 1),
    ),
    (
        // MuJoCo 3.5.0: XML Error: Schema violation: unrecognized element Element 'MUJOCO', line 1
        "l340_upper_root",
        "<MUJOCO><worldbody><geom size=\".1\"/></worldbody></MUJOCO>",
        Want::Refused("unrecognized element <MUJOCO> (line 1)"),
    ),
    (
        "l340_ws_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>\n \t\n",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_attribute_on_end_tag",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody a=\"1\"></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_doctype_subset_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco><!DOCTYPE x [ <!ELEMENT x ANY> ]>",
        Want::Refused(
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1",
        ),
    ),
    (
        "l463_doctype_subset_before_root",
        "<!DOCTYPE mujoco [ <!ELEMENT mujoco ANY> ]><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_doctype_subset_holds_root",
        "<!DOCTYPE x [ <mujoco model=\"evil\"/> ]><mujoco model=\"good\"><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("good", 1, 1),
    ),
    (
        "l463_element_decl_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco><!ELEMENT x ANY>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_ff_in_tag",
        "<mujoco><worldbody\u{c}><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        // MuJoCo 3.5.0: XML Error: Schema violation: unrecognized element Element 'x', line 1
        "l463_space_name_in_root",
        "<mujoco>< x/><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused("unrecognized element <x> in <mujoco> (line 1: x)"),
    ),
    (
        "l463_stray_end_decl_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco></foo><?xml version=\"1.0\"?>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_stray_end_garbage_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco></foo>garbage",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_vt_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>\u{b}\u{c}",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_vt_between_attributes",
        "<mujoco><worldbody><geom\u{b}size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l463_vt_in_tag",
        "<mujoco\u{b}><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l487_cdata_include",
        "<mujoco><![CDATA[<include file=\"nope.xml\"/>]]><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l487_comment_include",
        "<mujoco><!-- <include file=\"nope.xml\"/> --><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_amp_in_attribute",
        "<mujoco model=\"a & b\"><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("a & b", 1, 1),
    ),
    (
        "l488_amp_in_text",
        "<mujoco>a & b<worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_bang_foo_before_root",
        "<!FOO><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_bang_foo_in_root",
        "<mujoco><!FOO><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_bom",
        "\u{feff}<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_cdata_in_root",
        "<mujoco><![CDATA[ x ]]><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        // MuJoCo 3.5.0: XML Error: Schema violation: unrecognized element Element 'x:y', line 1
        "l488_colon_name",
        "<mujoco><x:y/><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused("unrecognized element <x:y> in <mujoco> (line 1: x:y)"),
    ),
    (
        // MuJoCo 3.5.0: XML Error: bad format in attribute 'size' Element 'geom', line 1
        "l488_cr_only_fault_line3",
        "<mujoco>\r<worldbody>\r<geom size=\"x\"/>\r</worldbody>\r</mujoco>",
        Want::Refused("bad number \"x\" in attribute 'size' on <geom> (line 1: worldbody > geom)"),
    ),
    (
        // MuJoCo 3.5.0: XML Error: bad format in attribute 'size' Element 'geom', line 3
        "l488_crlf_fault_line3",
        "<mujoco>\r\n<worldbody>\r\n<geom size=\"x\"/>\r\n</worldbody>\r\n</mujoco>",
        Want::Refused("bad number \"x\" in attribute 'size' on <geom> (line 3: worldbody > geom)"),
    ),
    (
        "l488_dash_start_attribute",
        "<mujoco><worldbody><geom -a=\"1\" size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 6: Error=XML_ERROR_PARSING_ELEMENT ErrorID=6 (0x6) Line number=1",
        ),
    ),
    (
        "l488_digit_attribute",
        "<mujoco><worldbody><geom 1a=\"2\" size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 6: Error=XML_ERROR_PARSING_ELEMENT ErrorID=6 (0x6) Line number=1",
        ),
    ),
    (
        "l488_digit_element",
        "<mujoco><1gemo/><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused("XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=1"),
    ),
    (
        "l488_doctype_named",
        "<!DOCTYPE mujoco><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_doctype_no_name",
        "<!DOCTYPE><mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_dot_start_name",
        "<mujoco><.x/><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused("XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=1"),
    ),
    (
        "l488_double_dash_comment",
        "<mujoco><!-- a -- b --><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_eq_space_attribute",
        "<mujoco><worldbody><geom size = \".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_gt_in_attribute",
        "<mujoco model=\"a>b\"><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("a>b", 1, 1),
    ),
    (
        // MuJoCo 3.5.0: XML Error: bad format in attribute 'size' Element 'geom', line 3
        "l488_lf_fault_line3",
        "<mujoco>\n<worldbody>\n<geom size=\"x\"/>\n</worldbody>\n</mujoco>",
        Want::Refused("bad number \"x\" in attribute 'size' on <geom> (line 3: worldbody > geom)"),
    ),
    (
        "l488_lt_in_attribute",
        "<mujoco model=\"a<b\"><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("a<b", 1, 1),
    ),
    (
        "l488_mixed_quotes",
        "<mujoco model='a\"><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number=1: XMLElement name=mujoco",
        ),
    ),
    (
        "l488_no_space_between_attributes",
        "<mujoco><worldbody><geom size=\".1\"name=\"g\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_nul_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>\0junk",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_nul_in_root",
        "<mujoco><worldbody>\0<geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=worldbody",
        ),
    ),
    (
        "l488_single_quotes",
        "<mujoco model='a'><worldbody><geom size='.1'/></worldbody></mujoco>",
        Want::Loads("a", 1, 1),
    ),
    (
        "l488_space_name_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>< a/>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_stray_mujoco_end_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_stray_zz_end_after_root",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco></zz>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
    (
        "l488_unknown_entity_attr",
        "<mujoco model=\"a&foo;b\"><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("a&foo;b", 1, 1),
    ),
    (
        "l488_unquoted_attribute",
        "<mujoco model=a><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused(
            "XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number=1: XMLElement name=mujoco",
        ),
    ),
    (
        "l488_unterminated_comment",
        "<mujoco><worldbody><geom size=\".1\"/></worldbody><!-- c</mujoco>",
        Want::Refused(
            "XML parse error 10: Error=XML_ERROR_PARSING_COMMENT ErrorID=10 (0xa) Line number=1",
        ),
    ),
    (
        // MuJoCo 3.5.0: XML Error: Schema violation: unrecognized element Element 'é', line 1
        "l488_utf8_name",
        "<mujoco><é/><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Refused("unrecognized element <é> in <mujoco> (line 1: é)"),
    ),
    (
        "l488_ws_then_bom",
        "  \u{feff}<mujoco><worldbody><geom size=\".1\"/></worldbody></mujoco>",
        Want::Loads("MuJoCo Model", 1, 1),
    ),
];

/// Each case through `parse_mjcf_str` (the parse alone), `load_model` (its
/// text) and `load_model_from_file` (the same text written to a file), as
/// MuJoCo 3.5.0 read the file (round 1 RW-3, RA-1: the file path's and the
/// parse's root rules were held by no test).
#[test]
fn each_document_is_read_as_mujocos_xml_reader_reads_it() {
    let dir = tempfile::tempdir().unwrap();
    let mut wrong = Vec::new();
    for (name, xml, want) in CASES {
        let path = dir.path().join(format!("{name}.xml"));
        std::fs::write(&path, xml).unwrap();
        match (parse_mjcf_str(xml), want) {
            (Ok(_), Want::Loads(..)) => {}
            (Err(e), Want::Refused(words)) if e.to_string() == *words => {}
            (Ok(_), _) => wrong.push(format!("{name} (parse): parses")),
            (Err(e), _) => wrong.push(format!("{name} (parse): {e}")),
        }
        for how in ["text", "file"] {
            let loaded = if how == "text" {
                load_model(xml)
            } else {
                load_model_from_file(&path)
            };
            match (loaded, want) {
                (Ok(m), Want::Loads(model, nbody, ngeom))
                    if (m.name.as_str(), m.nbody, m.ngeom) == (*model, *nbody, *ngeom) => {}
                (Err(e), Want::Refused(words)) if e.to_string() == *words => {}
                (Ok(m), _) => wrong.push(format!(
                    "{name} ({how}): loads ({}, {}, {})",
                    m.name, m.nbody, m.ngeom
                )),
                (Err(e), _) => wrong.push(format!("{name} ({how}): {e}")),
            }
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

/// A file of no bytes, in MuJoCo 3.5.0's words for it (measured); a string
/// of none or of whitespace, which MuJoCo's XML reader refuses as an empty
/// document (measured: `"   "`; MuJoCo's Python binding writes an empty string
/// to a file, `model_.xml`, and refuses that file as empty).
#[test]
fn an_empty_document_is_refused_in_mujocos_words() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("empty.xml");
    std::fs::write(&path, "").unwrap();
    let err = load_model_from_file(&path).unwrap_err().to_string();
    assert_eq!(err, format!("ParseXML: empty file '{}'", path.display()));
    for xml in ["", " \n\t"] {
        assert_eq!(
            load_model(xml).unwrap_err().to_string(),
            "XML parse error 13: Error=XML_ERROR_EMPTY_DOCUMENT ErrorID=13 (0xd) Line number=0",
            "{xml:?}"
        );
    }
}

/// tinyxml2 cuts its error text at 999 bytes (measured: a 2,000-byte
/// declaration's error, 999 bytes after MuJoCo's "XML parse error 11:").
#[test]
fn a_long_error_is_cut_as_tinyxml2_cuts_it() {
    let xml = format!("<mujoco><?{}?></mujoco>", "a".repeat(2000));
    let err = load_model(&xml).unwrap_err().to_string();
    let words = "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=";
    let tail = err.strip_prefix("XML parse error 11: ").unwrap();
    assert_eq!(tail.len(), 999, "{err}");
    assert!(err.starts_with(words), "{err}");
    assert!(tail.ends_with('a'), "{err}");
}

/// A URDF document, which MuJoCo 3.5.0 loads as URDF (measured: nbody 1),
/// is refused as not supported here, sim-urdf reading it (registry
/// D-MJCF-URDF-ROOT).
#[test]
fn a_urdf_document_is_refused_for_sim_urdf() {
    let err = load_model(r#"<robot name="r"><link name="a"/></robot>"#)
        .unwrap_err()
        .to_string();
    assert_eq!(
        err,
        "not supported by sim-mjcf (valid in MuJoCo 3.5.0): a URDF document (root <robot>), which MuJoCo 3.5.0 reads as URDF: sim-urdf reads it (line 1)"
    );
}

/// tinyxml2's name characters after the first (`XMLUtil::IsNameChar`: a
/// letter, `:`, `_`, a byte from 128, a digit, `.`, `-`): each name below is
/// read whole, then refused by the schema, as MuJoCo 3.5.0 refuses it
/// (measured: "Schema violation: unrecognized element", Element 'x.y' and
/// 'x-1'; "unrecognized attribute: 'a.b'", Element 'geom'); an end tag's too
/// (measured: error 14 at the `<worldbody>`).
#[test]
fn a_name_takes_tinyxml2s_name_characters() {
    for (xml, words) in [
        (
            "<mujoco><x.y/><worldbody/></mujoco>",
            "unrecognized element <x.y> in <mujoco> (line 1: x.y)",
        ),
        (
            "<mujoco><x-1/><worldbody/></mujoco>",
            "unrecognized element <x-1> in <mujoco> (line 1: x-1)",
        ),
        (
            r#"<mujoco><worldbody><geom a.b="1" size=".1"/></worldbody></mujoco>"#,
            "unrecognized attribute 'a.b' on <geom> (line 1: worldbody > geom)",
        ),
        (
            "<mujoco><worldbody></worldbody.x></mujoco>",
            "XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=worldbody",
        ),
    ] {
        assert_eq!(load_model(xml).unwrap_err().to_string(), words, "{xml}");
    }
}

/// tinyxml2 counts each line end it passes, inside an attribute's value, a
/// comment, CDATA, text, a declaration and a `<!…>` node too: a fault after
/// each is named at MuJoCo 3.5.0's line (measured).
#[test]
fn a_line_end_inside_a_node_is_counted() {
    let at = |line: usize, element: &str| {
        format!(
            "XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number={line}: XMLElement name={element}"
        )
    };
    for (xml, words) in [
        ("<mujoco a=\"1\"\n b=\"2\n\" b=\"3\"/>", at(3, "mujoco")),
        (
            "<mujoco><!-- a\nb\nc --><worldbody><geom size=/></worldbody></mujoco>",
            at(3, "geom"),
        ),
        (
            "<mujoco><![CDATA[a\nb]]><worldbody><geom size=/></worldbody></mujoco>",
            at(2, "geom"),
        ),
        (
            "<mujoco>a\nb\n<worldbody><geom size=/></worldbody></mujoco>",
            at(3, "geom"),
        ),
        (
            "<?xml version=\"1.0\"\n?>\n<mujoco><worldbody><geom size=/></worldbody></mujoco>",
            at(3, "geom"),
        ),
        (
            "<mujoco><!x\ny\n><worldbody><geom size=/></worldbody></mujoco>",
            at(3, "geom"),
        ),
    ] {
        assert_eq!(load_model(xml).unwrap_err().to_string(), words, "{xml:?}");
    }
}

/// The files an `<include>` names below (each in `inc/`).
const INCLUDED: [(&str, &str); 6] = [
    (
        "part.xml",
        r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#,
    ),
    (
        "textend.xml",
        r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>junk"#,
    ),
    (
        "vt.xml",
        "<mujoco><worldbody\u{b}><geom size=\".1\"/></worldbody></mujoco>",
    ),
    (
        "decl.xml",
        r#"<mujoco><?pi x?><worldbody><geom size=".1"/></worldbody></mujoco>"#,
    ),
    ("empty.xml", ""),
    (
        "bad.xml",
        "<mujoco>\n<worldbody><geom size=/></worldbody></mujoco>",
    ),
];

/// A main file `xml` in a directory holding [`INCLUDED`], loaded.
fn load_with_includes(xml: &str) -> sim_mjcf::Result<sim_core::Model> {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir(dir.path().join("inc")).unwrap();
    for (name, text) in INCLUDED {
        std::fs::write(dir.path().join("inc").join(name), text).unwrap();
    }
    let path = dir.path().join("main.xml");
    std::fs::write(&path, xml).unwrap();
    load_model_from_file(&path)
}

/// An included file read as MuJoCo 3.5.0's `IncludeXML` reads it, in its
/// words, at its `<include>` element's line (each measured; round 1 RW-2,
/// RA-1, RA-6, RB-3, RB-5): one MuJoCo's XML reader refuses ("Include error:
/// 'XML parse error …'", the included file's line), one of no bytes ("Empty
/// file '…'", refused before it is parsed), one it accepts (a vertical tab in
/// a tag, loading). `<include>`'s own repeated or malformed `file` is the main
/// file's XML fault (ledger L315; round 1 RW-5). A root `mujoco` in another
/// case has its includes expanded before the schema refuses it (round 1 RB-2:
/// MuJoCo names a missing include first).
#[test]
fn an_included_file_is_read_as_mujocos_include_reads_it() {
    let words7 =
        "XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number=";
    for (xml, words) in [
        (
            "<mujoco>\n<include file=\"inc/textend.xml\"/>\n</mujoco>".to_owned(),
            "include error: 'XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=1' (line 2: include)".to_owned(),
        ),
        (
            "<mujoco>\n<include file=\"inc/decl.xml\"/>\n</mujoco>".to_owned(),
            "include error: 'XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=pi x' (line 2: include)".to_owned(),
        ),
        (
            "<mujoco>\n<include file=\"inc/empty.xml\"/>\n</mujoco>".to_owned(),
            "include error: Empty file 'inc/empty.xml' (line 2: include)".to_owned(),
        ),
        (
            "<mujoco>\n\n<include file=\"inc/bad.xml\"/>\n</mujoco>".to_owned(),
            format!("include error: '{words7}2: XMLElement name=geom' (line 3: include)"),
        ),
        (
            r#"<mujoco><include file="inc/part.xml" file="inc/part.xml"/></mujoco>"#.to_owned(),
            format!("{words7}1: XMLElement name=include"),
        ),
        (
            "<mujoco><include file=/></mujoco>".to_owned(),
            format!("{words7}1: XMLElement name=include"),
        ),
        (
            r#"<MUJOCO><include file="inc/part.xml"/></MUJOCO>"#.to_owned(),
            "unrecognized element <MUJOCO> (line 1)".to_owned(),
        ),
    ] {
        let err = load_with_includes(&xml).unwrap_err().to_string();
        assert_eq!(err, words, "{xml}");
    }
    let err = load_with_includes(r#"<MUJOCO><include file="inc/missing.xml"/></MUJOCO>"#)
        .unwrap_err()
        .to_string();
    assert_eq!(
        err,
        "include error: Error opening file 'inc/missing.xml' (line 1: MUJOCO > include)"
    );
    let m = load_with_includes("<mujoco>\n<include file=\"inc/vt.xml\"/>\n</mujoco>").unwrap();
    assert_eq!((m.nbody, m.ngeom), (1, 1));
}

/// A location after a node blanked for quick-xml that spans lines (a
/// declaration and a comment, a comment) is MuJoCo 3.5.0's line: the blanking
/// keeps each line end (measured: "Element 'geom', line 6"; round 1 RA-2).
#[test]
fn a_location_after_a_blanked_node_of_several_lines_is_mujocos() {
    for xml in [
        "<?xml version=\"1.0\"?>\n<!-- a\nb -->\n<mujoco>\n<worldbody>\n<geom size=\"x\"/>\n</worldbody>\n</mujoco>",
        "<mujoco>\n<!-- a\nb\nc -->\n<worldbody>\n<geom size=\"x\"/>\n</worldbody>\n</mujoco>",
    ] {
        assert_eq!(
            load_model(xml).unwrap_err().to_string(),
            "bad number \"x\" in attribute 'size' on <geom> (line 6: worldbody > geom)",
            "{xml:?}"
        );
    }
}

/// tinyxml2's rules the round 1 review's mutants showed held by no test (RA-3),
/// each in MuJoCo 3.5.0's words (measured): a text node is named at its first
/// byte that is not whitespace, its leading line ends counted once; a tag that
/// runs to the document's end is named at its own line; a declaration's
/// `\n\r` is one line end; text that ends at a last `<` is error 15, not 8.
#[test]
fn more_of_tinyxml2s_rules_in_mujocos_words() {
    for (xml, words) in [
        (
            "<mujoco>\n x<worldbody><geom size=/></worldbody></mujoco>",
            "XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number=2: XMLElement name=geom",
        ),
        (
            "<mujoco/>\n\nabc",
            "XML parse error 8: Error=XML_ERROR_PARSING_TEXT ErrorID=8 (0x8) Line number=3",
        ),
        (
            "<mujoco>\n<worldbody\n\n",
            "XML parse error 6: Error=XML_ERROR_PARSING_ELEMENT ErrorID=6 (0x6) Line number=2: XMLElement name=worldbody",
        ),
        (
            "<mujoco/><?a\n\rb?>",
            "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=a\nb",
        ),
        (
            "<mujoco/>abc<",
            "XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=1",
        ),
    ] {
        assert_eq!(load_model(xml).unwrap_err().to_string(), words, "{xml:?}");
    }
}

/// tinyxml2 cuts its text at 999 bytes in the middle of a character, which
/// MuJoCo 3.5.0's Python binding cannot then decode (measured); this crate
/// cuts at the character before (round 1 RA-3's M07, RA-4).
#[test]
fn a_long_error_is_cut_at_a_characters_boundary() {
    let xml = format!(
        "<mujoco><?{}{}?></mujoco>",
        "a".repeat(905),
        "\u{e9}".repeat(60)
    );
    let err = load_model(&xml).unwrap_err().to_string();
    let tail = err.strip_prefix("XML parse error 11: ").unwrap();
    assert!(tail.len() == 998 || tail.len() == 999, "{}", tail.len());
    assert!(tail.ends_with('\u{e9}'), "{err}");
}

/// MuJoCo 3.5.0 cuts its loader's words at 499 bytes (`mjXError`'s `temp[500]`;
/// measured: a 600-byte root name's "XML Error: Unrecognized XML model type"
/// is 510 characters with its prefix; round 1 RA-5).
#[test]
fn the_loaders_words_are_cut_as_mujoco_cuts_them() {
    let name = "a".repeat(600);
    let err = load_model(&format!("<{name}/>")).unwrap_err().to_string();
    assert_eq!(err.len(), 499, "{err}");
    assert!(
        err.starts_with("Unrecognized XML model type: 'aaa"),
        "{err}"
    );
}

/// A directory of files an `<include>` names (in `inc/`, one under a long
/// path), and the long path's directory.
fn include_dir() -> (tempfile::TempDir, String) {
    let dir = tempfile::tempdir().unwrap();
    let inc = dir.path().join("inc");
    std::fs::create_dir(&inc).unwrap();
    let deep = format!(
        "<mujoco>{}{}</mujoco>",
        "<body>".repeat(300),
        "</body>".repeat(300)
    );
    for (name, text) in [
        (
            "part.xml",
            r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        ),
        (
            "bad.xml",
            "<mujoco>\n<worldbody><geom size=/></worldbody></mujoco>",
        ),
        (
            "longdecl.xml",
            &format!("<mujoco><?{}?></mujoco>", "a".repeat(600)),
        ),
        ("spaces.xml", " \n\t "),
        ("quote.xml", "<mujoco/><?a\n'b?>"),
        (
            "outer.xml",
            r#"<mujoco><include file="inc/bad.xml"/></mujoco>"#,
        ),
        ("deep300.xml", &deep),
    ] {
        std::fs::write(inc.join(name), text).unwrap();
    }
    let long_dir = ["x", "y", "z"].map(|c| c.repeat(200)).join("/");
    std::fs::create_dir_all(inc.join(&long_dir)).unwrap();
    std::fs::write(inc.join(&long_dir).join("empty.xml"), "").unwrap();
    (dir, long_dir)
}

/// `xml` written as the main file of `dir`, loaded.
fn load_in(dir: &tempfile::TempDir, xml: &str) -> sim_mjcf::Result<sim_core::Model> {
    let path = dir.path().join("main.xml");
    std::fs::write(&path, xml).unwrap();
    load_model_from_file(&path)
}

/// An included file's words cut at 499 bytes as MuJoCo 3.5.0 cuts them, the
/// wrapper's and an empty file's (fix-diff FA-1; measured: MuJoCo's text 499
/// bytes, of which "Include error: " is this crate's variant's name).
#[test]
fn the_include_path_cuts_as_mujoco_cuts() {
    let (dir, long_dir) = include_dir();
    let refused = |xml: &str| load_in(&dir, xml).unwrap_err().to_string();
    let long = refused("<mujoco>\n<include file=\"inc/longdecl.xml\"/>\n</mujoco>");
    let message = long
        .strip_prefix("include error: ")
        .and_then(|m| m.strip_suffix(" (line 2: include)"))
        .unwrap();
    assert!(
        message.starts_with("'XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION"),
        "{long}"
    );
    assert_eq!(message.len(), 499 - 15, "{long}");
    let empty = refused(&format!(
        "<mujoco>\n<include file=\"inc/{long_dir}/empty.xml\"/>\n</mujoco>"
    ));
    let message = empty
        .strip_prefix("include error: ")
        .and_then(|m| m.strip_suffix(" (line 2: include)"))
        .unwrap();
    assert!(message.starts_with("Empty file 'inc/xxx"), "{empty}");
    assert_eq!(message.len(), 499, "{empty}");
}

/// What the fix-diff pass found held by no test (each measured on MuJoCo
/// 3.5.0): tinyxml2's own text kept as it is in the wrapper, a line break
/// before a quote too (FA-8, FW-7); a whitespace-only included file,
/// tinyxml2's empty document (FW-13); the `<include>`'s location — line 0 for
/// a nested include's fault, as MuJoCo names it, the start-tag form's, and an
/// `<include>` an element follows (FA-5); an other-case root at its line, and
/// refused before the spliced document's depth rule (FA-6, FA-9); the main
/// file's text as the reader gives it to the include expander (FA-3, RA-1's
/// WM5: a vertical tab in `<include`, `< include`, an end tag's attribute, an
/// `<include>` after the root, each loading).
#[test]
fn the_include_path_is_read_as_mujocos() {
    let (dir, _) = include_dir();
    let load = |xml: &str| load_in(&dir, xml);
    let refused = |xml: &str| load(xml).unwrap_err().to_string();
    let words7 = "'XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number=2: XMLElement name=geom'";
    for (xml, words) in [
        (
            "<mujoco>\n<include file=\"inc/quote.xml\"/>\n</mujoco>",
            "include error: 'XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) Line number=1: XMLDeclaration value=a\n'b' (line 2: include)".to_owned(),
        ),
        (
            "<mujoco>\n<include file=\"inc/spaces.xml\"/>\n</mujoco>",
            "include error: 'XML parse error 13: Error=XML_ERROR_EMPTY_DOCUMENT ErrorID=13 (0xd) Line number=0' (line 2: include)".to_owned(),
        ),
        (
            "<mujoco>\n<include file=\"inc/outer.xml\"/>\n</mujoco>",
            format!("include error: {words7} (line 0: include)"),
        ),
        (
            "<mujoco>\n<include file=\"inc/bad.xml\"></include>\n</mujoco>",
            format!("include error: {words7} (line 2: include)"),
        ),
        (
            "<mujoco>\n<include file=\"inc/bad.xml\"/>\n<worldbody/>\n</mujoco>",
            format!("include error: {words7} (line 2: include)"),
        ),
        (
            "\n\n<MUJOCO><worldbody><geom size=\".1\"/></worldbody></MUJOCO>",
            "unrecognized element <MUJOCO> (line 3)".to_owned(),
        ),
        (
            &format!(
                "<MUJOCO><worldbody>{}<include file=\"inc/deep300.xml\"/>{}</worldbody></MUJOCO>",
                "<body>".repeat(300),
                "</body>".repeat(300)
            ),
            "unrecognized element <MUJOCO> (line 1)".to_owned(),
        ),
    ] {
        assert_eq!(refused(xml), words, "{xml:?}");
    }
    for (xml, ngeom) in [
        ("<mujoco><include\u{b}file=\"inc/part.xml\"/></mujoco>", 1),
        (r#"<mujoco>< include file="inc/part.xml"/></mujoco>"#, 1),
        (
            r#"<mujoco><include file="inc/part.xml"></include a="1"></mujoco>"#,
            1,
        ),
        (
            r#"<mujoco><worldbody/></mujoco><include file="inc/bad.xml"/>"#,
            0,
        ),
    ] {
        let m = load(xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
        assert_eq!((m.nbody, m.ngeom), (1, ngeom), "{xml}");
    }
}

/// `xml::cut_as_mujoco` cuts at a character's boundary: MuJoCo cuts a root's
/// 499 bytes inside an `é`, which its Python binding cannot then decode
/// (measured); this crate's words are the 498 bytes before it (FA-2).
#[test]
fn the_loaders_cut_falls_on_a_characters_boundary() {
    let xml = format!("<{}{}/>", "a".repeat(468), "\u{e9}".repeat(20));
    let err = load_model(&xml).unwrap_err().to_string();
    assert_eq!(err.len(), 498, "{err}");
    assert!(err.ends_with('a'), "{err}");
}
