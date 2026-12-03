//! MuJoCo 3.5.0's XML reader (tinyxml2, as MuJoCo 3.5.0 builds it) and its
//! loader's root rule, as this crate reads a document ([`sim_mjcf::xml`]):
//! each document of RL-12a4a's start set (ledger L297, L340, L463, L487, L488)
//! loads or is refused as MuJoCo 3.5.0 loads or refuses it (measured, each in
//! its own process), in MuJoCo's words where its XML reader or loader refuses
//! it; where MuJoCo refuses it later, this crate's words, MuJoCo's beside them.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{load_model, load_model_from_file};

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

#[test]
fn each_document_is_read_as_mujocos_xml_reader_reads_it() {
    let mut wrong = Vec::new();
    for (name, xml, want) in CASES {
        match (load_model(xml), want) {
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
