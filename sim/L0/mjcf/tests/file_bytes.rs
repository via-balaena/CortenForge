//! A model's file and each file it includes read as bytes, as MuJoCo 3.5.0's
//! XML reader (tinyxml2) reads them (ledger L466): a byte that is not UTF-8
//! where the reader drops it — a comment, text, CDATA, a `<!…>` node, the
//! declaration, the bytes after the root or from a NUL on, a closing tag's
//! attribute — is read past, as MuJoCo reads past it; one in a tag is refused
//! at its element (registry D-XML-NOT-UTF8), where MuJoCo keeps a name's or a
//! text's bytes and loads, and refuses the byte elsewhere in a tag in its own
//! words. A refusal tinyxml2 makes is MuJoCo's, the byte shown as U+FFFD. A
//! model path naming nothing is refused in MuJoCo's words. Each document was
//! measured on MuJoCo 3.5.0 (Rigid-loading PR RL-12c5's start set,
//! 2026-12-08). In each document written here `#` is the byte 0xE9 (é in
//! Latin-1) and `~` the byte 0xE8 (è), put in place as the file is written.

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_mjcf::load_model_from_file;

/// `text` as bytes, each `#` the byte 0xE9 and each `~` 0xE8.
fn latin1(text: &str) -> Vec<u8> {
    text.bytes()
        .map(|b| match b {
            b'#' => 0xE9,
            b'~' => 0xE8,
            _ => b,
        })
        .collect()
}

/// `files` written under a fresh directory, then `model.xml` there loaded by
/// its absolute path: the model, or its words with the directory `{D}`.
fn load(files: &[(&str, Vec<u8>)]) -> Result<sim_core::Model, String> {
    let dir = tempfile::tempdir().unwrap();
    for (name, bytes) in files {
        std::fs::write(dir.path().join(name), bytes).unwrap();
    }
    load_model_from_file(dir.path().join("model.xml"))
        .map_err(|e| e.to_string().replace(dir.path().to_str().unwrap(), "{D}"))
}

/// What a model holds that these documents vary.
fn fields(model: &sim_core::Model) -> (usize, usize, usize, Vec<Option<String>>, f64) {
    (
        model.nbody,
        model.njnt,
        model.ngeom,
        model.body_name.clone(),
        model.timestep,
    )
}

const BODY: &str = r#"<body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body>"#;

/// The document `<mujoco>` `top` `<worldbody>` `inner` `</worldbody></mujoco>`.
fn doc(top: &str, inner: &str) -> String {
    format!("<mujoco>{top}<worldbody>{inner}</worldbody></mujoco>")
}

#[test]
fn a_byte_not_utf8_where_mujocos_reader_drops_it_is_read_past() {
    let clean = load(&[("model.xml", doc("", BODY).into_bytes())]).unwrap();
    // Each measured: MuJoCo 3.5.0 loads it, with the clean document's model.
    let cases: Vec<(&str, Vec<u8>)> = vec![
        ("a comment", latin1(&doc("<!-- caf# -->", BODY))),
        (
            "a closing tag's attribute",
            latin1(&doc(
                "",
                r##"<body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body a="#">"##,
            )),
        ),
        ("text in the root", latin1(&doc("caf#", BODY))),
        ("CDATA", latin1(&doc("<![CDATA[caf#]]>", BODY))),
        ("a <!…> node", latin1(&doc("<!DOCTYPE caf#>", BODY))),
        ("after the root", latin1(&(doc("", BODY) + "<!-- caf# -->"))),
        (
            "the declaration",
            latin1(
                &(r#"<?xml version="1.0" encoding="ISO-8859-1"?><!-- # -->"#.to_owned()
                    + &doc("", BODY)),
            ),
        ),
        ("after a NUL", latin1(&(doc("", BODY) + "\0caf#"))),
        (
            "C1 bytes",
            [
                &b"<mujoco><!-- \x85\x92 -->"[..],
                &doc("", BODY).into_bytes()[8..],
            ]
            .concat(),
        ),
        (
            "a cut lead",
            [
                &b"<mujoco><!-- \xC3 -->"[..],
                &doc("", BODY).into_bytes()[8..],
            ]
            .concat(),
        ),
        (
            "after a UTF-8 byte-order mark",
            [&b"\xEF\xBB\xBF"[..], &latin1(&doc("<!-- caf# -->", BODY))].concat(),
        ),
    ];
    for (place, bytes) in cases {
        let model = load(&[("model.xml", bytes)]).unwrap_or_else(|e| panic!("{place}: {e}"));
        assert_eq!(fields(&model), fields(&clean), "{place}");
    }
    // An included file's comment, which MuJoCo reads past too.
    let model = load(&[
        (
            "model.xml",
            doc(r#"<include file="inc.xml"/>"#, BODY).into_bytes(),
        ),
        (
            "inc.xml",
            latin1(r#"<mujoco><!-- caf# --><option timestep="0.004"/></mujoco>"#),
        ),
    ])
    .unwrap();
    assert_eq!(model.timestep.to_bits(), 0.004_f64.to_bits());
    assert_eq!(model.nbody, clean.nbody);
}

#[test]
fn a_byte_not_utf8_in_a_tag_is_refused_at_its_element() {
    // (document, this crate's words). MuJoCo 3.5.0 loads the first seven,
    // keeping the name's or text's bytes (two names one byte apart are two
    // bodies there); it refuses the rest in its own words, the byte in them:
    // "Schema violation: unrecognized attribute: 'n\xE9'", "invalid keyword:
    // 'sph\xE9re'", "Error opening file 't\xE9t.stl'", "Schema violation:
    // unrecognized element … 'bod\xE9y'", "bad format in attribute 'size'".
    let at = |where_: &str| format!("a tag holds byte 0xE9, which is not UTF-8 ({where_})");
    let cases = [
        (
            doc("", r#"<body name="b#" pos="0 0 1"><freejoint/><geom size="0.1"/></body>"#),
            at("line 1: worldbody > body 'b?'"),
        ),
        (
            doc(
                "",
                r#"<body name="a#" pos="0 0 1"><freejoint/><geom size="0.1"/></body><body name="a~" pos="1 0 1"><freejoint/><geom size="0.1"/></body>"#,
            ),
            at("line 1: worldbody > body 'a?'"),
        ),
        (
            doc("", r#"<body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/><site name="s#"/></body>"#)
                .replace(
                    "</mujoco>",
                    r#"<sensor><framepos objtype="site" objname="s#"/></sensor></mujoco>"#,
                ),
            at("line 1: worldbody > body 'b' > site 's?'"),
        ),
        (
            doc("", BODY).replace("<mujoco>", r#"<mujoco model="m#">"#),
            at("line 1"),
        ),
        (
            doc(r#"<custom><text name="t" data="caf#"/></custom>"#, BODY),
            at("line 1: custom > text 't'"),
        ),
        (
            doc(r#"<default><default class="c#"><geom size="0.2"/></default></default>"#, BODY),
            at("line 1: default > default"),
        ),
        (
            "<mujoco>\n<worldbody>\n".to_owned()
                + r#"<body name="b#" pos="0 0 1"><freejoint/><geom size="0.1"/></body>"#
                + "\n</worldbody>\n</mujoco>\n",
            at("line 3: worldbody > body 'b?'"),
        ),
        (
            doc("", r#"<body name="b" pos="0 0 1" n#="1"><freejoint/><geom size="0.1"/></body>"#),
            at("line 1: worldbody > body 'b'"),
        ),
        (
            doc("", r#"<body name="b" pos="0 0 1"><freejoint/><geom type="sph#re" size="0.1"/></body>"#),
            at("line 1: worldbody > body 'b' > geom"),
        ),
        (
            r#"<mujoco><asset><mesh name="m" file="t#t.stl"/></asset><worldbody><body name="b" pos="0 0 1"><freejoint/><geom type="mesh" mesh="m"/></body></worldbody></mujoco>"#.to_owned(),
            at("line 1: asset > mesh 'm'"),
        ),
        (doc("", r#"<bod#y name="b"/>"#), at("line 1: worldbody > bod?y 'b'")),
        (
            doc("", r#"<body name="b" pos="0 0 1"><freejoint/><geom size="0.1#"/></body>"#),
            at("line 1: worldbody > body 'b' > geom"),
        ),
    ];
    for (text, words) in cases {
        let err = load(&[("model.xml", latin1(&text))]).unwrap_err();
        assert_eq!(err, words, "{text}");
    }
    // The first such byte is named: a comment's is read past.
    let err = load(&[(
        "model.xml",
        latin1(&doc(
            "<!-- # -->",
            r#"<body name="b#" pos="0 0 1"><geom size="0.1"/></body>"#,
        )),
    )])
    .unwrap_err();
    assert_eq!(err, at("line 1: worldbody > body 'b?'"));
}

#[test]
fn an_included_files_byte_not_utf8_in_a_tag_is_refused_at_the_include() {
    // MuJoCo 3.5.0 loads it, the body named with the byte.
    let err = load(&[
        ("model.xml", doc(r#"<include file="inc.xml"/>"#, BODY).into_bytes()),
        (
            "inc.xml",
            latin1(r#"<mujoco><worldbody><body name="i#" pos="0 0 2"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#),
        ),
    ])
    .unwrap_err();
    assert_eq!(
        err,
        "include error: in file 'inc.xml', a tag holds byte 0xE9, which is not UTF-8 \
         (line 1: worldbody > body 'i?') (line 1: include)"
    );
}

#[test]
fn what_tinyxml2_refuses_in_such_a_document_is_refused_in_mujocos_words() {
    // UTF-16: tinyxml2 reads to the first NUL, the second byte.
    let utf16: Vec<u8> = "\u{feff}<mujoco><worldbody/></mujoco>"
        .encode_utf16()
        .flat_map(u16::to_le_bytes)
        .collect();
    assert_eq!(
        load(&[("model.xml", utf16)]).unwrap_err(),
        "XML parse error 15: Error=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=1"
    );
    // A processing instruction in the root: MuJoCo's detail holds the byte,
    // shown here as U+FFFD.
    assert_eq!(
        load(&[("model.xml", latin1(&doc("<?pi caf#?>", BODY)))]).unwrap_err(),
        "XML parse error 11: Error=XML_ERROR_PARSING_DECLARATION ErrorID=11 (0xb) \
         Line number=1: XMLDeclaration value=pi caf\u{fffd}"
    );
    // An include's text or comment child holding the byte is a child, the
    // byte alone too (tinyxml2's whitespace is not it).
    for child in ["caf#", "<!-- caf# -->", "#"] {
        let err = load(&[
            (
                "model.xml",
                latin1(&doc(
                    &format!(r#"<include file="inc.xml">{child}</include>"#),
                    BODY,
                )),
            ),
            (
                "inc.xml",
                br#"<mujoco><option timestep="0.004"/></mujoco>"#.to_vec(),
            ),
        ])
        .unwrap_err();
        assert_eq!(
            err,
            "include error: Include element cannot have children (line 1: include)"
        );
    }
}

#[test]
fn a_model_path_naming_nothing_is_refused_in_mujocos_words() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("x.xml"), doc("", BODY)).unwrap();
    // MuJoCo 3.5.0: `stat` fails ("ParseXML: Error opening file '…'", the
    // path as given), for a name that is not there and, on Unix (measured on
    // macOS), for a file named as a directory.
    let names: &[&str] = if cfg!(unix) {
        &["nope.xml", "x.xml/"]
    } else {
        &["nope.xml"]
    };
    for name in names {
        let path = format!("{}/{name}", dir.path().display());
        assert_eq!(
            load_model_from_file(&path).unwrap_err().to_string(),
            format!("ParseXML: Error opening file '{path}'")
        );
    }
}
