//! `<include>` file expansion for MJCF models.
//!
//! Implements pre-parse XML rewriting that expands `<include file="..."/>`
//! elements by replacing them with the children of the included file's root
//! element. This runs before the MJCF parser sees the document.

use std::collections::HashSet;
use std::io::BufRead;
use std::path::{Path, PathBuf};

use quick_xml::Reader;
use quick_xml::Writer;
use quick_xml::XmlVersion;
use quick_xml::events::{BytesStart, Event};

use crate::error::{MjcfError, Result};

/// Expand all `<include file="..."/>` elements in the given XML string.
///
/// Include paths are resolved relative to `base_dir` (the directory containing
/// the main model file). The expansion is recursive: included files may
/// themselves contain `<include>` elements.
///
/// Each file may be included at most once; a second include of a file is an
/// [`MjcfError::Include`].
pub fn expand_includes(xml: &str, base_dir: &Path) -> Result<String> {
    let mut seen = HashSet::new();
    expand_includes_inner(xml, base_dir, &mut seen, true)
}

/// `xml`'s includes expanded (`xml` as MuJoCo's XML reader gives it,
/// [`crate::xml::XmlRead::text`]); an error quick-xml raises in it, a fault of
/// this crate's reading, is located in it when it is the `main` document, and
/// carries no location in an included file.
fn expand_includes_inner(
    xml: &str,
    base_dir: &Path,
    seen: &mut HashSet<PathBuf>,
    main: bool,
) -> Result<String> {
    // Check if there are any includes to expand (fast path)
    if !xml.contains("<include") {
        return Ok(xml.to_string());
    }

    let mut reader = Reader::from_str(xml);
    let mut writer = Writer::new(Vec::new());
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Empty(ref e)) if e.name().as_ref() == b"include" => {
                // Extract the file attribute
                let file_attr = extract_file_attr(e)?;
                let resolved = resolve_include_path(&file_attr, base_dir)?;

                // Check for duplicate includes
                let canonical = resolved
                    .canonicalize()
                    .map_err(|e| MjcfError::io(&resolved, e))?;
                if !seen.insert(canonical.clone()) {
                    return Err(MjcfError::include(format!(
                        "file '{}' included more than once",
                        resolved.display()
                    )));
                }

                // Read the included file
                let content = read_included(&resolved, &file_attr)
                    .map_err(|err| located_in_main(err, xml, reader.buffer_position(), main))?;

                // Extract root children and splice them in
                let children_xml = extract_root_children(&content, &resolved)?;

                // Recursively expand any includes in the children
                let expanded = expand_includes_inner(&children_xml, base_dir, seen, false)?;

                // Write the expanded content as raw XML
                writer
                    .write_event(Event::Text(quick_xml::events::BytesText::from_escaped(
                        &expanded,
                    )))
                    .map_err(|e| MjcfError::include(format!("write error: {e}")))?;
            }
            Ok(Event::Start(ref e)) if e.name().as_ref() == b"include" => {
                // <include ...> with children is invalid, but handle gracefully
                let file_attr = extract_file_attr(e)?;
                let resolved = resolve_include_path(&file_attr, base_dir)?;

                let canonical = resolved
                    .canonicalize()
                    .map_err(|e| MjcfError::io(&resolved, e))?;
                if !seen.insert(canonical.clone()) {
                    return Err(MjcfError::include(format!(
                        "file '{}' included more than once",
                        resolved.display()
                    )));
                }

                let content = read_included(&resolved, &file_attr)
                    .map_err(|err| located_in_main(err, xml, reader.buffer_position(), main))?;

                let children_xml = extract_root_children(&content, &resolved)?;
                let expanded = expand_includes_inner(&children_xml, base_dir, seen, false)?;

                writer
                    .write_event(Event::Text(quick_xml::events::BytesText::from_escaped(
                        &expanded,
                    )))
                    .map_err(|e| MjcfError::include(format!("write error: {e}")))?;

                // Skip the closing </include> tag
                skip_include_element(&mut reader)?;
            }
            Ok(Event::Eof) => break,
            Ok(event) => {
                writer
                    .write_event(event)
                    .map_err(|e| MjcfError::include(format!("write error: {e}")))?;
            }
            Err(e) => {
                let err = MjcfError::xml(e);
                return Err(if main {
                    err.at(crate::parser::locate_syntax_error(
                        xml,
                        reader.error_position(),
                    ))
                } else {
                    err
                });
            }
        }
        buf.clear();
    }

    let result = writer.into_inner();
    String::from_utf8(result).map_err(|e| MjcfError::include(format!("UTF-8 error: {e}")))
}

/// An included file's text, read as MuJoCo 3.5.0's `IncludeXML` reads it
/// (`xml.cc:170-201`): a file of no bytes refused before it is parsed, "Empty
/// file '…'" (the file as its `<include>` writes it: MuJoCo's words for an
/// include the main document writes; for a nested one MuJoCo names the
/// including file's directory with it, ledger L302); a file MuJoCo's XML
/// reader refuses ([`crate::xml::read`]), "Include error: 'XML parse error N:
/// …'", the two line breaks MuJoCo frames tinyxml2's text with written as a
/// space and dropped, tinyxml2's text as it is. Each is cut at 499 bytes as
/// MuJoCo cuts it ([`crate::xml::cut_as_mujoco`]); this crate's variant is
/// named "include error", so the message is what follows MuJoCo's "Include
/// error: ".
fn read_included(path: &Path, file: &str) -> Result<String> {
    let content = std::fs::read_to_string(path).map_err(|e| MjcfError::io(path, e))?;
    if content.is_empty() {
        return Err(MjcfError::include(crate::xml::cut_as_mujoco(&format!(
            "Empty file '{file}'"
        ))));
    }
    let read = crate::xml::read(&content).map_err(|e| {
        let frame = format!("'XML parse error {}:", e.id());
        let words =
            crate::xml::cut_as_mujoco(&format!("Include error: {frame}\n{}\n'", e.tinyxml2_text()));
        let words = words.trim_start_matches("Include error: ").replacen(
            &format!("{frame}\n"),
            &format!("{frame} "),
            1,
        );
        let words = match words.strip_suffix("\n'") {
            Some(text) => format!("{text}'"),
            None => words.strip_suffix('\n').unwrap_or(&words).to_owned(),
        };
        MjcfError::include(words)
    })?;
    Ok(read.text().to_owned())
}

/// `err`, raised for an `<include>` the main document writes, located at that
/// element (`position`: the reader's, just after it), as MuJoCo names the
/// `<include>` element's line; one an included file writes carries no
/// location (ledger L302).
fn located_in_main(err: MjcfError, xml: &str, position: u64, main: bool) -> MjcfError {
    if main {
        let offset = usize::try_from(position).unwrap_or(xml.len());
        err.at(crate::parser::locate_element(xml, offset))
    } else {
        err
    }
}

/// Extract the `file` attribute from an `<include>` element.
fn extract_file_attr(e: &BytesStart) -> Result<String> {
    for attr in e.attributes().flatten() {
        if attr.key.as_ref() == b"file" {
            // `normalized_value` performs XML attribute-value normalization
            // (entity unescaping plus tab/newline -> space), the spec-correct
            // reading of an attribute; `unescape_value` is deprecated as of
            // quick-xml 0.41. The version argument only selects 1.1 line-ending
            // handling: `Implicit1_0` and `Explicit1_0` normalize identically,
            // and MJCF is XML 1.0, so this is the right reading either way.
            let val = attr
                .normalized_value(XmlVersion::Implicit1_0)
                .map_err(|e| MjcfError::include(format!("invalid include file attr: {e}")))?;
            let val = val.to_string();
            if val.is_empty() {
                return Err(MjcfError::include(
                    "<include> element has empty file attribute",
                ));
            }
            return Ok(val);
        }
    }
    Err(MjcfError::missing_attribute("include", "file"))
}

/// Resolve an include file path relative to the base directory.
fn resolve_include_path(file: &str, base_dir: &Path) -> Result<PathBuf> {
    let path = Path::new(file);
    if path.is_absolute() {
        Ok(path.to_path_buf())
    } else {
        Ok(base_dir.join(file))
    }
}

/// Extract the XML content of all children of the root element.
///
/// The included file must have exactly one root element (the "wrapper").
/// We extract everything between the root's opening and closing tags.
fn extract_root_children(xml: &str, source_path: &Path) -> Result<String> {
    let mut reader = Reader::from_str(xml);
    let mut buf = Vec::new();

    // Skip to the first start element (the root wrapper)
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(_)) => {
                break;
            }
            Ok(Event::Empty(_)) => {
                // Self-closing root → no children
                return Err(empty_root(source_path));
            }
            Ok(Event::Eof) => {
                return Err(MjcfError::include(format!(
                    "include file '{}' has no root element",
                    source_path.display()
                )));
            }
            Ok(
                Event::Decl(_)
                | Event::Comment(_)
                | Event::Text(_)
                | Event::PI(_)
                | Event::DocType(_)
                | Event::End(_)
                | Event::CData(_)
                | Event::GeneralRef(_),
            ) => {
                // Skip XML declaration, comments, whitespace, processing instructions
            }
            Err(e) => {
                return Err(MjcfError::include(format!(
                    "error parsing include file '{}': {e}",
                    source_path.display()
                )));
            }
        }
        buf.clear();
    }

    // Now collect everything between root open and root close as raw XML.
    // We need to track depth to know when we hit the matching close tag.
    let mut depth = 1i32;
    let mut children_writer = Writer::new(Vec::new());
    let mut holds_an_element = false;

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) => {
                depth += 1;
                holds_an_element = true;
                children_writer
                    .write_event(Event::Start(e.clone()))
                    .map_err(|e| MjcfError::include(format!("write error: {e}")))?;
            }
            Ok(Event::End(ref e)) => {
                depth -= 1;
                if depth == 0 {
                    // This is the root's closing tag — we're done
                    break;
                }
                children_writer
                    .write_event(Event::End(e.clone()))
                    .map_err(|e| MjcfError::include(format!("write error: {e}")))?;
            }
            Ok(Event::Eof) => {
                return Err(MjcfError::include(format!(
                    "unexpected EOF in include file '{}'",
                    source_path.display()
                )));
            }
            Ok(event) => {
                holds_an_element |= matches!(event, Event::Empty(_));
                children_writer
                    .write_event(event)
                    .map_err(|e| MjcfError::include(format!("write error: {e}")))?;
            }
            Err(e) => {
                return Err(MjcfError::include(format!(
                    "error parsing include file '{}': {e}",
                    source_path.display()
                )));
            }
        }
        buf.clear();
    }

    // A root with an end tag that holds no element (only text or comments) is
    // as empty as a self-closing one: MuJoCo 3.5.0 takes the root's first child
    // element and refuses the file when there is none (`xml.cc:211-216`).
    if !holds_an_element {
        return Err(empty_root(source_path));
    }

    let bytes = children_writer.into_inner();
    String::from_utf8(bytes).map_err(|e| MjcfError::include(format!("UTF-8 error: {e}")))
}

/// The refusal of an included file whose root holds no element.
fn empty_root(source_path: &Path) -> MjcfError {
    MjcfError::include(format!(
        "include file '{}' has empty root element (no children to include)",
        source_path.display()
    ))
}

/// Skip past a non-self-closing `<include>...</include>` element.
fn skip_include_element<R: BufRead>(reader: &mut Reader<R>) -> Result<()> {
    let mut buf = Vec::new();
    let mut depth = 1i32;
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(_)) => depth += 1,
            Ok(Event::End(_)) => {
                depth -= 1;
                if depth == 0 {
                    break;
                }
            }
            Ok(Event::Eof) => {
                return Err(MjcfError::eof_in("include"));
            }
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use std::fs;

    fn setup_include_files(dir: &Path, files: &[(&str, &str)]) {
        for (name, content) in files {
            let path = dir.join(name);
            if let Some(parent) = path.parent() {
                fs::create_dir_all(parent).unwrap();
            }
            fs::write(&path, content).unwrap();
        }
    }

    #[test]
    fn test_no_includes_passthrough() {
        let xml = r"<mujoco><worldbody/></mujoco>";
        let result = expand_includes(xml, Path::new("/tmp")).unwrap();
        assert!(result.contains("mujoco"));
        assert!(result.contains("worldbody"));
    }

    #[test]
    fn test_simple_include() {
        let dir = tempfile::tempdir().unwrap();
        setup_include_files(
            dir.path(),
            &[(
                "bodies.xml",
                r#"<mujoco>
                <body name="arm">
                    <geom type="sphere" size="0.1"/>
                </body>
            </mujoco>"#,
            )],
        );

        let xml = r#"<mujoco>
                <worldbody>
                    <include file="bodies.xml"/>
                </worldbody>
            </mujoco>"#;

        let result = expand_includes(xml, dir.path()).unwrap();
        assert!(
            result.contains("arm"),
            "included body should be present: {result}"
        );
        assert!(
            !result.contains("<include"),
            "include tags should be removed: {result}"
        );
    }

    #[test]
    fn test_nested_includes() {
        let dir = tempfile::tempdir().unwrap();
        setup_include_files(
            dir.path(),
            &[
                (
                    "outer.xml",
                    r#"<wrapper>
                    <body name="outer_body">
                        <geom type="sphere" size="0.1"/>
                    </body>
                    <include file="inner.xml"/>
                </wrapper>"#,
                ),
                (
                    "inner.xml",
                    r#"<wrapper>
                    <body name="inner_body">
                        <geom type="box" size="0.1 0.1 0.1"/>
                    </body>
                </wrapper>"#,
                ),
            ],
        );

        let xml = r#"<mujoco>
                <worldbody>
                    <include file="outer.xml"/>
                </worldbody>
            </mujoco>"#;

        let result = expand_includes(xml, dir.path()).unwrap();
        assert!(
            result.contains("outer_body"),
            "outer body should be present"
        );
        assert!(
            result.contains("inner_body"),
            "nested inner body should be present"
        );
        assert!(
            !result.contains("<include"),
            "all include tags should be removed"
        );
    }

    #[test]
    fn test_duplicate_include_error() {
        let dir = tempfile::tempdir().unwrap();
        setup_include_files(
            dir.path(),
            &[(
                "shared.xml",
                r#"<wrapper>
                <body name="shared">
                    <geom type="sphere" size="0.1"/>
                </body>
            </wrapper>"#,
            )],
        );

        let xml = r#"<mujoco>
                <worldbody>
                    <include file="shared.xml"/>
                    <include file="shared.xml"/>
                </worldbody>
            </mujoco>"#;

        let result = expand_includes(xml, dir.path());
        assert!(result.is_err());
        match result.unwrap_err() {
            MjcfError::Include { message, .. } => {
                assert!(
                    message.contains("shared.xml") && message.contains("more than once"),
                    "error should mention file: {message}"
                );
            }
            other => panic!("expected Include, got: {other}"),
        }
    }

    #[test]
    fn test_missing_file_error() {
        let dir = tempfile::tempdir().unwrap();
        let xml = r#"<mujoco>
                <worldbody>
                    <include file="nonexistent.xml"/>
                </worldbody>
            </mujoco>"#;

        let result = expand_includes(xml, dir.path());
        assert!(result.is_err());
        match result.unwrap_err() {
            MjcfError::Io { path, source, .. } => {
                assert!(
                    path.ends_with("nonexistent.xml"),
                    "error should name the file: {}",
                    path.display()
                );
                assert_eq!(source.kind(), std::io::ErrorKind::NotFound);
            }
            other => panic!("expected Io, got: {other}"),
        }
    }

    #[test]
    fn test_missing_file_attr_error() {
        let dir = tempfile::tempdir().unwrap();
        let xml = r"<mujoco>
                <worldbody>
                    <include/>
                </worldbody>
            </mujoco>";

        let result = expand_includes(xml, dir.path());
        assert!(result.is_err());
        match result.unwrap_err() {
            MjcfError::MissingAttribute {
                element, attribute, ..
            } => {
                assert_eq!((element.as_str(), attribute.as_str()), ("include", "file"));
            }
            other => panic!("expected MissingAttribute, got: {other}"),
        }
    }

    #[test]
    fn test_include_at_top_level() {
        let dir = tempfile::tempdir().unwrap();
        setup_include_files(
            dir.path(),
            &[(
                "actuators.xml",
                r#"<mujoco>
                <actuator>
                    <motor joint="j1" name="m1"/>
                </actuator>
            </mujoco>"#,
            )],
        );

        let xml = r#"<mujoco>
                <worldbody>
                    <body name="b">
                        <joint name="j1" type="hinge"/>
                        <geom type="sphere" size="0.1"/>
                    </body>
                </worldbody>
                <include file="actuators.xml"/>
            </mujoco>"#;

        let result = expand_includes(xml, dir.path()).unwrap();
        assert!(
            result.contains("actuator"),
            "actuator section should be present"
        );
        assert!(result.contains("m1"), "motor should be present");
    }

    /// An included file whose root holds no element is refused, however its
    /// root is written, as MuJoCo 3.5.0 refuses it: it takes the root's first
    /// child element, and says "Empty include file" when there is none
    /// (`xml.cc:211-216`).
    #[test]
    fn an_include_whose_root_holds_no_element_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let roots = [
            ("closed.xml", "<wrap/>"),
            ("end_tag.xml", "<wrap></wrap>"),
            ("comment.xml", "<wrap><!-- nothing --></wrap>"),
            ("text.xml", "<wrap> text </wrap>"),
        ];
        setup_include_files(dir.path(), &roots);
        for (file, _) in roots {
            let xml = format!(r#"<mujoco><include file="{file}"/><worldbody/></mujoco>"#);
            let err = expand_includes(&xml, dir.path()).unwrap_err();
            assert!(
                err.to_string().contains("empty root element"),
                "{file}: {err}"
            );
        }
        // One element is enough, closed on itself or with an end tag.
        let held = [
            ("closed_child.xml", r#"<wrap><geom size=".1"/></wrap>"#),
            (
                "end_tag_child.xml",
                r#"<wrap><body name="b"></body></wrap>"#,
            ),
        ];
        setup_include_files(dir.path(), &held);
        for (file, _) in held {
            let xml =
                format!(r#"<mujoco><worldbody><include file="{file}"/></worldbody></mujoco>"#);
            expand_includes(&xml, dir.path()).unwrap_or_else(|e| panic!("{file}: {e}"));
        }
    }

    #[test]
    fn test_include_resolves_relative_to_base_dir() {
        let dir = tempfile::tempdir().unwrap();
        setup_include_files(
            dir.path(),
            &[(
                "subdir/part.xml",
                r#"<wrapper>
                <body name="part">
                    <geom type="sphere" size="0.1"/>
                </body>
            </wrapper>"#,
            )],
        );

        let xml = r#"<mujoco>
                <worldbody>
                    <include file="subdir/part.xml"/>
                </worldbody>
            </mujoco>"#;

        let result = expand_includes(xml, dir.path()).unwrap();
        assert!(
            result.contains("part"),
            "body from subdirectory should be present"
        );
    }
}
