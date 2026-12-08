//! `<include>` expansion for MJCF models, as MuJoCo 3.5.0's `IncludeXML`
//! expands them (`xml.cc:101-240`), before the parser sees the document.
//!
//! The document's tree is walked in its order. An element named `include` in
//! any case is an include (`strcasecmp`, `:124`): it may hold no child (text,
//! a comment or CDATA is one; text of whitespace alone is not, as tinyxml2
//! keeps none), its `file` is required, and its file is read and its root's
//! child elements put in its place, their own includes expanded in turn. Its
//! file's path is MuJoCo's, built as text ([`Expansion::resolve_file`]):
//! taken from the model's directory, else from the directory of the include
//! that wrote it;
//! a file already included by that path, or not opened, or of no bytes, or one
//! tinyxml2 refuses, or with no root, or a root with no child element, is
//! refused in MuJoCo's words. An include written in another case is read the
//! same way and then left in place, for the parser to refuse its name as
//! MuJoCo's schema or reader refuses it. Each refusal is located at the
//! `<include>`: at its line where the model's file writes it, at line 0 where
//! an included file does (MuJoCo's copy of an included element keeps no line).
//! MuJoCo's set of included files, by path text, can miss a cycle, and it then
//! recurses until it crashes; this crate refuses an include nested deeper than
//! [`MAX_NESTING`] (registry D-INCLUDE-CYCLE).
//!
//! A model given as text MuJoCo holds in a virtual file system as
//! `model_.xml` (`from_xml_string`, `MjSpec.from_string`), which answers an
//! include with the text itself, ahead of a file on disk, where its path,
//! reduced, begins `model_.xml/` (`VFS::FindMount`, `user_vfs.cc:272-283`)
//! or its last part is that name in any ASCII case (the legacy match,
//! `user_vfs.cc:302-308`): the text's copy then repeats the include, and it
//! is refused as already included (measured on MuJoCo 3.5.0).
//!
//! A `<mesh>`, `<texture>`, `<hfield>` or `<skin>` of an `<asset>`, a `<skin>`
//! of a `<deformable>` and a body's `<flexcomp>`, written in an included file, has
//! its file taken from that file's directory where it is not found from the
//! directory MuJoCo's reader first looks in (`ResolveFilePath`,
//! `xml_util.cc:79-107`): the `file` is rewritten to that path, as MuJoCo
//! holds it, once the walk has met every `<compiler>` whose directories that
//! first look reads.

use std::collections::HashSet;
use std::path::Path;

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};

use crate::builder::asset::{abs_prefix, combine, path_reduce, read_asset};
use crate::error::{Location, MjcfError, Result};

/// The deepest this crate nests includes, its own bound: MuJoCo's set of
/// included files, by path text, misses a cycle reached through a directory
/// not the model's, and MuJoCo then recurses until it crashes; a chain of
/// distinct files it loads to 2500 deep and crashes on at 2750 (measured from
/// Python's main thread, macOS arm64), so one of 1001 to 2500, which MuJoCo
/// loads, is refused here (registry D-INCLUDE-CYCLE).
const MAX_NESTING: usize = 1000;

/// The name MuJoCo 3.5.0 gives a model loaded from text (`from_xml_string`,
/// `MjSpec.from_string`) in the virtual file system that holds it: an
/// `<include>` of it is of a file already included (measured: "File
/// 'model_.xml' already included").
const TEXT_MODEL_FILE: &str = "model_.xml";

/// Where a model's text came from: its file, or text given to the loader,
/// which MuJoCo 3.5.0 reads as a model file [`TEXT_MODEL_FILE`] in the
/// process's working directory, held in a virtual file system.
#[derive(Clone, Copy)]
pub enum Source<'a> {
    /// The model's file, by its path.
    File(&'a Path),
    /// Text given to the loader.
    Text,
}

/// `xml`, the model's text from `source` as MuJoCo's XML reader gives it
/// ([`crate::xml::XmlRead::text`]), with its includes expanded as MuJoCo
/// 3.5.0 expands them (the module's doc); `original` the text as read, of
/// `xml`'s length, where an include's children are looked for.
///
/// # Errors
///
/// An include MuJoCo refuses, in its words ([`MjcfError::Include`],
/// [`MjcfError::MissingAttribute`]), located at the `<include>`.
pub fn expand_includes(xml: &str, original: &str, source: Source<'_>) -> Result<String> {
    if !holds_include(xml) {
        return Ok(xml.to_owned());
    }
    let name = match source {
        Source::File(path) => path.to_string_lossy().into_owned(),
        Source::Text => TEXT_MODEL_FILE.to_owned(),
    };
    // The model's directory: the resource's, its name reduced
    // (`ParseXML`, `xml.cc:359-362`), then reduced again (`SetModelFileDir`).
    let model_dir = path_reduce(dir_of(&path_reduce(&name)));
    let mut expansion = Expansion {
        model_dir,
        // MuJoCo's set starts with the model's file, as its name is given
        // (`xml.cc:283`).
        included: HashSet::from([name]),
        text: matches!(source, Source::Text).then(|| original.to_owned()),
        dirs: CompilerDirs::default(),
        holes: Vec::new(),
        depth: 0,
        out: String::with_capacity(xml.len()),
    };
    let main = Within {
        dir: "",
        nearest: None,
        main: true,
    };
    expansion.walk(xml, original, &main, &mut Vec::new())?;
    Ok(expansion.finish())
}

/// Whether `xml` writes `<include` in any case.
fn holds_include(xml: &str) -> bool {
    xml.as_bytes()
        .windows(8)
        .any(|w| w.eq_ignore_ascii_case(b"<include"))
}

/// Whether MuJoCo's virtual file system answers `path`, reduced
/// ([`path_reduce`]: past its absolute prefix, its separators are `/`), with a
/// model given as text (`VFS::FindMount`, `user_vfs.cc:268-311`): `path`
/// begins [`TEXT_MODEL_FILE`] and a `/`, the mount's own name in its own
/// case (`:272-283`), or its last part, past its last `/` or `\`, is that name
/// in any ASCII case (`StripPathAndLower`, `:94-102`).
fn names_the_text(path: &str) -> bool {
    let last = path.rfind(['/', '\\']).map_or(path, |at| &path[at + 1..]);
    path.strip_prefix(TEXT_MODEL_FILE)
        .is_some_and(|rest| rest.starts_with('/'))
        || last.eq_ignore_ascii_case(TEXT_MODEL_FILE)
}

/// The directory part of `path`, its last separator kept, as
/// `mju_getResourceDir` takes it (`user_resource.cc:82-100`).
fn dir_of(path: &str) -> &str {
    path.rfind(['/', '\\']).map_or("", |at| &path[..=at])
}

/// Where the walk is: the directory MuJoCo passes the includes it meets
/// (`IncludeXML`'s `dir`: `""` in the model's file, the including file's
/// directory in an included one), the directory of the nearest `include`
/// written in lower case around it (`ResolveFilePath` matches that name
/// exactly), and whether it is the model's own file.
struct Within<'a> {
    dir: &'a str,
    nearest: Option<&'a str>,
    main: bool,
}

/// The directories a `<compiler>` sets, as MuJoCo's reader takes them while
/// it expands the includes (`xml.cc:105-121`), each reduced; `""` unset.
#[derive(Default)]
struct CompilerDirs {
    asset: String,
    mesh: String,
    texture: String,
}

/// The directory MuJoCo's reader first looks for an element's file in.
#[derive(Clone, Copy)]
enum FirstLook {
    /// `MeshDir()`: the model's directory with `meshdir`, else `AssetDir()`.
    Mesh,
    /// `TextureDir()`: with `texturedir`, else `AssetDir()`.
    Texture,
    /// `AssetDir()`: the model's directory with `assetdir`.
    Asset,
    /// The model's directory.
    Model,
}

/// A file attribute of an element an included file writes, its value at
/// `at..at + len` of the expanded text, to be taken from `nearest` where it
/// is not found from its [`FirstLook`].
struct Hole {
    at: usize,
    len: usize,
    file: String,
    look: FirstLook,
    nearest: String,
}

/// One expansion's state.
struct Expansion {
    model_dir: String,
    included: HashSet<String>,
    /// The model's text, where it was given as text: what MuJoCo's virtual
    /// file system answers an include naming it with ([`names_the_text`]).
    text: Option<String>,
    dirs: CompilerDirs,
    holes: Vec<Hole>,
    /// How many includes are being expanded around the walk ([`MAX_NESTING`]).
    depth: usize,
    out: String,
}

impl Expansion {
    /// `xml`'s elements, `within` it, written to the expanded text with its
    /// includes expanded; `original` the text tinyxml2 read, of `xml`'s length
    /// ([`crate::xml::XmlRead::text`] blanks what tinyxml2 keeps as a child);
    /// `parents` the elements open around it.
    fn walk(
        &mut self,
        xml: &str,
        original: &str,
        within: &Within<'_>,
        parents: &mut Vec<String>,
    ) -> Result<()> {
        let mut reader = Reader::from_str(xml);
        loop {
            let before = position(&reader, xml);
            let event = reader
                .read_event()
                .map_err(|e| syntax_error(e, xml, &reader, within.main))?;
            let after = position(&reader, xml);
            match event {
                Event::Eof => return Ok(()),
                Event::Start(ref e) | Event::Empty(ref e) => {
                    let empty = matches!(event, Event::Empty(_));
                    let name = e.name();
                    if name.as_ref().eq_ignore_ascii_case(b"compiler") {
                        self.dirs.read(e);
                    }
                    if name.as_ref().eq_ignore_ascii_case(b"include") {
                        let tag = Tag {
                            element: e,
                            empty,
                            before,
                            after,
                        };
                        self.include(xml, original, &mut reader, &tag, within, parents)?;
                        continue;
                    }
                    match within.nearest {
                        Some(nearest) => self.copy_with_holes(
                            xml,
                            e,
                            before..after,
                            parents.last().map(String::as_str),
                            nearest,
                        )?,
                        None => self.out.push_str(&xml[before..after]),
                    }
                    if !empty {
                        parents.push(String::from_utf8_lossy(name.as_ref()).into_owned());
                    }
                }
                Event::End(_) => {
                    parents.pop();
                    self.out.push_str(&xml[before..after]);
                }
                _ => self.out.push_str(&xml[before..after]),
            }
        }
    }

    /// The include `tag` of `xml` (its reader just past its start tag)
    /// expanded, as `IncludeXML` expands one (`xml.cc:132-239`).
    fn include(
        &mut self,
        xml: &str,
        original: &str,
        reader: &mut Reader<&[u8]>,
        tag: &Tag<'_, '_>,
        within: &Within<'_>,
        parents: &mut Vec<String>,
    ) -> Result<()> {
        let name = String::from_utf8_lossy(tag.element.name().as_ref()).into_owned();
        let at = if within.main {
            crate::parser::locate_element(xml, tag.after)
        } else {
            Location::parsed(0, name.clone())
        };
        // MuJoCo's words, cut at 499 bytes as `mjXError` cuts them.
        let refuse =
            |words: String| MjcfError::include(crate::xml::cut_as_mujoco(&words)).at(at.clone());
        let end = if tag.empty {
            tag.after
        } else {
            let (end, end_tag) = scan_content(xml, reader, &name, within.main)?;
            // tinyxml2 keeps text that is not whitespace alone, a comment,
            // CDATA, an entity and an element as a child; whitespace alone it
            // keeps not (`XMLDocument::Identify`, `XMLNode::NoChildren`).
            let content = original
                .get(tag.after..end_tag)
                .unwrap_or_else(|| &xml[tag.after..end_tag]);
            if !content.bytes().all(crate::xml::is_whitespace) {
                return Err(refuse("Include element cannot have children".to_owned()));
            }
            end
        };
        let Some(file) = file_attribute(tag.element) else {
            return Err(MjcfError::missing_attribute("include", "file").at(at.clone()));
        };
        // `ReadAttrFile` with the model's directory (`xml.cc:138-139`).
        let filename = self.resolve_file(&path_reduce(&file), within.nearest);
        if self.included.contains(&filename) {
            return Err(refuse(format!("File '{filename}' already included")));
        }
        let resource = self.open_include(&filename, within.dir).map_err(&refuse)?;
        let shown = path_reduce(&combine(within.dir, &filename));
        let bytes = self.read_include(&resource);
        if bytes.is_empty() {
            return Err(refuse(format!("Empty file '{shown}'")));
        }
        // Read as bytes, as MuJoCo reads the file ([`crate::xml::read_bytes`]);
        // `content` the file as text, a byte that is not UTF-8 a `?` there.
        let (content, read) = crate::xml::read_bytes(bytes).map_err(|e| match e {
            crate::xml::ReadError::Xml(e) => include_parse_error(&e).at(at.clone()),
            crate::xml::ReadError::NotUtf8(e) => {
                MjcfError::include(format!("in file '{shown}', {e}")).at(at.clone())
            }
        })?;
        self.included.insert(shown.clone());
        if read.root().is_none() {
            return Err(refuse(format!("Root element missing in file '{shown}'")));
        }
        let (children, children_original) = root_children(read.text(), &content);
        if children.is_empty() {
            return Err(refuse(format!("Empty include file '{shown}'")));
        }
        // This crate's bound on nesting, where MuJoCo expands a cycle its set
        // misses until it crashes ([`MAX_NESTING`]; registry D-INCLUDE-CYCLE).
        if self.depth >= MAX_NESTING {
            return Err(MjcfError::too_deep(MAX_NESTING).at(at));
        }
        let next_dir = dir_of(&resource).to_owned();
        let lower = name == "include";
        let inner = Within {
            dir: &next_dir,
            nearest: if lower {
                Some(&next_dir)
            } else {
                within.nearest
            },
            main: false,
        };
        self.depth += 1;
        if lower {
            self.walk(&children, &children_original, &inner, parents)?;
            // The include's own line ends, after the content spliced in its
            // place on one line: an element the model's file writes after an
            // include of several lines keeps its line.
            let ends = xml[tag.before..end].matches('\n').count();
            self.out.extend(std::iter::repeat_n('\n', ends));
        } else {
            // Expanded for its own faults, then left as written: MuJoCo's
            // schema or reader refuses the name.
            let (out, holes) = (self.out.len(), self.holes.len());
            self.walk(&children, &children_original, &inner, &mut parents.clone())?;
            self.out.truncate(out);
            self.holes.truncate(holes);
            self.out.push_str(&xml[tag.before..end]);
        }
        self.depth -= 1;
        Ok(())
    }

    /// `filename` as `ResolveFilePath` resolves it (`xml_util.cc:79-107`):
    /// kept where it is absolute or opens from the model's directory
    /// ([`Expansion::opens_include`]), else put after `nearest`, the
    /// directory of the nearest include around it (`""` for none).
    fn resolve_file(&self, filename: &str, nearest: Option<&str>) -> String {
        if !abs_prefix(filename).is_empty()
            || self.opens_include(&path_reduce(&combine(&self.model_dir, filename)))
        {
            return filename.to_owned();
        }
        path_reduce(&combine(nearest.unwrap_or(""), filename))
    }

    /// Whether MuJoCo opens `path` as an include: as the text, where the
    /// model was given as text and `path` names it ([`names_the_text`]),
    /// else as a file ([`opens`]).
    fn opens_include(&self, path: &str) -> bool {
        (self.text.is_some() && names_the_text(path)) || opens(path)
    }

    /// The bytes of the include `resource`, which
    /// [`Expansion::opens_include`] opens.
    fn read_include(&self, resource: &str) -> Vec<u8> {
        match &self.text {
            Some(text) if names_the_text(resource) => text.clone().into_bytes(),
            _ => read_asset(Path::new(resource)),
        }
    }

    /// The resource an include's `filename` opens
    /// ([`Expansion::opens_include`]): from the model's directory, else, a
    /// relative one, after the including file's `dir` (`xml.cc:152-169`); or
    /// MuJoCo's words for neither.
    fn open_include(&self, filename: &str, dir: &str) -> std::result::Result<String, String> {
        let first = path_reduce(&combine(&self.model_dir, filename));
        if self.opens_include(&first) {
            return Ok(first);
        }
        if !abs_prefix(filename).is_empty() {
            return Err(format!("Error opening file '{filename}'"));
        }
        let fullname = path_reduce(&combine(dir, filename));
        let second = path_reduce(&combine(&self.model_dir, &fullname));
        if self.opens_include(&second) {
            Ok(second)
        } else {
            Err(format!("Error opening file '{fullname}'"))
        }
    }

    /// The element `e` (at `span` of `xml`), written by an included file
    /// whose nearest include's directory is `nearest`, copied with each file
    /// attribute MuJoCo's reader resolves recorded as a [`Hole`].
    fn copy_with_holes(
        &mut self,
        xml: &str,
        e: &BytesStart<'_>,
        span: std::ops::Range<usize>,
        parent: Option<&str>,
        nearest: &str,
    ) -> Result<()> {
        let looks = file_attributes(e.name().as_ref(), parent);
        let mut copied = span.start;
        for attr in e.attributes().with_checks(false).flatten() {
            let Some(&(_, look)) = looks
                .iter()
                .find(|(key, _)| attr.key.as_ref() == key.as_bytes())
            else {
                continue;
            };
            // The value's place in `xml`: a borrowed slice of it.
            let value = attr.value.as_ref();
            let Some(at) = (value.as_ptr() as usize).checked_sub(xml.as_ptr() as usize) else {
                continue;
            };
            if at < copied || at + value.len() > span.end {
                continue;
            }
            let file = tinyxml2_value(value);
            self.out.push_str(&xml[copied..at]);
            self.holes.push(Hole {
                at: self.out.len(),
                len: value.len(),
                file,
                look,
                nearest: nearest.to_owned(),
            });
            self.out.push_str(&xml[at..at + value.len()]);
            copied = at + value.len();
        }
        self.out.push_str(&xml[copied..span.end]);
        Ok(())
    }

    /// The expanded text, each [`Hole`] filled as `ResolveFilePath` resolves
    /// its file with the directories every `<compiler>` set.
    fn finish(mut self) -> String {
        let holes = std::mem::take(&mut self.holes);
        for hole in holes.iter().rev() {
            let filename = path_reduce(&hole.file);
            if !abs_prefix(&filename).is_empty() {
                continue;
            }
            let first = path_reduce(&combine(&self.first_look(hole.look), &filename));
            if opens(&first) {
                continue;
            }
            let taken = path_reduce(&combine(&hole.nearest, &filename));
            self.out
                .replace_range(hole.at..hole.at + hole.len, &escape_attribute(&taken));
        }
        self.out
    }

    /// The directory MuJoCo's reader first looks in (`mjXReader::AssetDir`,
    /// `MeshDir`, `TextureDir`, `xml_native_reader.cc:4590-4605`).
    fn first_look(&self, look: FirstLook) -> String {
        let asset = || path_reduce(&combine(&self.model_dir, &self.dirs.asset));
        let or_asset = |dir: &str| {
            if dir.is_empty() {
                asset()
            } else {
                path_reduce(&combine(&self.model_dir, dir))
            }
        };
        match look {
            FirstLook::Mesh => or_asset(&self.dirs.mesh),
            FirstLook::Texture => or_asset(&self.dirs.texture),
            FirstLook::Asset => asset(),
            FirstLook::Model => self.model_dir.clone(),
        }
    }
}

/// An include's start tag: the element, whether it closes itself, and the
/// span of its start tag.
struct Tag<'e, 'x> {
    element: &'e BytesStart<'x>,
    empty: bool,
    before: usize,
    after: usize,
}

impl CompilerDirs {
    /// The directories `compiler` sets, a later one over an earlier.
    fn read(&mut self, compiler: &BytesStart<'_>) {
        for (key, dir) in [
            ("assetdir", &mut self.asset),
            ("meshdir", &mut self.mesh),
            ("texturedir", &mut self.texture),
        ] {
            if let Some(value) = attribute(compiler, key) {
                *dir = path_reduce(&value);
            }
        }
    }
}

/// The file attributes MuJoCo's reader resolves on an element named `name`
/// read under `parent`, with where it first looks for each
/// (`xml_native_reader.cc:1564`, `:1658`, `:2720`, `:3326`, `:3370`, `:3420`).
fn file_attributes(name: &[u8], parent: Option<&str>) -> &'static [(&'static str, FirstLook)] {
    const CUBE: &[(&str, FirstLook)] = &[
        ("file", FirstLook::Texture),
        ("fileright", FirstLook::Texture),
        ("fileleft", FirstLook::Texture),
        ("fileup", FirstLook::Texture),
        ("filedown", FirstLook::Texture),
        ("filefront", FirstLook::Texture),
        ("fileback", FirstLook::Texture),
    ];
    match (name, parent) {
        (b"mesh", Some("asset")) => &[("file", FirstLook::Mesh)],
        (b"texture", Some("asset")) => CUBE,
        (b"hfield", Some("asset")) | (b"skin", Some("asset" | "deformable")) => {
            &[("file", FirstLook::Asset)]
        }
        (b"flexcomp", Some("worldbody" | "body" | "frame")) => &[("file", FirstLook::Model)],
        _ => &[],
    }
}

/// Whether MuJoCo's file provider opens `path`: where `stat` finds it
/// (`OpenFile`, `user_vfs.cc:50-62`), a directory or a file it may not read
/// among them, whose read then gives no byte (`FileToMemory`,
/// `user_util.cc:1118-1175`).
fn opens(path: &str) -> bool {
    std::fs::metadata(path).is_ok()
}

/// The content of an include not closed on itself, read to its end tag:
/// where the element ends in `xml`, and where its end tag starts.
fn scan_content(
    xml: &str,
    reader: &mut Reader<&[u8]>,
    name: &str,
    main: bool,
) -> Result<(usize, usize)> {
    let mut depth = 1usize;
    loop {
        let before = position(reader, xml);
        match reader
            .read_event()
            .map_err(|e| syntax_error(e, xml, reader, main))?
        {
            Event::Start(_) => depth += 1,
            Event::End(_) => {
                depth -= 1;
                if depth == 0 {
                    return Ok((position(reader, xml), before));
                }
            }
            Event::Eof => return Err(MjcfError::eof_in(name)),
            _ => {}
        }
    }
}

/// The text of `xml`'s root's child elements, each whole, in order: what
/// MuJoCo copies into the include (`DeepClone` of each, `xml.cc:222-233`),
/// empty where the root holds none; and the same spans of `original`, the
/// text tinyxml2 read (of `xml`'s length). Each line end is a space: the
/// copy spans no line of the document it is put in, and the include's own
/// line ends follow it ([`Expansion::include`]), so every element the
/// model's file writes keeps its line there, as in MuJoCo; one the copy
/// holds is located at its include's line, where MuJoCo's copy has none
/// (line 0). A line end inside an attribute's value is kept ([`one_line`]),
/// the two texts edited alike.
fn root_children(xml: &str, original: &str) -> (String, String) {
    let mut reader = Reader::from_str(xml);
    let mut depth = 0usize;
    let mut spans = Vec::new();
    let mut start = 0;
    loop {
        let before = position(&reader, xml);
        let Ok(event) = reader.read_event() else {
            break;
        };
        let after = position(&reader, xml);
        match event {
            Event::Start(_) => {
                if depth == 1 {
                    start = before;
                }
                depth += 1;
            }
            Event::End(_) => {
                depth = depth.saturating_sub(1);
                if depth == 1 {
                    spans.push(start..after);
                } else if depth == 0 {
                    break;
                }
            }
            Event::Empty(_) if depth == 1 => spans.push(before..after),
            Event::Empty(_) if depth == 0 => break,
            Event::Eof => break,
            _ => {}
        }
    }
    let mut text = String::new();
    let mut read = String::new();
    for span in spans {
        text.push_str(&xml[span.clone()]);
        read.push_str(original.get(span.clone()).unwrap_or_else(|| &xml[span]));
    }
    one_line(&text, &read)
}

/// `text`, the reader's, on one line, and `original`, the file's (of the same
/// length), with the same edits at the same bytes, so they keep one length: a
/// line end inside a quoted attribute value written `&#10;`, which the parser
/// reads as the line end tinyxml2 keeps there (a CR LF or an LF CR one line
/// feed, `StrPair::GetStr`; review RB-1, HC-1); any other a space in `text`,
/// and in `original` a space where it holds a line end too, else its own
/// byte (whitespace the reader moved after a name may lie inside one of the
/// file's characters there; review HC-2). Only `text` is read for quotes:
/// inside the root it holds tags alone, every text, CDATA, comment and `<!…>`
/// node blanked ([`crate::xml::XmlRead::text`]), so a quote is an
/// attribute's.
fn one_line(text: &str, original: &str) -> (String, String) {
    let (t, o) = (text.as_bytes(), original.as_bytes());
    debug_assert_eq!(t.len(), o.len());
    let (mut out_t, mut out_o) = (Vec::with_capacity(t.len()), Vec::with_capacity(t.len()));
    let mut quote = None;
    let mut at = 0;
    while at < t.len() {
        let byte = t[at];
        if byte == b'\r' || byte == b'\n' {
            let pair = matches!(
                (byte, t.get(at + 1)),
                (b'\r', Some(b'\n')) | (b'\n', Some(b'\r'))
            );
            let span = if pair { 2 } else { 1 };
            if quote.is_some() {
                out_t.extend_from_slice(b"&#10;");
                out_o.extend_from_slice(b"&#10;");
            } else {
                for k in at..at + span {
                    out_t.push(b' ');
                    out_o.push(match o.get(k) {
                        Some(b'\r' | b'\n') | None => b' ',
                        Some(&kept) => kept,
                    });
                }
            }
            at += span;
            continue;
        }
        match quote {
            None if byte == b'"' || byte == b'\'' => quote = Some(byte),
            Some(q) if byte == q => quote = None,
            _ => {}
        }
        out_t.push(byte);
        out_o.push(o.get(at).copied().unwrap_or(byte));
        at += 1;
    }
    (
        String::from_utf8_lossy(&out_t).into_owned(),
        String::from_utf8_lossy(&out_o).into_owned(),
    )
}

/// The reader's place in `xml`, as an offset.
fn position(reader: &Reader<&[u8]>, xml: &str) -> usize {
    usize::try_from(reader.buffer_position()).unwrap_or(xml.len())
}

/// A syntax error quick-xml raised in `xml`, located there where it is the
/// model's file (one in an included file's text, which tinyxml2 accepted,
/// carries no location).
fn syntax_error(e: quick_xml::Error, xml: &str, reader: &Reader<&[u8]>, main: bool) -> MjcfError {
    let err = MjcfError::xml(e);
    if main {
        err.at(crate::parser::locate_syntax_error(
            xml,
            reader.error_position(),
        ))
    } else {
        err
    }
}

/// An included file MuJoCo's XML reader refuses ([`crate::xml::read`]), in
/// MuJoCo's words, "Include error: 'XML parse error N: …'", the two line
/// breaks MuJoCo frames tinyxml2's text with written as a space and dropped,
/// tinyxml2's text as it is, cut at 499 bytes as MuJoCo cuts it
/// ([`crate::xml::cut_as_mujoco`]); this crate's variant is named "include
/// error", so the message is what follows MuJoCo's "Include error: ".
fn include_parse_error(e: &crate::xml::XmlError) -> MjcfError {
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
}

/// An include's `file`: `None` where it writes none.
fn file_attribute(e: &BytesStart<'_>) -> Option<String> {
    attribute(e, "file")
}

/// `e`'s attribute `key` as tinyxml2 reads it ([`tinyxml2_value`]).
fn attribute(e: &BytesStart<'_>, key: &str) -> Option<String> {
    e.attributes()
        .with_checks(false)
        .flatten()
        .find(|attr| attr.key.as_ref() == key.as_bytes())
        .map(|attr| tinyxml2_value(&attr.value))
}

/// An attribute's written value as tinyxml2 reads it, as the parser reads
/// every attribute ([`crate::parser::unescape`], `StrPair::GetStr`):
/// line ends a line feed, the five entities and character references
/// replaced, any other `&` kept, a reference of code 0 ending it; a tab or a
/// line end kept, where XML's normalization would make it a space (measured:
/// MuJoCo 3.5.0 opens an include's file named with either, or with a bare
/// `&`). The byte tinyxml2 leaves stale once an entity has shortened the text
/// is not kept (registry D-XML-STALE-BYTE, every attribute's).
fn tinyxml2_value(raw: &[u8]) -> String {
    crate::parser::unescape(&String::from_utf8_lossy(raw))
}

/// `value` written as an attribute's value in either quote.
fn escape_attribute(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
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
        let result = expand_includes(xml, xml, Source::File(Path::new("/tmp/model.xml"))).unwrap();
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

        let result =
            expand_includes(xml, xml, Source::File(&dir.path().join("model.xml"))).unwrap();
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

        let result =
            expand_includes(xml, xml, Source::File(&dir.path().join("model.xml"))).unwrap();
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

        let result = expand_includes(xml, xml, Source::File(&dir.path().join("model.xml")));
        assert!(result.is_err());
        match result.unwrap_err() {
            MjcfError::Include { message, .. } => {
                assert!(
                    message == "File 'shared.xml' already included",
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

        let result = expand_includes(xml, xml, Source::File(&dir.path().join("model.xml")));
        assert!(result.is_err());
        match result.unwrap_err() {
            MjcfError::Include { message, .. } => {
                assert_eq!(message, "Error opening file 'nonexistent.xml'");
            }
            other => panic!("expected Include, got: {other}"),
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

        let result = expand_includes(xml, xml, Source::File(&dir.path().join("model.xml")));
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

        let result =
            expand_includes(xml, xml, Source::File(&dir.path().join("model.xml"))).unwrap();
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
            let err = expand_includes(&xml, &xml, Source::File(&dir.path().join("model.xml")))
                .unwrap_err();
            assert!(
                err.to_string()
                    .contains(&format!("Empty include file '{file}'")),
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
            expand_includes(&xml, &xml, Source::File(&dir.path().join("model.xml")))
                .unwrap_or_else(|e| panic!("{file}: {e}"));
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

        let result =
            expand_includes(xml, xml, Source::File(&dir.path().join("model.xml"))).unwrap();
        assert!(
            result.contains("part"),
            "body from subdirectory should be present"
        );
    }
}
