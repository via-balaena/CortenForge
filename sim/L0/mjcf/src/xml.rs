//! MuJoCo 3.5.0's XML reader: tinyxml2 as MuJoCo 3.5.0 builds it, ported as
//! a recognizer.
//!
//! [`read`] accepts and refuses a document as tinyxml2's `XMLDocument::Parse`
//! does (`tinyxml2.cpp`, the copy MuJoCo 3.5.0 fetches), and refuses it in
//! MuJoCo's words ([`XmlError`]: tinyxml2's error, its line and its detail).
//! A document it accepts comes back as the same text with what tinyxml2 drops
//! or reads otherwise blanked to spaces, of the same length and with each line
//! end kept ([`XmlRead::text`]). quick-xml, which sim-mjcf and sim-urdf read
//! elements with, then reads the elements and attributes tinyxml2 read, and an
//! offset into the text is where the document wrote it, but in a tag whose
//! name the list below moves. Blanked or moved:
//!
//! - every node outside the root element (MuJoCo reads `RootElement()`
//!   only), a byte-order mark, and the bytes from a NUL on (tinyxml2 parses a
//!   NUL-terminated copy);
//! - inside the root, text, CDATA, comments and `<!…>` nodes;
//! - in a tag, a vertical tab or a form feed between its parts (tinyxml2's
//!   whitespace is C's `isspace`, quick-xml's is not), and whitespace between
//!   `<` and the name or the `/` (`< x/>` is an element `x`), moved after the
//!   name;
//! - a closing tag's attributes, which tinyxml2 parses and drops. A closing
//!   tag that ends `/>` is an empty element to tinyxml2: `</x a="1"/>` is
//!   `<x a="1"/>`.
//!
//! What MuJoCo does with the root ([`XmlRead::root`]) is its loader's
//! (`xml.cc`, `SpecFromXML`), each crate's.

use std::fmt;

/// tinyxml2's `TINYXML2_MAX_ELEMENT_DEPTH` (`tinyxml2.h:112`): the parse
/// fails when its depth reaches it. The document is at depth 1 and each
/// element's children one deeper, so an element that is not self-closing
/// nests at 498 at most, the root at 1 (measured, research A4 §1.1).
const MAX_DEPTH: usize = 500;

/// tinyxml2's error buffer (`XMLDocument::SetError`, `tinyxml2.cpp:2502`):
/// its text is cut at 999 bytes (measured: a 2,000-byte declaration's error
/// is 1,020 characters in MuJoCo's words, 999 of them tinyxml2's).
const ERROR_BUFFER: usize = 1000;

// tinyxml2's `XMLError` values (`tinyxml2.h`).
const PARSING_ELEMENT: u8 = 6;
const PARSING_ATTRIBUTE: u8 = 7;
const PARSING_TEXT: u8 = 8;
const PARSING_CDATA: u8 = 9;
const PARSING_COMMENT: u8 = 10;
const PARSING_DECLARATION: u8 = 11;
const PARSING_UNKNOWN: u8 = 12;
const EMPTY_DOCUMENT: u8 = 13;
const MISMATCHED_ELEMENT: u8 = 14;
const PARSING: u8 = 15;
const DEPTH_EXCEEDED: u8 = 18;

/// MuJoCo 3.5.0's text for a loader's fault as its `mjXError` keeps it: cut
/// at 499 bytes (`char temp[500]`, `xml_util.cc:259-266`), at a character's
/// boundary (MuJoCo cuts mid-character).
pub fn cut_as_mujoco(text: &str) -> String {
    let mut end = text.len().min(499);
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    text[..end].to_owned()
}

/// A document tinyxml2 refuses, as MuJoCo 3.5.0 reports it: "XML parse error
/// %d:\n%s\n" (`xml.cc:261`), its line breaks written as spaces.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct XmlError {
    id: u8,
    line: usize,
    detail: Option<String>,
    /// Where the parse stood in the document (bytes) when it failed past the
    /// depth limit; 0 for another error.
    offset: usize,
}

impl XmlError {
    /// tinyxml2's `XMLError` value (`XML_ERROR_PARSING_ELEMENT` is 6).
    pub fn id(&self) -> u8 {
        self.id
    }

    /// tinyxml2's name for the error (`XMLDocument::ErrorIDToName`).
    pub fn name(&self) -> &'static str {
        match self.id {
            PARSING_ELEMENT => "XML_ERROR_PARSING_ELEMENT",
            PARSING_ATTRIBUTE => "XML_ERROR_PARSING_ATTRIBUTE",
            PARSING_TEXT => "XML_ERROR_PARSING_TEXT",
            PARSING_CDATA => "XML_ERROR_PARSING_CDATA",
            PARSING_COMMENT => "XML_ERROR_PARSING_COMMENT",
            PARSING_DECLARATION => "XML_ERROR_PARSING_DECLARATION",
            PARSING_UNKNOWN => "XML_ERROR_PARSING_UNKNOWN",
            EMPTY_DOCUMENT => "XML_ERROR_EMPTY_DOCUMENT",
            MISMATCHED_ELEMENT => "XML_ERROR_MISMATCHED_ELEMENT",
            DEPTH_EXCEEDED => "XML_ELEMENT_DEPTH_EXCEEDED",
            _ => "XML_ERROR_PARSING",
        }
    }

    /// The line tinyxml2 names, 1-based; 0 for an empty document.
    pub fn line(&self) -> usize {
        self.line
    }

    /// Whether the document nests deeper than tinyxml2 takes.
    pub(crate) fn is_depth_exceeded(&self) -> bool {
        self.id == DEPTH_EXCEEDED
    }

    /// Where the parse stood in the document (bytes) when it failed past the
    /// depth limit; 0 for another error.
    pub(crate) fn offset(&self) -> usize {
        self.offset
    }

    /// tinyxml2's own text (`ErrorStr`): "Error=… Line number=L[: detail]",
    /// cut at 999 bytes, at a character's boundary (this crate's text is
    /// UTF-8: tinyxml2 cuts mid-character, which MuJoCo's Python binding then
    /// cannot decode, measured).
    pub(crate) fn tinyxml2_text(&self) -> String {
        let mut text = format!(
            "Error={} ErrorID={} (0x{:x}) Line number={}",
            self.name(),
            self.id,
            self.id,
            self.line
        );
        if let Some(detail) = &self.detail {
            text.push_str(": ");
            text.push_str(detail);
        }
        let mut end = text.len().min(ERROR_BUFFER - 1);
        while !text.is_char_boundary(end) {
            end -= 1;
        }
        text.truncate(end);
        text
    }
}

impl fmt::Display for XmlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "XML parse error {}: {}", self.id, self.tinyxml2_text())
    }
}

impl std::error::Error for XmlError {}

/// A document tinyxml2 accepts, as quick-xml is to read it.
#[derive(Debug, Clone)]
pub struct XmlRead {
    text: String,
    root: Option<String>,
}

impl XmlRead {
    /// The document with what tinyxml2 drops or reads otherwise blanked or
    /// moved (the module's list), its length and line ends the document's.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The root element's name (tinyxml2's `RootElement()`: the document's
    /// first element), or `None` when the document holds no element.
    pub fn root(&self) -> Option<&str> {
        self.root.as_deref()
    }
}

/// `xml` read as MuJoCo 3.5.0's XML reader reads it: refused as tinyxml2
/// refuses it, or the text quick-xml is to read (the module's list).
///
/// # Errors
///
/// tinyxml2's first error, in MuJoCo's words ([`XmlError`]).
pub fn read(xml: &str) -> Result<XmlRead, XmlError> {
    read_parsed(xml).map(|(read, _)| read)
}

/// A document given as bytes, read as MuJoCo 3.5.0's XML reader reads it.
///
/// tinyxml2 reads bytes, so a document that is not UTF-8 is read as [`read`]
/// reads a text, and accepted where each byte of it that is not UTF-8 lies in
/// what tinyxml2 drops (the module's list: a comment, text, CDATA, a `<!…>`
/// node, the bytes outside the root or from a NUL on, a closing tag's
/// attributes). Returns the document as text, each such byte a `?` (so of the
/// bytes' length, with their line ends), and the read.
///
/// # Errors
///
/// [`ReadError::Xml`] where tinyxml2 refuses the bytes, in MuJoCo's words (a
/// byte that is not UTF-8 in its detail shown as U+FFFD, where MuJoCo's holds
/// the byte); [`ReadError::NotUtf8`] where it accepts them and a tag holds a
/// byte that is not UTF-8 — in an element's name, an attribute's name or
/// value. MuJoCo 3.5.0 loads such a byte in many places — a name, a text
/// value, a directory no asset uses, what its URDF reader does not read — and
/// refuses it in others in its own words (registry D-XML-NOT-UTF8, which
/// lists those measured); this crate's names and texts are Rust strings,
/// UTF-8.
pub fn read_bytes(bytes: Vec<u8>) -> Result<(String, XmlRead), ReadError> {
    let bytes = match String::from_utf8(bytes) {
        Ok(xml) => {
            let read = read(&xml)?;
            return Ok((xml, read));
        }
        Err(e) => e.into_bytes(),
    };
    let (out, parser) = blanked(&bytes)?;
    let root = parser.root.as_ref().map(|r| r.name.clone());
    match String::from_utf8(out) {
        Ok(text) => Ok((mark(&bytes, '?'), XmlRead { text, root })),
        Err(e) => {
            let offset = e.utf8_error().valid_up_to();
            let byte = e.as_bytes()[offset];
            Err(ReadError::NotUtf8(NotUtf8 {
                byte,
                // `_` where the byte begins an element's name: `<?` would
                // begin a processing instruction.
                at: locate_in_tag(&mark(e.as_bytes(), '_'), offset),
            }))
        }
    }
}

/// Where byte `offset` of `text` falls in the start tag that holds it: that
/// element's line and path ([`crate::parser::locate_element`] past the tag,
/// which names the last element begun before its offset); where no start tag
/// holds it, `offset`'s.
fn locate_in_tag(text: &str, offset: usize) -> crate::Location {
    use quick_xml::events::Event;
    let mut reader = quick_xml::Reader::from_str(text);
    let position = |reader: &quick_xml::Reader<&[u8]>| {
        usize::try_from(reader.buffer_position()).unwrap_or(text.len())
    };
    loop {
        let before = position(&reader);
        match reader.read_event() {
            Ok(Event::Start(_) | Event::Empty(_)) => {
                let after = position(&reader);
                if (before..after).contains(&offset) {
                    return crate::parser::locate_element(text, after);
                }
            }
            Ok(Event::Eof) | Err(_) => break,
            Ok(_) => {}
        }
    }
    crate::parser::locate_element(text, offset)
}

/// `bytes` as text, each byte that is not UTF-8 a `?`, or the ASCII
/// `name_start` where it follows a `<`: of their length, so an offset into
/// them is one into it.
fn mark(bytes: &[u8], name_start: char) -> String {
    let mut text = String::with_capacity(bytes.len());
    for chunk in bytes.utf8_chunks() {
        text.push_str(chunk.valid());
        for _ in chunk.invalid() {
            text.push(if text.ends_with('<') { name_start } else { '?' });
        }
    }
    text
}

/// Why [`read_bytes`] refuses a document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReadError {
    /// tinyxml2 refuses it, in MuJoCo's words.
    Xml(XmlError),
    /// tinyxml2 accepts it, and a tag holds a byte that is not UTF-8.
    NotUtf8(NotUtf8),
}

impl From<XmlError> for ReadError {
    fn from(error: XmlError) -> Self {
        Self::Xml(error)
    }
}

impl fmt::Display for ReadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Xml(error) => error.fmt(f),
            Self::NotUtf8(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for ReadError {}

/// A tag's first byte that is not UTF-8 ([`read_bytes`]), and its place.
///
/// The place is the byte's line and the path of elements open there, each
/// byte that is not UTF-8 in a name shown as `?`, one that begins an
/// element's name as `_`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NotUtf8 {
    byte: u8,
    at: crate::Location,
}

impl NotUtf8 {
    /// The byte.
    pub fn byte(&self) -> u8 {
        self.byte
    }

    /// Where it is.
    pub fn location(&self) -> &crate::Location {
        &self.at
    }
}

impl fmt::Display for NotUtf8 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "a tag holds byte 0x{:02X}, which is not UTF-8{}",
            self.byte, self.at
        )
    }
}

impl std::error::Error for NotUtf8 {}

/// [`read`], with the parser that read the document.
fn read_parsed(xml: &str) -> Result<(XmlRead, Parser<'_>), XmlError> {
    let (out, parser) = blanked(xml.as_bytes())?;
    // Every edit writes ASCII over whole characters or moves whole ones, so
    // the text is the document's UTF-8.
    let read = XmlRead {
        text: String::from_utf8_lossy(&out).into_owned(),
        root: parser.root.as_ref().map(|r| r.name.clone()),
    };
    Ok((read, parser))
}

/// `bytes` read by tinyxml2's rules: what quick-xml is to read
/// ([`XmlRead::text`], as bytes), and the parser that read them.
fn blanked(bytes: &[u8]) -> Result<(Vec<u8>, Parser<'_>), XmlError> {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    let mut parser = Parser {
        s: &bytes[..end],
        line: 1,
        depth: 0,
        error: None,
        root: None,
        edits: Vec::new(),
        #[cfg(test)]
        in_root: false,
        #[cfg(test)]
        seen: Vec::new(),
        #[cfg(test)]
        attributes: Vec::new(),
    };
    // `XMLDocument::Parse` (`tinyxml2.cpp:2447-2463`, `:2550-2563`).
    let mut p = parser.skip_whitespace(0);
    if parser.s[p..].starts_with(b"\xef\xbb\xbf") {
        p += 3;
    }
    if p >= end {
        return Err(XmlError {
            id: EMPTY_DOCUMENT,
            line: 0,
            detail: None,
            offset: p,
        });
    }
    parser.parse_document(p);
    if let Some(error) = parser.error.take() {
        return Err(error);
    }
    let mut out = bytes.to_vec();
    let (start, stop) = parser
        .root
        .as_ref()
        .map_or((end, end), |r| (r.start, r.end));
    blank(&mut out, 0..start);
    blank(&mut out, stop..bytes.len());
    for edit in &parser.edits {
        match *edit {
            Edit::Blank(from, to) => blank(&mut out, from..to),
            Edit::Space(at) => out[at] = b' ',
            Edit::Rotate { from, mid, to } => out[from..to].rotate_left(mid - from),
        }
    }
    Ok((out, parser))
}

/// Each byte of `range` a space, but a line end.
fn blank(out: &mut [u8], range: std::ops::Range<usize>) {
    for byte in &mut out[range] {
        if *byte != b'\n' {
            *byte = b' ';
        }
    }
}

/// tinyxml2's whitespace (`XMLUtil::IsWhiteSpace`, `tinyxml2.h:565-569`):
/// C's `isspace`, a vertical tab and a form feed among it.
pub(crate) fn is_whitespace(byte: u8) -> bool {
    matches!(byte, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

/// `XMLUtil::IsNameStartChar` (`tinyxml2.h:571-580`), in the C locale.
fn is_name_start(byte: u8) -> bool {
    byte >= 128 || byte.is_ascii_alphabetic() || byte == b':' || byte == b'_'
}

/// `XMLUtil::IsNameChar` (`tinyxml2.h:582-587`).
fn is_name_char(byte: u8) -> bool {
    is_name_start(byte) || byte.is_ascii_digit() || byte == b'.' || byte == b'-'
}

/// A change to the text quick-xml reads, applied in order.
enum Edit {
    /// Bytes `.0..1` blanked.
    Blank(usize, usize),
    /// The byte a space.
    Space(usize),
    /// Bytes `from..to` turned so that `mid..to` comes first.
    Rotate { from: usize, mid: usize, to: usize },
}

/// The root element: its name and the bytes it spans.
struct Root {
    name: String,
    start: usize,
    end: usize,
}

/// The node `XMLDocument::Identify` makes of what follows
/// (`tinyxml2.cpp:702-779`).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Declaration,
    Comment,
    CData,
    Unknown,
    Element,
    Text,
}

impl Kind {
    /// The markup `Identify` consumes before the node's parse.
    fn prefix(self) -> usize {
        match self {
            Self::Declaration | Self::Unknown => 2,
            Self::Comment => 4,
            Self::CData => 9,
            Self::Element => 1,
            Self::Text => 0,
        }
    }
}

/// How an element's tag closed (`XMLElement::ElementClosingType`).
#[derive(Clone, Copy, PartialEq, Eq)]
enum ClosingType {
    /// `<x …>`, which children and an end tag follow.
    Open,
    /// `<x …/>`, or `</x …/>`.
    Closed,
    /// `</x …>`.
    Closing,
}

/// A tag tinyxml2 read: its name, where the name's bytes are, how it closed,
/// and the position after it.
struct Tag {
    name: String,
    name_at: std::ops::Range<usize>,
    closing: ClosingType,
    end: usize,
}

/// An element whose children are being read: its name, where the name's bytes
/// are, its line, and where it starts.
struct Open {
    name: String,
    name_at: std::ops::Range<usize>,
    line: usize,
    start: usize,
}

/// A level of the parse: the document's (`open` `None`) or an open element's
/// children, and whether its nodes so far are all declarations.
struct Level {
    open: Option<Open>,
    only_declarations: bool,
}

struct Parser<'a> {
    /// The document up to its first NUL.
    s: &'a [u8],
    /// `_parseCurLineNum`.
    line: usize,
    /// `_parsingDepth`.
    depth: usize,
    /// The first error; the parse stops at it.
    error: Option<XmlError>,
    root: Option<Root>,
    edits: Vec<Edit>,
    /// The element being parsed is in the root's tree.
    #[cfg(test)]
    in_root: bool,
    /// The root's elements as tinyxml2 read them, in order.
    #[cfg(test)]
    seen: Vec<Seen>,
    /// The last element's attributes: name and value spans.
    #[cfg(test)]
    attributes: Vec<(usize, usize, usize, usize)>,
}

/// An element tinyxml2 read in the root's tree: a start tag (its name, its
/// attributes' names and values as written, and whether it closed itself),
/// or an end tag.
#[cfg(test)]
#[derive(Debug, PartialEq, Eq)]
enum Seen {
    Start(String, Vec<(String, String)>, bool),
    End(String),
}

impl Parser<'_> {
    fn at(&self, p: usize) -> u8 {
        self.s.get(p).copied().unwrap_or(0)
    }

    fn set_error(&mut self, id: u8, line: usize, detail: Option<String>) {
        self.set_error_at(id, line, detail, 0);
    }

    /// [`Self::set_error`], the parse standing at byte `offset`.
    fn set_error_at(&mut self, id: u8, line: usize, detail: Option<String>, offset: usize) {
        self.error = Some(XmlError {
            id,
            line,
            detail,
            offset,
        });
    }

    /// `XMLUtil::SkipWhiteSpace`, counting line ends.
    fn skip_whitespace(&mut self, mut p: usize) -> usize {
        while p < self.s.len() && is_whitespace(self.s[p]) {
            if self.s[p] == b'\n' {
                self.line += 1;
            }
            p += 1;
        }
        p
    }

    /// `skip_whitespace` inside a tag: a vertical tab or a form feed made a
    /// space for quick-xml.
    fn skip_tag_whitespace(&mut self, p: usize) -> usize {
        let q = self.skip_whitespace(p);
        for at in p..q {
            if matches!(self.s[at], 0x0b | 0x0c) {
                self.edits.push(Edit::Space(at));
            }
        }
        q
    }

    /// `StrPair::ParseText`: the position after `end`, counting the line ends
    /// before it; `None` when the document ends first.
    fn parse_text(&mut self, mut p: usize, end: &[u8]) -> Option<usize> {
        while p < self.s.len() {
            if self.s[p..].starts_with(end) {
                return Some(p + end.len());
            }
            if self.s[p] == b'\n' {
                self.line += 1;
            }
            p += 1;
        }
        None
    }

    /// `StrPair::ParseName`: the name's end, or `None` when none starts.
    fn parse_name(&self, p: usize) -> Option<usize> {
        if !is_name_start(self.at(p)) {
            return None;
        }
        let mut q = p + 1;
        while q < self.s.len() && is_name_char(self.s[q]) {
            q += 1;
        }
        Some(q)
    }

    /// `XMLDocument::Identify`: the node after the whitespace at `p`, its
    /// line, and where its parse starts; `None` at the document's end.
    fn identify(&mut self, p: usize) -> Option<(Kind, usize, usize)> {
        let start_line = self.line;
        let q = self.skip_whitespace(p);
        if q >= self.s.len() {
            return None;
        }
        let line = self.line;
        let rest = &self.s[q..];
        let kind = if rest.starts_with(b"<?") {
            Kind::Declaration
        } else if rest.starts_with(b"<!--") {
            Kind::Comment
        } else if rest.starts_with(b"<![CDATA[") {
            Kind::CData
        } else if rest.starts_with(b"<!") {
            Kind::Unknown
        } else if rest.starts_with(b"<") {
            Kind::Element
        } else {
            // Text keeps the whitespace before it, and is named at the line
            // of its first other byte.
            self.line = start_line;
            return Some((Kind::Text, line, p));
        };
        Some((kind, line, q + kind.prefix()))
    }

    /// `XMLNode::ParseDeep` (`tinyxml2.cpp:1072-1186`) for the document and,
    /// for each open element, its children, without recursing: `levels` holds
    /// the document's level and each open element's, the innermost last, and
    /// `depth` counts them as tinyxml2's `DepthTracker` counts its calls. The
    /// parse stops at the first error, at the document's end, or at a closing
    /// tag at the document's level, which ends it without an error.
    fn parse_document(&mut self, mut p: usize) {
        let mut levels = vec![Level {
            open: None,
            only_declarations: true,
        }];
        self.depth = 1;
        while let Some(level) = levels.last() {
            let document = level.open.is_none();
            let only_declarations = level.only_declarations;
            let Some((kind, line, from)) = self.identify(p) else {
                // The end inside an open element: its parse returned nothing,
                // and its parent names it (`XML_ERROR_PARSING`).
                if let Some(open) = &level.open {
                    let line = open.line;
                    self.set_error(PARSING, line, None);
                }
                return;
            };
            let start = if kind == Kind::Text {
                p
            } else {
                from - kind.prefix()
            };
            if kind == Kind::Element {
                #[cfg(test)]
                if document {
                    self.in_root = self.root.is_none();
                }
                let Some(tag) = self.parse_tag(from, line) else {
                    // A tag's own error stands; a name that does not start
                    // is `XML_ERROR_PARSING` at the tag's line.
                    if self.error.is_none() {
                        self.set_error(PARSING, line, None);
                    }
                    return;
                };
                p = tag.end;
                let complete = match tag.closing {
                    // A closing tag at the document's level ends the parse.
                    ClosingType::Closing if document => return,
                    // A closing tag ends its level: the element it closes is
                    // complete if the names match.
                    ClosingType::Closing => {
                        #[cfg(test)]
                        if self.in_root {
                            self.seen.push(Seen::End(tag.name.clone()));
                        }
                        let open = levels.pop().and_then(|l| l.open);
                        self.depth -= 1;
                        let Some(open) = open else { return };
                        // tinyxml2 compares the names' bytes (`StringEqual`,
                        // `tinyxml2.cpp:1173`), where `name` shows a byte
                        // that is not UTF-8 as U+FFFD.
                        if self.s[open.name_at.clone()] != self.s[tag.name_at.clone()] {
                            self.set_error(
                                MISMATCHED_ELEMENT,
                                open.line,
                                Some(format!("XMLElement name={}", open.name)),
                            );
                            return;
                        }
                        Some((open.name, open.start))
                    }
                    ClosingType::Closed => Some((tag.name, start)),
                    // The document's end just after the tag: no end tag.
                    ClosingType::Open if p >= self.s.len() => {
                        self.set_error(
                            MISMATCHED_ELEMENT,
                            line,
                            Some(format!("XMLElement name={}", tag.name)),
                        );
                        return;
                    }
                    ClosingType::Open => {
                        levels.push(Level {
                            open: Some(Open {
                                name: tag.name,
                                name_at: tag.name_at,
                                line,
                                start,
                            }),
                            only_declarations: true,
                        });
                        // `DepthTracker`, at the start of the children's parse.
                        self.depth += 1;
                        if self.depth == MAX_DEPTH {
                            let line = self.line;
                            self.set_error_at(
                                DEPTH_EXCEEDED,
                                line,
                                Some("Element nesting is too deep.".into()),
                                p,
                            );
                            return;
                        }
                        None
                    }
                };
                if let Some((name, start)) = complete
                    && let Some(parent) = levels.last_mut()
                {
                    if parent.open.is_none() && self.root.is_none() {
                        self.root = Some(Root {
                            name,
                            start,
                            end: p,
                        });
                    }
                    parent.only_declarations = false;
                }
                continue;
            }
            let after = match kind {
                Kind::Declaration => self.parse_text(from, b"?>").ok_or(PARSING_DECLARATION),
                Kind::Comment => self.parse_text(from, b"-->").ok_or(PARSING_COMMENT),
                Kind::CData => self.parse_text(from, b"]]>").ok_or(PARSING_CDATA),
                Kind::Unknown => self.parse_text(from, b">").ok_or(PARSING_UNKNOWN),
                // An element was read above.
                Kind::Text | Kind::Element => self.parse_text_node(from, line),
            };
            let q = match after {
                Ok(q) => q,
                Err(id) => {
                    // The node's own error (a comment's, a declaration's, …,
                    // a text's at the document's end) stands; a text that
                    // ends at the last byte, `<`, is `XML_ERROR_PARSING`.
                    if self.error.is_none() {
                        self.set_error(id, line, None);
                    }
                    return;
                }
            };
            if kind == Kind::Declaration && !(document && only_declarations) {
                let value = normalize_line_ends(&self.s[from..q - 2]);
                self.set_error(
                    PARSING_DECLARATION,
                    line,
                    Some(format!("XMLDeclaration value={value}")),
                );
                return;
            }
            // Inside an element, a node that is not one is blanked; at the
            // document's level every byte but the root's is.
            if !document {
                self.edits.push(Edit::Blank(start, q));
            }
            if let Some(level) = levels.last_mut() {
                level.only_declarations &= kind == Kind::Declaration;
            }
            p = q;
        }
    }

    /// `XMLText::ParseDeep` (`tinyxml2.cpp:1233-1257`): text ends before a
    /// `<`; the document's end refuses it.
    fn parse_text_node(&mut self, from: usize, line: usize) -> Result<usize, u8> {
        match self.parse_text(from, b"<") {
            Some(q) if q < self.s.len() => Ok(q - 1),
            Some(_) => Err(PARSING),
            None => {
                self.set_error(PARSING_TEXT, line, None);
                Err(PARSING_TEXT)
            }
        }
    }

    /// `XMLElement::ParseDeep`'s tag (`tinyxml2.cpp:2075-2091`) from just after
    /// the `<`: its name, attributes and how it closed, and the position after
    /// it; `None` when it does not parse (the error set, or a name that does
    /// not start, for the caller to name).
    fn parse_tag(&mut self, from: usize, line: usize) -> Option<Tag> {
        let mut p = self.skip_tag_whitespace(from);
        let mut closing = ClosingType::Open;
        let slash = p;
        if self.at(p) == b'/' {
            closing = ClosingType::Closing;
            p += 1;
        }
        let name_end = self.parse_name(p)?;
        let name = String::from_utf8_lossy(&self.s[p..name_end]).into_owned();
        let was_closing = closing == ClosingType::Closing;
        let q = self.parse_attributes(name_end, &mut closing, &name, line)?;
        // The tag as quick-xml is to read it: `<name` or `</name`, then the
        // whitespace that stood before.
        if was_closing && closing == ClosingType::Closed {
            self.edits.push(Edit::Space(slash));
        }
        let mid = if closing == ClosingType::Closing {
            slash
        } else {
            p
        };
        if from < mid {
            self.edits.push(Edit::Rotate {
                from,
                mid,
                to: name_end,
            });
        }
        if closing == ClosingType::Closing {
            self.edits.push(Edit::Blank(name_end, q - 1));
        }
        #[cfg(test)]
        if self.in_root && closing != ClosingType::Closing {
            let text =
                |from: usize, to: usize| String::from_utf8_lossy(&self.s[from..to]).into_owned();
            let attributes = self
                .attributes
                .iter()
                .map(|&(a, b, c, d)| (text(a, b), text(c, d)))
                .collect();
            self.seen.push(Seen::Start(
                name.clone(),
                attributes,
                closing == ClosingType::Closed,
            ));
        }
        Some(Tag {
            name,
            name_at: p..name_end,
            closing,
            end: q,
        })
    }

    /// `XMLElement::ParseAttributes` (`tinyxml2.cpp:1959-2016`) from the name's
    /// end: the position after the tag, `closing` made `Closed` by a `/>`;
    /// `None` with the error set.
    fn parse_attributes(
        &mut self,
        mut p: usize,
        closing: &mut ClosingType,
        name: &str,
        line: usize,
    ) -> Option<usize> {
        // Each attribute's name.
        let mut names: Vec<(usize, usize)> = Vec::new();
        #[cfg(test)]
        self.attributes.clear();
        loop {
            p = self.skip_tag_whitespace(p);
            if p >= self.s.len() {
                self.set_error(
                    PARSING_ELEMENT,
                    line,
                    Some(format!("XMLElement name={name}")),
                );
                return None;
            }
            let c = self.s[p];
            if is_name_start(c) {
                let attribute_line = self.line;
                match self.parse_attribute(p) {
                    Some((name_end, q))
                        if !names
                            .iter()
                            .any(|&(s, e)| self.s[s..e] == self.s[p..name_end]) =>
                    {
                        names.push((p, name_end));
                        #[cfg(test)]
                        {
                            let value = self.s[..q - 1]
                                .iter()
                                .rposition(|&b| b == self.s[q - 1])
                                .map_or(q - 1, |open| open + 1);
                            self.attributes.push((p, name_end, value, q - 1));
                        }
                        p = q;
                    }
                    _ => {
                        self.set_error(
                            PARSING_ATTRIBUTE,
                            attribute_line,
                            Some(format!("XMLElement name={name}")),
                        );
                        return None;
                    }
                }
            } else if c == b'>' {
                return Some(p + 1);
            } else if c == b'/' && self.at(p + 1) == b'>' {
                *closing = ClosingType::Closed;
                return Some(p + 2);
            } else {
                self.set_error(PARSING_ELEMENT, line, None);
                return None;
            }
        }
    }

    /// `XMLAttribute::ParseDeep` (`tinyxml2.cpp:1442-1465`): the name's end
    /// and the position after the closing quote, or `None`.
    fn parse_attribute(&mut self, p: usize) -> Option<(usize, usize)> {
        let name_end = self.parse_name(p)?;
        if name_end >= self.s.len() {
            return None;
        }
        let q = self.skip_tag_whitespace(name_end);
        if self.at(q) != b'=' {
            return None;
        }
        let r = self.skip_tag_whitespace(q + 1);
        let quote = self.at(r);
        if quote != b'"' && quote != b'\'' {
            return None;
        }
        let end = self.parse_text(r + 1, &[quote])?;
        Some((name_end, end))
    }
}

/// A declaration's value as tinyxml2 gives it (`NEEDS_NEWLINE_NORMALIZATION`):
/// each `\r\n`, `\n\r` and lone `\r` a `\n`.
fn normalize_line_ends(raw: &[u8]) -> String {
    let text = String::from_utf8_lossy(raw);
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '\r' => {
                out.push('\n');
                if chars.peek() == Some(&'\n') {
                    chars.next();
                }
            }
            '\n' => {
                out.push('\n');
                if chars.peek() == Some(&'\r') {
                    chars.next();
                }
            }
            c => out.push(c),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

    use super::{Seen, read_parsed};
    use quick_xml::Reader;
    use quick_xml::events::{BytesStart, Event};

    /// The attributes quick-xml reads in `start`, names and values as written.
    fn attributes(start: &BytesStart) -> Option<Vec<(String, String)>> {
        start
            .attributes()
            .map(|a| {
                a.ok().map(|a| {
                    (
                        String::from_utf8_lossy(a.key.as_ref()).into_owned(),
                        String::from_utf8_lossy(&a.value).into_owned(),
                    )
                })
            })
            .collect()
    }

    /// What quick-xml reads from `text`, or `None` when it refuses it.
    fn quick_xml_reads(text: &str) -> Option<Vec<Seen>> {
        let mut reader = Reader::from_str(text);
        let mut seen = Vec::new();
        loop {
            match reader.read_event().ok()? {
                Event::Start(e) => {
                    let name = String::from_utf8_lossy(e.name().as_ref()).into_owned();
                    seen.push(Seen::Start(name, attributes(&e)?, false));
                }
                Event::Empty(e) => {
                    let name = String::from_utf8_lossy(e.name().as_ref()).into_owned();
                    seen.push(Seen::Start(name, attributes(&e)?, true));
                }
                Event::End(e) => {
                    seen.push(Seen::End(
                        String::from_utf8_lossy(e.name().as_ref()).into_owned(),
                    ));
                }
                Event::Eof => return Some(seen),
                _ => {}
            }
        }
    }

    /// A document with one change at a place: one of the bytes or nodes
    /// below, inserted, put in place of a byte, or a byte deleted (`pick`
    /// chooses each).
    fn changed(doc: &str, pick: u64) -> String {
        const PIECES: [&str; 28] = [
            "<",
            ">",
            "/",
            "?",
            "!",
            "=",
            "\"",
            "'",
            "&",
            ";",
            "-",
            "\u{b}",
            "\u{c}",
            "\r",
            "\n",
            " ",
            "a",
            "1",
            "<?pi x?>",
            "<!x>",
            "</x>",
            "<!-- c -->",
            "<![CDATA[x]]>",
            "< x/>",
            "</x a='1'/>",
            "<x/>",
            " b='2'",
            "\u{b}b='2'",
        ];
        let mut at = usize::try_from(pick % (doc.len() as u64 + 1)).unwrap();
        while !doc.is_char_boundary(at) {
            at -= 1;
        }
        let piece = PIECES[usize::try_from((pick >> 20) % PIECES.len() as u64).unwrap()];
        let next = doc[at..].chars().next().map_or(0, char::len_utf8);
        match (pick >> 40) % 3 {
            0 => format!("{}{piece}{}", &doc[..at], &doc[at..]),
            1 => format!("{}{piece}{}", &doc[..at], &doc[at + next..]),
            _ => format!("{}{}", &doc[..at], &doc[at + next..]),
        }
    }

    /// For each document the reader accepts, quick-xml reads from its text
    /// the elements and attributes the reader read, in order: the census's
    /// documents, and each with four changes made by a fixed sequence. It
    /// holds the blanking to the reader's own reading; the reader against
    /// tinyxml2 is measured outside the suite (the PR's fuzz on MuJoCo 3.5.0,
    /// its review's tinyxml2 compiled alone: round 1 RA-8).
    #[test]
    fn quick_xml_reads_what_the_reader_read() {
        let dir =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../tests/assets/census/docs");
        let mut paths: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.extension().is_some_and(|x| x == "xml"))
            .collect();
        paths.sort();
        assert!(paths.len() > 4000, "{}", paths.len());
        let mut state: u64 = 0x2026_1203;
        let (mut accepted, mut refused) = (0, 0);
        let mut differ = Vec::new();
        for path in &paths {
            let Ok(doc) = std::fs::read_to_string(path) else {
                continue;
            };
            let mut docs = vec![doc.clone()];
            for _ in 0..4 {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                docs.push(changed(&doc, state));
            }
            for (k, xml) in docs.iter().enumerate() {
                match read_parsed(xml) {
                    Err(_) => refused += 1,
                    Ok((read, parser)) => {
                        accepted += 1;
                        if quick_xml_reads(read.text()).as_ref() != Some(&parser.seen) {
                            differ.push(format!("{} #{k}", path.display()));
                        }
                    }
                }
            }
        }
        assert!(
            differ.is_empty(),
            "{} differ: {:?}",
            differ.len(),
            &differ[..differ.len().min(5)]
        );
        assert!(
            accepted > 10_000 && refused > 1_000,
            "accepted {accepted}, refused {refused}"
        );
    }
}
