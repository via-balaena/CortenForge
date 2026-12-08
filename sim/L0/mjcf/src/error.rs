//! Error types for MJCF parsing and loading.

use std::fmt;
use std::path::PathBuf;

use thiserror::Error;

/// Errors from reading MJCF and building a [`sim_core::Model`] from it.
///
/// Each message ends with where the problem was found, when that is known
/// ([`Location`]). The enum and each of its variants are `#[non_exhaustive]`:
/// match a variant with `{ .. }`.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum MjcfError {
    // ── reading input ──
    /// A file the MJB reader or writer could not open (a model's file and an
    /// included file are opened as MuJoCo 3.5.0 opens them, refused in its
    /// words: [`MjcfError::Document`], [`MjcfError::Include`]).
    #[error("cannot read '{}': {source}", path.display())]
    #[non_exhaustive]
    Io {
        /// The file, as the caller or the document named it.
        path: PathBuf,
        /// What the operating system reported.
        source: std::io::Error,
    },

    /// A document MuJoCo 3.5.0's XML reader (tinyxml2) refuses, in MuJoCo's
    /// words: tinyxml2's error, the line it names, and its detail
    /// ([`crate::xml`]).
    #[error("{error}")]
    #[non_exhaustive]
    XmlParse {
        /// tinyxml2's error.
        error: crate::xml::XmlError,
    },

    /// A document MuJoCo 3.5.0's XML reader accepts whose tag — an element's
    /// name, an attribute's name or value — holds a byte that is not UTF-8
    /// ([`crate::xml::read_bytes`]; registry D-XML-NOT-UTF8): the first such
    /// byte, at its line and the path of elements open there, each byte that
    /// is not UTF-8 in a name shown as `?`, one that begins an element's name
    /// as `_`. An included file's is refused as [`MjcfError::Include`], at
    /// its `<include>`, with these words.
    #[error("a tag holds byte 0x{byte:02X}, which is not UTF-8{at}")]
    #[non_exhaustive]
    NotUtf8 {
        /// The byte.
        byte: u8,
        /// Where it is.
        at: Location,
    },

    /// A document MuJoCo 3.5.0's loader does not read as MJCF, in its words
    /// (`xml.cc`): no root element ("XML root element not found"), a root
    /// that is not `<mujoco>` ("Unrecognized XML model type: 'foo'", without
    /// the `XML Error: ` prefix MuJoCo's `mjXError` adds, cut at 499 bytes as
    /// it cuts it), a model path naming nothing ("ParseXML: Error opening file
    /// '…'"), an empty file ("ParseXML: empty file '…'"); and a root
    /// `mujoco` in another case, which MuJoCo's schema
    /// refuses, in this crate's words for the schema's fault (`unrecognized
    /// element <MUJOCO>`).
    #[error("{message}{at}")]
    #[non_exhaustive]
    Document {
        /// MuJoCo's words.
        message: String,
        /// Where it was found.
        at: Location,
    },

    /// quick-xml could not read what MuJoCo 3.5.0's XML reader accepted
    /// ([`crate::xml::XmlRead::text`]): a fault of this crate's reading.
    #[error("XML syntax error: {message}{at}")]
    #[non_exhaustive]
    Xml {
        /// What quick-xml reported.
        message: String,
        /// Where it was found.
        at: Location,
    },

    /// An `<include>` could not be expanded.
    #[error("include error: {message}{at}")]
    #[non_exhaustive]
    Include {
        /// What went wrong.
        message: String,
        /// Where it was found.
        at: Location,
    },

    /// Nested deeper than the loader takes. A document spliced from its
    /// `<include>`s: MuJoCo's XML reader's limit for one file, with the root at
    /// depth 1 an element that is not self-closing at 498 (registry
    /// D-INCLUDE-DEPTH; a document itself MuJoCo's reader refuses,
    /// [`MjcfError::XmlParse`]). A tree of bodies and frames built in code, by
    /// a composite or decoded from a `.mjb`: 4096.
    #[error("nested deeper than {limit}{at}")]
    #[non_exhaustive]
    TooDeep {
        /// The deepest nesting taken.
        limit: usize,
        /// Where the limit was passed.
        at: Location,
    },

    // ── elements and attributes ──
    /// A required attribute is missing.
    #[error("required attribute missing: '{attribute}' on <{element}>{at}")]
    #[non_exhaustive]
    MissingAttribute {
        /// The element's tag.
        element: String,
        /// The missing attribute.
        attribute: String,
        /// Where the element is.
        at: Location,
    },

    /// An element MuJoCo 3.5.0's schema does not take inside its parent
    /// ("Schema violation: unrecognized element").
    #[error("unrecognized element <{element}> in <{parent}>{at}")]
    #[non_exhaustive]
    UnknownElement {
        /// The element's tag.
        element: String,
        /// Its parent's tag.
        parent: String,
        /// Where it is.
        at: Location,
    },

    /// An element MuJoCo 3.5.0's schema takes at most once inside its parent,
    /// written again ("Schema violation: unique element … found 2 times").
    #[error("element <{element}> written more than once in <{parent}>{at}")]
    #[non_exhaustive]
    RepeatedElement {
        /// The element's tag.
        element: String,
        /// Its parent's tag.
        parent: String,
        /// Where the second one is.
        at: Location,
    },

    /// An attribute MuJoCo 3.5.0's schema does not take on its element
    /// ("Schema violation: unrecognized attribute").
    #[error("unrecognized attribute '{attribute}' on <{element}>{at}")]
    #[non_exhaustive]
    UnknownAttribute {
        /// The element's tag.
        element: String,
        /// The attribute.
        attribute: String,
        /// Where the element is.
        at: Location,
    },

    /// Attributes that exclude each other were set together.
    #[error("<{element}> may set only one of: {}{at}", attributes.join(", "))]
    #[non_exhaustive]
    ConflictingAttributes {
        /// The element's tag.
        element: String,
        /// The attributes, of which at most one may be set.
        attributes: Vec<String>,
        /// Where the element is.
        at: Location,
    },

    // ── attribute values ──
    /// A value that should be a number is not one.
    #[error("bad number \"{value}\" in attribute '{attribute}' on <{element}>{at}")]
    #[non_exhaustive]
    BadNumber {
        /// The element's tag.
        element: String,
        /// The attribute.
        attribute: String,
        /// The text that does not parse.
        value: String,
        /// Where it was found.
        at: Location,
    },

    /// A number out of its type's range, which MuJoCo 3.5.0 refuses as
    /// "number is too large" (`ERANGE`): a literal past a double's range, or
    /// one whose digits are not all zero that reads as zero or a subnormal; for
    /// an attribute MuJoCo reads as a `float`, the same against a float's
    /// range; an integer outside `i32` in a list of integers.
    #[error("number \"{value}\" is out of range in attribute '{attribute}' on <{element}>{at}")]
    #[non_exhaustive]
    OutOfRange {
        /// The element's tag.
        element: String,
        /// The attribute.
        attribute: String,
        /// The text of the number.
        value: String,
        /// Where it was found.
        at: Location,
    },

    /// An attribute has the wrong number of values.
    #[error(
        "expected {expected} values, found {found} in attribute '{attribute}' on <{element}>{at}"
    )]
    #[non_exhaustive]
    WrongValueCount {
        /// The element's tag.
        element: String,
        /// The attribute.
        attribute: String,
        /// How many values the attribute takes.
        expected: ValueCount,
        /// How many it has.
        found: usize,
        /// Where it was found.
        at: Location,
    },

    /// A keyword attribute has a value that is not one of its keywords.
    #[error("invalid keyword \"{value}\" in attribute '{attribute}' on <{element}>{at}")]
    #[non_exhaustive]
    InvalidKeyword {
        /// The element's tag.
        element: String,
        /// The attribute.
        attribute: String,
        /// The value given.
        value: String,
        /// Where the element is.
        at: Location,
    },

    /// A number is NaN or infinite.
    #[error("{attribute} on <{element}> is not finite ({value}){at}")]
    #[non_exhaustive]
    NonFinite {
        /// The element's tag.
        element: String,
        /// The attribute or field.
        attribute: String,
        /// The value given.
        value: f64,
        /// Where the element is.
        at: Location,
    },

    /// A value breaks one of the rules for its attribute: MuJoCo's, or a
    /// stricter one of this crate's.
    #[error("invalid {attribute} on <{element}>: {reason}{at}")]
    #[non_exhaustive]
    InvalidValue {
        /// The element's tag.
        element: String,
        /// The attribute or field.
        attribute: String,
        /// The rule it breaks.
        reason: String,
        /// Where the element is.
        at: Location,
    },

    // ── names, references, default classes ──
    /// Two elements of one kind share a name.
    #[error("repeated name '{name}' in {kind}{at}")]
    #[non_exhaustive]
    DuplicateName {
        /// The kind of element.
        kind: ElementKind,
        /// The repeated name.
        name: String,
        /// Where the second one is.
        at: Location,
    },

    /// A name refers to an element that does not exist.
    #[error("unknown {kind} '{name}'{at}")]
    #[non_exhaustive]
    UndefinedReference {
        /// The kind of element the name should refer to.
        kind: ElementKind,
        /// The name.
        name: String,
        /// Where the reference is.
        at: Location,
    },

    /// A `class` or `childclass` names no default class.
    #[error("unknown default class name '{name}'{at}")]
    #[non_exhaustive]
    UnknownClass {
        /// The class name.
        name: String,
        /// Where the reference is.
        at: Location,
    },

    /// A nested `<default>` without a class name.
    #[error("empty class name: a nested <default> needs class=\"…\"{at}")]
    #[non_exhaustive]
    EmptyClassName {
        /// The class it is nested in.
        at: Location,
    },

    /// A top-level `<default>` with a class name other than `main`, the one
    /// main class's.
    #[error("top-level default class 'main' cannot be renamed (class=\"{name}\"){at}")]
    #[non_exhaustive]
    RenamedRootClass {
        /// The name it was given.
        name: String,
        /// Where it is: none is set, the name saying which block.
        at: Location,
    },

    // ── model-level compiler rules, assets ──
    /// The model breaks one of MuJoCo's compiler rules that is not about one
    /// attribute's value.
    #[error("{reason}{at}")]
    #[non_exhaustive]
    InvalidModel {
        /// The rule it breaks.
        reason: String,
        /// Where it was found.
        at: Location,
    },

    /// An actuator's length range, as MuJoCo's compiler computes it, refuses
    /// the model: its words (`mj_setLengthRange`'s), or a step of the run
    /// this crate refuses.
    #[error("{source}{at}")]
    #[non_exhaustive]
    LengthRange {
        /// The actuator's refusal.
        source: sim_core::LengthRangeError,
        /// Where it was found.
        at: Location,
    },

    /// A mesh, height field or asset file could not be loaded or is not valid.
    #[error("{kind} '{name}': {reason}{at}")]
    #[non_exhaustive]
    Asset {
        /// The kind of asset.
        kind: ElementKind,
        /// The asset's name.
        name: String,
        /// What is wrong with it.
        reason: String,
        /// Where it was found.
        at: Location,
    },

    // ── stated limitation ──
    /// Valid MuJoCo 3.5.0 that this crate does not implement.
    #[error("not supported by sim-mjcf (valid in MuJoCo 3.5.0): {feature}{at}")]
    #[non_exhaustive]
    Unsupported {
        /// What is not supported.
        feature: String,
        /// Where it was found.
        at: Location,
    },

    // ── .mjb ──
    /// The bytes do not start with the MJB magic number.
    #[cfg(feature = "mjb")]
    #[error("not an MJB file: magic bytes {found:?}, expected \"MJB1\"")]
    #[non_exhaustive]
    MjbMagic {
        /// The first four bytes.
        found: [u8; 4],
    },

    /// The MJB file's version is not this crate's.
    #[cfg(feature = "mjb")]
    #[error("unsupported MJB version {found} (supported: {supported})")]
    #[non_exhaustive]
    MjbVersion {
        /// The file's version.
        found: u32,
        /// The version this crate reads and writes.
        supported: u32,
    },

    /// An MJB file could not be written.
    #[cfg(feature = "mjb")]
    #[error("MJB encode error: {message}")]
    #[non_exhaustive]
    MjbEncode {
        /// What the encoder reported.
        message: String,
    },

    /// An MJB file could not be read.
    #[cfg(feature = "mjb")]
    #[error("MJB decode error: {message}")]
    #[non_exhaustive]
    MjbDecode {
        /// What the decoder reported.
        message: String,
    },

    /// An MJB file's decoded model claims more bytes than the readers take
    /// ([`crate::MJB_DECODE_LIMIT`]), or would once written: each value at its
    /// size in memory, a string at its length. bincode's limit error names no
    /// size, so this names the limit only.
    #[cfg(feature = "mjb")]
    #[error("MJB data claims more than {limit} bytes")]
    #[non_exhaustive]
    MjbTooLarge {
        /// The most bytes the readers take.
        limit: usize,
    },
}

/// Which kind of element an error is about.
///
/// Displays as its MJCF tag, or for a kind written with several tags (an
/// equality, a tendon, an actuator, a sensor) as the tag of the section that
/// holds them; a flex, `<flex>` or `<flexcomp>`, as `flex`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ElementKind {
    /// `<body>`.
    Body,
    /// `<frame>`.
    Frame,
    /// `<joint>`.
    Joint,
    /// `<geom>`.
    Geom,
    /// `<site>`.
    Site,
    /// `<camera>`.
    Camera,
    /// `<light>`.
    Light,
    /// `<mesh>`.
    Mesh,
    /// `<hfield>`.
    Hfield,
    /// `<texture>`.
    Texture,
    /// `<material>`.
    Material,
    /// `<flex>` or `<flexcomp>`.
    Flex,
    /// `<skin>`.
    Skin,
    /// `<pair>`.
    Pair,
    /// `<exclude>`.
    Exclude,
    /// An `<equality>` constraint.
    Equality,
    /// A `<tendon>`.
    Tendon,
    /// An `<actuator>`.
    Actuator,
    /// A `<sensor>`.
    Sensor,
    /// A `<custom><numeric>`.
    Numeric,
    /// A `<custom><text>`.
    Text,
    /// A `<custom><tuple>`.
    Tuple,
    /// `<key>`.
    Keyframe,
    /// A `<default>` class.
    DefaultClass,
    /// An `<extension>` plugin's `<instance>`.
    Plugin,
    /// A body's `<inertial>`.
    Inertial,
    /// A `<composite>`.
    Composite,
}

impl fmt::Display for ElementKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Body => "body",
            Self::Frame => "frame",
            Self::Joint => "joint",
            Self::Geom => "geom",
            Self::Site => "site",
            Self::Camera => "camera",
            Self::Light => "light",
            Self::Mesh => "mesh",
            Self::Hfield => "hfield",
            Self::Texture => "texture",
            Self::Material => "material",
            Self::Flex => "flex",
            Self::Skin => "skin",
            Self::Pair => "pair",
            Self::Exclude => "exclude",
            Self::Equality => "equality",
            Self::Tendon => "tendon",
            Self::Actuator => "actuator",
            Self::Sensor => "sensor",
            Self::Numeric => "numeric",
            Self::Text => "text",
            Self::Tuple => "tuple",
            Self::Keyframe => "key",
            Self::DefaultClass => "default",
            Self::Plugin => "plugin",
            Self::Inertial => "inertial",
            Self::Composite => "composite",
        })
    }
}

/// How many values an attribute takes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ValueCount {
    /// Exactly this many.
    Exactly(usize),
    /// One up to this many: MuJoCo's `exact = false` attributes
    /// ([`crate::Prefix`]).
    AtMost(usize),
}

impl fmt::Display for ValueCount {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Exactly(n) => write!(f, "exactly {n}"),
            Self::AtMost(n) => write!(f, "at most {n}"),
        }
    }
}

/// Where an error was found: empty, or a line and element path for an error
/// found while parsing, or the element for an error found while building.
///
/// Display-only. A line counts lines of the text that was parsed: for
/// [`crate::load_model_from_file`] that is the text after `<include>`s are
/// expanded, not the included file, but the location of an `<include>` the
/// main document writes, a line of the main document. A document MuJoCo's XML reader refuses
/// ([`MjcfError::XmlParse`]) carries tinyxml2's line in MuJoCo's words and no
/// location; an included file it refuses ([`MjcfError::Include`]) carries the
/// included file's line in MuJoCo's words and, where the main document writes
/// the `<include>`, its location; any other parse error names the element the
/// reader last began, which is the one at fault
/// unless the error was raised after the reader went past it. An element is
/// named by its name, or, without one, by its index among its kind from 0
/// where the pass knows it (`actuator #1`), else by its kind alone. A body's
/// index counts the world as #0. A body's and a geom's are their ids as each
/// body is built, before `fusestatic` fuses any or `discardvisual` deletes
/// any, as MuJoCo checks each body and its geoms before both.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Location(Option<Box<Place>>);

#[derive(Debug, Clone, PartialEq, Eq)]
enum Place {
    Parsed {
        line: usize,
        path: String,
    },
    Element {
        kind: ElementKind,
        ident: Ident,
        within: Option<(ElementKind, Ident)>,
    },
    /// A byte position of the document, just past an element's start tag,
    /// which the parser's caller turns into the element's line and path.
    Position(u64),
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Ident {
    Name(String),
    Index(usize),
    None,
}

impl Location {
    /// No location.
    pub(crate) fn unknown() -> Self {
        Self(None)
    }

    /// A line of parsed text and the path of elements to it (`worldbody >
    /// body 'a' > geom`); an empty path shows the line alone.
    pub(crate) fn parsed(line: usize, path: String) -> Self {
        Self(Some(Box::new(Place::Parsed { line, path })))
    }

    /// An element by its name, or by kind alone when the name is empty.
    pub(crate) fn named(kind: ElementKind, name: &str) -> Self {
        let ident = if name.is_empty() {
            Ident::None
        } else {
            Ident::Name(name.to_owned())
        };
        Self::element(kind, ident)
    }

    /// An element by its name, or by its index among its kind when it has
    /// none (`actuator #3`).
    pub(crate) fn nth(kind: ElementKind, name: Option<&str>, index: usize) -> Self {
        let ident = match name {
            Some(n) if !n.is_empty() => Ident::Name(n.to_owned()),
            _ => Ident::Index(index),
        };
        Self::element(kind, ident)
    }

    fn element(kind: ElementKind, ident: Ident) -> Self {
        Self(Some(Box::new(Place::Element {
            kind,
            ident,
            within: None,
        })))
    }

    /// The body the element belongs to.
    pub(crate) fn in_body(self, body: &str) -> Self {
        if body.is_empty() {
            return self;
        }
        self.within(ElementKind::Body, Ident::Name(body.to_owned()))
    }

    /// The element of `kind` this one belongs to, by its name, or by its
    /// index among its kind where it has none.
    pub(crate) fn within_nth(self, kind: ElementKind, name: Option<&str>, index: usize) -> Self {
        let ident = match name {
            Some(n) if !n.is_empty() => Ident::Name(n.to_owned()),
            _ => Ident::Index(index),
        };
        self.within(kind, ident)
    }

    fn within(mut self, kind: ElementKind, ident: Ident) -> Self {
        if let Some(place) = self.0.as_deref_mut()
            && let Place::Element { within, .. } = place
        {
            *within = Some((kind, ident));
        }
        self
    }

    /// The element whose start tag ends just before byte `position` of the
    /// document: an element the parser read after reading past it, located
    /// at it by the parser's caller ([`MjcfError::at_reader_position`]).
    pub(crate) fn position(position: u64) -> Self {
        Self(Some(Box::new(Place::Position(position))))
    }

    /// The element whose start tag ends just before byte `offset` of a
    /// document MuJoCo 3.5.0's XML reader read ([`crate::xml::XmlRead::text`]),
    /// shown as that byte until [`Location::in_text`] places it: for a reader
    /// of such a document outside this crate, as sim-urdf's.
    #[must_use]
    pub fn at_byte(offset: usize) -> Self {
        Self::position(u64::try_from(offset).unwrap_or(u64::MAX))
    }

    /// This location placed in `text`, the document it is a byte of
    /// ([`Location::at_byte`]): the line of that element's start tag and the
    /// path of elements to it, as this crate names a parsed element. Any other
    /// location is kept.
    #[must_use]
    pub fn in_text(self, text: &str) -> Self {
        match self.0.as_deref() {
            Some(Place::Position(position)) => crate::parser::locate_element(
                text,
                usize::try_from(*position).unwrap_or(text.len()),
            ),
            _ => self,
        }
    }

    fn is_unknown(&self) -> bool {
        self.0.is_none()
    }
}

impl fmt::Display for Location {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.0.as_deref() {
            None => Ok(()),
            Some(Place::Parsed { line, path }) if path.is_empty() => write!(f, " (line {line})"),
            Some(Place::Parsed { line, path }) => write!(f, " (line {line}: {path})"),
            Some(Place::Position(position)) => write!(f, " (byte {position})"),
            Some(Place::Element {
                kind,
                ident,
                within,
            }) => {
                f.write_str(" (")?;
                write_element(f, *kind, ident)?;
                if let Some((outer, outer_ident)) = within {
                    f.write_str(" in ")?;
                    write_element(f, *outer, outer_ident)?;
                }
                f.write_str(")")
            }
        }
    }
}

/// `kind 'name'`, `kind #index`, or `kind` alone.
fn write_element(f: &mut fmt::Formatter<'_>, kind: ElementKind, ident: &Ident) -> fmt::Result {
    match ident {
        Ident::Name(n) => write!(f, "{kind} '{n}'"),
        Ident::Index(i) => write!(f, "{kind} #{i}"),
        Ident::None => write!(f, "{kind}"),
    }
}

// Constructors, each with an unknown location; `at` sets one.
impl MjcfError {
    /// An [`MjcfError::Io`].
    #[cfg(feature = "mjb")]
    pub(crate) fn io(path: impl Into<PathBuf>, source: std::io::Error) -> Self {
        Self::Io {
            path: path.into(),
            source,
        }
    }

    /// An [`MjcfError::Document`].
    pub(crate) fn document(message: impl Into<String>) -> Self {
        Self::Document {
            message: message.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::Xml`].
    pub(crate) fn xml(message: impl fmt::Display) -> Self {
        Self::Xml {
            message: message.to_string(),
            at: Location::unknown(),
        }
    }

    /// The input ended inside `<tag>`.
    pub(crate) fn eof_in(tag: impl fmt::Display) -> Self {
        Self::xml(format!("unexpected EOF in {tag}"))
    }

    /// An [`MjcfError::Include`].
    pub(crate) fn include(message: impl Into<String>) -> Self {
        Self::Include {
            message: message.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::TooDeep`].
    pub(crate) fn too_deep(limit: usize) -> Self {
        Self::TooDeep {
            limit,
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::MissingAttribute`].
    pub(crate) fn missing_attribute(
        element: impl Into<String>,
        attribute: impl Into<String>,
    ) -> Self {
        Self::MissingAttribute {
            element: element.into(),
            attribute: attribute.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::UnknownElement`].
    pub(crate) fn unknown_element(element: impl Into<String>, parent: impl Into<String>) -> Self {
        Self::UnknownElement {
            element: element.into(),
            parent: parent.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::UnknownAttribute`].
    pub(crate) fn unknown_attribute(
        element: impl Into<String>,
        attribute: impl Into<String>,
    ) -> Self {
        Self::UnknownAttribute {
            element: element.into(),
            attribute: attribute.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::ConflictingAttributes`].
    pub(crate) fn conflicting(element: impl Into<String>, attributes: &[&str]) -> Self {
        Self::ConflictingAttributes {
            element: element.into(),
            attributes: attributes.iter().map(|a| (*a).to_owned()).collect(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::BadNumber`] in a known attribute.
    pub(crate) fn bad_number_in(
        element: impl Into<String>,
        attribute: impl Into<String>,
        value: impl Into<String>,
    ) -> Self {
        Self::BadNumber {
            element: element.into(),
            attribute: attribute.into(),
            value: value.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::OutOfRange`].
    pub(crate) fn out_of_range_in(
        element: impl Into<String>,
        attribute: impl Into<String>,
        value: impl Into<String>,
    ) -> Self {
        Self::OutOfRange {
            element: element.into(),
            attribute: attribute.into(),
            value: value.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::WrongValueCount`] in a known attribute.
    pub(crate) fn wrong_count_in(
        element: impl Into<String>,
        attribute: impl Into<String>,
        expected: ValueCount,
        found: usize,
    ) -> Self {
        Self::WrongValueCount {
            element: element.into(),
            attribute: attribute.into(),
            expected,
            found,
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::InvalidKeyword`].
    pub(crate) fn invalid_keyword(
        element: impl Into<String>,
        attribute: impl Into<String>,
        value: impl Into<String>,
    ) -> Self {
        Self::InvalidKeyword {
            element: element.into(),
            attribute: attribute.into(),
            value: value.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::NonFinite`].
    pub(crate) fn non_finite(
        element: impl Into<String>,
        attribute: impl Into<String>,
        value: f64,
    ) -> Self {
        Self::NonFinite {
            element: element.into(),
            attribute: attribute.into(),
            value,
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::InvalidValue`].
    pub(crate) fn invalid_value(
        element: impl Into<String>,
        attribute: impl Into<String>,
        reason: impl Into<String>,
    ) -> Self {
        Self::InvalidValue {
            element: element.into(),
            attribute: attribute.into(),
            reason: reason.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::DuplicateName`].
    pub(crate) fn duplicate_name(kind: ElementKind, name: impl Into<String>) -> Self {
        Self::DuplicateName {
            kind,
            name: name.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::UndefinedReference`].
    pub(crate) fn undefined(kind: ElementKind, name: impl Into<String>) -> Self {
        Self::UndefinedReference {
            kind,
            name: name.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::UnknownClass`].
    pub(crate) fn unknown_class(name: impl Into<String>) -> Self {
        Self::UnknownClass {
            name: name.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::EmptyClassName`].
    pub(crate) fn empty_class_name() -> Self {
        Self::EmptyClassName {
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::RenamedRootClass`].
    pub(crate) fn renamed_root_class(name: impl Into<String>) -> Self {
        Self::RenamedRootClass {
            name: name.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::RepeatedElement`].
    pub(crate) fn repeated_element(element: impl Into<String>, parent: impl Into<String>) -> Self {
        Self::RepeatedElement {
            element: element.into(),
            parent: parent.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::InvalidModel`].
    pub(crate) fn invalid_model(reason: impl Into<String>) -> Self {
        Self::InvalidModel {
            reason: reason.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::LengthRange`].
    pub(crate) fn length_range(source: sim_core::LengthRangeError) -> Self {
        Self::LengthRange {
            source,
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::Asset`].
    pub(crate) fn asset(
        kind: ElementKind,
        name: impl Into<String>,
        reason: impl Into<String>,
    ) -> Self {
        Self::Asset {
            kind,
            name: name.into(),
            reason: reason.into(),
            at: Location::unknown(),
        }
    }

    /// An [`MjcfError::Unsupported`].
    pub(crate) fn unsupported(feature: impl Into<String>) -> Self {
        Self::Unsupported {
            feature: feature.into(),
            at: Location::unknown(),
        }
    }

    /// The error with its location set to `at` (variants without one are
    /// returned as they are).
    pub(crate) fn at(mut self, at: Location) -> Self {
        if let Some(slot) = self.location_mut() {
            *slot = at;
        }
        self
    }

    /// The error with a location that is a byte position of the document
    /// ([`Location::position`]) replaced by the one `locate` makes of it.
    pub(crate) fn at_reader_position(mut self, locate: impl FnOnce(u64) -> Location) -> Self {
        if let Some(slot) = self.location_mut()
            && let Some(Place::Position(position)) = slot.0.as_deref()
        {
            *slot = locate(*position);
        }
        self
    }

    /// The error with its location set to `at` if it has none yet.
    pub(crate) fn with_location_if_unknown(mut self, at: Location) -> Self {
        if let Some(slot) = self.location_mut()
            && slot.is_unknown()
        {
            *slot = at;
        }
        self
    }

    fn location_mut(&mut self) -> Option<&mut Location> {
        match self {
            Self::Xml { at, .. }
            | Self::NotUtf8 { at, .. }
            | Self::Document { at, .. }
            | Self::Include { at, .. }
            | Self::TooDeep { at, .. }
            | Self::MissingAttribute { at, .. }
            | Self::UnknownElement { at, .. }
            | Self::RepeatedElement { at, .. }
            | Self::UnknownAttribute { at, .. }
            | Self::ConflictingAttributes { at, .. }
            | Self::BadNumber { at, .. }
            | Self::OutOfRange { at, .. }
            | Self::WrongValueCount { at, .. }
            | Self::InvalidKeyword { at, .. }
            | Self::NonFinite { at, .. }
            | Self::InvalidValue { at, .. }
            | Self::DuplicateName { at, .. }
            | Self::UndefinedReference { at, .. }
            | Self::UnknownClass { at, .. }
            | Self::EmptyClassName { at }
            | Self::RenamedRootClass { at, .. }
            | Self::InvalidModel { at, .. }
            | Self::LengthRange { at, .. }
            | Self::Asset { at, .. }
            | Self::Unsupported { at, .. } => Some(at),
            Self::Io { .. } | Self::XmlParse { .. } => None,
            #[cfg(feature = "mjb")]
            Self::MjbMagic { .. }
            | Self::MjbVersion { .. }
            | Self::MjbEncode { .. }
            | Self::MjbDecode { .. }
            | Self::MjbTooLarge { .. } => None,
        }
    }
}

impl From<crate::xml::XmlError> for MjcfError {
    fn from(error: crate::xml::XmlError) -> Self {
        Self::XmlParse { error }
    }
}

impl From<crate::xml::ReadError> for MjcfError {
    fn from(error: crate::xml::ReadError) -> Self {
        match error {
            crate::xml::ReadError::Xml(error) => Self::XmlParse { error },
            crate::xml::ReadError::NotUtf8(e) => Self::NotUtf8 {
                byte: e.byte(),
                at: e.location().clone(),
            },
        }
    }
}

/// Result type for MJCF operations.
pub type Result<T> = std::result::Result<T, MjcfError>;

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    #[test]
    fn a_location_names_the_element_its_body_or_its_line() {
        assert_eq!(Location::unknown().to_string(), "");
        assert_eq!(
            Location::named(ElementKind::Geom, "g")
                .in_body("arm")
                .to_string(),
            " (geom 'g' in body 'arm')"
        );
        assert_eq!(
            Location::nth(ElementKind::Actuator, Some(""), 0).to_string(),
            " (actuator #0)"
        );
        assert_eq!(
            Location::named(ElementKind::Site, "").to_string(),
            " (site)"
        );
        assert_eq!(
            Location::parsed(4, "worldbody > body 'a' > geom".into()).to_string(),
            " (line 4: worldbody > body 'a' > geom)"
        );
        assert_eq!(Location::parsed(2, String::new()).to_string(), " (line 2)");
    }

    #[test]
    fn a_location_is_kept_once_set() {
        let first = Location::named(ElementKind::Body, "a");
        let err = MjcfError::duplicate_name(ElementKind::Body, "a")
            .at(first.clone())
            .with_location_if_unknown(Location::parsed(9, String::new()));
        assert!(
            matches!(&err, MjcfError::DuplicateName { at, .. } if at == &first),
            "{err:?}"
        );
        assert_eq!(err.to_string(), "repeated name 'a' in body (body 'a')");
    }

    #[test]
    fn displays_name_what_is_wrong() {
        let cases = [
            (
                MjcfError::missing_attribute("pair", "geom1"),
                "required attribute missing: 'geom1' on <pair>",
            ),
            (
                MjcfError::conflicting("actuator", &["joint", "tendon"]),
                "<actuator> may set only one of: joint, tendon",
            ),
            (
                MjcfError::bad_number_in("geom", "mass", "2kg"),
                "bad number \"2kg\" in attribute 'mass' on <geom>",
            ),
            (
                MjcfError::out_of_range_in("geom", "mass", "1e-999"),
                "number \"1e-999\" is out of range in attribute 'mass' on <geom>",
            ),
            (
                MjcfError::wrong_count_in("geom", "friction", ValueCount::AtMost(3), 4),
                "expected at most 3 values, found 4 in attribute 'friction' on <geom>",
            ),
            (
                MjcfError::invalid_keyword("compiler", "angle", "grad"),
                "invalid keyword \"grad\" in attribute 'angle' on <compiler>",
            ),
            (
                MjcfError::non_finite("key", "time", f64::INFINITY),
                "time on <key> is not finite (inf)",
            ),
            (
                MjcfError::undefined(ElementKind::Joint, "nope"),
                "unknown joint 'nope'",
            ),
            (
                MjcfError::unsupported("hfield files"),
                "not supported by sim-mjcf (valid in MuJoCo 3.5.0): hfield files",
            ),
        ];
        for (err, text) in cases {
            assert_eq!(err.to_string(), text);
        }
    }
}
