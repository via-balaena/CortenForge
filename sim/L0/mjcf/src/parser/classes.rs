//! The classes MuJoCo 3.5.0's reader looks up, read from a document's text,
//! so that a fault this crate's reader meets after MuJoCo's reader has looked
//! up a class no `<default>` makes names that class, as MuJoCo does.
//!
//! MuJoCo's reader reads the root's sections in a fixed order, not the
//! document's (`xml_native_reader.cc:990-1082`): every `<compiler>`, then
//! every `<option>`, `<size>`, `<visual>`, `<statistic>`, `<default>`,
//! `<extension>`, `<custom>`, `<asset>`, `<contact>`, `<deformable>`,
//! `<equality>`, `<tendon>`, `<actuator>`, `<sensor>` and `<keyframe>`, and
//! the `<worldbody>` last. It looks up an element's `class` before anything
//! else of the element (`mjXReader::GetClass`, `:4558-4571`) for each child of
//! an `<asset>`, `<contact>`, `<equality>`, `<tendon>` and `<actuator>`
//! (`:3298`, `:3840`, `:3887`, `:3951`, `:4017`; a `<deformable>`'s too,
//! `:3915`, but its schema gives none a class), and for each child of the
//! world body, a body, a frame or a replicate (`:3518`, before the world
//! body's own checks); then a frame's, a replicate's or a body's `childclass`
//! (`:3631-3634`, `:3679-3682`, `:3732-3735`). A replicate's `count`,
//! `offset`, `euler` and `sep` are read before its `childclass`
//! (`:3665-3668`): a fault in those, MuJoCo's, is not seen here (this crate
//! refuses `<replicate>`, registry D-REPLICATE). The classes it knows are
//! those every `<default>` makes, read first: `main` and each nested
//! `<default>`'s (`mjXReader::Default`, `:2884-2904`), where it refuses a
//! nested `<default>` without a class, a class made twice or named `main`,
//! and a top-level `<default>` named other than `main` — and, among a
//! class's elements, an actuator its `mjs_setTo*` refuses, which this scan
//! does not see (this crate meets it after the parse; ledger L353).

use std::collections::HashSet;

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};

use super::attrs::Attrs;

/// The root's sections, in the order MuJoCo 3.5.0's reader reads them.
const SECTION_ORDER: &[&[u8]] = &[
    b"compiler",
    b"option",
    b"size",
    b"visual",
    b"statistic",
    b"default",
    b"extension",
    b"custom",
    b"asset",
    b"contact",
    b"deformable",
    b"equality",
    b"tendon",
    b"actuator",
    b"sensor",
    b"keyframe",
    b"worldbody",
];

/// The sections whose every child MuJoCo 3.5.0's reader looks a class up
/// for (the world body's children aside).
const CLASSED_SECTIONS: &[&[u8]] = &[b"asset", b"contact", b"equality", b"tendon", b"actuator"];

/// The body-loop children whose own children MuJoCo 3.5.0's reader reads as
/// a body's, and whose `childclass` it looks up.
const HOLDERS: &[&[u8]] = &[b"body", b"frame", b"replicate"];

/// What MuJoCo 3.5.0's reader does with an open element's children.
#[derive(Clone, Copy)]
enum Children {
    /// The root's: its sections.
    Sections,
    /// A `<default>`'s: each nested `<default>` makes a class.
    Defaults,
    /// A classed section's: each one's `class` looked up, in the section at
    /// this place of [`SECTION_ORDER`].
    Classed(usize),
    /// The world body's or a holder's: each one's `class` looked up, then a
    /// holder's `childclass`, in the `<worldbody>` (its place).
    Body(usize),
    /// None of their classes read.
    Unread,
}

/// A class MuJoCo 3.5.0's reader looks up.
struct Lookup {
    /// Its section's place in [`SECTION_ORDER`].
    section: usize,
    /// Where its element starts in the text.
    offset: usize,
    /// Where its element's start tag ends, which locates the element.
    tag_end: usize,
    /// The class's name.
    name: String,
    /// Whether it is a `childclass`, looked up after the element's `class`.
    childclass: bool,
}

/// What MuJoCo 3.5.0's reader looks up in a document, and what it knows.
pub(super) struct ClassLookups {
    /// The classes the document's `<default>`s make, `main` among them.
    known: HashSet<String>,
    /// Each class MuJoCo's reader looks up, in the document's order.
    lookups: Vec<Lookup>,
    /// Whether a `<default>` holds one of the three faults of its own that
    /// MuJoCo's reader meets before it looks any class up (an actuator a
    /// class writes is not seen).
    defaults_fault: bool,
}

/// A class MuJoCo 3.5.0's reader looks up that no `<default>` makes.
pub(super) struct UnknownClass {
    /// The class's name.
    pub(super) name: String,
    /// Where its element's start tag ends in the text: the element is the last
    /// begun before it.
    pub(super) tag_end: usize,
}

impl ClassLookups {
    /// The classes `xml` makes and looks up, `xml` a document MuJoCo's XML
    /// reader accepted whose schema has been checked (an attribute this scan
    /// cannot read is passed over: the element reader names it).
    pub(super) fn scan(xml: &str) -> Self {
        let mut known = HashSet::from(["main".to_owned()]);
        let mut lookups = Vec::new();
        let mut defaults_fault = false;
        let mut reader = Reader::from_str(xml);
        // What MuJoCo's reader does with each open element's children.
        let mut open: Vec<Children> = Vec::new();
        loop {
            let before = usize::try_from(reader.buffer_position()).unwrap_or(xml.len());
            let (element, empty) = match reader.read_event() {
                Ok(Event::Start(e)) => (e, false),
                Ok(Event::Empty(e)) => (e, true),
                Ok(Event::End(_)) => {
                    open.pop();
                    continue;
                }
                Ok(Event::Eof) | Err(_) => break,
                Ok(_) => continue,
            };
            let name = element.name();
            let name = name.as_ref();
            let offset = xml[before..].find('<').map_or(before, |i| before + i);
            let tag_end = usize::try_from(reader.buffer_position()).unwrap_or(xml.len());
            let mut look_up = |section: usize, which: &str| {
                if let Some(class) = attribute(&element, which) {
                    lookups.push(Lookup {
                        section,
                        offset,
                        tag_end,
                        name: class,
                        childclass: which == "childclass",
                    });
                }
            };
            let children = match open.last().copied() {
                None => Children::Sections,
                Some(Children::Sections) => match place(name) {
                    Some(at) if name == b"worldbody" => Children::Body(at),
                    Some(at) if CLASSED_SECTIONS.contains(&name) => Children::Classed(at),
                    _ if name == b"default" => {
                        let class = attribute(&element, "class");
                        defaults_fault |= class.is_some_and(|c| !c.is_empty() && c != "main");
                        Children::Defaults
                    }
                    _ => Children::Unread,
                },
                Some(Children::Defaults) if name == b"default" => {
                    match attribute(&element, "class") {
                        Some(class) if !class.is_empty() => {
                            defaults_fault |= !known.insert(class);
                        }
                        _ => defaults_fault = true,
                    }
                    Children::Defaults
                }
                Some(Children::Classed(section)) => {
                    look_up(section, "class");
                    Children::Unread
                }
                Some(Children::Body(section)) => {
                    look_up(section, "class");
                    if HOLDERS.contains(&name) {
                        look_up(section, "childclass");
                        Children::Body(section)
                    } else {
                        Children::Unread
                    }
                }
                Some(Children::Defaults | Children::Unread) => Children::Unread,
            };
            if !empty {
                open.push(children);
            }
        }
        Self {
            known,
            lookups,
            defaults_fault,
        }
    }

    /// The first class MuJoCo 3.5.0's reader looks up, in its order, that no
    /// `<default>` makes, where it looks it up before it would reach byte
    /// `position` of a `section` this crate's reader stopped in: every class
    /// of a section it reads earlier, wherever written, and of `section`'s
    /// kind the classes written before `position`. `None` for a section read
    /// before any class is looked up, or one not listed, and where a
    /// `<default>` holds a fault MuJoCo's reader meets first (this crate meets
    /// it after the parse, `DefaultResolver::new`).
    pub(super) fn unknown_before(&self, section: &[u8], position: usize) -> Option<UnknownClass> {
        if self.defaults_fault {
            return None;
        }
        let section = place(section)?;
        self.lookups
            .iter()
            .filter(|l| l.section < section || (l.section == section && l.offset < position))
            .filter(|l| !self.known.contains(&l.name))
            .min_by_key(|l| (l.section, l.offset, l.childclass))
            .map(|l| UnknownClass {
                name: l.name.clone(),
                tag_end: l.tag_end,
            })
    }
}

/// A section's place in MuJoCo 3.5.0's reading order.
fn place(section: &[u8]) -> Option<usize> {
    SECTION_ORDER.iter().position(|s| *s == section)
}

/// The text of `element`'s attribute `name`, as the element readers read it.
fn attribute(element: &BytesStart, name: &str) -> Option<String> {
    Attrs::peek(element).ok().and_then(|a| a.string(name))
}
