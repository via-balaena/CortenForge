//! MuJoCo 3.5.0's MJCF schema check, run on a read document before the
//! parser reads it, as `mjXReader::Parse` runs `mjXSchema::Check` on the
//! whole tree before reading any element (`xml_native_reader.cc:961-973`).
//!
//! The schema is MuJoCo's own ([`mujoco_3_5_0`], generated from the pinned
//! wheel's `mj_printSchema`), with this crate's extensions added
//! ([`EXTENSIONS`]). The check is MuJoCo's (`xml_util.cc:474-589`): an
//! element's attributes in the order written, then its child `body` (or
//! `default`) elements, each in turn and whole, where its node is recursive,
//! then each child in document order, each whole, then the count of each child
//! the schema takes at most once, the last over-counted in the schema's order
//! named. A child `frame` or `replicate` of a body stands for a body and is not
//! checked, nor is anything below it, as in MuJoCo; the `worldbody` stands for
//! the body node at the top. Before it, an `<include>` in the root's subtree
//! is refused: MuJoCo expands the root's includes before it checks
//! (`xml.cc:286`), and a string's are not expanded here (`include.rs` expands
//! a file's).

mod mujoco_3_5_0;

use quick_xml::Reader;
use quick_xml::events::Event;

use crate::error::{MjcfError, Result};

pub use mujoco_3_5_0::MUJOCO_3_5_0;

/// How often a schema element may appear in its parent (MuJoCo's type codes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Repeat {
    /// `!`: exactly once.
    One,
    /// `?`: at most once.
    AtMostOne,
    /// `*`: any number of times.
    Many,
    /// `R`: any number of times, and in itself (a body in a body, a default
    /// in a default).
    Recursive,
}

/// One element of the schema: its name, how often it may appear, the
/// attributes it takes and the elements it may hold.
#[derive(Debug)]
pub struct SchemaNode {
    /// The element's name.
    pub name: &'static str,
    /// How often it may appear in its parent.
    pub repeat: Repeat,
    /// The attributes it takes.
    pub attrs: &'static [&'static str],
    /// The elements it may hold.
    pub children: &'static [SchemaNode],
}

/// This crate's extensions to MuJoCo's schema, each on the schema path of the
/// element that takes it (`mujoco/…`; a default, of any depth, at
/// `mujoco/default`): an attribute, an attribute on every child, or a child
/// element with its attributes. Each is read by the parser and has its row,
/// of kind `extension`, in the divergence registry
/// (`sim/L0/tests/assets/census/divergences.tsv`).
pub static EXTENSIONS: &[Extension] = &[
    // D-EQ-DISTANCE
    Extension::Child {
        path: "mujoco/equality",
        node: SchemaNode {
            name: "distance",
            repeat: Repeat::Many,
            attrs: &[
                "active", "class", "distance", "geom1", "geom2", "name", "solimp", "solref",
            ],
            children: &[],
        },
    },
    // D-MUSCLE-ACTEARLY
    Extension::Attribute {
        path: "mujoco/actuator/muscle",
        attribute: "actearly",
    },
    Extension::Attribute {
        path: "mujoco/default/muscle",
        attribute: "actearly",
    },
    // D-SENSOR-DEFAULTS
    Extension::Child {
        path: "mujoco/default",
        node: SchemaNode {
            name: "sensor",
            repeat: Repeat::AtMostOne,
            attrs: &["cutoff", "noise", "user"],
            children: &[],
        },
    },
    Extension::EveryChildAttribute {
        path: "mujoco/sensor",
        attribute: "class",
    },
    // D-ACTUATOR-ACTLIMITED
    Extension::Attribute {
        path: "mujoco/actuator/position",
        attribute: "actlimited",
    },
    Extension::Attribute {
        path: "mujoco/actuator/position",
        attribute: "actrange",
    },
    Extension::Attribute {
        path: "mujoco/actuator/muscle",
        attribute: "actlimited",
    },
    Extension::Attribute {
        path: "mujoco/actuator/muscle",
        attribute: "actrange",
    },
    // D-FLEX-BENDING-MODEL
    Extension::Attribute {
        path: "mujoco/deformable/flex/elasticity",
        attribute: "bending_model",
    },
];

/// An extension to MuJoCo's schema ([`EXTENSIONS`]).
pub enum Extension {
    /// An attribute on the element at `path`.
    Attribute {
        path: &'static str,
        attribute: &'static str,
    },
    /// An attribute on every child of the element at `path`.
    EveryChildAttribute {
        path: &'static str,
        attribute: &'static str,
    },
    /// A child element of the element at `path`.
    Child {
        path: &'static str,
        node: SchemaNode,
    },
}

/// An element of the document: its name, its attributes' names in the order
/// written, its children, and the byte offset just after its start tag.
struct Element {
    name: String,
    attrs: Vec<String>,
    children: Vec<usize>,
    end_of_tag: usize,
}

/// Check `xml` against the schema. MuJoCo's XML reader has read it already
/// ([`crate::xml::read`]), as MuJoCo's refuses a document before its schema is
/// checked.
///
/// The document's `<include>`s are expanded and its root's name checked
/// before (`builder::parse_model`): the root is `mujoco`.
///
/// # Errors
/// The fault MuJoCo's check reports, at the element MuJoCo names: an element the
/// schema does not take in its parent ([`MjcfError::UnknownElement`]), an
/// attribute it does not take on the element ([`MjcfError::UnknownAttribute`]),
/// or an element it takes at most once written again, at the parent
/// ([`MjcfError::RepeatedElement`]).
pub fn check(xml: &str, locate: &dyn Fn(usize) -> crate::error::Location) -> Result<()> {
    let Some((elements, root)) = read_tree(xml) else {
        return Ok(());
    };
    let checker = Checker {
        elements: &elements,
        locate,
    };
    checker.check(root, &MUJOCO_3_5_0, "mujoco", 0)
}

/// The document's elements in document order, and the root's index; `None`
/// if quick-xml meets an error (MuJoCo's XML reader accepted the text,
/// [`crate::xml::read`]) or the document holds no element.
fn read_tree(xml: &str) -> Option<(Vec<Element>, usize)> {
    let mut reader = Reader::from_str(xml);
    let mut elements: Vec<Element> = Vec::new();
    let mut open: Vec<usize> = Vec::new();
    let mut root = None;
    loop {
        let event = reader.read_event().ok()?;
        let end_of_tag = usize::try_from(reader.buffer_position()).unwrap_or(xml.len());
        let (start, empty) = match event {
            Event::Start(e) => (e, false),
            Event::Empty(e) => (e, true),
            Event::End(_) => {
                open.pop();
                continue;
            }
            Event::Eof => break,
            _ => continue,
        };
        let name = String::from_utf8_lossy(start.name().as_ref()).into_owned();
        let attrs = start
            .attributes()
            .filter_map(std::result::Result::ok)
            .map(|a| String::from_utf8_lossy(a.key.as_ref()).into_owned())
            .collect();
        let index = elements.len();
        elements.push(Element {
            name,
            attrs,
            children: Vec::new(),
            end_of_tag,
        });
        match open.last() {
            Some(&parent) => elements[parent].children.push(index),
            None => {
                root.get_or_insert(index);
            }
        }
        if !empty {
            open.push(index);
        }
    }
    root.map(|root| (elements, root))
}

struct Checker<'a> {
    elements: &'a [Element],
    locate: &'a dyn Fn(usize) -> crate::error::Location,
}

impl Checker<'_> {
    /// MuJoCo's `mjXSchema::Check` of `element` against `node` at `level`
    /// (the root at 0), `path` the node's schema path.
    fn check(&self, element: usize, node: &SchemaNode, path: &str, level: usize) -> Result<()> {
        let e = &self.elements[element];
        let at = || (self.locate)(e.end_of_tag);
        if let Some(attribute) = e.attrs.iter().find(|a| !takes_attribute(node, path, a)) {
            return Err(MjcfError::unknown_attribute(&e.name, attribute).at(at()));
        }
        if node.repeat == Repeat::Recursive {
            for &child in &e.children {
                if self.elements[child].name == node.name {
                    self.check(child, node, path, level + 1)?;
                }
            }
        }
        let children = children_of(node, path);
        let mut counts = vec![0usize; children.len()];
        for &child in &e.children {
            let c = &self.elements[child];
            match children
                .iter()
                .position(|(sub, _)| name_matches(sub, &c.name, level + 1))
            {
                Some(i) => {
                    let (sub, sub_path) = &children[i];
                    self.check(child, sub, sub_path, level + 1)?;
                    counts[i] += 1;
                }
                None if node.repeat == Repeat::Recursive
                    && name_matches(node, &c.name, level + 1) => {}
                None => {
                    return Err(MjcfError::unknown_element(&c.name, &e.name)
                        .at((self.locate)(c.end_of_tag)));
                }
            }
        }
        // MuJoCo writes its message over for each child counted too often and
        // reports the last, at the parent (`xml_util.cc:559-587`).
        let mut over = children.iter().zip(counts).filter(|((sub, _), count)| {
            matches!(sub.repeat, Repeat::One | Repeat::AtMostOne) && *count > 1
        });
        match over.next_back() {
            Some(((sub, _), _)) => Err(MjcfError::repeated_element(sub.name, &e.name).at(at())),
            None => Ok(()),
        }
    }
}

/// MuJoCo's `NameMatch`: an element of the node's name, and for the body node
/// a `worldbody` at level 1 and a `frame` or `replicate` at any level from 1.
fn name_matches(node: &SchemaNode, name: &str, level: usize) -> bool {
    node.name == name
        || node.name == "body"
            && ((level == 1 && name == "worldbody")
                || (level >= 1 && (name == "frame" || name == "replicate")))
}

fn takes_attribute(node: &SchemaNode, path: &str, attribute: &str) -> bool {
    let parent = path.rsplit_once('/').map_or("", |(parent, _)| parent);
    node.attrs.contains(&attribute)
        || EXTENSIONS.iter().any(|x| match x {
            Extension::Attribute {
                path: p,
                attribute: a,
            } => *p == path && *a == attribute,
            Extension::EveryChildAttribute {
                path: p,
                attribute: a,
            } => *p == parent && *a == attribute,
            Extension::Child { .. } => false,
        })
}

/// What MuJoCo 3.5.0's reader reads at a schema path beyond its schema's
/// attributes there and changes its model by: a body's `class`, its
/// children's default (`GetClass`, `xml_native_reader.cc:3518`,
/// `:4558-4570`). Reached only in a frame's subtree, which the schema does
/// not check; counted as taken, so the guard refuses it, which this crate
/// does not read (registry `D-UNREAD-ATTRIBUTE`).
const READER_ONLY: &[(&str, &str)] = &[("mujoco/body", "class")];

/// What the element at a schema path takes: its node's attributes, this
/// crate's extensions and [`READER_ONLY`], or, for a frame, what MuJoCo's
/// reader reads of it.
pub enum Taken<'n> {
    /// The element of `node` at `path`.
    Node { node: &'n SchemaNode, path: String },
    /// A `<frame>`, which the schema does not hold (a body stands for it,
    /// unchecked): its name, `childclass`, position and orientation
    /// (`xml_native_reader.cc:3628-3655`) and its `class` (`GetClass`,
    /// `:3518`), as MuJoCo 3.5.0's reader reads them.
    Frame,
}

impl Taken<'_> {
    /// Whether the element takes `attribute`.
    pub(crate) fn takes(&self, attribute: &str) -> bool {
        match self {
            Self::Node { node, path } => {
                takes_attribute(node, path, attribute)
                    || READER_ONLY.contains(&(path.as_str(), attribute))
            }
            Self::Frame => [
                "name",
                "childclass",
                "class",
                "pos",
                "quat",
                "axisangle",
                "xyaxes",
                "zaxis",
                "euler",
            ]
            .contains(&attribute),
        }
    }
}

/// What the element at schema path `path` takes (`mujoco/body/joint`: a body
/// of any depth at `mujoco/body`, a default of any depth at
/// `mujoco/default`, a frame at `mujoco/body/frame`), or `None` where no
/// element is.
pub fn at(path: &str) -> Option<Taken<'static>> {
    if path == "mujoco/body/frame" {
        return Some(Taken::Frame);
    }
    let mut segments = path.split('/');
    if segments.next() != Some(MUJOCO_3_5_0.name) {
        return None;
    }
    let mut node: &'static SchemaNode = &MUJOCO_3_5_0;
    let mut at = MUJOCO_3_5_0.name.to_owned();
    for segment in segments {
        let (child, child_path) = children_of(node, &at)
            .into_iter()
            .find(|(child, _)| child.name == segment)?;
        node = child;
        at = child_path;
    }
    Some(Taken::Node { node, path: at })
}

/// The first attribute of `written` (each with whether a model holds a value
/// for it) the element at schema path `path` does not take, with this
/// crate's extensions, refused on the path's last element as [`check`]
/// refuses a document's: a model's attributes checked as its document's would
/// be (`reader_checks`). A path no element is at is an internal error, as a
/// reader's is (`Attrs::read`).
///
/// # Errors
///
/// [`MjcfError::UnknownAttribute`] for the first held attribute the element
/// does not take; [`MjcfError::Xml`] for a path no element is at.
pub fn check_attributes(path: &str, written: &[(&str, bool)]) -> Result<()> {
    let taken = at(path).ok_or_else(|| {
        MjcfError::xml(format!(
            "no element at schema path {path} (an internal error)"
        ))
    })?;
    let element = path.rsplit('/').next().unwrap_or(path);
    match written
        .iter()
        .find(|&&(attribute, held)| held && !taken.takes(attribute))
    {
        Some(&(attribute, _)) => Err(MjcfError::unknown_attribute(element, attribute)),
        None => Ok(()),
    }
}

/// Whether the element at schema path `path` takes `attribute`, with this
/// crate's extensions, or `None` where no element is.
pub fn takes_attribute_at(path: &str, attribute: &str) -> Option<bool> {
    at(path).map(|taken| taken.takes(attribute))
}

/// Whether MuJoCo 3.5.0's schema, with this crate's extensions, takes an
/// element `name` as a child of the element at schema path `parent` (as
/// MuJoCo's `NameMatch` matches it: a body takes a body, a frame and a
/// replicate, at any depth), or `None` where no element is at `parent`.
pub fn takes_child(parent: &str, name: &str) -> Option<bool> {
    let Taken::Node { node, path } = at(parent)? else {
        // A frame's children are a body's (MuJoCo's reader reads them as
        // its body's).
        return takes_child("mujoco/body", name);
    };
    let body_like = node.name == "body" && matches!(name, "body" | "frame" | "replicate");
    let recursive = node.repeat == Repeat::Recursive && node.name == name;
    Some(
        body_like
            || recursive
            || children_of(node, &path)
                .iter()
                .any(|(child, _)| child.name == name),
    )
}

/// The node's children with their schema paths, MuJoCo's then this crate's.
fn children_of<'n>(node: &'n SchemaNode, path: &str) -> Vec<(&'n SchemaNode, String)> {
    let extended = EXTENSIONS.iter().filter_map(|x| match x {
        Extension::Child { path: p, node } if *p == path => Some(node),
        _ => None,
    });
    node.children
        .iter()
        .chain(extended)
        .map(|sub| (sub, format!("{path}/{}", sub.name)))
        .collect()
}

// A test's unwrap or expect is its assertion.
#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::{MUJOCO_3_5_0, Repeat, SchemaNode};

    /// `takes_child` answers as MuJoCo 3.5.0's schema with `NameMatch`: a
    /// body takes a body, a frame and a replicate, and a frame takes what a
    /// body takes; a recursive node takes itself; no element at the path is
    /// `None`. The parser's arms read each of these before asking, so only
    /// this test reaches them.
    #[test]
    fn takes_child_answers_as_mujocos_schema() {
        use super::takes_child;
        for child in ["body", "frame", "replicate", "geom", "joint", "flexcomp"] {
            assert_eq!(
                takes_child("mujoco/body", child),
                Some(true),
                "body, {child}"
            );
            assert_eq!(
                takes_child("mujoco/body/frame", child),
                Some(true),
                "frame, {child}"
            );
        }
        assert_eq!(takes_child("mujoco/default", "default"), Some(true));
        assert_eq!(takes_child("mujoco/custom", "numeric"), Some(true));
        assert_eq!(takes_child("mujoco/body", "bogus"), Some(false));
        assert_eq!(takes_child("mujoco/body", "default"), Some(false));
        assert_eq!(takes_child("mujoco/geom", "body"), None);
    }

    /// The generated tree is MuJoCo 3.5.0's printed schema
    /// (`tests/assets/mujoco_schema_3.5.0.txt`), element for element: its
    /// name (`(world)body` as `body`), repeat code and attributes, in order.
    #[test]
    fn schema_text_is_mujocos() {
        let text = include_str!("../../../tests/assets/mujoco_schema_3.5.0.txt");
        let mut printed: Vec<(usize, String, char, Vec<String>)> = Vec::new();
        for line in text.lines().filter(|l| !l.trim().is_empty()) {
            let indent = line.len() - line.trim_start().len();
            let mut words = line.split_whitespace();
            match (words.next(), words.next()) {
                (Some(name), Some(code)) if code.starts_with('(') && code.len() == 3 => {
                    let name = if name == "(world)body" { "body" } else { name };
                    let code = code.chars().nth(1).unwrap();
                    printed.push((
                        indent / 3,
                        name.to_owned(),
                        code,
                        words.map(str::to_owned).collect(),
                    ));
                }
                (Some(first), second) => {
                    let last = printed
                        .last_mut()
                        .expect("an element before its attributes");
                    last.3.push(first.to_owned());
                    last.3.extend(second.map(str::to_owned));
                    last.3.extend(words.map(str::to_owned));
                }
                (None, _) => {}
            }
        }
        let mut walked = Vec::new();
        fn walk(
            node: &SchemaNode,
            depth: usize,
            out: &mut Vec<(usize, String, char, Vec<String>)>,
        ) {
            let code = match node.repeat {
                Repeat::One => '!',
                Repeat::AtMostOne => '?',
                Repeat::Many => '*',
                Repeat::Recursive => 'R',
            };
            out.push((
                depth,
                node.name.to_owned(),
                code,
                node.attrs.iter().map(|a| (*a).to_owned()).collect(),
            ));
            for child in node.children {
                walk(child, depth + 1, out);
            }
        }
        walk(&MUJOCO_3_5_0, 0, &mut walked);
        assert_eq!(walked.len(), 171);
        assert_eq!(walked, printed);
        // Only the root is `!`, so MuJoCo's "element 'x' is required", which
        // the check does not make, cannot be reached in 3.5.0.
        assert!(walked[1..].iter().all(|(_, _, code, _)| *code != '!'));
    }
}
