//! The attribute reader, and the parser's other low-level helpers.
//!
//! [`Attrs`] reads an element's attributes with MuJoCo 3.5.0's rules
//! (`xml_util.cc` `ReadAttr`, `ReadAttrInt`; `user_util.cc` `StringToVector`):
//! - a number list is split on C's `isspace` (a vertical tab included) and
//!   each token read whole: a token that is not a number is refused, and so is
//!   one whose nonzero digits underflow to zero or a subnormal (MuJoCo's
//!   "number is too large"; `1e-999` and `1e-310` measured);
//! - a written NaN or infinity is refused, where MuJoCo loads it
//!   (D-NONFINITE), and a number that overflows is out of range, as MuJoCo's
//!   "number is too large"; an attribute MuJoCo reads as a `float` is read as
//!   one, to a float's range and rounding ([`SINGLE_PRECISION`],
//!   [`FLOAT_ELEMENTS`]);
//! - an empty or all-space number list is the attribute absent, except for an
//!   integer read alone, which is refused (measured);
//! - an attribute takes exactly its count, or, where MuJoCo reads it with
//!   `exact = false`, one up to its count ([`Prefix`]); more is always refused;
//! - a keyword is its whole text, untrimmed and case-sensitive, as MuJoCo's
//!   `MapValue` reads it ([`Attrs::keyword`]);
//! - text is read as tinyxml2 gives it to MuJoCo ([`unescape`]); a malformed
//!   attribute, or one given twice, is an XML error.
//!
//! Hexadecimal floats (`0x1p1`) are refused, where MuJoCo's `strtod` reads
//! them (D-HEX-FLOAT).

use nalgebra::{Vector3, Vector4};
use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::cell::Cell;
use std::io::BufRead;
use std::num::IntErrorKind;

use crate::error::{Location, MjcfError, Result, ValueCount};
use crate::types::{Prefix, TfAuto};

/// C's `isspace` in the "C" locale: Rust's ASCII whitespace and the vertical tab.
pub fn is_c_space(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\u{b}' | '\u{c}' | '\r')
}

/// Whether a token spells an infinity (`inf`, `-Infinity`), as Rust's parser
/// reads one, rather than overflowing to it.
fn names_infinity(token: &str) -> bool {
    token
        .trim_start_matches(['+', '-'])
        .get(..3)
        .is_some_and(|s| s.eq_ignore_ascii_case("inf"))
}

/// Whether a decimal number's mantissa has a nonzero digit, so that reading it
/// as zero or a subnormal is an underflow.
fn mantissa_is_nonzero(token: &str) -> bool {
    token
        .split(['e', 'E'])
        .next()
        .is_some_and(|m| m.bytes().any(|b| (b'1'..=b'9').contains(&b)))
}

/// An attribute's text as tinyxml2 gives it to MuJoCo 3.5.0 (`StrPair::GetStr`):
/// line ends made `\n`; the five predefined entities and numeric character
/// references replaced; any other `&` kept as written (measured: `a&amp;b` is
/// `a&b`, while `a & b` and `a&foo;b` load as written), where tinyxml2 leaves
/// a stale byte once an entity has shortened the text (D-XML-STALE-BYTE). A character reference
/// of code 0 ends the text, as the NUL tinyxml2 writes ends the C string
/// MuJoCo reads (measured: `pos="1 2 3&#0;junk"` is 1 2 3).
pub fn unescape(raw: &str) -> String {
    const ENTITIES: [(&str, char); 5] = [
        ("quot;", '"'),
        ("amp;", '&'),
        ("apos;", '\''),
        ("lt;", '<'),
        ("gt;", '>'),
    ];
    let mut out = String::with_capacity(raw.len());
    let mut rest = raw;
    while let Some(c) = rest.chars().next() {
        let after = &rest[c.len_utf8()..];
        match c {
            '\r' | '\n' => {
                out.push('\n');
                let other = if c == '\r' { '\n' } else { '\r' };
                rest = after.strip_prefix(other).unwrap_or(after);
            }
            '&' => {
                if after.starts_with('#') {
                    match character_reference(after) {
                        Reference::Char(ch, len) => {
                            out.push(ch);
                            rest = &after[len..];
                        }
                        Reference::End => return out,
                        Reference::Dropped => rest = after,
                        Reference::Kept => {
                            out.push('&');
                            rest = after;
                        }
                    }
                } else if let Some((pattern, ch)) = ENTITIES
                    .iter()
                    .find(|(pattern, _)| after.starts_with(pattern))
                {
                    out.push(*ch);
                    rest = &after[pattern.len()..];
                } else {
                    out.push('&');
                    rest = after;
                }
            }
            _ => {
                out.push(c);
                rest = after;
            }
        }
    }
    out
}

/// What tinyxml2 makes of an `&` before a `#` (`XMLUtil::GetCharacterRef`).
enum Reference {
    /// A character, and the length of the text read after the `&`.
    Char(char, usize),
    /// Code 0: the text ends there.
    End,
    /// `&#` closing the text: the `&` is dropped.
    Dropped,
    /// Anything else: the `&` is kept as written.
    Kept,
}

/// A numeric character reference, `after_amp` being the text after its `&`
/// and starting with `#`, as tinyxml2 reads it: hexadecimal after a lowercase
/// `x`; its digits are those back from the next `;` to the nearest `#` (or
/// `x`), so `&#1#53;` is `5`; a code past U+10FFFF is kept as written
/// (measured, each case). A surrogate code, which tinyxml2 writes as bytes no
/// Rust string holds, is kept as written too (D-XML-SURROGATE).
fn character_reference(after_amp: &str) -> Reference {
    const MAX_CODE_POINT: u32 = 0x10_FFFF;
    let bytes = after_amp.as_bytes();
    if bytes.len() < 2 {
        return Reference::Dropped;
    }
    let (start, terminator, radix) = if bytes[1] == b'x' {
        (2, b'x', 16)
    } else {
        (1, b'#', 10)
    };
    let Some(semicolon) = after_amp
        .get(start..)
        .and_then(|digits| digits.find(';'))
        .map(|i| start + i)
    else {
        return Reference::Kept;
    };
    let first = bytes[..semicolon]
        .iter()
        .rposition(|&b| b == terminator)
        .map_or(start, |i| i + 1);
    let (mut code, mut mult) = (0_u32, 1_u32);
    for &b in bytes[first..semicolon].iter().rev() {
        let digit = match b {
            b'0'..=b'9' => b - b'0',
            b'a'..=b'f' if radix == 16 => b - b'a' + 10,
            b'A'..=b'F' if radix == 16 => b - b'A' + 10,
            _ => return Reference::Kept,
        };
        code = code.wrapping_add(mult * u32::from(digit));
        mult = (mult * radix).min(MAX_CODE_POINT);
    }
    if code == 0 {
        return Reference::End;
    }
    // `from_u32` refuses a code past U+10FFFF, as tinyxml2 does.
    char::from_u32(code).map_or(Reference::Kept, |ch| Reference::Char(ch, semicolon + 1))
}

/// The attributes MuJoCo 3.5.0 reads as a `float` (`mjspec.h`), as
/// (element, attribute): each number is read as `strtof` reads it
/// (`user_util.cc` `StringToVector<float>`), rounded to a float, and one
/// past a float's range is "number is too large" (measured on each).
const SINGLE_PRECISION: [(&str, &str); 20] = [
    ("geom", "rgba"),
    ("site", "rgba"),
    ("tendon", "rgba"),
    ("spatial", "rgba"),
    ("mesh", "vertex"),
    ("mesh", "normal"),
    ("mesh", "texcoord"),
    ("hfield", "elevation"),
    ("composite", "vertex"),
    ("skin", "rgba"),
    ("skin", "inflate"),
    ("skin", "vertex"),
    ("skin", "texcoord"),
    ("bone", "bindpos"),
    ("bone", "bindquat"),
    ("bone", "vertweight"),
    ("flex", "rgba"),
    ("flex", "texcoord"),
    ("flexcomp", "rgba"),
    ("flexcomp", "texcoord"),
];

/// The elements whose real numbers MuJoCo 3.5.0 reads as `float`s: the
/// children of `<visual>` but `<quality>`, which holds integers alone
/// (`mjVisual`, `mjmodel.h`), their integers and keywords read as such
/// (`options::VISUAL`); and `<material>` (`mjsMaterial`, `mjspec.h`).
const FLOAT_ELEMENTS: [&str; 6] = ["global", "headlight", "map", "scale", "rgba", "material"];

/// The camera's and the light's attributes MuJoCo 3.5.0 reads as a `float`
/// (`mjsCamera`, `mjsLight`, `mjspec.h`), as (element, attribute).
const CAMERA_LIGHT_FLOATS: [(&str, &str); 14] = [
    ("camera", "sensorsize"),
    ("camera", "focal"),
    ("camera", "focalpixel"),
    ("camera", "principal"),
    ("camera", "principalpixel"),
    ("light", "bulbradius"),
    ("light", "intensity"),
    ("light", "range"),
    ("light", "attenuation"),
    ("light", "cutoff"),
    ("light", "exponent"),
    ("light", "ambient"),
    ("light", "diffuse"),
    ("light", "specular"),
];

/// Whether MuJoCo 3.5.0 reads `attribute` on `element` as a `float`
/// ([`SINGLE_PRECISION`], [`CAMERA_LIGHT_FLOATS`], [`FLOAT_ELEMENTS`]).
pub fn read_as_float(element: &str, attribute: &str) -> bool {
    SINGLE_PRECISION.contains(&(element, attribute))
        || CAMERA_LIGHT_FLOATS.contains(&(element, attribute))
        || FLOAT_ELEMENTS.contains(&element)
}

/// `token` read as a `float`, when it is neither past the largest float nor,
/// with digits not all zero, below the smallest normal one. Rust's parser
/// rounds as `strtof` does: from the decimal, once.
fn as_a_float(token: &str) -> Option<f32> {
    token
        .parse::<f32>()
        .ok()
        .filter(|x| x.is_finite() && !(x.abs() < f32::MIN_POSITIVE && mantissa_is_nonzero(token)))
}

/// Whether `token` is a NaN written with a payload, `nan(…)` in any case and
/// with a sign or none: `strtod` reads it as NaN, where Rust's parser refuses
/// it (measured: `nan(1)`, `nan()`, `-nan(1)` and `+NAN(x)` load; `nan(1` and
/// `nan(1)x` are a bad format). A payload with a space in it spans two of the
/// reader's tokens, and stays a bad number.
fn names_nan_with_payload(token: &str) -> bool {
    let unsigned = token.strip_prefix(['+', '-']).unwrap_or(token);
    unsigned
        .get(..4)
        .is_some_and(|nan| nan.eq_ignore_ascii_case("nan("))
        && unsigned[4..]
            .strip_suffix(')')
            .is_some_and(|payload| !payload.contains(')'))
}

/// The attributes of one element, each read once, as tinyxml2 gives them.
pub(super) struct Attrs {
    element: String,
    list: Vec<(String, String)>,
    /// Whether each attribute of `list` has been taken: read, or passed
    /// over for a reason its reader gives ([`Attrs::pass_over`]).
    taken: Vec<Cell<bool>>,
    /// What the element takes at the schema path it is read at
    /// ([`Attrs::read`]); `None` for a peek.
    taken_at: Option<super::schema::Taken<'static>>,
    /// Whether the reader serves several elements ([`Attrs::read_shared`]).
    shared: bool,
}

impl Attrs {
    /// Reads `e`'s attributes with `read`, then refuses the first attribute,
    /// in the order written, that MuJoCo 3.5.0's schema takes at `path`
    /// ([`super::schema::at`]) and `read` did not take: a document that
    /// writes one is refused, not loaded without it (book L47's read-tracking
    /// guard; registry `D-UNREAD-ATTRIBUTE`). An attribute the schema does not
    /// take there reaches the parser only in a frame's subtree, which
    /// MuJoCo's schema does not check: a frame's or a body's `class` is taken
    /// there too, so refused ([`super::schema::Taken`]); any other is passed
    /// over. A fault `read` finds comes first, as MuJoCo's reader meets it.
    pub(super) fn read<T>(
        e: &BytesStart,
        path: &str,
        read: impl FnOnce(&Self) -> Result<T>,
    ) -> Result<T> {
        Self::read_at(e, path, false, read)
    }

    /// [`Attrs::read`] for a reader that serves several elements (each
    /// actuator kind, each sensor kind, both tendons, a flex's and a
    /// flexcomp's contact and elasticity), each at its own schema path: an
    /// attribute the element's schema does not take reads as absent, as it
    /// is in every document the schema checked, so one reader holds the
    /// union of its elements' attributes and the schema picks each one's.
    pub(super) fn read_shared<T>(
        e: &BytesStart,
        path: &str,
        read: impl FnOnce(&Self) -> Result<T>,
    ) -> Result<T> {
        Self::read_at(e, path, true, read)
    }

    fn read_at<T>(
        e: &BytesStart,
        path: &str,
        shared: bool,
        read: impl FnOnce(&Self) -> Result<T>,
    ) -> Result<T> {
        let taken_at = super::schema::at(path).ok_or_else(|| {
            MjcfError::xml(format!(
                "no element at schema path {path} (an internal error)"
            ))
        })?;
        let mut a = Self::new(e)?;
        a.taken_at = Some(taken_at);
        a.shared = shared;
        let value = read(&a)?;
        let taken_at = a.taken_at.as_ref();
        match a
            .list
            .iter()
            .zip(&a.taken)
            .find(|((name, _), taken)| !taken.get() && taken_at.is_some_and(|t| t.takes(name)))
        {
            Some(((name, _), _)) => Err(MjcfError::unsupported(format!(
                "attribute '{name}' on <{}> (registry D-UNREAD-ATTRIBUTE)",
                a.element
            ))),
            None => Ok(value),
        }
    }

    /// `e`'s attributes for a look at one or two of them (an element's name
    /// in a message, a class's name), not its reading: nothing is checked.
    pub(super) fn peek(e: &BytesStart) -> Result<Self> {
        Self::new(e)
    }

    /// Marks `names` taken without reading them: an attribute this crate
    /// passes over as MuJoCo 3.5.0's reader does, or one with no effect here;
    /// each caller says which, and why.
    pub(super) fn pass_over(&self, names: &[&str]) {
        for ((name, _), taken) in self.list.iter().zip(&self.taken) {
            if names.contains(&name.as_str()) {
                taken.set(true);
            }
        }
    }

    /// Reads every attribute of `e`. A malformed attribute (`size=`) or one
    /// given twice is an XML error, as tinyxml2's `XML_ERROR_PARSING_ATTRIBUTE`
    /// is in MuJoCo (measured).
    fn new(e: &BytesStart) -> Result<Self> {
        let element = String::from_utf8_lossy(e.name().as_ref()).into_owned();
        let mut list = Vec::new();
        for attr in e.attributes() {
            let attr = attr.map_err(MjcfError::xml)?;
            let raw = std::str::from_utf8(&attr.value).map_err(MjcfError::xml)?;
            list.push((
                String::from_utf8_lossy(attr.key.as_ref()).into_owned(),
                unescape(raw),
            ));
        }
        let taken = list.iter().map(|_| Cell::new(false)).collect();
        Ok(Self {
            element,
            list,
            taken,
            taken_at: None,
            shared: false,
        })
    }

    /// The element's tag.
    pub(super) fn element(&self) -> &str {
        &self.element
    }

    /// The attribute's text, as written but for its entities.
    pub(super) fn text(&self, name: &str) -> Option<&str> {
        // What the element does not take at the read's path reads as absent:
        // the schema refused it before the parser ran, but in a frame's
        // subtree. A reader of one
        // element that asks for one reads it nowhere: the guard's other
        // direction (book L47; ledger L489) flags it in a debug build.
        if let Some(at) = &self.taken_at
            && !at.takes(name)
        {
            debug_assert!(
                self.shared,
                "<{}> asks for '{name}', which MuJoCo 3.5.0's schema does not take there",
                self.element
            );
            return None;
        }
        let i = self.list.iter().position(|(key, _)| key == name)?;
        self.taken[i].set(true);
        Some(self.list[i].1.as_str())
    }

    /// The attribute's text, owned.
    pub(super) fn string(&self, name: &str) -> Option<String> {
        self.text(name).map(str::to_owned)
    }

    /// A keyword, as MuJoCo's `MapValue` (`xml_util.cc`) reads it: the whole
    /// text, untrimmed and case-sensitive, must be one `parse` knows; any other
    /// text, the empty string included, is an invalid keyword.
    pub(super) fn keyword<T>(
        &self,
        name: &str,
        parse: impl Fn(&str) -> Option<T>,
    ) -> Result<Option<T>> {
        let Some(text) = self.text(name) else {
            return Ok(None);
        };
        parse(text)
            .map(Some)
            .ok_or_else(|| MjcfError::invalid_keyword(&self.element, name, text))
    }

    /// A keyword checked as [`Attrs::keyword`] checks it and kept as written,
    /// for a field the builder converts.
    pub(super) fn keyword_text<T>(
        &self,
        name: &str,
        parse: impl Fn(&str) -> Option<T>,
    ) -> Result<Option<String>> {
        self.keyword(name, |text| parse(text).map(|_| text.to_owned()))
    }

    /// Keywords written apart by spaces, as MuJoCo's `MapValues`
    /// (`xml_util.cc:952-984`) reads them: each one `known` holds, none
    /// twice, met in the order written; no keyword (an empty text, or spaces)
    /// is the attribute absent.
    pub(super) fn keywords(&self, name: &str, known: &[&str]) -> Result<Option<Vec<String>>> {
        let Some(text) = self.text(name) else {
            return Ok(None);
        };
        let mut found: Vec<String> = Vec::new();
        for word in text.split(is_c_space).filter(|w| !w.is_empty()) {
            if found.iter().any(|f| f == word) {
                return Err(MjcfError::invalid_value(
                    &self.element,
                    name,
                    format!("duplicate keyword: '{word}'"),
                ));
            }
            if !known.contains(&word) {
                return Err(MjcfError::invalid_keyword(&self.element, name, word));
            }
            found.push(word.to_owned());
        }
        Ok((!found.is_empty()).then_some(found))
    }

    /// Whether the attribute is written.
    pub(super) fn has(&self, name: &str) -> bool {
        self.text(name).is_some()
    }

    /// A boolean, MuJoCo's `bool_map` keyword: exactly `false` or `true`.
    pub(super) fn boolean(&self, name: &str) -> Result<Option<bool>> {
        self.keyword(name, |s| match s {
            "false" => Some(false),
            "true" => Some(true),
            _ => None,
        })
    }

    /// MuJoCo's `TFAuto_map` keyword: exactly `false`, `true` or `auto`.
    pub(super) fn tf_auto(&self, name: &str) -> Result<Option<TfAuto>> {
        self.keyword(name, TfAuto::from_str)
    }

    /// The attribute's numbers, any count; `None` when absent or empty.
    pub(super) fn vector(&self, name: &str) -> Result<Option<Vec<f64>>> {
        let Some(text) = self.text(name) else {
            return Ok(None);
        };
        let values = text
            .split(is_c_space)
            .filter(|t| !t.is_empty())
            .map(|t| self.real_token(name, t))
            .collect::<Result<Vec<_>>>()?;
        Ok((!values.is_empty()).then_some(values))
    }

    /// Exactly `N` numbers.
    pub(super) fn array<const N: usize>(&self, name: &str) -> Result<Option<[f64; N]>> {
        let Some(values) = self.vector(name)? else {
            return Ok(None);
        };
        <[f64; N]>::try_from(values.as_slice())
            .map(Some)
            .map_err(|_| self.wrong_count(name, ValueCount::Exactly(N), values.len()))
    }

    /// One number.
    pub(super) fn real(&self, name: &str) -> Result<Option<f64>> {
        Ok(self.array::<1>(name)?.map(|[x]| x))
    }

    /// Exactly three numbers.
    pub(super) fn vec3(&self, name: &str) -> Result<Option<Vector3<f64>>> {
        Ok(self.array::<3>(name)?.map(Vector3::from))
    }

    /// Exactly four numbers.
    pub(super) fn vec4(&self, name: &str) -> Result<Option<Vector4<f64>>> {
        Ok(self.array::<4>(name)?.map(Vector4::from))
    }

    /// A quaternion, as MuJoCo's `ReadQuat` reads one (`xml_util.cc:834-844`):
    /// exactly four numbers, not all zero (measured: "zero quaternion is not
    /// allowed").
    pub(super) fn quat(&self, name: &str) -> Result<Option<Vector4<f64>>> {
        let Some(q) = self.vec4(name)? else {
            return Ok(None);
        };
        if q.iter().all(|&x| x == 0.0) {
            return Err(MjcfError::invalid_value(
                &self.element,
                name,
                "zero quaternion is not allowed",
            ));
        }
        Ok(Some(q))
    }

    /// At most one orientation, as MuJoCo's `ReadAlternative` counts them
    /// (`xml_base.cc:54-77`): `quat` when it is written, even empty, and
    /// `axisangle`, `xyaxes`, `zaxis` and `euler` when they hold a value
    /// (measured: `quat="" euler="0 0 30"` is refused, `quat="1 0 0 0"
    /// euler=""` loads). Each alternative is read first, in that order and
    /// with its count, so a malformed one is its own error, on an element
    /// whose alternatives sim-mjcf does not otherwise read too (measured:
    /// `euler="b" xyaxes="a"` is a bad xyaxes). Returns whether one is
    /// written.
    pub(super) fn one_orientation(&self) -> Result<bool> {
        let mut given = Vec::new();
        if self.has("quat") {
            given.push("quat");
        }
        if self.array::<4>("axisangle")?.is_some() {
            given.push("axisangle");
        }
        if self.array::<6>("xyaxes")?.is_some() {
            given.push("xyaxes");
        }
        if self.array::<3>("zaxis")?.is_some() {
            given.push("zaxis");
        }
        if self.array::<3>("euler")?.is_some() {
            given.push("euler");
        }
        if given.len() > 1 {
            return Err(MjcfError::conflicting(&self.element, &given));
        }
        Ok(!given.is_empty())
    }

    /// One up to `N` numbers (MuJoCo's `exact = false`).
    pub(super) fn prefix<const N: usize>(&self, name: &str) -> Result<Option<Prefix<N>>> {
        let Some(values) = self.vector(name)? else {
            return Ok(None);
        };
        Prefix::new(&values)
            .map(Some)
            .ok_or_else(|| self.wrong_count(name, ValueCount::AtMost(N), values.len()))
    }

    /// One integer, as MuJoCo's `ReadAttrInt` reads it: spaces around it and a
    /// sign are taken; empty text, a fraction, an exponent or a value outside
    /// `i32` is a bad number, as MuJoCo's "problem reading attribute", and a
    /// second number a wrong count (measured).
    pub(super) fn int(&self, name: &str) -> Result<Option<i32>> {
        let Some(text) = self.text(name) else {
            return Ok(None);
        };
        let tokens: Vec<&str> = text.split(is_c_space).filter(|t| !t.is_empty()).collect();
        match tokens.as_slice() {
            [] => Err(self.bad_number(name, text)),
            [token] => token
                .parse::<i32>()
                .map(Some)
                .map_err(|_| self.bad_number(name, token)),
            _ => Err(self.wrong_count(name, ValueCount::Exactly(1), tokens.len())),
        }
    }

    /// Integers, any count, as MuJoCo's `ReadAttr` reads them (`strtol`): `None`
    /// when absent or empty; a value outside `i32` is out of range.
    pub(super) fn int_vector(&self, name: &str) -> Result<Option<Vec<i32>>> {
        let Some(text) = self.text(name) else {
            return Ok(None);
        };
        let values = text
            .split(is_c_space)
            .filter(|t| !t.is_empty())
            .map(|t| {
                t.parse::<i32>().map_err(|e| match e.kind() {
                    IntErrorKind::PosOverflow | IntErrorKind::NegOverflow => {
                        MjcfError::out_of_range_in(&self.element, name, t)
                    }
                    _ => self.bad_number(name, t),
                })
            })
            .collect::<Result<Vec<_>>>()?;
        Ok((!values.is_empty()).then_some(values))
    }

    /// Exactly `N` integers, read as [`Attrs::int_vector`].
    pub(super) fn int_array<const N: usize>(&self, name: &str) -> Result<Option<[i32; N]>> {
        let Some(values) = self.int_vector(name)? else {
            return Ok(None);
        };
        <[i32; N]>::try_from(values.as_slice())
            .map(Some)
            .map_err(|_| self.wrong_count(name, ValueCount::Exactly(N), values.len()))
    }

    fn real_token(&self, name: &str, token: &str) -> Result<f64> {
        let x: f64 = token.parse().map_err(|_| {
            if names_nan_with_payload(token) {
                MjcfError::non_finite(&self.element, name, f64::NAN)
            } else {
                self.bad_number(name, token)
            }
        })?;
        if x.is_finite() {
            let underflows = x.abs() < f64::MIN_POSITIVE && mantissa_is_nonzero(token);
            if underflows {
                return Err(MjcfError::out_of_range_in(&self.element, name, token));
            }
            if read_as_float(&self.element, name) {
                return as_a_float(token)
                    .map(f64::from)
                    .ok_or_else(|| MjcfError::out_of_range_in(&self.element, name, token));
            }
            return Ok(x);
        }
        // A literal that overflows (`1e400`) is MuJoCo's "number is too large";
        // a written NaN or infinity, which MuJoCo loads, is refused
        // (D-NONFINITE).
        if x.is_infinite() && !names_infinity(token) {
            return Err(MjcfError::out_of_range_in(&self.element, name, token));
        }
        Err(MjcfError::non_finite(&self.element, name, x))
    }

    pub(super) fn bad_number(&self, name: &str, value: &str) -> MjcfError {
        MjcfError::bad_number_in(&self.element, name, value)
    }

    pub(super) fn wrong_count(&self, name: &str, expected: ValueCount, found: usize) -> MjcfError {
        MjcfError::wrong_count_in(&self.element, name, expected, found)
    }
}

/// A `maxhullvert` as MuJoCo's reader takes it (`xml_native_reader.cc:1584-1587`):
/// `-1` (no limit) or at least 4, kept as written; any other value an error.
pub fn parse_maxhullvert(n: i32) -> Result<i32> {
    if n == -1 || n >= 4 {
        Ok(n)
    } else {
        Err(MjcfError::invalid_value(
            "mesh",
            "maxhullvert",
            "maxhullvert must be larger than 3",
        ))
    }
}

/// The verdict on child `tag` of the element at schema path `parent`, which no
/// arm of its reader takes. Where MuJoCo 3.5.0's schema takes it there, this
/// crate does not read it: refused rather than dropped without a word (book
/// L47; registry `D-UNREAD-ELEMENT`). Where it does not, the element is in a
/// frame's subtree, which the schema does not check: MuJoCo's reader refuses
/// a body's or a frame's unknown child ("unrecognized model element", ledger
/// L490) and passes over any other element's (`None`; measured: a composite's,
/// a flexcomp's, a geom's, a site's and a joint's).
pub(super) fn unread_child(parent: &str, tag: &[u8]) -> Option<MjcfError> {
    unread_child_of(parent, parent.rsplit('/').next().unwrap_or(parent), tag)
}

/// [`unread_child`], its words naming the parent `parent_tag`: the world
/// body's children are a body's, the element `<worldbody>` (review RA-3).
pub(super) fn unread_child_of(parent: &str, parent_tag: &str, tag: &[u8]) -> Option<MjcfError> {
    let tag = String::from_utf8_lossy(tag);
    match super::schema::takes_child(parent, &tag) {
        Some(true) => Some(MjcfError::unsupported(format!(
            "<{tag}> in <{parent_tag}> (registry D-UNREAD-ELEMENT)"
        ))),
        Some(false) if matches!(parent, "mujoco/body" | "mujoco/body/frame") => {
            Some(MjcfError::unknown_element(tag, parent_tag))
        }
        Some(false) => None,
        None => Some(MjcfError::xml(format!(
            "no element at schema path {parent} (an internal error)"
        ))),
    }
}

/// A child element kept to be read after the reader has passed it, as MuJoCo
/// 3.5.0 reads some elements' children in its own order: its start tag, and
/// where it is, so that an error reading it names it.
pub(super) struct Kept {
    element: BytesStart<'static>,
    at: u64,
}

impl Kept {
    /// `e`, the element `reader` has just read.
    pub(super) fn new<R>(e: &BytesStart, reader: &Reader<R>) -> Self {
        Self {
            element: e.clone().into_owned(),
            at: reader.buffer_position(),
        }
    }

    /// The element read by `read`, an error it raises named at the element.
    pub(super) fn read<T>(&self, read: impl FnOnce(&BytesStart) -> Result<T>) -> Result<T> {
        read(&self.element).map_err(|e| e.with_location_if_unknown(Location::position(self.at)))
    }
}

/// Read past an element just opened, children and all, to its end tag. A
/// self-closing element (`empty`: its event was [`Event::Empty`]) was the
/// whole element, so nothing is read.
pub(super) fn skip_element<R: BufRead>(
    reader: &mut Reader<R>,
    name: &[u8],
    empty: bool,
) -> Result<()> {
    if empty {
        return Ok(());
    }
    let mut buf = Vec::new();
    let mut depth = 1;

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) if e.name().as_ref() == name => {
                depth += 1;
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == name => {
                depth -= 1;
                if depth == 0 {
                    break;
                }
            }
            Ok(Event::Eof) => return Err(MjcfError::eof_in(String::from_utf8_lossy(name))),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok(())
}
