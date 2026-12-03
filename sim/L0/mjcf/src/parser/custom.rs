//! `<custom>`: its numerics, texts and tuples, read as MuJoCo 3.5.0's reader
//! reads them (`mjXReader::Custom`, `xml_native_reader.cc:3024-3149`), each
//! refused where that reader refuses it. Nothing of them reaches the model
//! (registry `D-CUSTOM-NUMERIC-TEXT`); a tuple's elements are looked up as
//! MuJoCo's compiler looks them up (`builder`), and keep the bodies
//! `fusestatic` keeps and the geoms `discardvisual` keeps for one.

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::io::BufRead;

use crate::error::{ElementKind, MjcfError, Result};
use crate::types::{MjcfModel, MjcfNumeric, MjcfText, MjcfTuple, MjcfTupleElement};

use super::attrs::{Attrs, skip_element, unread_child};

/// The object types MuJoCo's `mju_str2Type` knows, each by its exact
/// keyword (`engine_util_misc.c:1430-1532`): a tuple's element names one.
const OBJECT_TYPES: [&str; 25] = [
    "body", "xbody", "joint", "dof", "geom", "site", "camera", "light", "flex", "mesh", "skin",
    "hfield", "texture", "material", "pair", "exclude", "equality", "tendon", "actuator", "sensor",
    "numeric", "text", "tuple", "key", "plugin",
];

/// A `<custom>` section's numerics, texts and tuples, in document order,
/// appended to `model`'s (`empty`: it closed itself, so it has none). A name
/// one of its kind's earlier names repeats is refused as the element is read,
/// before its other attributes, as MuJoCo's `mjs_setName` refuses it (an
/// empty name may repeat).
pub(super) fn parse_custom<R: BufRead>(
    reader: &mut Reader<R>,
    empty: bool,
    model: &mut MjcfModel,
) -> Result<()> {
    if empty {
        return Ok(());
    }
    let mut buf = Vec::new();
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"numeric" => {
                        let numeric =
                            read_numeric(e, |name| model.numerics.iter().any(|n| n.name == name))?;
                        model.numerics.push(numeric);
                        skip_element(reader, b"numeric", child_empty)?;
                    }
                    b"text" => {
                        let text = read_text(e, |name| model.texts.iter().any(|t| t.name == name))?;
                        model.texts.push(text);
                        skip_element(reader, b"text", child_empty)?;
                    }
                    b"tuple" => {
                        let name =
                            read_name(e, "mujoco/custom/tuple", ElementKind::Tuple, |name| {
                                model.tuples.iter().any(|t| t.name == name)
                            })?;
                        model.tuples.push(parse_tuple(reader, name, child_empty)?);
                    }
                    other => {
                        if let Some(error) = unread_child("mujoco/custom", other) {
                            return Err(error);
                        }
                        skip_element(reader, other, child_empty)?;
                    }
                }
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"custom" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("custom")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(())
}

/// An element's `name`, which MuJoCo requires, refused where one of its
/// kind's earlier names (`taken`) repeats it, an empty name excepted.
fn read_name(
    e: &BytesStart,
    path: &str,
    kind: ElementKind,
    taken: impl Fn(&str) -> bool,
) -> Result<String> {
    let name = Attrs::read(e, path, |a| {
        a.pass_over(&["size", "data"]);
        a.string("name")
            .ok_or_else(|| MjcfError::missing_attribute(kind.to_string(), "name"))
    })?;
    if !name.is_empty() && taken(&name) {
        return Err(MjcfError::duplicate_name(kind, name));
    }
    Ok(name)
}

/// A `<numeric>`, as MuJoCo's reader reads it
/// (`xml_native_reader.cc:3036-3067`): its name ([`read_name`]); its `size`,
/// one `int`, 501 ("not given") where unwritten; its `data`, every number read
/// first, then refused where there are more than a size of 0 or above (a
/// negative size, compared as unsigned, bounds none); a size not given takes
/// the data's count; then the size refused outside 1 to 500. Its data is the
/// numbers written, zeros to its size.
fn read_numeric(e: &BytesStart, taken: impl Fn(&str) -> bool) -> Result<MjcfNumeric> {
    let name = read_name(e, "mujoco/custom/numeric", ElementKind::Numeric, taken)?;
    Attrs::read(e, "mujoco/custom/numeric", |a| {
        a.pass_over(&["name"]);
        let mut size = a.int("size")?.unwrap_or(501);
        let data = a.vector("data")?.unwrap_or_default();
        if let Ok(bound) = usize::try_from(size)
            && data.len() > bound
        {
            return Err(a.wrong_count("data", crate::error::ValueCount::AtMost(bound), data.len()));
        }
        if size == 501 {
            size = i32::try_from(data.len()).unwrap_or(i32::MAX);
        }
        let Ok(len) = usize::try_from(size).map(|n| n.min(500)) else {
            return Err(custom_size());
        };
        if !(1..=500).contains(&size) {
            return Err(custom_size());
        }
        let mut values = data;
        values.resize(len, 0.0);
        Ok(MjcfNumeric {
            name: name.clone(),
            data: values,
        })
    })
}

/// MuJoCo's words for a numeric's size outside 1 to 500.
fn custom_size() -> MjcfError {
    MjcfError::invalid_value(
        "numeric",
        "size",
        "custom field size must be between 1 and 500",
    )
}

/// A `<text>`, as MuJoCo's reader reads it (`xml_native_reader.cc:3070-3089`):
/// its name ([`read_name`]), then its `data`, required and refused empty
/// (spaces alone are taken).
fn read_text(e: &BytesStart, taken: impl Fn(&str) -> bool) -> Result<MjcfText> {
    let name = read_name(e, "mujoco/custom/text", ElementKind::Text, taken)?;
    Attrs::read(e, "mujoco/custom/text", |a| {
        a.pass_over(&["name"]);
        let data = a
            .string("data")
            .ok_or_else(|| MjcfError::missing_attribute("text", "data"))?;
        if data.is_empty() {
            return Err(MjcfError::invalid_value(
                "text",
                "data",
                "text field cannot be empty",
            ));
        }
        Ok(MjcfText {
            name: name.clone(),
            data,
        })
    })
}

/// A `<tuple>` named `name`, each `<element>` read as MuJoCo's reader reads
/// it (`xml_native_reader.cc:3092-3142`): its `objtype`, required and one of
/// [`OBJECT_TYPES`] ("unknown object type"); its `objname`, required; its
/// `prm`, one number.
fn parse_tuple<R: BufRead>(reader: &mut Reader<R>, name: String, empty: bool) -> Result<MjcfTuple> {
    let mut tuple = MjcfTuple {
        name,
        elements: Vec::new(),
    };
    if empty {
        return Ok(tuple);
    }
    let mut buf = Vec::new();
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                if e.name().as_ref() == b"element" {
                    let (objtype, objname) = Attrs::read(e, "mujoco/custom/tuple/element", |a| {
                        let objtype = a
                            .string("objtype")
                            .ok_or_else(|| MjcfError::missing_attribute("element", "objtype"))?;
                        if !OBJECT_TYPES.contains(&objtype.as_str()) {
                            return Err(MjcfError::invalid_value(
                                "element",
                                "objtype",
                                "unknown object type",
                            ));
                        }
                        let objname = a
                            .string("objname")
                            .ok_or_else(|| MjcfError::missing_attribute("element", "objname"))?;
                        // Its value, which sim-core keeps nowhere, has no
                        // effect (D-CUSTOM-NUMERIC-TEXT).
                        a.real("prm")?;
                        Ok((objtype, objname))
                    })?;
                    tuple.elements.push(MjcfTupleElement { objtype, objname });
                } else if let Some(error) = unread_child("mujoco/custom/tuple", e.name().as_ref()) {
                    return Err(error);
                }
                skip_element(reader, e.name().as_ref(), child_empty)?;
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"tuple" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("tuple")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(tuple)
}
