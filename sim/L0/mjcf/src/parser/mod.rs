//! MJCF XML parser.
//!
//! Parses MJCF XML into the intermediate representation types.

mod actuator;
mod asset;
mod attrs;
pub use attrs::unescape;
mod body;
mod classes;
mod composite;
mod contact;
mod custom;
pub use custom::OBJECT_TYPES;
mod defaults;
mod deformable;
mod equality;
mod extension;
mod flexcomp;
mod keyframe;
mod mesh_builtin;
mod options;
mod schema;
mod sensor;
mod tendon;
mod view;

pub use actuator::check_targets;
pub use attrs::is_c_space;
pub use attrs::parse_maxhullvert;
pub use attrs::read_as_float;
pub use schema::{check_attributes, takes_attribute_at};
pub use view::{check_gridlayout, unknown_texture_role};

#[cfg(test)]
mod tests;

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::io::BufRead;

use crate::error::{Location, MjcfError, Result};

use crate::types::{EqualityKind, MjcfModel, MjcfSkin};

use self::actuator::parse_actuators;
use self::asset::parse_asset;
use self::attrs::{Attrs, skip_element, unread_child};
use self::body::parse_worldbody;
use self::contact::parse_contact;
use self::custom::parse_custom;
use self::defaults::parse_default;
use self::deformable::parse_deformable;
use self::equality::parse_equality;
use self::extension::parse_extension;
use self::keyframe::parse_keyframes;
use self::options::{
    SizeSeen, parse_compiler, parse_option, parse_size_attrs, parse_statistic_attrs, parse_visual,
};
use self::sensor::parse_sensors;
use self::tendon::parse_tendons;

/// Parse an MJCF string into a model.
///
/// An `<include>` in it may open a file anywhere the process may read — by an
/// absolute path, or through `..` — as MuJoCo 3.5.0's does
/// ([`crate::load_model`]).
///
/// # Errors
///
/// Returns an error if MuJoCo 3.5.0's XML reader refuses the document
/// ([`crate::xml`], in its words), its root is not `<mujoco>` (MuJoCo's
/// loader's words; `mujoco` in another case the schema's fault, `<robot>` not
/// supported), an `<include>` MuJoCo refuses (the text read as a model file
/// named `model_.xml` in the process's working directory, from which its
/// includes are opened, as MuJoCo 3.5.0's `MjSpec.from_string` reads it), it
/// breaks MuJoCo 3.5.0's schema (an element or attribute it does not take,
/// this crate's extensions aside, or an element it takes once written twice;
/// `parser/schema`), or is missing required elements.
pub fn parse_mjcf_str(xml: &str) -> Result<MjcfModel> {
    crate::stack::on_large_stack(|| parse_mjcf_unwrapped(xml))
}

/// [`parse_mjcf_str`]'s work, on the caller's stack.
pub fn parse_mjcf_unwrapped(xml: &str) -> Result<MjcfModel> {
    crate::builder::parse_model_text(xml)
}

/// A root named `mujoco` in another case (`MUJOCO`), which MuJoCo 3.5.0's
/// loader reads as MJCF and its schema refuses ("Schema violation:
/// unrecognized element"), refused at its line in `xml` (the text the reader
/// gives, [`crate::xml::XmlRead::text`]: its first `<` is the root's).
pub fn other_case_root(xml: &str, name: &str) -> MjcfError {
    MjcfError::document(format!("unrecognized element <{name}>"))
        .at(locate(xml, xml.find('<').unwrap_or(0)))
}

/// MuJoCo 3.5.0's loader's root rule (`xml.cc`, `SpecFromXML`): a document's
/// root is read as MJCF when its name is `mujoco` in any case — another case is
/// refused after the includes are expanded ([`other_case_root`]), as MuJoCo's
/// schema refuses it — and as URDF when it is `robot`, which this crate
/// refuses as not supported (registry D-MJCF-URDF-ROOT: sim-urdf reads it); any
/// other root ("Unrecognized XML model type: '…'", MuJoCo's words without the
/// `XML Error: ` prefix its `mjXError` adds), and none ("XML root element not
/// found"), is refused in MuJoCo's words.
pub fn check_root(read: &crate::xml::XmlRead) -> Result<()> {
    match read.root() {
        None => Err(MjcfError::document("XML root element not found")),
        Some(root) if root.eq_ignore_ascii_case("mujoco") => Ok(()),
        Some(root) if root.eq_ignore_ascii_case("robot") => Err(MjcfError::unsupported(format!(
            "a URDF document (root <{root}>), which MuJoCo 3.5.0 reads as URDF: sim-urdf reads it"
        ))
        .at(locate(read.text(), read.text().find('<').unwrap_or(0)))),
        Some(root) => Err(MjcfError::document(crate::xml::cut_as_mujoco(&format!(
            "Unrecognized XML model type: '{root}'"
        )))),
    }
}

/// A document MuJoCo 3.5.0's XML reader accepted, its root `<mujoco>`, as
/// [`crate::xml::XmlRead::text`] gives it: its schema checked, then read.
pub fn parse_read(xml: &str) -> Result<MjcfModel> {
    schema::check(xml, &|offset| locate(xml, offset))?;
    let mut reader = Reader::from_str(xml);
    reader.config_mut().trim_text(true);
    let locate_at = |position: u64| locate(xml, offset_of(position, xml));
    // Read only when the reader refuses the document: one that reads is read
    // as it would be without it.
    let class_before = |section: &[u8], position: u64| {
        classes::ClassLookups::scan(xml)
            .unknown_before(section, offset_of(position, xml))
            .map(|class| MjcfError::unknown_class(class.name).at(locate(xml, class.tag_end)))
    };
    parse_mjcf_reader(&mut reader, &locate_at, &class_before).map_err(|e| {
        // An error quick-xml raises (MuJoCo's XML reader accepted the text:
        // a fault of this crate's reading) stops the reader where it was
        // found, so it is named there; an element read after the reader
        // passed it, at the position kept for it; any other error was raised
        // after the reader read the element it is about.
        let at = match reader.error_position() {
            0 => locate(xml, offset_of(reader.buffer_position(), xml)),
            p => locate_syntax_error(xml, p),
        };
        e.at_reader_position(locate_at).with_location_if_unknown(at)
    })
}

/// Where byte `offset` of `xml` falls: the line of the last element that
/// starts before it, and the path of elements open at that element (the root
/// `<mujoco>` left out, the last eight kept).
pub fn locate_element(xml: &str, offset: usize) -> Location {
    locate(xml, offset)
}

/// [`locate_element`].
fn locate(xml: &str, offset: usize) -> Location {
    let (end, _, last) = scan_to(xml, offset);
    let Some((before, path)) = last else {
        return Location::parsed(line_at(xml, end), String::new());
    };
    let tag = xml[before..end].find('<').map_or(before, |i| before + i);
    Location::parsed(line_at(xml, tag), show_path(&path))
}

/// Where a syntax error the XML reader raised at byte `position` of `xml` is:
/// that byte's line, and the path of elements open there.
pub fn locate_syntax_error(xml: &str, position: u64) -> Location {
    let (end, open, _) = scan_to(xml, offset_of(position, xml));
    Location::parsed(line_at(xml, end), show_path(&open))
}

/// A reader's byte position as an offset into `xml`.
fn offset_of(position: u64, xml: &str) -> usize {
    usize::try_from(position).unwrap_or(xml.len())
}

/// `xml` read up to byte `offset` (moved back to a character boundary): that
/// end, the elements open there, and the last element begun before it with
/// its start and the path of elements to it.
fn scan_to(xml: &str, offset: usize) -> (usize, Vec<String>, Option<(usize, Vec<String>)>) {
    let mut end = offset.min(xml.len());
    while !xml.is_char_boundary(end) {
        end -= 1;
    }
    let mut reader = Reader::from_str(&xml[..end]);
    let mut open: Vec<String> = Vec::new();
    let mut last: Option<(usize, Vec<String>)> = None;
    loop {
        let before = usize::try_from(reader.buffer_position()).unwrap_or(end);
        match reader.read_event() {
            Ok(Event::Start(e)) => {
                open.push(segment(&e));
                last = Some((before, open.clone()));
            }
            Ok(Event::Empty(e)) => {
                let mut path = open.clone();
                path.push(segment(&e));
                last = Some((before, path));
            }
            Ok(Event::End(_)) => {
                open.pop();
            }
            Ok(Event::Eof) | Err(_) => break,
            Ok(_) => {}
        }
    }
    (end, open, last)
}

/// A path of elements, the root `<mujoco>` left out and the last eight kept.
fn show_path(path: &[String]) -> String {
    let path: Vec<&str> = path
        .iter()
        .map(String::as_str)
        .skip_while(|s| *s == "mujoco")
        .collect();
    if path.len() > 8 {
        format!("… > {}", path[path.len() - 8..].join(" > "))
    } else {
        path.join(" > ")
    }
}

/// An element's tag, with its name when it has one (`body 'a'`).
fn segment(e: &BytesStart) -> String {
    let tag = String::from_utf8_lossy(e.name().as_ref()).into_owned();
    match Attrs::peek(e).ok().and_then(|a| a.string("name")) {
        Some(name) => format!("{tag} '{name}'"),
        None => tag,
    }
}

/// The 1-based line of byte `offset`.
fn line_at(xml: &str, offset: usize) -> usize {
    xml[..offset].matches('\n').count() + 1
}

/// Parse MJCF from a reader; `locate_at` locates a reader position, and
/// `class_before` gives the class [`parse_mujoco`] names before a fault.
fn parse_mjcf_reader<R: BufRead>(
    reader: &mut Reader<R>,
    locate_at: &dyn Fn(u64) -> Location,
    class_before: &dyn Fn(&[u8], u64) -> Option<MjcfError>,
) -> Result<MjcfModel> {
    let mut buf = Vec::new();
    // The text holds the root alone (`crate::xml::XmlRead::text`), and the
    // schema check took its name: the first element read is the `<mujoco>`.
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let empty = matches!(event, Event::Empty(_));
                return parse_mujoco(reader, e, empty, locate_at, class_before);
            }
            Ok(Event::Eof) => return Err(MjcfError::xml("no root element read")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
}

/// Parse the mujoco root element and its children (`empty`: it closed
/// itself, so the model is empty, as MuJoCo 3.5.0 loads it). MuJoCo's reader
/// reads every `<compiler>`, then every `<option>`, then every `<size>`,
/// then every `<visual>`, before any other section
/// (`xml_native_reader.cc:990-1010`): the first fault in a `<size>` is kept,
/// located at its `<size>` (`locate_at`, a reader position), and so is the
/// first in a `<visual>`, located at its child; each is returned once the
/// document is read, or in place of a later fault outside `<compiler>` and
/// `<option>`, the `<size>`'s before the `<visual>`'s. An actuator's
/// transmission fault (`actuator::parse_actuators`) is held too, returned
/// once the document is read, after the `<size>`'s and the `<visual>`'s, or
/// in place of a later fault MuJoCo's reader does not meet first: one in a
/// section it reads after the actuators, or one its reader does not make
/// (`reader_makes`) unless a class it looks up there comes first.
/// Of a fault in another section and one in a section written after it that
/// MuJoCo reads first (a camera's in `<worldbody>` before a `<default>`'s),
/// this crate names the first written (ledger L353). In place of a fault in
/// any other section, the first class MuJoCo's reader looks up before it
/// that no `<default>` makes is named (`class_before`: the section and the
/// reader's position at the fault in, that class's refusal out;
/// [`classes`]), as MuJoCo's reader looks a class up before the element's
/// attributes and its sections in its own order (ledgers L353, L506) — none
/// where a `<default>` holds a fault of its own MuJoCo meets first
/// (`classes::ClassLookups::unknown_before`).
fn parse_mujoco<R: BufRead>(
    reader: &mut Reader<R>,
    start: &BytesStart,
    empty: bool,
    locate_at: &dyn Fn(u64) -> Location,
    class_before: &dyn Fn(&[u8], u64) -> Option<MjcfError>,
) -> Result<MjcfModel> {
    // A model without a `model` attribute takes MuJoCo 3.5.0's default name
    // (`user_model.cc:158`); `model=""` names it "" (measured).
    let name = Attrs::read(start, "mujoco", |a| {
        Ok(a.string("model")
            .unwrap_or_else(|| crate::types::DEFAULT_MODEL_NAME.to_string()))
    })?;
    let mut model = MjcfModel::new(name);
    if empty {
        return Ok(model);
    }
    let mut buf = Vec::new();
    let mut size_fault: Option<MjcfError> = None;
    // What the `<size>` elements read so far wrote of the arena's sizes
    // (`parse_size_attrs`).
    let mut size_seen = SizeSeen::default();
    // The first fault in a `<visual>`, held as a `<size>`'s is.
    let mut visual_fault: Option<MjcfError> = None;
    // The first fault of an actuator's transmission checks
    // (`actuator::parse_actuators`), held: MuJoCo's reader reads the sections
    // `read_before_actuators` names first, so a fault in one written after
    // the `<actuator>` is named in its place; any other gives way to it.
    let mut actuator_fault: Option<MjcfError> = None;
    let mut transmission: Option<(MjcfError, u64)> = None;
    // The `<deformable>` skins, which MuJoCo's reader takes after every
    // `<asset>` (`xml_native_reader.cc:1034-1047`): its list holds them after
    // the `<asset>` skins, whatever the document's order.
    let mut deformable_skins = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            // A self-closing section is the same section with no children, so
            // one arm reads both forms (MuJoCo's reader does not tell them apart).
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                let section = e.name();
                if section.as_ref() == b"size" {
                    if let Err(fault) = parse_size_attrs(e, &mut model, &mut size_seen)
                        && size_fault.is_none()
                    {
                        let at = locate_at(reader.buffer_position());
                        size_fault = Some(fault.with_location_if_unknown(at));
                    }
                    skip_element(reader, b"size", child_empty)?;
                } else if section.as_ref() == b"visual" {
                    let fault = parse_visual(reader, child_empty, locate_at)?;
                    visual_fault = visual_fault.or(fault);
                } else {
                    let read = parse_section(
                        reader,
                        e,
                        child_empty,
                        &mut model,
                        &mut deformable_skins,
                        &mut transmission,
                    );
                    if let Some((fault, at)) = transmission.take() {
                        actuator_fault.get_or_insert_with(|| {
                            class_before(b"actuator", at).unwrap_or_else(|| {
                                fault.with_location_if_unknown(Location::position(at))
                            })
                        });
                    }
                    if let Err(error) = read {
                        let read_first = matches!(section.as_ref(), b"compiler" | b"option");
                        let class = class_before(section.as_ref(), reader.buffer_position());
                        // A held transmission fault gives way to a later one
                        // only where MuJoCo's reader meets it first: in a
                        // section it reads before the actuators, a fault its
                        // reader makes, or a class it looks up there.
                        let yields = read_before_actuators(section.as_ref())
                            && (class.is_some() || reader_makes(&error));
                        return Err(match (size_fault.or(visual_fault), actuator_fault) {
                            (Some(fault), _) if !read_first => fault,
                            (_, Some(fault)) if !yields => fault,
                            _ => class.unwrap_or(error),
                        });
                    }
                }
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"mujoco" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("mujoco")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    model.skins.extend(deformable_skins);
    size_fault
        .or(visual_fault)
        .or(actuator_fault)
        .map_or(Ok(model), Err)
}

/// Whether MuJoCo 3.5.0's reader reads `section` before the actuators
/// (`mjXReader::Parse`, `xml_native_reader.cc:990-1057`); a `<size>` and a
/// `<visual>`, which it reads before them too, are held apart
/// ([`parse_mujoco`]).
fn read_before_actuators(section: &[u8]) -> bool {
    matches!(
        section,
        b"compiler"
            | b"option"
            | b"statistic"
            | b"default"
            | b"extension"
            | b"custom"
            | b"asset"
            | b"contact"
            | b"deformable"
            | b"equality"
            | b"tendon"
    )
}

/// Whether MuJoCo 3.5.0's reader makes `fault`, which this crate's parser
/// met: not this crate's own refusals (a non-finite value,
/// `D-NONFINITE`; what it does not take, `D-*`), nor a fault MuJoCo makes
/// only as it compiles (an element's spring length that does not increase,
/// read with no check at `xml_native_reader.cc:2269`).
fn reader_makes(fault: &MjcfError) -> bool {
    match fault {
        MjcfError::NonFinite { .. } | MjcfError::Unsupported { .. } => false,
        MjcfError::InvalidValue { attribute, .. } => attribute != "springlength",
        _ => true,
    }
}

/// One section of the root, other than `<size>`, read onto `model`
/// (`empty`: it closed itself); a `<deformable>` section's skins onto
/// `deformable_skins`, an `<actuator>`'s transmission fault with the reader's
/// position at it onto `transmission`.
fn parse_section<R: BufRead>(
    reader: &mut Reader<R>,
    e: &BytesStart,
    empty: bool,
    model: &mut MjcfModel,
    deformable_skins: &mut Vec<MjcfSkin>,
    transmission: &mut Option<(MjcfError, u64)>,
) -> Result<()> {
    match e.name().as_ref() {
        b"option" => {
            parse_option(reader, e, &mut model.option, empty)?;
        }
        b"compiler" => {
            parse_compiler(reader, e, &mut model.compiler, empty)?;
        }
        b"default" => {
            let defaults = parse_default(reader, e, None, empty)?;
            model.defaults.extend(defaults);
        }
        b"asset" => {
            let assets = parse_asset(reader, empty)?;
            model.meshes.extend(assets.meshes);
            model.hfields.extend(assets.hfields);
            model.skins.extend(assets.skins);
            model.textures.extend(assets.textures);
            model.materials.extend(assets.materials);
        }
        b"worldbody" => {
            // MuJoCo 3.5.0's reader refuses any attribute of the world body
            // (`xml_native_reader.cc:3508`; ledger L251).
            if e.attributes().next().is_some() {
                return Err(MjcfError::invalid_model(
                    "World body cannot have attributes",
                ));
            }
            let wb = parse_worldbody(reader, empty)?;
            // Merge: append its children, geoms, sites, frames, composites and
            // flexcomps, and their order, to the existing worldbody's
            model.worldbody.children.extend(wb.children);
            model.worldbody.geoms.extend(wb.geoms);
            model.worldbody.sites.extend(wb.sites);
            model.worldbody.joints.extend(wb.joints);
            model.worldbody.frames.extend(wb.frames);
            model.worldbody.composites.extend(wb.composites);
            model.worldbody.flexcomps.extend(wb.flexcomps);
            model.worldbody.items.extend(wb.items);
            model.worldbody.cameras.extend(wb.cameras);
            model.worldbody.lights.extend(wb.lights);
        }
        b"actuator" => {
            let (actuators, fault) = parse_actuators(reader, empty)?;
            model.actuators.extend(actuators);
            *transmission = fault;
        }
        b"equality" => {
            let eq = parse_equality(reader, empty)?;
            // Offset order indices before merging (indices are relative
            // to the parsed block's vecs, but must reference positions
            // in the merged vecs).
            let co = model.equality.connects.len();
            let wo = model.equality.welds.len();
            let jo = model.equality.joints.len();
            let do_ = model.equality.distances.len();
            let to = model.equality.tendons.len();
            let fo = model.equality.flexes.len();
            for &(kind, idx) in &eq.order {
                let offset_idx = match kind {
                    EqualityKind::Connect => idx + co,
                    EqualityKind::Weld => idx + wo,
                    EqualityKind::Joint => idx + jo,
                    EqualityKind::Distance => idx + do_,
                    EqualityKind::Tendon => idx + to,
                    EqualityKind::Flex => idx + fo,
                };
                model.equality.order.push((kind, offset_idx));
            }
            model.equality.connects.extend(eq.connects);
            model.equality.welds.extend(eq.welds);
            model.equality.joints.extend(eq.joints);
            model.equality.distances.extend(eq.distances);
            model.equality.tendons.extend(eq.tendons);
            model.equality.flexes.extend(eq.flexes);
        }
        b"deformable" => {
            let (skins, flex) = parse_deformable(reader, empty)?;
            deformable_skins.extend(skins);
            model.flex.extend(flex);
        }
        b"tendon" => {
            let tendons = parse_tendons(reader, empty)?;
            model.tendons.extend(tendons);
        }
        b"sensor" => {
            let sensors = parse_sensors(reader, empty)?;
            model.sensors.extend(sensors);
        }
        b"contact" => {
            let ct = parse_contact(reader, empty)?;
            model.contact.pairs.extend(ct.pairs);
            model.contact.excludes.extend(ct.excludes);
        }
        b"keyframe" => {
            let kfs = parse_keyframes(reader, empty)?;
            model.keyframes.extend(kfs);
        }
        b"extension" => {
            let ext = parse_extension(reader, empty)?;
            model.extensions.push(ext);
        }
        b"custom" => parse_custom(reader, empty, model)?,
        // The schema takes any number, with no children.
        b"statistic" => {
            parse_statistic_attrs(e, &mut model.statistic)?;
            skip_element(reader, b"statistic", empty)?;
        }
        // MuJoCo 3.5.0's reader reads the world body by its name; a <body> or a
        // <frame> at the top passes its schema as the body node and is not
        // read (measured: it loads with neither body nor geom).
        tag @ (b"body" | b"frame") => skip_element(reader, tag, empty)?,
        other => {
            if let Some(error) = unread_child("mujoco", other) {
                return Err(error);
            }
            skip_element(reader, other, empty)?;
        }
    }
    Ok(())
}
