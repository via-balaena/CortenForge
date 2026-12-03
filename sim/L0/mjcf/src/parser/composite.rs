//! `<composite>` body parsing.

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::io::BufRead;

use crate::error::{Location, MjcfError, Result, ValueCount};
use crate::keywords;

use crate::types::{
    CompositeGeom, CompositeJoint, CompositeShape, CompositeSite, CompositeType, MjcfComposite,
    MjcfGeomType, MjcfJointType,
};

use super::attrs::{Attrs, Kept, is_c_space, skip_element, unread_child};

// ============================================================================
// Composite parsing
// ============================================================================

/// Parse a `<composite>` element with all its attributes and child elements
/// (`empty`: it closed itself, so it has none). A fault MuJoCo names at the
/// composite is named at it, though its children are read first.
pub(super) fn parse_composite<R: BufRead>(
    reader: &mut Reader<R>,
    e: &BytesStart,
    empty: bool,
) -> Result<MjcfComposite> {
    let at = Location::position(reader.buffer_position());
    read_composite(reader, e, empty, &at).map_err(|e| e.with_location_if_unknown(at))
}

/// [`parse_composite`]'s work; `at` is the composite's place.
fn read_composite<R: BufRead>(
    reader: &mut Reader<R>,
    e: &BytesStart,
    empty: bool,
    at: &Location,
) -> Result<MjcfComposite> {
    Attrs::read(e, "mujoco/body/composite", |a| {
        let prefix = a.string("prefix").unwrap_or_default();

        let comp_type = a
            .keyword("type", keywords::composite_type)?
            .ok_or_else(|| MjcfError::missing_attribute("composite", "type"))?;

        // One up to three counts, the rest 1 (MuJoCo reads three with `exact =
        // false`).
        let mut count = [1, 1, 1];
        if let Some(given) = a.int_vector("count")? {
            if given.len() > 3 {
                return Err(a.wrong_count("count", ValueCount::AtMost(3), given.len()));
            }
            count[..given.len()].copy_from_slice(&given);
        }

        let offset = a.array::<3>("offset")?.unwrap_or([0.0; 3]);
        let quat = a.array::<4>("quat")?.unwrap_or([1.0, 0.0, 0.0, 0.0]);

        let initial = a.string("initial").unwrap_or_else(|| "ball".to_string());

        let size = a
            .prefix::<3>("size")?
            .map_or([1.0, 0.0, 0.0], |size| size.over([1.0, 0.0, 0.0]));

        let curve = if let Some(s) = a.text("curve") {
            parse_curve_shapes(a, s)?
        } else {
            [CompositeShape::Zero; 3]
        };

        let uservert = a.vector("vertex")?.unwrap_or_default();

        let (joint, geom, site, skin_material) = if empty {
            (None, None, None, None)
        } else {
            parse_composite_children(reader, at, comp_type == CompositeType::Particle)?
        };
        // MuJoCo 3.5.0 reads the composite's own `limited` for each `<joint>`
        // child (`OneComposite`, `xml_native_reader.cc:2669`), its schema
        // not taking it: reached only in a frame's subtree. Beside a joint
        // it is refused, which this crate does not read
        // (D-UNREAD-ATTRIBUTE); with none, MuJoCo does not read it either.
        if joint.is_some() && Attrs::peek(e)?.text("limited").is_some() {
            return Err(MjcfError::unsupported(
                "attribute 'limited' on <composite> (registry D-UNREAD-ATTRIBUTE)",
            ));
        }

        Ok(MjcfComposite {
            prefix,
            comp_type,
            count,
            offset,
            quat,
            initial,
            curve,
            size,
            uservert,
            joint,
            geom,
            site,
            skin_material,
        })
    })
}

/// A `<composite>`'s children MuJoCo 3.5.0's `OneComposite` reads, each kept
/// to be read in its order: the first `<skin>`, `<geom>` and `<site>`
/// (`FirstChildElement`, `xml_native_reader.cc:2578`, `:2598`, `:2626`; a
/// later one, which MuJoCo's schema refuses outside a frame, it does not
/// read: fix-diff review FA-2), then every `<joint>` (`:2638-2685`).
#[derive(Default)]
struct Children {
    skin: Option<Kept>,
    geom: Option<Kept>,
    site: Option<Kept>,
    joints: Vec<Kept>,
    /// The refusal of the first child this crate does not take.
    unread: Option<MjcfError>,
}

/// A `<composite>`'s children, up to its end tag, read in `OneComposite`'s
/// order whatever theirs in the document: its skin's material, its geom, its
/// site, then its `<joint kind="main">`; a second joint refused at the
/// composite (`at`), as MuJoCo names it.
fn parse_composite_children<R: BufRead>(
    reader: &mut Reader<R>,
    at: &Location,
    particle: bool,
) -> Result<(
    Option<CompositeJoint>,
    Option<CompositeGeom>,
    Option<CompositeSite>,
    Option<String>,
)> {
    // A fault met keeping them (a child the composite does not take) is
    // named where the reader meets it.
    let children = keep_children(reader)
        .map_err(|e| e.with_location_if_unknown(Location::position(reader.buffer_position())))?;

    // Its skin, its group from 0 to 5: a skin is drawn, not simulated (book
    // L47), and its material is kept for the skin a cable of boxes makes.
    let skin = match children.skin {
        Some(ref skin) => skin.read(|e| {
            Attrs::read(e, "mujoco/body/composite/skin", |a| {
                a.boolean("texcoord")?;
                let material = a.string("material");
                a.vec4("rgba")?;
                a.real("inflate")?;
                a.int("subgrid")?;
                super::deformable::skin_group(a)?;
                Ok(material)
            })
        })?,
        None => None,
    };
    let geom = children
        .geom
        .as_ref()
        .map(|geom| geom.read(parse_composite_geom_attrs))
        .transpose()?;
    let site = children
        .site
        .as_ref()
        .map(|site| site.read(parse_composite_site_attrs))
        .transpose()?;
    let mut joint = None;
    for kept in &children.joints {
        // A particle may have more (`AddDefaultJoint`); MuJoCo then refuses
        // the type as deprecated, as the builder does.
        let second = (joint.is_some() && !particle).then_some(at);
        joint = Some(kept.read(|e| parse_composite_joint_attrs(e, second))?);
    }
    if let Some(error) = children.unread {
        return Err(error);
    }
    Ok((joint, geom, site, skin))
}

/// A `<composite>`'s children, kept up to its end tag ([`Children`]).
fn keep_children<R: BufRead>(reader: &mut Reader<R>) -> Result<Children> {
    let mut children = Children::default();
    let mut buf = Vec::new();
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref child) | Event::Empty(ref child))) => {
                let child_empty = matches!(event, Event::Empty(_));
                let owned = Kept::new(child, reader);
                match child.name().as_ref() {
                    b"skin" => {
                        children.skin.get_or_insert(owned);
                    }
                    b"geom" => {
                        children.geom.get_or_insert(owned);
                    }
                    b"site" => {
                        children.site.get_or_insert(owned);
                    }
                    b"joint" => children.joints.push(owned),
                    // A child this crate does not take, which MuJoCo reads
                    // (a `<plugin>`): refused after the children MuJoCo
                    // checks (review round 1 RA-7), at its place.
                    other => {
                        if children.unread.is_none()
                            && let Some(error) = unread_child("mujoco/body/composite", other)
                        {
                            children.unread = Some(error.with_location_if_unknown(
                                Location::position(reader.buffer_position()),
                            ));
                        }
                    }
                }
                skip_element(reader, child.name().as_ref(), child_empty)?;
            }
            Ok(Event::End(ref end)) if end.name().as_ref() == b"composite" => break,
            Ok(Event::Eof) => {
                return Err(MjcfError::eof_in("composite"));
            }
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(children)
}

/// Parse attributes of a `<composite><site>` child: its `size` over MuJoCo's
/// default 0.005 for each, element-wise (`ReadAttr` with `exact` false), its
/// `group`, `material` and `rgba` (`xml_native_reader.cc`, OneComposite).
fn parse_composite_site_attrs(e: &BytesStart) -> Result<CompositeSite> {
    Attrs::read(e, "mujoco/body/composite/site", |a| {
        Ok(CompositeSite {
            size: a
                .prefix::<3>("size")?
                .map_or([0.005; 3], |size| size.over([0.005; 3])),
            group: a.int("group")?,
            material: a.string("material"),
            rgba: a.array("rgba")?,
        })
    })
}

/// Parse attributes of a `<composite><joint kind="main">` child, in
/// `OneComposite`'s order (`xml_native_reader.cc:2638-2685`). `kind` is
/// required, and `main` is MuJoCo's one kind (`jkind_map`). A second joint
/// of a kind (`second`: the composite's place) is refused at the composite
/// after its kind is read, as MuJoCo's `mjCComposite::AddDefaultJoint`
/// refuses it for every type but the particle, which 3.5.0 no longer makes
/// (`user_composite.cc:91-103`).
fn parse_composite_joint_attrs(
    e: &BytesStart,
    second: Option<&Location>,
) -> Result<CompositeJoint> {
    Attrs::read(e, "mujoco/body/composite/joint", |a| {
        a.keyword("kind", |s| (s == "main").then_some(()))?
            .ok_or_else(|| MjcfError::missing_attribute("joint", "kind"))?;
        if let Some(composite) = second {
            return Err(MjcfError::invalid_value(
                "composite",
                "joint",
                "Only particles are allowed to have multiple joints",
            )
            .at(composite.clone()));
        }
        // A cable's joints take none of these (measured: every model array
        // equal with and without each, `MakeCable` setting each joint's type,
        // `user_composite.cc:421`), but a short key's `qpos`, which MuJoCo
        // pads by the `type` written (`CompositeJoint::joint_type`; fix-diff
        // FA-1). Each is read as MuJoCo's reader reads it, but a NaN or an
        // infinity, which this crate refuses in any number (registry
        // D-NONFINITE; review round 1 RB-3).
        let joint_type = a.keyword("type", MjcfJointType::from_str)?;
        a.array::<3>("axis")?;
        a.prefix::<2>("solreffix")?;
        a.prefix::<5>("solimpfix")?;
        let group = a.int("group")?;
        let (solreflimit, solimplimit) = (a.prefix("solreflimit")?, a.prefix("solimplimit")?);
        let (solreffriction, solimpfriction) =
            (a.prefix("solreffriction")?, a.prefix("solimpfriction")?);
        let stiffness = a.real("stiffness")?;
        let range = a.array("range")?;
        let margin = a.real("margin")?;
        let armature = a.real("armature")?;
        let damping = a.real("damping")?;
        let frictionloss = a.real("frictionloss")?;
        Ok(CompositeJoint {
            group,
            solreflimit,
            solimplimit,
            solreffriction,
            solimpfriction,
            stiffness,
            damping,
            armature,
            frictionloss,
            // MuJoCo reads this from the <composite> element, which may not hold
            // it, so a written value is never read (D-COMPOSITE-JOINT-LIMITED).
            limited: a.tf_auto("limited")?,
            range,
            margin,
            joint_type,
        })
    })
}

/// Parse attributes of a `<composite><geom>` child, over MuJoCo's composite
/// default (`mjCComposite`'s `def`, made by `mjs_defaultGeom`,
/// `user_init.c:109-113`): a sphere of size 0. A cable refuses a sphere
/// (`MakeCable`, `user_composite.cc:249-254`) and the size check a size of 0
/// (`checksize`), so a cable's geom must write its type and its size.
fn parse_composite_geom_attrs(e: &BytesStart) -> Result<CompositeGeom> {
    Attrs::read(e, "mujoco/body/composite/geom", |a| {
        let geom_type = a
            .keyword("type", MjcfGeomType::from_str)?
            .unwrap_or(MjcfGeomType::Sphere);

        let size = a
            .prefix::<3>("size")?
            .map_or([0.0; 3], |size| size.over([0.0; 3]));

        Ok(CompositeGeom {
            geom_type,
            size,
            rgba: a.array("rgba")?,
            contype: a.int("contype")?,
            conaffinity: a.int("conaffinity")?,
            condim: a.int("condim")?,
            group: a.int("group")?,
            friction: a.prefix("friction")?,
            mass: a.real("mass")?,
            density: a.real("density")?,
            solmix: a.real("solmix")?,
            solref: a.prefix("solref")?,
            solimp: a.prefix("solimp")?,
            margin: a.real("margin")?,
            gap: a.real("gap")?,
            material: a.string("material"),
            priority: a.int("priority")?,
        })
    })
}

/// A `<composite>`'s `curve`: up to three of MuJoCo's shapes
/// ([`keywords::composite_shape`]), split on C's `isspace`, the rest zero;
/// four or more are refused, as MuJoCo's "maximum of 3 components". Space
/// after the last shape is read as no more shapes. MuJoCo's read loop takes
/// the last shape once more there (`xml_native_reader.cc`, OneComposite): it
/// reads `"s "` as `"s s"` (D-CURVE-TRAILING-SPACE), and refuses three shapes
/// then space, or a curve of only space (D-CURVE-WHITESPACE).
fn parse_curve_shapes(a: &Attrs, text: &str) -> Result<[CompositeShape; 3]> {
    let tokens: Vec<&str> = text.split(is_c_space).filter(|t| !t.is_empty()).collect();
    if tokens.len() > 3 {
        return Err(a.wrong_count("curve", ValueCount::AtMost(3), tokens.len()));
    }
    let mut shapes = [CompositeShape::Zero; 3];
    for (shape, token) in shapes.iter_mut().zip(tokens) {
        *shape = keywords::composite_shape(token)
            .ok_or_else(|| MjcfError::invalid_keyword("composite", "curve", token))?;
    }
    Ok(shapes)
}
