//! `<composite>` body parsing.

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::io::BufRead;

use crate::error::{MjcfError, Result, ValueCount};
use crate::keywords;

use crate::types::{
    CompositeGeom, CompositeJoint, CompositeShape, CompositeSite, MjcfComposite, MjcfGeomType,
};

use super::attrs::{Attrs, is_c_space, skip_element, unread_child};

// ============================================================================
// Composite parsing
// ============================================================================

/// Parse a `<composite>` element with all its attributes and child elements
/// (`empty`: it closed itself, so it has none).
pub(super) fn parse_composite<R: BufRead>(
    reader: &mut Reader<R>,
    e: &BytesStart,
    empty: bool,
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
            parse_composite_children(reader)?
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

/// A `<composite>`'s children, up to its end tag: its `<joint kind="main">`,
/// `<geom>` and `<site>`, and its first `<skin>`'s material; others are
/// skipped.
fn parse_composite_children<R: BufRead>(
    reader: &mut Reader<R>,
) -> Result<(
    Option<CompositeJoint>,
    Option<CompositeGeom>,
    Option<CompositeSite>,
    Option<String>,
)> {
    let mut joint = None;
    let mut geom = None;
    let mut site = None;
    let mut skin = None;
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref child) | Event::Empty(ref child))) => {
                let child_empty = matches!(event, Event::Empty(_));
                match child.name().as_ref() {
                    b"joint" => joint = Some(parse_composite_joint_attrs(child)?),
                    // Its first geom and its first site, as `OneComposite`
                    // reads them (`FirstChildElement`,
                    // `xml_native_reader.cc:2598`, `:2626`); a later one,
                    // which MuJoCo's schema refuses outside a frame, it does
                    // not read (fix-diff review FA-2).
                    b"geom" if geom.is_none() => geom = Some(parse_composite_geom_attrs(child)?),
                    b"site" if site.is_none() => site = Some(parse_composite_site_attrs(child)?),
                    // Its first skin, read as `OneComposite` reads it
                    // (`FirstChildElement`, `xml_native_reader.cc:2578-2591`),
                    // its group from 0 to 5: a skin is drawn, not simulated
                    // (book L47), and its material is kept for the skin a
                    // cable of boxes makes. A later one MuJoCo does not read
                    // (its schema refuses one outside a frame).
                    b"skin" if skin.is_none() => {
                        skin = Some(Attrs::read(child, "mujoco/body/composite/skin", |a| {
                            a.boolean("texcoord")?;
                            let material = a.string("material");
                            a.vec4("rgba")?;
                            a.real("inflate")?;
                            a.int("subgrid")?;
                            super::deformable::skin_group(a)?;
                            Ok(material)
                        })?);
                    }
                    b"geom" | b"site" | b"skin" => {}
                    other => {
                        if let Some(error) = unread_child("mujoco/body/composite", other) {
                            return Err(error);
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

    Ok((joint, geom, site, skin.flatten()))
}

/// Parse attributes of a `<composite><site>` child: its `size` over MuJoCo's
/// default 0.005 for each, element-wise (`ReadAttr` with `exact` false), its
/// `group`, `material` and `rgba` (`xml_native_reader.cc`, OneComposite).
pub(super) fn parse_composite_site_attrs(e: &BytesStart) -> Result<CompositeSite> {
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

/// Parse attributes of a `<composite><joint kind="main">` child. `kind` is
/// required, and `main` is MuJoCo's one kind (`jkind_map`).
pub(super) fn parse_composite_joint_attrs(e: &BytesStart) -> Result<CompositeJoint> {
    Attrs::read(e, "mujoco/body/composite/joint", |a| {
        a.keyword("kind", |s| (s == "main").then_some(()))?
            .ok_or_else(|| MjcfError::missing_attribute("joint", "kind"))?;
        // MuJoCo 3.5.0 makes only a cable, whose joints these change nothing
        // in (measured: every model array equal with and without each).
        a.pass_over(&["type", "axis", "solreffix", "solimpfix"]);
        Ok(CompositeJoint {
            group: a.int("group")?,
            solreflimit: a.prefix("solreflimit")?,
            solimplimit: a.prefix("solimplimit")?,
            solreffriction: a.prefix("solreffriction")?,
            solimpfriction: a.prefix("solimpfriction")?,
            stiffness: a.real("stiffness")?,
            damping: a.real("damping")?,
            armature: a.real("armature")?,
            frictionloss: a.real("frictionloss")?,
            // MuJoCo reads this from the <composite> element, which may not hold
            // it, so a written value is never read (D-COMPOSITE-JOINT-LIMITED).
            limited: a.tf_auto("limited")?,
            range: a.array("range")?,
            margin: a.real("margin")?,
        })
    })
}

/// Parse attributes of a `<composite><geom>` child, over MuJoCo's composite
/// default (`mjCComposite`'s `def`, made by `mjs_defaultGeom`,
/// `user_init.c:109-113`): a sphere of size 0. A cable refuses a sphere
/// (`MakeCable`, `user_composite.cc:249-254`) and the size check a size of 0
/// (`checksize`), so a cable's geom must write its type and its size.
pub(super) fn parse_composite_geom_attrs(e: &BytesStart) -> Result<CompositeGeom> {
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
