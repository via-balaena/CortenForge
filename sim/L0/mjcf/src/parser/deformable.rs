//! `<deformable>`'s `<flex>` and `<skin>` parsing. A `<flexcomp>` in it is
//! refused, as MuJoCo 3.5.0's schema refuses it; MuJoCo reads one in a body
//! (`super::flexcomp`).

use nalgebra::Vector3;
use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::io::BufRead;

use crate::error::{MjcfError, Result};
use crate::keywords;

use crate::types::{MjcfFlex, MjcfSkin, MjcfSkinBone};

use super::attrs::{Attrs, skip_element, unread_child};

// ============================================================================
// Deformable / Skin parsing
// ============================================================================

/// Parse deformable section (contains skin and flex elements; `empty`: it
/// closed itself, so it has none). A `<flexcomp>` in it is refused by MuJoCo
/// 3.5.0's schema before the parser reads the document (`parser/schema`,
/// 'unrecognized element'), and here too.
pub(super) fn parse_deformable<R: BufRead>(
    reader: &mut Reader<R>,
    empty: bool,
) -> Result<(Vec<MjcfSkin>, Vec<MjcfFlex>)> {
    let mut skins = Vec::new();
    let mut flex_bodies = Vec::new();
    if empty {
        return Ok((skins, flex_bodies));
    }
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"skin" => skins.push(parse_skin(
                        reader,
                        e,
                        child_empty,
                        "mujoco/deformable/skin",
                    )?),
                    b"flex" => flex_bodies.push(parse_flex(reader, e, child_empty)?),
                    name => {
                        if let Some(error) = unread_child("mujoco/deformable", name) {
                            return Err(error);
                        }
                        skip_element(reader, name, child_empty)?;
                    }
                }
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"deformable" => break,
            Ok(Event::Eof) => {
                return Err(MjcfError::eof_in("deformable"));
            }
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok((skins, flex_bodies))
}

/// Parse a `<flex>` element: MuJoCo 3.5.0's, whose vertices are the bodies
/// `body` names, with `vertex` offsets and `element` ids, its attributes in
/// the order its `OneFlex` reads them (`xml_native_reader.cc:1460-1499`), a
/// missing `body` or `element` among them where it reads each, and then its
/// `<contact>`, `<elasticity>` and `<edge>` children, each read once (the
/// read-tracking guard, [`Attrs::read`]).
/// MuJoCo's schema refuses the `<vertex>`, `<element>` and `<pin>` children
/// and the attributes sim-mjcf once read for its own flexcomp (`mass`,
/// `density`, `inertiabox`, `scale`, `quat`, `file`) before the parser runs.
/// `empty`: it closed itself, so it has no children.
pub(super) fn parse_flex<R: BufRead>(
    reader: &mut Reader<R>,
    start: &BytesStart,
    empty: bool,
) -> Result<MjcfFlex> {
    let mut flex = Attrs::read(start, "mujoco/deformable/flex", |a| {
        let mut flex = MjcfFlex::default();
        if let Some(s) = a.string("name") {
            flex.name = s;
        }
        // Its material, whose name MuJoCo's compiler looks up.
        flex.material = a.string("material");
        if let Some(radius) = a.real("radius")? {
            flex.radius = radius;
        }
        // How it is drawn, which this crate does not draw (registry
        // `D-FLEX-VISUAL`).
        if let Some(rgba) = a.vec4("rgba")? {
            flex.rgba = rgba;
        }
        if let Some(flatskin) = a.boolean("flatskin")? {
            flex.flatskin = flatskin;
        }
        if let Some(dim) = a.int("dim")? {
            flex.dim = usize::try_from(dim)
                .map_err(|_| MjcfError::invalid_value(a.element(), "dim", "dim is negative"))?;
        }
        // Visualization group (0-5).
        if let Some(group) = a.int("group")? {
            flex.group = group;
        }
        // The vertex bodies, which MuJoCo 3.5.0 requires here, before what
        // it reads after them; it reads an empty `body` as given (measured).
        if !a.has("body") {
            return Err(MjcfError::missing_attribute("flex", "body"));
        }
        if let Some(s) = a.text("body") {
            flex.body = s.split_whitespace().map(str::to_string).collect();
        }
        // An empty `node` is no node, as MuJoCo 3.5.0 reads it (measured).
        if let Some(s) = a.text("node") {
            flex.node = s.split_whitespace().map(str::to_string).collect();
        }
        read_flex_data(a, &mut flex)?;
        // MuJoCo 3.5.0 requires `element` too, after `vertex`; it reads an
        // empty one as missing (measured).
        if flex.elements.is_empty() {
            return Err(MjcfError::missing_attribute("flex", "element"));
        }
        // Its texture coordinates, counted by the builder and not kept
        // (registry `D-FLEX-VISUAL`).
        flex.texcoord = a.vector("texcoord")?;
        flex.elemtexcoord = a.int_vector("elemtexcoord")?;
        Ok(flex)
    })?;
    if !empty {
        read_flex_children(reader, &mut flex)?;
    }
    Ok(flex)
}

/// A `<flex>`'s children, up to its end tag: its `<contact>`, `<elasticity>`
/// and `<edge>` attributes onto `flex`, and MuJoCo's refused children refused.
fn read_flex_children<R: BufRead>(reader: &mut Reader<R>, flex: &mut MjcfFlex) -> Result<()> {
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"contact" => {
                        parse_flex_contact_attrs(e, "mujoco/deformable/flex/contact", flex)?;
                    }
                    b"elasticity" => {
                        parse_flex_elasticity_attrs(e, "mujoco/deformable/flex/elasticity", flex)?;
                    }
                    b"edge" => parse_flex_edge_attrs(e, flex)?,
                    other => {
                        if let Some(error) = unread_child("mujoco/deformable/flex", other) {
                            return Err(error);
                        }
                    }
                }
                skip_element(reader, e.name().as_ref(), child_empty)?;
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"flex" => break,
            Ok(Event::Eof) => {
                return Err(MjcfError::eof_in("flex"));
            }
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(())
}

/// A `<flex>`'s `vertex` and `element` attributes, read as MuJoCo 3.5.0
/// reads them (`OneFlex`) and sized as its compiler checks them
/// (`mjCFlex::Compile`, `user_mesh.cc`): three reals per vertex, `dim + 1`
/// vertex ids per element. A trailing partial element is kept for the
/// builder's element check, which refuses it.
fn read_flex_data(a: &Attrs, flex: &mut MjcfFlex) -> Result<()> {
    if let Some(reals) = a.vector("vertex")? {
        if reals.len() % 3 != 0 {
            return Err(MjcfError::invalid_value(
                a.element(),
                "vertex",
                "vert size must be a multiple of 3",
            ));
        }
        flex.vertices = reals
            .chunks(3)
            .map(|c| Vector3::new(c[0], c[1], c[2]))
            .collect();
    }
    if let Some(ids) = indices(a, "element")? {
        // Under a dim that is not 1, 2 or 3 the ids stay one element, and the
        // builder refuses the dim, as MuJoCo's compiler does.
        let size = if (1..=3).contains(&flex.dim) {
            flex.dim + 1
        } else {
            ids.len()
        };
        flex.elements = ids.chunks(size).map(<[usize]>::to_vec).collect();
    }
    Ok(())
}

/// Parse `<contact>` child element attributes into MjcfFlex, in the order
/// MuJoCo 3.5.0's readers of a `<flex>` and a `<flexcomp>` read them
/// (`xml_native_reader.cc:2796-2816`), so that of two malformed attributes
/// the same one is named.
pub(super) fn parse_flex_contact_attrs(
    e: &BytesStart,
    path: &str,
    flex: &mut MjcfFlex,
) -> Result<()> {
    Attrs::read_shared(e, path, |a| {
        flex.contype = a.int("contype")?;
        flex.conaffinity = a.int("conaffinity")?;
        if let Some(condim) = a.int("condim")? {
            flex.condim = condim;
        }
        if let Some(priority) = a.int("priority")? {
            flex.priority = priority;
        }
        // MuJoCo friction is real(3): "tangential torsional rolling", read with
        // `exact = false`: the values not given keep the flex's, MuJoCo's
        // defaults, as solref and solimp below do.
        if let Some(friction) = a.prefix("friction")? {
            flex.friction = Vector3::from(friction.over(flex.friction.into()));
        }
        if let Some(solmix) = a.real("solmix")? {
            flex.solmix = solmix;
        }
        if let Some(solref) = a.prefix("solref")? {
            flex.solref = solref.over(flex.solref);
        }
        if let Some(solimp) = a.prefix("solimp")? {
            flex.solimp = solimp.over(flex.solimp);
        }
        if let Some(margin) = a.real("margin")? {
            flex.margin = margin;
        }
        if let Some(gap) = a.real("gap")? {
            flex.gap = gap;
        }
        // DT-85: Flex contact runtime attributes
        if let Some(internal) = a.boolean("internal")? {
            flex.internal = internal;
        }
        if let Some(s) = a.keyword_text("selfcollide", keywords::flex_selfcollide)? {
            flex.selfcollide = Some(s);
        }
        if let Some(vertcollide) = a.boolean("vertcollide")? {
            flex.vertcollide = vertcollide;
        }
        if let Some(passive) = a.boolean("passive")? {
            flex.passive = passive;
        }
        if let Some(val) = a.int("activelayers")? {
            flex.activelayers = val;
        }
        Ok(())
    })
}

/// Parse `<elasticity>` child element attributes into MjcfFlex.
pub(super) fn parse_flex_elasticity_attrs(
    e: &BytesStart,
    path: &str,
    flex: &mut MjcfFlex,
) -> Result<()> {
    Attrs::read_shared(e, path, |a| {
        if let Some(young) = a.real("young")? {
            flex.young = young;
        }
        if let Some(poisson) = a.real("poisson")? {
            flex.poisson = poisson;
        }
        if let Some(damping) = a.real("damping")? {
            flex.damping = damping;
        }
        if let Some(thickness) = a.real("thickness")? {
            flex.thickness = thickness;
        }
        if let Some(elastic2d) = a.keyword("elastic2d", keywords::elastic2d)? {
            flex.elastic2d = elastic2d;
        }
        // §42B S4: bending_model, an extension attribute, written only beside
        // `elastic2d` bend or both.
        if let Some(model) = a.keyword("bending_model", keywords::bending_model)? {
            if !flex.elastic2d.bends() {
                return Err(MjcfError::invalid_value(
                    "elasticity",
                    "bending_model",
                    "a bending model needs elastic2d bend or both",
                ));
            }
            flex.bending_model = model;
        }
        Ok(())
    })
}

/// Parse `<edge>` child element attributes into MjcfFlex.
/// These are passive spring-damper coefficients (not constraint params).
pub(super) fn parse_flex_edge_attrs(e: &BytesStart, flex: &mut MjcfFlex) -> Result<()> {
    Attrs::read(e, "mujoco/deformable/flex/edge", |a| {
        if let Some(stiffness) = a.real("stiffness")? {
            flex.edge_stiffness = stiffness;
        }
        if let Some(damping) = a.real("damping")? {
            flex.edge_damping = damping;
        }
        Ok(())
    })
}

/// Non-negative integers: vertex or element indices.
fn indices(a: &Attrs, name: &str) -> Result<Option<Vec<usize>>> {
    a.int_vector(name)?
        .map(|ints| {
            ints.into_iter()
                .map(|i| {
                    usize::try_from(i).map_err(|_| {
                        MjcfError::invalid_value(
                            a.element(),
                            name,
                            format!("index {i} is negative"),
                        )
                    })
                })
                .collect()
        })
        .transpose()
}

/// A `<skin>` and its `<bone>`s, through its end tag (nothing more when it
/// closed itself, `empty`), as MuJoCo 3.5.0's `OneSkin` reads one in
/// `<asset>` and in `<deformable>` alike (`xml_native_reader.cc:1648-1735`;
/// `path`, its schema path): its name, `file` and `material`; its `group`, an
/// integer `ReadAttrInt` reads, from 0 to 5 ("skin group must be between 0
/// and 5"); its colour, `inflate`, vertices and texture coordinates as
/// `float`s; its faces as `strtol` reads integers, none checked; then each
/// bone's `body`, `bindpos`, `bindquat`, `vertid` and `vertweight`, each
/// required (an empty one is missing). A skin is drawn, not simulated (book
/// L47): its group is dropped.
pub(super) fn parse_skin<R: BufRead>(
    reader: &mut Reader<R>,
    start: &BytesStart,
    empty: bool,
    path: &str,
) -> Result<MjcfSkin> {
    let mut skin = parse_skin_attrs(start, path)?;
    if empty {
        return Ok(skin);
    }
    let bone_path = format!("{path}/bone");
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                if e.name().as_ref() == b"bone" {
                    skin.bones.push(parse_skin_bone_attrs(e, &bone_path)?);
                } else if let Some(error) = unread_child(path, e.name().as_ref()) {
                    return Err(error);
                }
                skip_element(reader, e.name().as_ref(), child_empty)?;
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"skin" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("skin")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok(skin)
}

/// A skin's attributes, in `OneSkin`'s order ([`parse_skin`]).
fn parse_skin_attrs(e: &BytesStart, path: &str) -> Result<MjcfSkin> {
    Attrs::read(e, path, |a| {
        let mut skin = MjcfSkin::default();
        skin.name = a.string("name").unwrap_or_default();
        skin.file = a.string("file");
        skin.material = a.string("material");
        skin_group(a)?;
        if let Some(rgba) = a.vec4("rgba")? {
            skin.rgba = rgba;
        }
        if let Some(inflate) = a.real("inflate")? {
            skin.inflate = inflate;
        }
        skin.vertex_positions = a.vector("vertex")?;
        skin.texcoord = a.vector("texcoord")?;
        skin.faces = a.int_vector("face")?;
        Ok(skin)
    })
}

/// A skin's `group`, an integer `ReadAttrInt` reads, refused outside 0 to 5
/// as MuJoCo refuses it (`OneSkin`, `OneComposite`).
pub(super) fn skin_group(a: &Attrs) -> Result<()> {
    if a.int("group")?
        .is_some_and(|group| !(0..6).contains(&group))
    {
        return Err(MjcfError::invalid_value(
            "skin",
            "group",
            "skin group must be between 0 and 5",
        ));
    }
    Ok(())
}

/// A `<bone>`'s attributes, each required, in `OneSkin`'s order.
fn parse_skin_bone_attrs(e: &BytesStart, path: &str) -> Result<MjcfSkinBone> {
    Attrs::read(e, path, |a| {
        let missing = |name: &str| MjcfError::missing_attribute("bone", name);
        Ok(MjcfSkinBone {
            body: a.string("body").ok_or_else(|| missing("body"))?,
            bindpos: a.vec3("bindpos")?.ok_or_else(|| missing("bindpos"))?,
            bindquat: a.vec4("bindquat")?.ok_or_else(|| missing("bindquat"))?,
            vertid: a.int_vector("vertid")?.ok_or_else(|| missing("vertid"))?,
            vertweight: a
                .vector("vertweight")?
                .ok_or_else(|| missing("vertweight"))?,
        })
    })
}
