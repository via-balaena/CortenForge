//! `<worldbody>` / `<body>` tree parsing (joints, geoms, sites, frames).

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::io::BufRead;

use crate::error::{MjcfError, Result};
use crate::keywords;

use crate::types::{
    MjcfBody, MjcfChildClass, MjcfClassedChild, MjcfFrame, MjcfGeom, MjcfGeomType, MjcfInertial,
    MjcfItem, MjcfJoint, MjcfJointType, MjcfPluginRef, MjcfSite,
};

use super::attrs::{Attrs, skip_element, unread_child, unread_child_of};
use super::composite::parse_composite;
use super::extension::parse_plugin_ref;
use super::flexcomp::parse_flexcomp;
use super::view::{read_camera, read_light};

/// Parse worldbody element (`empty`: it closed itself, so it has no children).
pub(super) fn parse_worldbody<R: BufRead>(reader: &mut Reader<R>, empty: bool) -> Result<MjcfBody> {
    let mut worldbody = MjcfBody::new("world");
    if empty {
        return Ok(worldbody);
    }
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            // A self-closing element is the same element with no children, so
            // one arm reads both forms (MuJoCo's reader does not tell them apart).
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"body" => {
                        worldbody.children.push(parse_body(reader, e, child_empty)?);
                        worldbody.items.push(MjcfItem::Body);
                    }
                    b"geom" => {
                        // Static geom attached to world
                        let geom = parse_geom(reader, e, child_empty)?;
                        worldbody.geoms.push(geom);
                        worldbody.items.push(MjcfItem::Geom);
                    }
                    b"site" => {
                        let site = parse_leaf(reader, e, child_empty, parse_site_attrs)?;
                        worldbody.sites.push(site);
                        worldbody.items.push(MjcfItem::Site);
                    }
                    b"frame" => {
                        worldbody
                            .frames
                            .push(parse_frame(reader, e, child_empty, true)?);
                        worldbody.items.push(MjcfItem::Frame);
                    }
                    b"composite" => {
                        let composite = parse_composite(reader, e, child_empty)?;
                        worldbody.composites.push(composite);
                        worldbody.items.push(MjcfItem::Composite);
                    }
                    b"flexcomp" => {
                        worldbody
                            .flexcomps
                            .push(parse_flexcomp(reader, e, child_empty)?);
                        worldbody.items.push(MjcfItem::Flexcomp);
                    }
                    // Accepted with no effect (book L47), read as MuJoCo's
                    // reader reads them (`super::view`).
                    b"camera" => {
                        worldbody.cameras.push(read_camera(e, false)?);
                        worldbody.items.push(MjcfItem::Camera);
                        skip_element(reader, b"camera", child_empty)?;
                    }
                    b"light" => {
                        worldbody.lights.push(read_light(e, false)?);
                        worldbody.items.push(MjcfItem::Light);
                        skip_element(reader, b"light", child_empty)?;
                    }
                    tag @ (b"joint" | b"freejoint" | b"inertial") => {
                        return Err(world_body_child(tag));
                    }
                    tag @ (b"replicate" | b"attach") => return Err(attach_refusal(tag)),
                    name => {
                        if let Some(error) = unread_child_of("mujoco/body", "worldbody", name) {
                            return Err(error);
                        }
                        skip_element(reader, name, child_empty)?;
                    }
                }
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"worldbody" => break,
            Ok(Event::Eof) => {
                return Err(MjcfError::eof_in("worldbody"));
            }
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok(worldbody)
}

/// Parse body element (`empty`: it closed itself, so it has no children).
pub(super) fn parse_body<R: BufRead>(
    reader: &mut Reader<R>,
    start: &BytesStart,
    empty: bool,
) -> Result<MjcfBody> {
    let mut body = parse_body_attrs(start)?;
    if empty {
        return Ok(body);
    }
    let mut buf = Vec::new();
    let mut joint_counter = 0;

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"body" => {
                        body.children.push(parse_body(reader, e, child_empty)?);
                        body.items.push(MjcfItem::Body);
                    }
                    tag @ (b"joint" | b"freejoint") => {
                        if tag == b"freejoint" {
                            child_class(
                                e,
                                MjcfClassedChild::Freejoint,
                                &mut body.child_classes,
                                body.items.len(),
                            )?;
                        }
                        // <freejoint/> is MuJoCo shorthand for <joint type="free"/>
                        let mut joint = if tag == b"joint" {
                            parse_leaf(reader, e, child_empty, parse_joint_attrs)?
                        } else {
                            parse_leaf(reader, e, child_empty, parse_freejoint_attrs)?
                        };
                        // Auto-generate name only when the parent body has a
                        // name. Anonymous joints in anonymous bodies stay
                        // empty — mirrors the parser's anonymous-body fix
                        // (commit `c7fa0c25`); validation.rs:211 exempts
                        // empty joint names from the dedup check.
                        if joint.name.is_empty() && !body.name.is_empty() {
                            joint.name = format!("{}_joint{}", body.name, joint_counter);
                            joint_counter += 1;
                        }
                        joint.body = Some(body.name.clone());
                        body.joints.push(joint);
                        body.items.push(MjcfItem::Joint);
                    }
                    b"geom" => {
                        let geom = parse_geom(reader, e, child_empty)?;
                        body.geoms.push(geom);
                        body.items.push(MjcfItem::Geom);
                    }
                    b"inertial" => {
                        child_class(
                            e,
                            MjcfClassedChild::Inertial,
                            &mut body.child_classes,
                            body.items.len(),
                        )?;
                        let earlier = body.inertial;
                        body.inertial = Some(parse_leaf(reader, e, child_empty, |e| {
                            parse_inertial_attrs(e, earlier.as_ref())
                        })?);
                    }
                    b"site" => {
                        let site = parse_leaf(reader, e, child_empty, parse_site_attrs)?;
                        body.sites.push(site);
                        body.items.push(MjcfItem::Site);
                    }
                    b"frame" => {
                        body.frames
                            .push(parse_frame(reader, e, child_empty, false)?);
                        body.items.push(MjcfItem::Frame);
                    }
                    b"composite" => {
                        child_class(
                            e,
                            MjcfClassedChild::Composite,
                            &mut body.child_classes,
                            body.items.len(),
                        )?;
                        let composite = parse_composite(reader, e, child_empty)?;
                        body.composites.push(composite);
                        body.items.push(MjcfItem::Composite);
                    }
                    b"flexcomp" => {
                        child_class(
                            e,
                            MjcfClassedChild::Flexcomp,
                            &mut body.child_classes,
                            body.items.len(),
                        )?;
                        body.flexcomps.push(parse_flexcomp(reader, e, child_empty)?);
                        body.items.push(MjcfItem::Flexcomp);
                    }
                    b"plugin" => {
                        child_class(
                            e,
                            MjcfClassedChild::Plugin,
                            &mut body.child_classes,
                            body.items.len(),
                        )?;
                        body.plugin = Some(parse_plugin_ref(
                            reader,
                            e,
                            child_empty,
                            "mujoco/body/plugin",
                        )?);
                    }
                    // Accepted with no effect (book L47), read as MuJoCo's
                    // reader reads them (`super::view`).
                    b"camera" => {
                        body.cameras.push(read_camera(e, false)?);
                        body.items.push(MjcfItem::Camera);
                        skip_element(reader, b"camera", child_empty)?;
                    }
                    b"light" => {
                        body.lights.push(read_light(e, false)?);
                        body.items.push(MjcfItem::Light);
                        skip_element(reader, b"light", child_empty)?;
                    }
                    tag @ (b"replicate" | b"attach") => return Err(attach_refusal(tag)),
                    name => {
                        if let Some(error) = unread_child("mujoco/body", name) {
                            return Err(error);
                        }
                        skip_element(reader, name, child_empty)?;
                    }
                }
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"body" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("body")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok(body)
}

/// Parse body attributes only.
pub(super) fn parse_body_attrs(e: &BytesStart) -> Result<MjcfBody> {
    // Empty string for missing name; matches the builder's anonymous-body
    // contract (body.rs:127, 200 — name lookup and Option<String> mapping
    // both use is_empty() as the anonymous sentinel). The previous "unnamed"
    // placeholder collided across multiple anonymous bodies.
    Attrs::read(e, "mujoco/body", |a| {
        let name = a.string("name").unwrap_or_default();
        let mut body = MjcfBody::new(name);

        if let Some(pos) = a.vec3("pos")? {
            body.pos = pos;
        }
        if let Some(quat) = a.quat("quat")? {
            body.quat = quat;
        }
        a.one_orientation()?;
        body.euler = a.vec3("euler")?;
        body.axisangle = a.vec4("axisangle")?;
        body.xyaxes = a.array("xyaxes")?;
        body.zaxis = a.vec3("zaxis")?;
        body.childclass = a.string("childclass");
        if let Some(mocap) = a.boolean("mocap")? {
            body.mocap = mocap;
        }
        body.sleep = a.keyword_text("sleep", keywords::body_sleep)?;
        if let Some(gc) = a.real("gravcomp")? {
            body.gravcomp = Some(gc);
        }
        if let Some(user) = a.vector("user")? {
            body.user = user;
        }

        Ok(body)
    })
}

/// Parse joint attributes. MuJoCo 3.5.0's schema refuses `align` on a
/// `<joint>` it checks; in a `<frame>`'s subtree, which it does not check,
/// its reader passes it over, and so does this one.
pub(super) fn parse_joint_attrs(e: &BytesStart) -> Result<MjcfJoint> {
    Attrs::read(e, "mujoco/body/joint", |a| {
        let mut joint = MjcfJoint::default();

        joint.name = a.string("name").unwrap_or_default();
        joint.class = a.string("class");

        joint.joint_type = a.keyword("type", MjcfJointType::from_str)?;

        joint.pos = a.vec3("pos")?;
        joint.axis = a.vec3("axis")?;
        joint.limited = a.tf_auto("limited")?;
        joint.actuatorfrclimited = a.tf_auto("actuatorfrclimited")?;
        // After `limited` and `actuatorfrclimited`, which MuJoCo's `OneJoint`
        // reads before it (`xml_native_reader.cc:1804-1813`).
        joint.springdamper = a.array::<2>("springdamper")?;
        if let Some(pair) = a.array::<2>("range")? {
            joint.range = Some(pair.into());
        }
        if let Some(pair) = a.array::<2>("actuatorfrcrange")? {
            joint.actuatorfrcrange = Some(pair.into());
        }
        joint.ref_pos = a.real("ref")?;
        joint.spring_ref = a.real("springref")?;
        joint.damping = a.real("damping")?;
        joint.stiffness = a.real("stiffness")?;
        joint.armature = a.real("armature")?;
        joint.frictionloss = a.real("frictionloss")?;
        joint.group = a.int("group")?;

        // Joint limit solver parameters: solreflimit=[timeconst, dampratio],
        // solimplimit=[d0, d_width, width, midpoint, power]
        joint.solref_limit = a.prefix("solreflimit")?;
        joint.solimp_limit = a.prefix("solimplimit")?;

        // Joint friction loss solver parameters: solreffriction=[timeconst, dampratio],
        // solimpfriction=[d0, d_width, width, midpoint, power]
        joint.solreffriction = a.prefix("solreffriction")?;
        joint.solimpfriction = a.prefix("solimpfriction")?;

        // Gravity compensation routing (S4.2a).
        joint.actuatorgravcomp = a.boolean("actuatorgravcomp")?;

        joint.margin = a.real("margin")?;
        if let Some(user) = a.vector("user")? {
            joint.user = user;
        }

        Ok(joint)
    })
}

/// Parse freejoint attributes: a free joint MuJoCo 3.5.0 makes without
/// defaults (`mjs_addFreeJoint`), so no class reaches it; it reads `name`,
/// `group` and `align` (`xml_native_reader.cc:3569-3576`).
pub(super) fn parse_freejoint_attrs(e: &BytesStart) -> Result<MjcfJoint> {
    Attrs::read(e, "mujoco/body/freejoint", |a| {
        let mut joint = MjcfJoint::default();
        joint.joint_type = Some(MjcfJointType::Free);
        joint.freejoint = true;
        joint.name = a.string("name").unwrap_or_default();
        joint.group = a.int("group")?;
        joint.align = a.tf_auto("align")?;
        Ok(joint)
    })
}

/// Parse geom attributes only.
pub(super) fn parse_geom_attrs(e: &BytesStart) -> Result<MjcfGeom> {
    Attrs::read(e, "mujoco/body/geom", |a| {
        let mut geom = MjcfGeom::default();

        geom.name = a.string("name");
        geom.class = a.string("class");

        geom.geom_type = a.keyword("type", MjcfGeomType::from_str)?;

        geom.pos = a.vec3("pos")?;
        geom.quat = a.quat("quat")?;
        a.one_orientation()?;
        geom.euler = a.vec3("euler")?;
        geom.axisangle = a.vec4("axisangle")?;
        geom.xyaxes = a.array("xyaxes")?;
        geom.zaxis = a.vec3("zaxis")?;
        // One up to three numbers (MuJoCo's `exact = false`), over its class's.
        geom.size = a.prefix("size")?;
        geom.fromto = a.array("fromto")?;
        geom.friction = a.prefix("friction")?;
        geom.density = a.real("density")?;
        geom.mass = a.real("mass")?;

        geom.rgba = a.vec4("rgba")?;
        geom.contype = a.int("contype")?;
        geom.conaffinity = a.int("conaffinity")?;
        geom.condim = a.int("condim")?;
        geom.mesh = a.string("mesh");
        geom.hfield = a.string("hfield");

        // Contact solver parameters: solref=[timeconst, dampratio],
        // solimp=[d0, d_width, width, midpoint, power].
        // When two geoms collide, their params are combined via mj_contactParam:
        // friction = element-wise max, solref/solimp = solmix-weighted average, condim = max.
        geom.solref = a.prefix("solref")?;
        geom.solimp = a.prefix("solimp")?;

        // Contact parameter combination attributes (MuJoCo mj_contactParam)
        geom.priority = a.int("priority")?;
        geom.solmix = a.real("solmix")?;
        geom.margin = a.real("margin")?;
        geom.gap = a.real("gap")?;
        geom.group = a.int("group")?;
        geom.material = a.string("material");

        // Fluid force parameters
        geom.fluidshape = a.keyword("fluidshape", keywords::fluid_shape)?;
        geom.fluidcoef = a.prefix("fluidcoef")?;
        if let Some(user) = a.vector("user")? {
            geom.user = user;
        }

        // Parse shellinertia (boolean attribute)
        geom.shellinertia = a.boolean("shellinertia")?;
        geom.fitscale = a.real("fitscale")?;

        Ok(geom)
    })
}

/// Parse inertial attributes only.
pub(super) fn parse_inertial_attrs(
    e: &BytesStart,
    earlier: Option<&MjcfInertial>,
) -> Result<MjcfInertial> {
    Attrs::read(e, "mujoco/body/inertial", |a| {
        // A body's second `<inertial>` (written in a frame's subtree, where
        // the schema does not refuse the repeat) is read onto its first, as
        // MuJoCo 3.5.0's reader reads each onto the body
        // (`xml_native_reader.cc:3523-3538`; ledger L495): what it writes
        // replaces the first's, what it does not write stays.
        let mut inertial = earlier.copied().unwrap_or_default();

        // MuJoCo requires both (`xml_native_reader.cc`, measured: "required
        // attribute missing"); an empty value is a missing one.
        inertial.pos = a
            .vec3("pos")?
            .ok_or_else(|| MjcfError::missing_attribute("inertial", "pos"))?;
        if let Some(quat) = a.quat("quat")? {
            inertial.quat = quat;
        }
        let orientation = a.one_orientation()?;
        // MuJoCo keeps one alternative, the last written (`ReadAlternative`,
        // `xml_base.cc:51-75`, sets its type): a written one replaces any
        // the first wrote; a `quat` alone does not.
        let alternative = (
            a.vec3("euler")?,
            a.vec4("axisangle")?,
            a.array("xyaxes")?,
            a.vec3("zaxis")?,
        );
        if alternative != (None, None, None, None) {
            (
                inertial.euler,
                inertial.axisangle,
                inertial.xyaxes,
                inertial.zaxis,
            ) = alternative;
        }
        inertial.mass = a
            .real("mass")?
            .ok_or_else(|| MjcfError::missing_attribute("inertial", "mass"))?;
        if let Some(diaginertia) = a.vec3("diaginertia")? {
            inertial.diaginertia = Some(diaginertia);
        }
        let fullinertia = a.array("fullinertia")?;
        if fullinertia.is_some() {
            inertial.fullinertia = fullinertia;
        }
        // MuJoCo's reader refuses a `fullinertia` beside any orientation, a
        // `quat` counted when written (`xml_native_reader.cc:3534-3537`), of
        // the one element.
        if orientation && fullinertia.is_some() {
            return Err(MjcfError::invalid_value(
                "inertial",
                "fullinertia",
                "fullinertia and inertial orientation cannot both be specified",
            ));
        }

        Ok(inertial)
    })
}

/// Parse site attributes only.
pub(super) fn parse_site_attrs(e: &BytesStart) -> Result<MjcfSite> {
    Attrs::read(e, "mujoco/body/site", |a| {
        let mut site = MjcfSite::default();

        site.name = a.string("name").unwrap_or_default();
        site.class = a.string("class");

        site.site_type = a.keyword_text("type", MjcfGeomType::from_str)?;
        site.pos = a.vec3("pos")?;
        site.quat = a.quat("quat")?;
        a.one_orientation()?;
        site.euler = a.vec3("euler")?;
        site.axisangle = a.vec4("axisangle")?;
        site.xyaxes = a.array("xyaxes")?;
        site.zaxis = a.vec3("zaxis")?;
        site.fromto = a.array("fromto")?;
        site.size = a.prefix("size")?;
        site.rgba = a.vec4("rgba")?;
        site.group = a.int("group")?;
        site.material = a.string("material");
        if let Some(user) = a.vector("user")? {
            site.user = user;
        }

        Ok(site)
    })
}

/// Parse frame element (`empty`: it closed itself, so it has no children;
/// `in_world`: the world body holds it, through any frames).
pub(super) fn parse_frame<R: BufRead>(
    reader: &mut Reader<R>,
    start: &BytesStart,
    empty: bool,
    in_world: bool,
) -> Result<MjcfFrame> {
    let mut frame = parse_frame_attrs(start)?;
    if empty {
        return Ok(frame);
    }
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"body" => {
                        frame.bodies.push(parse_body(reader, e, child_empty)?);
                        frame.items.push(MjcfItem::Body);
                    }
                    b"geom" => {
                        let geom = parse_geom(reader, e, child_empty)?;
                        frame.geoms.push(geom);
                        frame.items.push(MjcfItem::Geom);
                    }
                    b"site" => {
                        let site = parse_leaf(reader, e, child_empty, parse_site_attrs)?;
                        frame.sites.push(site);
                        frame.items.push(MjcfItem::Site);
                    }
                    b"frame" => {
                        frame
                            .frames
                            .push(parse_frame(reader, e, child_empty, in_world)?);
                        frame.items.push(MjcfItem::Frame);
                    }
                    b"composite" => {
                        child_class(
                            e,
                            MjcfClassedChild::Composite,
                            &mut frame.child_classes,
                            frame.items.len(),
                        )?;
                        frame
                            .composites
                            .push(parse_composite(reader, e, child_empty)?);
                        frame.items.push(MjcfItem::Composite);
                    }
                    b"flexcomp" => {
                        child_class(
                            e,
                            MjcfClassedChild::Flexcomp,
                            &mut frame.child_classes,
                            frame.items.len(),
                        )?;
                        frame
                            .flexcomps
                            .push(parse_flexcomp(reader, e, child_empty)?);
                        frame.items.push(MjcfItem::Flexcomp);
                    }
                    // Accepted with no effect (book L47), read as MuJoCo's
                    // reader reads them (`super::view`).
                    b"camera" => {
                        frame.cameras.push(read_camera(e, false)?);
                        frame.items.push(MjcfItem::Camera);
                        skip_element(reader, b"camera", child_empty)?;
                    }
                    b"light" => {
                        frame.lights.push(read_light(e, false)?);
                        frame.items.push(MjcfItem::Light);
                        skip_element(reader, b"light", child_empty)?;
                    }
                    // MuJoCo reads a frame's children as its body's
                    // (`mjXReader::Body`, given the frame), so in the world
                    // body's frames as the world body's (ledger L497).
                    tag @ (b"joint" | b"freejoint" | b"inertial") if in_world => {
                        return Err(world_body_child(tag));
                    }
                    tag @ (b"joint" | b"freejoint" | b"inertial") => {
                        return Err(MjcfError::unsupported(format!(
                            "<{}> inside <frame>",
                            String::from_utf8_lossy(tag)
                        )));
                    }
                    tag @ (b"replicate" | b"attach") => return Err(attach_refusal(tag)),
                    name => {
                        if let Some(error) = unread_child("mujoco/body/frame", name) {
                            return Err(error);
                        }
                        skip_element(reader, name, child_empty)?;
                    }
                }
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"frame" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("frame")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok(frame)
}

/// The `class` written on `e`, a `child` of a body or frame that a class
/// changes nothing in, after `item` of its holder's `items`, added to
/// `classes` to be looked up with the others ([`MjcfChildClass`]).
fn child_class(
    e: &BytesStart,
    child: MjcfClassedChild,
    classes: &mut Vec<MjcfChildClass>,
    item: usize,
) -> Result<()> {
    if let Some(class) = Attrs::peek(e)?.text("class") {
        classes.push(MjcfChildClass {
            child,
            class: class.to_owned(),
            item,
        });
    }
    Ok(())
}

/// The refusal of a `<joint>`, `<freejoint>` or `<inertial>` (`tag`) in the
/// world body, directly or in its frames, in MuJoCo 3.5.0's words
/// (`xml_native_reader.cc:3523-3528`, `:3545`, `:3558`; ledgers L251, L410,
/// L497).
fn world_body_child(tag: &[u8]) -> MjcfError {
    MjcfError::invalid_model(if tag == b"inertial" {
        "World body cannot have inertia"
    } else {
        "World body cannot have joints"
    })
}

/// The refusal of a `<replicate>` or an `<attach>`, which sim-mjcf does not
/// make (registry D-REPLICATE, D-ATTACH): MuJoCo 3.5.0 makes a `<replicate>`
/// and an `<attach>` of another model with `mjs_attach`, and an `<attach>`
/// whose `prefix` and `body` name a body the document already has moves that
/// body into the attach's frame (refused when the frame's parent is not the
/// body's).
fn attach_refusal(tag: &[u8]) -> MjcfError {
    MjcfError::unsupported(format!("<{}>", String::from_utf8_lossy(tag)))
}

/// A `<geom>`: its attributes, and the plugin a `<plugin>` child names (its
/// `plugin` and `instance`; its configuration is not read), every other
/// child skipped. MuJoCo reads a plugin on a geom of type `sdf` as its field;
/// the builder refuses that geom (registry D-GEOM-SDF-PLUGIN).
fn parse_geom<R: BufRead>(reader: &mut Reader<R>, e: &BytesStart, empty: bool) -> Result<MjcfGeom> {
    let mut geom = parse_geom_attrs(e)?;
    if empty {
        return Ok(geom);
    }
    let mut buf = Vec::new();
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref c) | Event::Empty(ref c))) => {
                let child_empty = matches!(event, Event::Empty(_));
                let name = c.name().as_ref().to_vec();
                if name == b"plugin" {
                    geom.plugin = Some(Attrs::read(c, "mujoco/body/geom/plugin", |a| {
                        Ok(MjcfPluginRef {
                            plugin: a.string("plugin").unwrap_or_default(),
                            instance: a.string("instance"),
                            config: Vec::new(),
                            active: true,
                        })
                    })?);
                } else if let Some(error) = unread_child("mujoco/body/geom", &name) {
                    return Err(error);
                }
                skip_element(reader, &name, child_empty)?;
            }
            Ok(Event::End(ref c)) if c.name().as_ref() == b"geom" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("geom")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(geom)
}

/// An element whose children this parser does not read: its attributes, by
/// `read`, then past its end tag (nothing more when it closed itself).
fn parse_leaf<R: BufRead, T>(
    reader: &mut Reader<R>,
    e: &BytesStart,
    empty: bool,
    read: impl FnOnce(&BytesStart) -> Result<T>,
) -> Result<T> {
    let value = read(e)?;
    skip_element(reader, e.name().as_ref(), empty)?;
    Ok(value)
}

/// Parse frame attributes only.
pub(super) fn parse_frame_attrs(e: &BytesStart) -> Result<MjcfFrame> {
    Attrs::read(e, "mujoco/body/frame", |a| {
        let mut frame = MjcfFrame::default();

        frame.name = a.string("name");
        frame.childclass = a.string("childclass");

        if let Some(pos) = a.vec3("pos")? {
            frame.pos = pos;
        }
        if let Some(quat) = a.quat("quat")? {
            frame.quat = quat;
        }
        a.one_orientation()?;
        frame.euler = a.vec3("euler")?;
        frame.axisangle = a.vec4("axisangle")?;
        frame.xyaxes = a.array("xyaxes")?;
        frame.zaxis = a.vec3("zaxis")?;

        Ok(frame)
    })
}
