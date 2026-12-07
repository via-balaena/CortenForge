//! Every element's class applied in one pass over the parsed model, before
//! frames, composites and the compiler passes move or make elements.
//!
//! MuJoCo 3.5.0 applies an element's class when it reads the element
//! (`mjXReader::GetClass`, then the element's own attributes over the
//! class's), so a frame composes, and fusion moves, the element its class
//! made, and the elements a `<composite>` makes later take none of the
//! user's classes (`mjCComposite` builds them from its own default). An
//! actuator stays as written: its class's actuator default, as the actuator
//! writes it (`DefaultResolver::apply_to_actuator`), is returned for it. The
//! builder reads each element as this pass leaves it, and each actuator with
//! the default returned for it; it applies no class.

use std::collections::HashSet;

use super::geom::{resolve_geom_fromto, resolve_site_fromto};
use crate::actuator_spec::{ActuatorSpec, Refusal};
use crate::defaults::{DefaultResolver, MAIN};
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{
    EqualityKind, MjcfBody, MjcfCamera, MjcfChildClass, MjcfClassedChild, MjcfEquality, MjcfFrame,
    MjcfGeom, MjcfItem, MjcfJoint, MjcfLight, MjcfModel, MjcfSite,
};

/// A body or frame still to visit, with the `childclass` its contents take
/// where they name no class of their own, and (for a frame) the body that
/// holds it and that body's class, which a flexcomp in the frame takes.
enum Pending<'a> {
    Body(&'a mut MjcfBody, Option<String>),
    Frame(&'a mut MjcfFrame, Option<String>, String, Option<String>),
}

/// Every element given its class, in the order MuJoCo 3.5.0's reader reads
/// their sections (`xml_native_reader.cc:1034-1082`): each mesh and material,
/// contact pair, equality, tendon and actuator, then the body tree's
/// (`apply_to_body_tree`; first until RL-12a4b). So of two classes no
/// `<default>` makes, or of a class and an actuator's value MuJoCo's reader
/// refuses, the one MuJoCo's reader meets first is named (ledger L353), and
/// the body tree's `fromto` refusals, which MuJoCo's compiler makes, come
/// after both. A refusal this crate makes where MuJoCo's reader takes the
/// actuator ([`Refusal::Divergence`]) is held until the body tree is given
/// its classes, and given up for a fault MuJoCo makes in a later actuator;
/// then each sensor's class, which MuJoCo's schema gives no sensor (registry
/// D-SENSOR-DEFAULTS: MuJoCo refuses the attribute before anything else),
/// last, as this crate's own extension, after the body tree's as before. An
/// actuator stays as written: its class's actuator default, written by the
/// actuator (`DefaultResolver::apply_to_actuator`), is returned in its place,
/// one per actuator in order, for the builder.
///
/// # Errors
///
/// [`MjcfError::UnknownClass`](crate::MjcfError::UnknownClass) for a `class`
/// or `childclass` no `<default>` makes; an actuator's value its kind
/// refuses; a `fromto` the body tree's pass refuses;
/// [`MjcfError::InvalidModel`](crate::MjcfError::InvalidModel) for an
/// equality order naming an equality the model does not hold, naming one
/// twice, or leaving one out.
pub fn apply_defaults(
    mjcf: &mut MjcfModel,
    resolver: &DefaultResolver,
) -> Result<Vec<ActuatorSpec>> {
    for (i, mesh) in mjcf.meshes.iter_mut().enumerate() {
        let at = Location::nth(ElementKind::Mesh, Some(&mesh.name), i);
        *mesh = resolver.apply_to_mesh(mesh).map_err(|e| e.at(at))?;
    }
    for (i, material) in mjcf.materials.iter_mut().enumerate() {
        let at = Location::nth(ElementKind::Material, Some(&material.name), i);
        *material = resolver.apply_to_material(material).map_err(|e| e.at(at))?;
    }
    for (i, pair) in mjcf.contact.pairs.iter_mut().enumerate() {
        let at = Location::nth(ElementKind::Pair, pair.name.as_deref(), i);
        *pair = resolver.apply_to_pair(pair).map_err(|e| e.at(at))?;
    }
    apply_to_equalities(&mut mjcf.equality, resolver)?;
    for (i, tendon) in mjcf.tendons.iter_mut().enumerate() {
        let at = Location::nth(ElementKind::Tendon, Some(&tendon.name), i);
        *tendon = resolver.apply_to_tendon(tendon).map_err(|e| e.at(at))?;
    }
    let mut actuators = Vec::with_capacity(mjcf.actuators.len());
    let mut held = None;
    for (i, actuator) in mjcf.actuators.iter().enumerate() {
        let at = Location::nth(ElementKind::Actuator, Some(&actuator.name), i);
        match resolver.apply_to_actuator(actuator) {
            Ok(spec) => actuators.push(spec),
            Err(Refusal::Mujoco(e)) => return Err(e.with_location_if_unknown(at)),
            Err(Refusal::Divergence(e)) => {
                held.get_or_insert_with(|| e.with_location_if_unknown(at));
            }
        }
    }
    apply_to_body_tree(&mut mjcf.worldbody, resolver)?;
    if let Some(refusal) = held {
        return Err(refusal);
    }
    for (i, sensor) in mjcf.sensors.iter_mut().enumerate() {
        let at = Location::nth(ElementKind::Sensor, Some(&sensor.name), i);
        *sensor = resolver.apply_to_sensor(sensor).map_err(|e| e.at(at))?;
    }
    Ok(actuators)
}

/// Each equality given its class, numbered among them all in document order.
///
/// The order names each equality of the lists once: the parser writes it so,
/// and a model built in code, or read from an MJB file (which stores the
/// order as saved), that names one twice (built twice) or leaves one out
/// (dropped) is refused, this crate's own check (ledger L347). MuJoCo's
/// spec keeps its equalities in one list, which no document can make
/// otherwise.
///
/// # Errors
///
/// [`MjcfError::UnknownClass`](crate::MjcfError::UnknownClass) for a class no
/// `<default>` makes; [`MjcfError::InvalidModel`](crate::MjcfError::InvalidModel)
/// where the order names an equality its lists do not hold, names one twice,
/// or leaves one out (a model built in code, or read from an MJB file).
fn apply_to_equalities(equality: &mut MjcfEquality, resolver: &DefaultResolver) -> Result<()> {
    let MjcfEquality {
        connects,
        welds,
        joints,
        distances,
        tendons,
        flexes,
        order,
    } = equality;
    let held = [
        (EqualityKind::Connect, connects.len()),
        (EqualityKind::Weld, welds.len()),
        (EqualityKind::Joint, joints.len()),
        (EqualityKind::Distance, distances.len()),
        (EqualityKind::Tendon, tendons.len()),
        (EqualityKind::Flex, flexes.len()),
    ];
    let mut named = HashSet::new();
    for (i, &(kind, k)) in order.iter().enumerate() {
        // The equality's name, class, and the three values a class gives.
        let (name, class, active, solref, solimp) = match kind {
            EqualityKind::Connect => connects.get_mut(k).map(|e| {
                (
                    &e.name,
                    &e.class,
                    &mut e.active,
                    &mut e.solref,
                    &mut e.solimp,
                )
            }),
            EqualityKind::Weld => welds.get_mut(k).map(|e| {
                (
                    &e.name,
                    &e.class,
                    &mut e.active,
                    &mut e.solref,
                    &mut e.solimp,
                )
            }),
            EqualityKind::Joint => joints.get_mut(k).map(|e| {
                (
                    &e.name,
                    &e.class,
                    &mut e.active,
                    &mut e.solref,
                    &mut e.solimp,
                )
            }),
            EqualityKind::Distance => distances.get_mut(k).map(|e| {
                (
                    &e.name,
                    &e.class,
                    &mut e.active,
                    &mut e.solref,
                    &mut e.solimp,
                )
            }),
            EqualityKind::Tendon => tendons.get_mut(k).map(|e| {
                (
                    &e.name,
                    &e.class,
                    &mut e.active,
                    &mut e.solref,
                    &mut e.solimp,
                )
            }),
            EqualityKind::Flex => flexes.get_mut(k).map(|e| {
                (
                    &e.name,
                    &e.class,
                    &mut e.active,
                    &mut e.solref,
                    &mut e.solimp,
                )
            }),
        }
        .ok_or_else(|| {
            MjcfError::invalid_model(format!(
                "the equality order names {} #{k}, which the model does not hold",
                equality_tag(kind)
            ))
            .at(Location::nth(ElementKind::Equality, None, i))
        })?;
        if !named.insert((kind, k)) {
            return Err(MjcfError::invalid_model(format!(
                "the equality order names {} #{k} twice",
                equality_tag(kind)
            ))
            .at(Location::nth(ElementKind::Equality, name.as_deref(), i)));
        }
        resolver
            .apply_equality_defaults(class.as_deref(), active, solref, solimp)
            .map_err(|e| e.at(Location::nth(ElementKind::Equality, name.as_deref(), i)))?;
    }
    for (kind, len) in held {
        if let Some(k) = (0..len).find(|&k| !named.contains(&(kind, k))) {
            return Err(MjcfError::invalid_model(format!(
                "the equality order does not name {} #{k}",
                equality_tag(kind)
            )));
        }
    }
    Ok(())
}

/// An equality kind's MJCF tag.
fn equality_tag(kind: EqualityKind) -> &'static str {
    match kind {
        EqualityKind::Connect => "connect",
        EqualityKind::Weld => "weld",
        EqualityKind::Joint => "joint",
        EqualityKind::Distance => "distance",
        EqualityKind::Tendon => "tendon",
        EqualityKind::Flex => "flex",
    }
}

/// Each geom, joint and site of the body tree given its class: its own, else
/// the `childclass` of the nearest body or frame holding it (`main` where
/// none has one); a `<freejoint>` takes none, as MuJoCo makes it. A
/// flexcomp records the class of the body holding it, a frame around it
/// giving it none (measured on MuJoCo 3.5.0), for its vertex bodies' joints
/// and spheres. A geom's
/// and a site's `fromto` is then made into its `pos`, `quat` and `size` in
/// its own frame, which a frame or fusion composes after, as MuJoCo compiles
/// the element before either. Every class and `childclass` is first looked
/// up where the document writes it ([`look_up_classes_in_document_order`]).
/// The walk keeps its own stack, so a deep tree costs no call depth.
fn apply_to_body_tree(world: &mut MjcfBody, resolver: &DefaultResolver) -> Result<()> {
    look_up_classes_in_document_order(world, resolver)?;
    let mut pending = vec![Pending::Body(world, None)];
    while let Some(next) = pending.pop() {
        match next {
            Pending::Body(body, inherited) => {
                let MjcfBody {
                    name,
                    childclass,
                    joints,
                    geoms,
                    sites,
                    frames,
                    children,
                    flexcomps,
                    cameras,
                    lights,
                    ..
                } = body;
                if let Some(cc) = childclass.as_deref() {
                    resolver
                        .class(Some(cc))
                        .map_err(|e| e.at(Location::named(ElementKind::Body, name)))?;
                }
                let effective = childclass.clone().or(inherited);
                // A `<freejoint>` takes no class.
                for joint in joints.iter_mut().filter(|j| !j.freejoint) {
                    if joint.class.is_none() {
                        joint.class.clone_from(&effective);
                    }
                    let at = Location::named(ElementKind::Joint, &joint.name).in_body(name);
                    *joint = resolver.apply_to_joint(joint).map_err(|e| e.at(at))?;
                }
                apply_to_geoms(geoms, resolver, effective.as_deref(), name)?;
                apply_to_sites(sites, resolver, effective.as_deref(), name)?;
                apply_to_cameras_and_lights(cameras, lights, resolver, effective.as_deref(), name)?;
                for flexcomp in flexcomps.iter_mut() {
                    flexcomp.class.clone_from(&effective);
                }
                // Popped frames first, then child bodies, each in the order
                // written; a body's elements are visited by kind (joints,
                // geoms, sites), not as they interleave in the document.
                for child in children.iter_mut().rev() {
                    pending.push(Pending::Body(child, effective.clone()));
                }
                for frame in frames.iter_mut().rev() {
                    pending.push(Pending::Frame(
                        frame,
                        effective.clone(),
                        name.clone(),
                        effective.clone(),
                    ));
                }
            }
            Pending::Frame(frame, inherited, body, body_class) => {
                if let Some(cc) = frame.childclass.as_deref() {
                    resolver.class(Some(cc)).map_err(|e| {
                        e.at(Location::named(
                            ElementKind::Frame,
                            frame.name.as_deref().unwrap_or(""),
                        )
                        .in_body(&body))
                    })?;
                }
                let effective = frame.childclass.clone().or(inherited);
                apply_to_geoms(&mut frame.geoms, resolver, effective.as_deref(), &body)?;
                apply_to_sites(&mut frame.sites, resolver, effective.as_deref(), &body)?;
                apply_to_cameras_and_lights(
                    &mut frame.cameras,
                    &mut frame.lights,
                    resolver,
                    effective.as_deref(),
                    &body,
                )?;
                for flexcomp in &mut frame.flexcomps {
                    flexcomp.class.clone_from(&body_class);
                }
                for child in frame.bodies.iter_mut().rev() {
                    pending.push(Pending::Body(child, effective.clone()));
                }
                for sub in frame.frames.iter_mut().rev() {
                    pending.push(Pending::Frame(
                        sub,
                        effective.clone(),
                        body.clone(),
                        body_class.clone(),
                    ));
                }
            }
        }
    }
    Ok(())
}

/// A class the body tree writes, with where a fault in it is named, or a
/// body or frame whose classes come next
/// ([`look_up_classes_in_document_order`]).
enum Written<'a> {
    Class(&'a str, Location),
    Body(&'a MjcfBody),
    /// A frame, and the body holding it.
    Frame(&'a MjcfFrame, &'a str),
}

/// Every class and `childclass` the body tree writes, looked up where the
/// document writes it, as MuJoCo 3.5.0's reader looks each up when it meets
/// its element (`mjXReader::GetClass`, `xml_native_reader.cc:3518`; a body's
/// or a frame's `childclass` when it meets the body or frame, before its
/// children): the first no `<default>` makes is refused, in MuJoCo's words,
/// before any fault the defaults walk meets after it (fix-diff FA-2, FW-1;
/// review round 1 RB-1). A body's or a frame's elements come in its
/// `items`' order, then any no entry reaches, each list in its own order
/// (as `items::Contents::into_elements`). The walk keeps its own stack.
fn look_up_classes_in_document_order(world: &MjcfBody, resolver: &DefaultResolver) -> Result<()> {
    let mut pending = vec![Written::Body(world)];
    while let Some(next) = pending.pop() {
        let mut next_ones = Vec::new();
        match next {
            Written::Class(class, at) => {
                resolver.class(Some(class)).map_err(|e| e.at(at))?;
            }
            Written::Body(body) => {
                if let Some(cc) = body.childclass.as_deref() {
                    next_ones.push(Written::Class(
                        cc,
                        Location::named(ElementKind::Body, &body.name),
                    ));
                }
                holder_classes(
                    &Holder {
                        body: &body.name,
                        items: &body.items,
                        child_classes: &body.child_classes,
                        joints: &body.joints,
                        geoms: &body.geoms,
                        sites: &body.sites,
                        bodies: &body.children,
                        frames: &body.frames,
                        cameras: &body.cameras,
                        lights: &body.lights,
                    },
                    &mut next_ones,
                );
            }
            Written::Frame(frame, body) => {
                if let Some(cc) = frame.childclass.as_deref() {
                    let at =
                        Location::named(ElementKind::Frame, frame.name.as_deref().unwrap_or(""))
                            .in_body(body);
                    next_ones.push(Written::Class(cc, at));
                }
                holder_classes(
                    &Holder {
                        body,
                        items: &frame.items,
                        child_classes: &frame.child_classes,
                        joints: &[],
                        geoms: &frame.geoms,
                        sites: &frame.sites,
                        bodies: &frame.bodies,
                        frames: &frame.frames,
                        cameras: &frame.cameras,
                        lights: &frame.lights,
                    },
                    &mut next_ones,
                );
            }
        }
        pending.extend(next_ones.into_iter().rev());
    }
    Ok(())
}

/// A body's or a frame's elements that may write a class, for
/// [`holder_classes`]; `body` names the body holding them.
struct Holder<'a> {
    body: &'a str,
    items: &'a [MjcfItem],
    child_classes: &'a [MjcfChildClass],
    joints: &'a [MjcfJoint],
    geoms: &'a [MjcfGeom],
    sites: &'a [MjcfSite],
    bodies: &'a [MjcfBody],
    frames: &'a [MjcfFrame],
    cameras: &'a [MjcfCamera],
    lights: &'a [MjcfLight],
}

/// `holder`'s classes, child bodies and frames, into `out` in the order the
/// document writes them; each is named where the defaults walk names it.
fn holder_classes<'a>(holder: &Holder<'a>, out: &mut Vec<Written<'a>>) {
    let body = holder.body;
    let child = |written: &'a MjcfChildClass| {
        let kind = match written.child {
            MjcfClassedChild::Inertial => ElementKind::Inertial,
            MjcfClassedChild::Freejoint => ElementKind::Joint,
            MjcfClassedChild::Composite => ElementKind::Composite,
            MjcfClassedChild::Flexcomp => ElementKind::Flex,
            MjcfClassedChild::Plugin => ElementKind::Plugin,
        };
        Written::Class(&written.class, Location::named(kind, "").in_body(body))
    };
    // A `<freejoint>`'s class is a child class: it takes none.
    let joint = |joint: &'a MjcfJoint| {
        joint
            .class
            .as_deref()
            .filter(|_| !joint.freejoint)
            .map(|class| {
                Written::Class(
                    class,
                    Location::named(ElementKind::Joint, &joint.name).in_body(body),
                )
            })
    };
    let geom = |geom: &'a MjcfGeom| {
        geom.class.as_deref().map(|class| {
            let name = geom.name.as_deref().unwrap_or("");
            Written::Class(
                class,
                Location::named(ElementKind::Geom, name).in_body(body),
            )
        })
    };
    let site = |site: &'a MjcfSite| {
        site.class.as_deref().map(|class| {
            Written::Class(
                class,
                Location::named(ElementKind::Site, &site.name).in_body(body),
            )
        })
    };
    let camera = |camera: &'a MjcfCamera| {
        camera.class.as_deref().map(|class| {
            Written::Class(
                class,
                Location::named(ElementKind::Camera, &camera.name).in_body(body),
            )
        })
    };
    let light = |light: &'a MjcfLight| {
        light.class.as_deref().map(|class| {
            Written::Class(
                class,
                Location::named(ElementKind::Light, &light.name).in_body(body),
            )
        })
    };
    let (mut joints, mut geoms, mut sites) = (
        holder.joints.iter(),
        holder.geoms.iter(),
        holder.sites.iter(),
    );
    let (mut bodies, mut frames) = (holder.bodies.iter(), holder.frames.iter());
    let (mut cameras, mut lights) = (holder.cameras.iter(), holder.lights.iter());
    for (k, item) in holder.items.iter().enumerate() {
        out.extend(
            holder
                .child_classes
                .iter()
                .filter(|c| c.item == k)
                .map(child),
        );
        match item {
            MjcfItem::Joint => out.extend(joints.next().and_then(joint)),
            MjcfItem::Geom => out.extend(geoms.next().and_then(geom)),
            MjcfItem::Site => out.extend(sites.next().and_then(site)),
            MjcfItem::Body => out.extend(bodies.next().map(Written::Body)),
            MjcfItem::Frame => out.extend(frames.next().map(|f| Written::Frame(f, body))),
            MjcfItem::Camera => out.extend(cameras.next().and_then(camera)),
            MjcfItem::Light => out.extend(lights.next().and_then(light)),
            // Their classes are child classes, at this entry.
            MjcfItem::Composite | MjcfItem::Flexcomp => {}
        }
    }
    let after = holder.items.len();
    out.extend(
        holder
            .child_classes
            .iter()
            .filter(|c| c.item >= after)
            .map(child),
    );
    out.extend(joints.filter_map(joint));
    out.extend(geoms.filter_map(geom));
    out.extend(sites.filter_map(site));
    out.extend(bodies.map(Written::Body));
    out.extend(frames.map(|f| Written::Frame(f, body)));
    out.extend(cameras.filter_map(camera));
    out.extend(lights.filter_map(light));
}

/// Each geom of `body` (directly or in one of its frames) given its class,
/// then its `fromto`.
fn apply_to_geoms(
    geoms: &mut [MjcfGeom],
    resolver: &DefaultResolver,
    childclass: Option<&str>,
    body: &str,
) -> Result<()> {
    for geom in geoms {
        if geom.class.is_none() {
            geom.class = childclass.map(str::to_string);
        }
        let at =
            Location::named(ElementKind::Geom, geom.name.as_deref().unwrap_or("")).in_body(body);
        *geom = resolver.apply_to_geom(geom).map_err(|e| e.at(at.clone()))?;
        resolve_geom_fromto(geom).map_err(|e| e.with_location_if_unknown(at))?;
    }
    Ok(())
}

/// Each camera, then each light, of `body` (directly or in one of its
/// frames) given its class: its own, else `childclass`.
fn apply_to_cameras_and_lights(
    cameras: &mut [MjcfCamera],
    lights: &mut [MjcfLight],
    resolver: &DefaultResolver,
    childclass: Option<&str>,
    body: &str,
) -> Result<()> {
    for camera in cameras {
        if camera.class.is_none() {
            camera.class = childclass.map(str::to_string);
        }
        let at = Location::named(ElementKind::Camera, &camera.name).in_body(body);
        *camera = resolver.apply_to_camera(camera).map_err(|e| e.at(at))?;
    }
    for light in lights {
        if light.class.is_none() {
            light.class = childclass.map(str::to_string);
        }
        let at = Location::named(ElementKind::Light, &light.name).in_body(body);
        *light = resolver.apply_to_light(light).map_err(|e| e.at(at))?;
    }
    Ok(())
}

/// Each site of `body` (directly or in one of its frames) given its class,
/// then its `fromto`. Each leaves naming its class, the main class's name
/// where neither it nor `childclass` names one, so that a site with none is
/// one a composite made after the classes were applied
/// ([`crate::validation`]'s look-up of a class's values).
fn apply_to_sites(
    sites: &mut [MjcfSite],
    resolver: &DefaultResolver,
    childclass: Option<&str>,
    body: &str,
) -> Result<()> {
    for site in sites {
        if site.class.is_none() {
            site.class = Some(childclass.unwrap_or(MAIN).to_string());
        }
        let at = Location::named(ElementKind::Site, &site.name).in_body(body);
        *site = resolver.apply_to_site(site).map_err(|e| e.at(at.clone()))?;
        resolve_site_fromto(site).map_err(|e| e.with_location_if_unknown(at))?;
    }
    Ok(())
}
