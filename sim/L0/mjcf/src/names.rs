//! A repeated name, refused as MuJoCo 3.5.0 refuses it (book L23).
//!
//! MuJoCo checks a kind's names whenever its reader names an element of it
//! (`mjs_setName`, `user_api.cc:1734-1749`), and again when it compiles the
//! model (`ProcessLists`, `user_model.cc:4888`): of one kind, two elements
//! with one non-empty name are refused, "repeated name 'n' in `kind`"
//! (`CheckRepeat`, `user_model.cc:4448-4475`). The world body is named
//! `world`. Elements of different kinds may share a name. Its reader takes
//! the sections in its own order, the world's bodies last
//! (`mjXReader::Parse`, `xml_native_reader.cc:990-1080`).
//!
//! [`check_names`] takes the sections in that order, then the world's tree,
//! on the model with its classes applied and its frames and composites
//! expanded, where this crate checked a body's, a joint's and an actuator's
//! name before; a composite's bodies are met where the document writes it,
//! among its parent's children. In the tree MuJoCo reads a body's elements
//! in document order, and this crate a body's joints, geoms and sites
//! before its children, so of two repeats there it can name the other
//! (L353). A frame's name, which expanding the frames drops, is collected
//! first ([`frame_names`]) and checked after the tree, where no document
//! this crate refused before for MuJoCo's fault is refused for another; the
//! check does not follow a frame's place among its body's elements, which
//! `MjcfBody::items` records (L353). Where MuJoCo
//! meets a repeated name before another fault and this crate meets the
//! other first (a parse fault, an undefined class, a composite's, a frame
//! repeated before a later name in the tree), this crate names the other
//! (ledger L353).
//!
//! A body's cameras and lights are checked after its sites (ledger L376).
//! A `<custom>` element's name is checked as it is read (`parser::custom`),
//! as MuJoCo's reader checks it; a cable's text, among the texts, after the
//! tree (ledger L503). A mesh's and a
//! height field's written names are checked before any other, before the
//! classes are applied (`builder::mesh::check_written_names`), then the
//! names they take from their files (`builder::mesh::name_assets`), which
//! MuJoCo gives as its compile begins, after every name its reader checks
//! (ledger L353).

use std::collections::{HashMap, HashSet};

use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{EqualityKind, MjcfBody, MjcfFrame, MjcfModel};

/// The world body's name (`mjCModel`'s first body).
const WORLD: &str = "world";

/// The names met so far, one set per kind.
#[derive(Default)]
struct Seen(HashMap<ElementKind, HashSet<String>>);

impl Seen {
    /// Refuses `name` if an earlier element of `kind` has it; an empty name
    /// is no name. `at` locates the element.
    fn add(&mut self, kind: ElementKind, name: &str, at: impl FnOnce() -> Location) -> Result<()> {
        if name.is_empty() || self.0.entry(kind).or_default().insert(name.to_owned()) {
            Ok(())
        } else {
            Err(MjcfError::duplicate_name(kind, name).at(at()))
        }
    }
}

/// Refuses the first element whose name an earlier one of its kind has, in
/// this order, MuJoCo 3.5.0's between sections: the contact pairs, then
/// exclusions; the flexes, then skins; the equalities in document order; the
/// tendons, actuators, sensors and keyframes; then the world's tree, each
/// body, then its joints, geoms, sites, cameras and lights, then its child
/// bodies (MuJoCo reads a body's elements in document order); then the
/// `frames` ([`frame_names`]); then, in MuJoCo's object order (`mjtObj`,
/// `mjmodel.h:278`, `:292`), the skins the cables make, the numerics, the
/// texts (a cable's after the written ones), the tuples and the extension's
/// plugin instances: MuJoCo refuses a repeat of a cable's skin or text, or of
/// a plugin instance, only as it compiles (`ProcessLists`). `parser::custom`
/// refuses a repeated numeric, text or tuple as it reads a document; a model
/// built in code or read from `.mjb` meets them here, as MuJoCo's compiler
/// meets a spec's.
///
/// Within a section and within a body this crate keeps each kind apart, so
/// of two repeats there, the one it names can be another than MuJoCo's
/// (ledger L353).
pub fn check_names(model: &MjcfModel, frames: &[FrameName]) -> Result<()> {
    let mut seen = Seen::default();
    for pair in &model.contact.pairs {
        seen.add(
            ElementKind::Pair,
            pair.name.as_deref().unwrap_or(""),
            Location::unknown,
        )?;
    }
    for exclude in &model.contact.excludes {
        let name = exclude.name.as_deref().unwrap_or("");
        seen.add(ElementKind::Exclude, name, Location::unknown)?;
    }
    for flex in &model.flex {
        seen.add(ElementKind::Flex, &flex.name, Location::unknown)?;
    }
    for skin in model.skins.iter().filter(|s| !s.from_cable) {
        seen.add(ElementKind::Skin, &skin.name, Location::unknown)?;
    }
    let equality = &model.equality;
    for &(kind, idx) in &equality.order {
        let name = match kind {
            EqualityKind::Connect => equality.connects[idx].name.as_deref(),
            EqualityKind::Weld => equality.welds[idx].name.as_deref(),
            EqualityKind::Joint => equality.joints[idx].name.as_deref(),
            EqualityKind::Distance => equality.distances[idx].name.as_deref(),
            EqualityKind::Tendon => equality.tendons[idx].name.as_deref(),
            EqualityKind::Flex => equality.flexes[idx].name.as_deref(),
        };
        seen.add(ElementKind::Equality, name.unwrap_or(""), Location::unknown)?;
    }
    for tendon in &model.tendons {
        seen.add(ElementKind::Tendon, &tendon.name, Location::unknown)?;
    }
    for actuator in &model.actuators {
        seen.add(ElementKind::Actuator, &actuator.name, Location::unknown)?;
    }
    for sensor in &model.sensors {
        seen.add(ElementKind::Sensor, &sensor.name, Location::unknown)?;
    }
    for key in &model.keyframes {
        seen.add(ElementKind::Keyframe, &key.name, Location::unknown)?;
    }
    seen.add(ElementKind::Body, WORLD, Location::unknown)?;
    // The tree, without recursing (it is as deep as `check_tree_depth`
    // lets it be): a body, then its elements, then its children in order.
    body_elements(&model.worldbody, &mut seen)?;
    let mut stack: Vec<&MjcfBody> = model.worldbody.children.iter().rev().collect();
    while let Some(body) = stack.pop() {
        seen.add(ElementKind::Body, &body.name, Location::unknown)?;
        body_elements(body, &mut seen)?;
        stack.extend(body.children.iter().rev());
    }
    for frame in frames {
        seen.add(ElementKind::Frame, &frame.name, || {
            Location::named(ElementKind::Frame, &frame.name).in_body(&frame.body)
        })?;
    }
    // The skins a cable makes, which MuJoCo checks among the elements it
    // made when it compiles (`ProcessLists`), after every name its reader
    // checks, a frame's among them (fix-diff reviews FA-3, FX-3).
    for skin in model.skins.iter().filter(|s| s.from_cable) {
        seen.add(ElementKind::Skin, &skin.name, Location::unknown)?;
    }
    // The texts, the written ones (each checked as it was read,
    // `parser::custom`) and then the one each cable makes: MuJoCo names it as
    // it makes the cable and drops what that check finds (`mjs_setName`'s
    // result, `user_composite.cc:258`; `Compile` clears the error,
    // `user_model.cc:4527`), so a repeat is refused as it compiles, among the
    // texts, after the skins and before the plugins (ledger L503). Of two
    // repeats there, this crate names the first it meets, and MuJoCo the
    // first of its names sorted (`CheckRepeat`, `:4468`; ledger L353).
    for numeric in &model.numerics {
        seen.add(ElementKind::Numeric, &numeric.name, Location::unknown)?;
    }
    for text in &model.texts {
        seen.add(ElementKind::Text, &text.name, Location::unknown)?;
    }
    for tuple in &model.tuples {
        seen.add(ElementKind::Tuple, &tuple.name, Location::unknown)?;
    }
    for plugin in model.extensions.iter().flat_map(|e| &e.plugins) {
        for instance in &plugin.instances {
            seen.add(ElementKind::Plugin, &instance.name, Location::unknown)?;
        }
    }
    Ok(())
}

/// A body's joints', geoms', sites', cameras' and lights' names, for
/// [`check_names`].
fn body_elements(body: &MjcfBody, seen: &mut Seen) -> Result<()> {
    let at = |kind, name: &str| Location::named(kind, name).in_body(&body.name);
    for joint in &body.joints {
        seen.add(ElementKind::Joint, &joint.name, || {
            at(ElementKind::Joint, &joint.name)
        })?;
    }
    for geom in &body.geoms {
        let name = geom.name.as_deref().unwrap_or("");
        seen.add(ElementKind::Geom, name, || at(ElementKind::Geom, name))?;
    }
    for site in &body.sites {
        seen.add(ElementKind::Site, &site.name, || {
            at(ElementKind::Site, &site.name)
        })?;
    }
    for camera in &body.cameras {
        seen.add(ElementKind::Camera, &camera.name, || {
            at(ElementKind::Camera, &camera.name)
        })?;
    }
    for light in &body.lights {
        seen.add(ElementKind::Light, &light.name, || {
            at(ElementKind::Light, &light.name)
        })?;
    }
    Ok(())
}

/// A `<frame>`'s name and the name of the body holding it.
pub struct FrameName {
    name: String,
    body: String,
}

/// Every named `<frame>` of the tree, before its frames are expanded: a
/// body's frames before its child bodies, a frame's nested frames before its
/// bodies (not the document's order, which `items` records: ledger L353).
pub fn frame_names(worldbody: &MjcfBody) -> Vec<FrameName> {
    enum Next<'a> {
        Body(&'a MjcfBody),
        Frame(&'a MjcfFrame, &'a str),
    }
    let mut names = Vec::new();
    let mut stack = vec![Next::Body(worldbody)];
    while let Some(next) = stack.pop() {
        let pending: Vec<Next<'_>> = match next {
            Next::Body(body) => {
                let frames = body.frames.iter().map(|f| Next::Frame(f, &body.name));
                frames.chain(body.children.iter().map(Next::Body)).collect()
            }
            Next::Frame(frame, body) => {
                if let Some(name) = frame.name.as_deref().filter(|n| !n.is_empty()) {
                    names.push(FrameName {
                        name: name.to_owned(),
                        body: body.to_owned(),
                    });
                }
                let frames = frame.frames.iter().map(|f| Next::Frame(f, body));
                frames.chain(frame.bodies.iter().map(Next::Body)).collect()
            }
        };
        stack.extend(pending.into_iter().rev());
    }
    names
}
