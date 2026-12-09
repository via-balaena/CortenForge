//! The checks MuJoCo 3.5.0's XML reader makes on a value [`MjcfModel`] holds,
//! made again on every model however it was made, so that a model is refused
//! the same however it was made (ledger L505): a model built in code, or read
//! from `.mjb` (which only decodes), reaches the builder without the reader.
//! A document this crate read meets none of them: its reader refused each
//! ([`crate::parser`]). Where MuJoCo's spec (`MjSpec`) loads what these
//! refuse, registry `D-CODE-BUILT` says so.
//!
//! Each fault is named in the reader's words and located by its element's
//! kind and name and the body that holds it, never by an index: before the
//! front end composes frames and makes composites, an index is not MuJoCo's.
//! The model is checked in MuJoCo's schema's order of sections (a model
//! keeps no document's order): the classes, then the world body and its
//! tree, a body before what it holds, which it holds kind by kind.

use nalgebra::Vector4;

use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{MjcfBody, MjcfCamera, MjcfFlexcomp, MjcfFrame, MjcfInertial, MjcfModel};

/// The first fault of `mjcf` this crate's reader refuses as it reads a
/// document, in its words.
pub fn check(mjcf: &MjcfModel) -> Result<()> {
    for class in &mjcf.defaults {
        let at = || Location::named(ElementKind::DefaultClass, &class.class);
        if let Some(geom) = &class.geom {
            let alternatives = [
                geom.axisangle.is_some(),
                geom.xyaxes.is_some(),
                geom.zaxis.is_some(),
                geom.euler.is_some(),
            ];
            orientation("geom", geom.quat, true, alternatives).map_err(|e| e.at(at()))?;
        }
        if let Some(site) = &class.site {
            let alternatives = [
                site.axisangle.is_some(),
                site.xyaxes.is_some(),
                site.zaxis.is_some(),
                site.euler.is_some(),
            ];
            orientation("site", site.quat, true, alternatives).map_err(|e| e.at(at()))?;
        }
        if let Some(camera) = &class.camera {
            camera_orientation(camera).map_err(|e| e.at(at()))?;
        }
    }
    world_body(&mjcf.worldbody)?;
    holdings(&mjcf.worldbody, "world")
}

/// The world body as MuJoCo's reader takes it: no attribute
/// (`xml_native_reader.cc:3508`) and no inertial (`:3545`). Its joints are
/// refused where MuJoCo's compiler refuses them, in its words (`builder::front_end`).
fn world_body(world: &MjcfBody) -> Result<()> {
    let identity = Vector4::new(1.0, 0.0, 0.0, 0.0);
    let attribute = world.name != "world"
        || world.pos.iter().any(|&x| x != 0.0)
        || world.quat != identity
        || world.axisangle.is_some()
        || world.xyaxes.is_some()
        || world.zaxis.is_some()
        || world.euler.is_some()
        || world.childclass.is_some()
        || world.mocap
        || world.sleep.is_some()
        || world.gravcomp.is_some()
        || !world.user.is_empty()
        || world.plugin.is_some();
    if attribute {
        return Err(MjcfError::invalid_model(
            "World body cannot have attributes",
        ));
    }
    if world.inertial.is_some() {
        return Err(MjcfError::invalid_model("World body cannot have inertia"));
    }
    Ok(())
}

/// `body`'s orientation and inertial, then what it holds.
fn body(body: &MjcfBody) -> Result<()> {
    let at = || Location::named(ElementKind::Body, &body.name);
    let alternatives = [
        body.axisangle.is_some(),
        body.xyaxes.is_some(),
        body.zaxis.is_some(),
        body.euler.is_some(),
    ];
    orientation("body", held(body.quat), true, alternatives).map_err(|e| e.at(at()))?;
    if let Some(inertial) = &body.inertial {
        inertial_orientation(inertial)
            .map_err(|e| e.at(Location::named(ElementKind::Inertial, "").in_body(&body.name)))?;
    }
    holdings(body, &body.name)
}

/// What a body (`holder`, the name of the body it is) holds, kind by kind:
/// its geoms, sites, cameras, frames, flexcomps, then its bodies.
fn holdings(b: &MjcfBody, holder: &str) -> Result<()> {
    contents(
        Contents {
            geoms: &b.geoms,
            sites: &b.sites,
            cameras: &b.cameras,
            frames: &b.frames,
            flexcomps: &b.flexcomps,
            bodies: &b.children,
        },
        holder,
    )
}

/// The elements a body or a frame holds.
struct Contents<'a> {
    geoms: &'a [crate::types::MjcfGeom],
    sites: &'a [crate::types::MjcfSite],
    cameras: &'a [MjcfCamera],
    frames: &'a [MjcfFrame],
    flexcomps: &'a [MjcfFlexcomp],
    bodies: &'a [MjcfBody],
}

fn contents(c: Contents<'_>, holder: &str) -> Result<()> {
    for geom in c.geoms {
        let alternatives = [
            geom.axisangle.is_some(),
            geom.xyaxes.is_some(),
            geom.zaxis.is_some(),
            geom.euler.is_some(),
        ];
        orientation("geom", geom.quat, true, alternatives).map_err(|e| {
            e.at(
                Location::named(ElementKind::Geom, geom.name.as_deref().unwrap_or(""))
                    .in_body(holder),
            )
        })?;
    }
    for site in c.sites {
        let alternatives = [
            site.axisangle.is_some(),
            site.xyaxes.is_some(),
            site.zaxis.is_some(),
            site.euler.is_some(),
        ];
        orientation("site", site.quat, true, alternatives)
            .map_err(|e| e.at(Location::named(ElementKind::Site, &site.name).in_body(holder)))?;
    }
    for camera in c.cameras {
        camera_orientation(camera).map_err(|e| {
            e.at(Location::named(ElementKind::Camera, &camera.name).in_body(holder))
        })?;
    }
    for frame in c.frames {
        let alternatives = [
            frame.axisangle.is_some(),
            frame.xyaxes.is_some(),
            frame.zaxis.is_some(),
            frame.euler.is_some(),
        ];
        orientation("frame", held(frame.quat), true, alternatives).map_err(|e| {
            e.at(
                Location::named(ElementKind::Frame, frame.name.as_deref().unwrap_or(""))
                    .in_body(holder),
            )
        })?;
        contents(
            Contents {
                geoms: &frame.geoms,
                sites: &frame.sites,
                cameras: &frame.cameras,
                frames: &frame.frames,
                flexcomps: &frame.flexcomps,
                bodies: &frame.bodies,
            },
            holder,
        )?;
    }
    for flexcomp in c.flexcomps {
        // MuJoCo reads a flexcomp's `quat` with `ReadAttr`, not `ReadQuat`
        // (`parser::flexcomp`): a zero one is not refused. A flexcomp makes
        // the flex of its name, by which it is located.
        let alternatives = [
            flexcomp.axisangle.is_some(),
            flexcomp.xyaxes.is_some(),
            flexcomp.zaxis.is_some(),
            flexcomp.euler.is_some(),
        ];
        orientation("flexcomp", held(flexcomp.quat), false, alternatives).map_err(|e| {
            e.at(Location::named(ElementKind::Flex, &flexcomp.name).in_body(holder))
        })?;
    }
    c.bodies.iter().try_for_each(body)
}

/// An inertial's orientation. A body's second `<inertial>` is read onto its
/// first (`parser::body`), so a read model's inertial may hold one's `quat`
/// beside the other's alternative, which then gives the orientation, as in
/// MuJoCo, and either beside the other's `fullinertia`, which the builder
/// refuses beside an alternative as MuJoCo's compiler does: of the reader's
/// checks, a zero `quat` and two alternatives (a written alternative replaces
/// all four) are the ones a model can be seen to fail.
fn inertial_orientation(inertial: &MjcfInertial) -> Result<()> {
    let alternatives = [
        inertial.axisangle.is_some(),
        inertial.xyaxes.is_some(),
        inertial.zaxis.is_some(),
        inertial.euler.is_some(),
    ];
    let zero = held(inertial.quat).filter(|q| q.iter().all(|&x| x == 0.0));
    orientation("inertial", zero, true, alternatives)
}

/// A camera's alternatives: its `quat`, which the reader reads and checks,
/// is not kept.
fn camera_orientation(camera: &MjcfCamera) -> Result<()> {
    let alternatives = [
        camera.axisangle.is_some(),
        camera.xyaxes.is_some(),
        camera.zaxis.is_some(),
        camera.euler.is_some(),
    ];
    orientation("camera", None, false, alternatives)
}

/// A `quat` the model holds as a value, not an option: written where it is
/// not the identity, which the reader leaves where none is written.
fn held(quat: Vector4<f64>) -> Option<Vector4<f64>> {
    (quat != Vector4::new(1.0, 0.0, 0.0, 0.0)).then_some(quat)
}

/// An `element`'s `quat` (where written) and its alternatives (`axisangle`,
/// `xyaxes`, `zaxis`, `euler`, held or not) as the reader checks them: a
/// zero `quat` where `zero_refused` (`Attrs::quat`), then more than one
/// written (`Attrs::one_orientation`), in its order.
fn orientation(
    element: &str,
    quat: Option<Vector4<f64>>,
    zero_refused: bool,
    alternatives: [bool; 4],
) -> Result<()> {
    if zero_refused && quat.is_some_and(|q| q.iter().all(|&x| x == 0.0)) {
        return Err(MjcfError::invalid_value(
            element,
            "quat",
            "zero quaternion is not allowed",
        ));
    }
    let names = ["axisangle", "xyaxes", "zaxis", "euler"];
    let given: Vec<&str> = quat
        .map(|_| "quat")
        .into_iter()
        .chain(
            names
                .into_iter()
                .zip(alternatives)
                .filter_map(|(n, g)| g.then_some(n)),
        )
        .collect();
    if given.len() > 1 {
        return Err(MjcfError::conflicting(element, &given));
    }
    Ok(())
}
