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
//! keeps no document's order): the compiler, option and statistic, the
//! classes, the extensions, the numerics, the assets, then the world body and
//! its tree, a body before what it holds, which it holds kind by kind, then
//! the flexes and the equalities. The reader's checks this pass does not make
//! are made where the builder meets the value: a `<size>`'s `nuser_` sizes
//! (`validation::check_user_sizes`), an actuator's targets
//! ([`crate::parser::check_targets`], from `validation`), a sensor's
//! reference (`builder::sensor`).

use std::collections::HashSet;

use nalgebra::Vector4;
use sim_core::FlexBendingType;

use crate::error::{ElementKind, Location, MjcfError, Result, ValueCount};
use crate::types::{
    FlexcompType, MjcfBody, MjcfCamera, MjcfDefault, MjcfExtension, MjcfFlex, MjcfFlexcomp,
    MjcfFrame, MjcfInertial, MjcfModel, MjcfPluginConfig, MjcfPluginRef, MjcfTexture,
};

/// The first fault of `mjcf` this crate's reader refuses as it reads a
/// document, in its words.
pub fn check(mjcf: &MjcfModel) -> Result<()> {
    settings(mjcf)?;
    mjcf.defaults.iter().try_for_each(class)?;
    mjcf.extensions.iter().try_for_each(extension)?;
    for numeric in &mjcf.numerics {
        // `parser::custom`: a numeric's size, at most 500 values (one with
        // none is refused where MuJoCo's compiler refuses it,
        // `builder::tuple`).
        if numeric.data.len() > 500 {
            return Err(MjcfError::invalid_value(
                "numeric",
                "size",
                "custom field size must be between 1 and 500",
            )
            .at(Location::named(ElementKind::Numeric, &numeric.name)));
        }
    }
    assets(mjcf)?;
    world_body(&mjcf.worldbody)?;
    holdings(&mjcf.worldbody, "world")?;
    mjcf.flex.iter().try_for_each(flex)?;
    equalities(mjcf)
}

/// The compiler's, the option's and the statistic's values as the reader
/// reads them (`parser::options`): an `eulerseq` of other than three bytes,
/// an `actuatorgroupdisable` holding group 31, which no group the reader
/// takes sets (it takes 0 to 30), and an `extent` not above zero.
fn settings(mjcf: &MjcfModel) -> Result<()> {
    if mjcf.compiler.eulerseq.len() != 3 {
        return Err(MjcfError::invalid_value(
            "compiler",
            "eulerseq",
            "euler format must have length 3",
        ));
    }
    if mjcf.option.actuatorgroupdisable & (1 << 31) != 0 {
        return Err(MjcfError::invalid_value(
            "option",
            "actuatorgroupdisable",
            "group 31 is not in 0..=30",
        ));
    }
    if mjcf.statistic.extent.is_some_and(|extent| extent <= 0.0) {
        return Err(MjcfError::invalid_value(
            "statistic",
            "extent",
            "extent must be strictly positive",
        ));
    }
    Ok(())
}

/// A class's elements as the reader reads them (`parser::defaults`): its
/// geom's, site's and camera's orientation, its camera's `fovy` beside
/// `sensorsize`, its mesh's `maxhullvert`, and an actuator element written
/// twice (MuJoCo's schema takes each once in a class).
fn class(class: &MjcfDefault) -> Result<()> {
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
        camera_checks(camera).map_err(|e| e.at(at()))?;
    }
    if let Some(mesh) = &class.mesh {
        mesh.maxhullvert
            .map(crate::parser::parse_maxhullvert)
            .transpose()
            .map_err(|e| e.at(at()))?;
    }
    let mut tags = HashSet::new();
    for actuator in &class.actuators {
        let tag = actuator.actuator_type.as_str();
        if !tags.insert(tag) {
            return Err(MjcfError::repeated_element(tag, "default").at(at()));
        }
    }
    Ok(())
}

/// An extension's plugin instances: a config key written twice
/// (`parser::extension`).
fn extension(extension: &MjcfExtension) -> Result<()> {
    for instance in extension.plugins.iter().flat_map(|p| &p.instances) {
        repeated_key(&instance.config)
            .map_err(|e| e.at(Location::named(ElementKind::Plugin, &instance.name)))?;
    }
    Ok(())
}

/// The assets as the reader reads them (`parser::asset`): a mesh's
/// `maxhullvert`, then a texture's `gridlayout`.
fn assets(mjcf: &MjcfModel) -> Result<()> {
    for mesh in &mjcf.meshes {
        mesh.maxhullvert
            .map(crate::parser::parse_maxhullvert)
            .transpose()
            .map_err(|e| e.at(Location::named(ElementKind::Mesh, &mesh.name)))?;
    }
    let unwritten = MjcfTexture::default().gridlayout;
    for texture in &mjcf.textures {
        // MuJoCo's default layout is the one the reader leaves where none is
        // written.
        if texture.gridlayout != unwritten {
            crate::parser::check_gridlayout(&texture.gridlayout, texture.gridsize)
                .map_err(|e| e.at(Location::named(ElementKind::Texture, &texture.name)))?;
        }
    }
    Ok(())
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

/// `body`'s orientation, inertial and plugin, then what it holds.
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
    if let Some(plugin) = &body.plugin {
        plugin_ref(plugin)
            .map_err(|e| e.at(Location::named(ElementKind::Plugin, "").in_body(&body.name)))?;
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
        camera_checks(camera).map_err(|e| {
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
        flexcomp_checks(flexcomp).map_err(|e| {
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

/// A camera's alternatives (its `quat`, which the reader reads and checks,
/// is not kept), then its `fovy` beside a `sensorsize` (`parser::view`).
fn camera_checks(camera: &MjcfCamera) -> Result<()> {
    let alternatives = [
        camera.axisangle.is_some(),
        camera.xyaxes.is_some(),
        camera.zaxis.is_some(),
        camera.euler.is_some(),
    ];
    orientation("camera", None, false, alternatives)?;
    if camera.fovy.is_some() && camera.sensorsize.is_some() {
        return Err(MjcfError::invalid_value(
            "camera",
            "fovy",
            "either 'fovy' or 'sensorsize' attribute can be specified, not both",
        ));
    }
    Ok(())
}

/// A flexcomp as the reader reads it (`parser::flexcomp`): a mesh flexcomp
/// of dim 3 with no `origin`, then its orientation (MuJoCo reads its `quat`
/// with `ReadAttr`, not `ReadQuat`: a zero one is not refused), then a
/// stretch elasticity beside an edge equality.
fn flexcomp_checks(flexcomp: &MjcfFlexcomp) -> Result<()> {
    if flexcomp.origin.is_none() && flexcomp.kind == FlexcompType::Mesh && flexcomp.dim == 3 {
        return Err(MjcfError::invalid_value(
            "flexcomp",
            "origin",
            "origin must be specified for mesh flexcomps if dim=3",
        ));
    }
    let alternatives = [
        flexcomp.axisangle.is_some(),
        flexcomp.xyaxes.is_some(),
        flexcomp.zaxis.is_some(),
        flexcomp.euler.is_some(),
    ];
    orientation("flexcomp", held(flexcomp.quat), false, alternatives)?;
    if flexcomp.flex.elastic2d.stretches() && flexcomp.flex.edge_equality.is_some() {
        return Err(MjcfError::invalid_value(
            "flexcomp",
            "elastic2d",
            "elasticity and edge constraints cannot both be present",
        ));
    }
    Ok(())
}

/// A body's `<plugin>` as the reader reads it (`parser::extension`): a
/// config key written twice, then config beside a named instance.
fn plugin_ref(plugin: &MjcfPluginRef) -> Result<()> {
    repeated_key(&plugin.config)?;
    if plugin.instance.is_some() && !plugin.config.is_empty() {
        return Err(MjcfError::invalid_model(
            "plugin configuration attributes cannot be used in an element \
             that references a predefined plugin instance",
        ));
    }
    Ok(())
}

/// A config key written twice in one plugin's config.
fn repeated_key(config: &[MjcfPluginConfig]) -> Result<()> {
    let mut keys = HashSet::new();
    match config.iter().find(|c| !keys.insert(c.key.as_str())) {
        Some(c) => Err(MjcfError::invalid_value(
            "config",
            "key",
            format!("duplicate config key: {}", c.key),
        )),
        None => Ok(()),
    }
}

/// A deformable flex's bending model other than the default without a
/// bending `elastic2d` (`parser::deformable`): the reader refuses one
/// written; a model holds the default where none is.
fn flex(flex: &MjcfFlex) -> Result<()> {
    if flex.bending_model != FlexBendingType::Cotangent && !flex.elastic2d.bends() {
        return Err(MjcfError::invalid_value(
            "elasticity",
            "bending_model",
            "a bending model needs elastic2d bend or both",
        )
        .at(Location::named(ElementKind::Flex, &flex.name)));
    }
    Ok(())
}

/// A joint or tendon equality's `polycoef` longer than the reader reads
/// (`parser::equality`): eleven coefficients for a joint's, five for a
/// tendon's.
fn equalities(mjcf: &MjcfModel) -> Result<()> {
    let coefficients = mjcf
        .equality
        .joints
        .iter()
        .map(|e| ("joint", 11, &e.name, e.polycoef.len()))
        .chain(
            mjcf.equality
                .tendons
                .iter()
                .map(|e| ("tendon", 5, &e.name, e.polycoef.len())),
        );
    for (element, most, name, found) in coefficients {
        if found > most {
            return Err(MjcfError::wrong_count_in(
                element,
                "polycoef",
                ValueCount::AtMost(most),
                found,
            )
            .at(Location::named(
                ElementKind::Equality,
                name.as_deref().unwrap_or(""),
            )));
        }
    }
    Ok(())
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
