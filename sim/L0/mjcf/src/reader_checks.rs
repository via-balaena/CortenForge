//! The checks MuJoCo 3.5.0's XML reader makes on a value [`MjcfModel`] holds,
//! made again on every model however it was made, so that a model is refused
//! the same however it was made (ledger L505): a model built in code, or read
//! from `.mjb` (which only decodes), reaches the builder without the reader.
//! A document this crate read meets none of them: its reader refused each
//! ([`crate::parser`]). Where MuJoCo's spec (`MjSpec`) loads what these
//! refuse, registry `D-CODE-BUILT` says so.
//!
//! Each fault is named in the reader's words and located by its element's
//! kind and name and the body that holds it; a tendon, an actuator and a
//! sensor by its index among its kind too, as the builder locates one, and a
//! class by its name, the unnamed top class as MuJoCo names it, "main". An
//! element of the tree is located by no index: before the front end composes
//! frames and makes composites, its index is not MuJoCo's.
//! The model is checked in MuJoCo's schema's order of sections (a model
//! keeps no document's order): the compiler, option and statistic, the
//! classes, the extensions, the numerics, the assets, then the world body and
//! its tree, a body before what it holds, which it holds kind by kind, then
//! the flexes, the equalities, the actuators and the sensors. Before them, as
//! MuJoCo's reader checks a document's attributes before it reads a value,
//! the attributes of each struct several elements share, against the element
//! at hand (a joint's element, `<joint>` or `<freejoint>`; an actuator's, a
//! sensor's and a tendon's kind; a class's element; a flexcomp's flex). Then,
//! before any other value, each number the model holds, as the reader refuses
//! one written ([`numbers`], which names the numbers MuJoCo's compiler checks
//! itself and where they are refused). The reader's checks this pass does not
//! make
//! are made where the builder meets the value: a `<size>`'s `nuser_` sizes
//! (`validation::check_user_sizes`), an actuator's targets
//! ([`crate::parser::check_targets`], from `validation`), a sensor's
//! reference (`builder::sensor`).
//!
//! A value the model holds where the reader leaves its default cannot be
//! told from that default written, so it is taken as unwritten where a
//! document writing it is refused: an identity `quat` beside an alternative,
//! MuJoCo's default `gridlayout` on a grid of other cells, a flex's default
//! bending model with no bending `elastic2d`. A body's second `<inertial>`
//! is read onto its first, so an inertial's `quat` beside an alternative is
//! taken ([`inertial_orientation`]). A numeric of more than 500 values is
//! refused in the words of one whose `size` is written (the reader refuses
//! more than 501 written with none as too many values).

mod numbers;

use std::collections::HashSet;

use nalgebra::Vector4;
use sim_core::FlexBendingType;

use crate::defaults::MAIN;
use crate::error::{ElementKind, Location, MjcfError, Result, ValueCount};
use crate::keywords;
use crate::parser::{check_attributes, takes_attribute_at, unknown_texture_role};
use crate::types::{
    FlexcompType, MjcfActuator, MjcfActuatorType, MjcfBody, MjcfCamera, MjcfDefault, MjcfExtension,
    MjcfFlex, MjcfFlexcomp, MjcfFrame, MjcfGeomType, MjcfInertial, MjcfJoint, MjcfJointType,
    MjcfLight, MjcfMaterial, MjcfModel, MjcfPluginConfig, MjcfPluginRef, MjcfSensor,
    MjcfSensorType, MjcfTendon, MjcfTexture, TEXTURE_ROLES,
};

/// The first fault of `mjcf` this crate's reader refuses as it reads a
/// document, in its words; the numbers MuJoCo's compiler checks itself are
/// left to where it checks them ([`numbers`]).
pub fn check(mjcf: &MjcfModel) -> Result<()> {
    attributes(mjcf)?;
    numbers::check(mjcf)?;
    settings(mjcf)?;
    mjcf.defaults
        .iter()
        .enumerate()
        .try_for_each(|(i, default)| class(default, i))?;
    mjcf.extensions.iter().try_for_each(extension)?;
    for numeric in &mjcf.numerics {
        // `parser::custom`: a numeric's size, at most 500 values, in the
        // words of a `size` written (one with none is refused where MuJoCo's
        // compiler refuses it, `builder::tuple`).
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
    equalities(mjcf)?;
    actuators_and_sensors(mjcf)
}

/// The attributes MuJoCo 3.5.0's schema refuses an element ("unrecognized
/// attribute"), which its reader checks of a whole document before it reads
/// a value: of a struct several elements share, a field set that the element
/// at hand does not take ([`check_attributes`]). In the schema's order of
/// sections: the classes, the tree's joints and flexcomps, then the flexes,
/// the tendons, the actuators and the sensors, the last three located as the
/// builder locates them (`builder::resolve`).
fn attributes(mjcf: &MjcfModel) -> Result<()> {
    for (i, default) in mjcf.defaults.iter().enumerate() {
        class_attributes(default).map_err(|e| e.at(class_location(default, i)))?;
    }
    body_attributes(&mjcf.worldbody)?;
    for flex in &mjcf.flex {
        flex_attributes(flex, FLEX)
            .map_err(|e| e.at(Location::named(ElementKind::Flex, &flex.name)))?;
    }
    for (i, tendon) in mjcf.tendons.iter().enumerate() {
        tendon_attributes(tendon)
            .map_err(|e| e.at(Location::nth(ElementKind::Tendon, Some(&tendon.name), i)))?;
    }
    for (i, actuator) in mjcf.actuators.iter().enumerate() {
        actuator_attributes(actuator, "actuator").map_err(|e| {
            e.at(Location::nth(
                ElementKind::Actuator,
                Some(&actuator.name),
                i,
            ))
        })?;
    }
    for (i, sensor) in mjcf.sensors.iter().enumerate() {
        sensor_attributes(sensor)
            .map_err(|e| e.at(Location::nth(ElementKind::Sensor, Some(&sensor.name), i)))?;
    }
    Ok(())
}

/// A class's material, camera, light and actuator elements, whose structs
/// are an element's: MuJoCo's default schema takes no `name` or `class` of
/// any, no `target` of a camera or light, and no `texture` of a light; an
/// actuator element's as [`actuator_attributes`] checks one.
fn class_attributes(default: &MjcfDefault) -> Result<()> {
    if let Some(material) = &default.material {
        let MjcfMaterial {
            name,
            class,
            textures,
            rgba,
        } = material;
        check_attributes(
            "mujoco/default/material",
            &[
                ("name", !name.is_empty()),
                ("class", class.is_some()),
                ("texture", textures.iter().any(Option::is_some)),
                ("rgba", rgba.is_some()),
            ],
        )?;
    }
    if let Some(camera) = &default.camera {
        let MjcfCamera {
            name,
            class,
            target,
            euler,
            axisangle,
            xyaxes,
            zaxis,
            fovy,
            sensorsize,
            resolution,
            focal,
            focalpixel,
            principal,
            principalpixel,
            user,
        } = camera;
        check_attributes(
            "mujoco/default/camera",
            &[
                ("name", !name.is_empty()),
                ("class", class.is_some()),
                ("target", target.is_some()),
                ("euler", euler.is_some()),
                ("axisangle", axisangle.is_some()),
                ("xyaxes", xyaxes.is_some()),
                ("zaxis", zaxis.is_some()),
                ("fovy", fovy.is_some()),
                ("sensorsize", sensorsize.is_some()),
                ("resolution", resolution.is_some()),
                ("focal", focal.is_some()),
                ("focalpixel", focalpixel.is_some()),
                ("principal", principal.is_some()),
                ("principalpixel", principalpixel.is_some()),
                ("user", user.is_some()),
            ],
        )?;
    }
    if let Some(light) = &default.light {
        let MjcfLight {
            name,
            class,
            target,
            texture,
            dir,
        } = light;
        check_attributes(
            "mujoco/default/light",
            &[
                ("name", !name.is_empty()),
                ("class", class.is_some()),
                ("target", target.is_some()),
                ("texture", texture.is_some()),
                ("dir", dir.is_some()),
            ],
        )?;
    }
    default
        .actuators
        .iter()
        .try_for_each(|actuator| actuator_attributes(actuator, "default"))
}

/// The flexcomps and the bodies' joints a body or a frame (of the body
/// `holder`) holds, and those below it, in [`contents`]' order.
fn tree_attributes(c: Contents<'_>, holder: &str) -> Result<()> {
    for frame in c.frames {
        tree_attributes(Contents::of_frame(frame), holder)?;
    }
    for flexcomp in c.flexcomps {
        flex_attributes(&flexcomp.flex, FLEXCOMP).map_err(|e| {
            e.at(Location::named(ElementKind::Flex, &flexcomp.name).in_body(holder))
        })?;
    }
    c.bodies.iter().try_for_each(body_attributes)
}

/// Body `b`'s joints ([`joint_attributes`]), then what it holds
/// ([`tree_attributes`]).
fn body_attributes(b: &MjcfBody) -> Result<()> {
    for joint in &b.joints {
        joint_attributes(joint)
            .map_err(|e| e.at(Location::named(ElementKind::Joint, &joint.name).in_body(&b.name)))?;
    }
    tree_attributes(Contents::of_body(b), &b.name)
}

/// A joint's attributes its element does not take: a `<freejoint>`
/// (`freejoint`) takes only `name`, `group` and `align`, its type free
/// (`parser::body`); a `<joint>` takes no `align`. The body the reader read
/// it in (`body`) is no attribute.
fn joint_attributes(joint: &MjcfJoint) -> Result<()> {
    let MjcfJoint {
        name,
        class,
        joint_type,
        freejoint,
        align,
        pos,
        axis,
        limited,
        range,
        ref_pos,
        spring_ref,
        damping,
        stiffness,
        springdamper,
        armature,
        frictionloss,
        group,
        solref_limit,
        solimp_limit,
        solreffriction,
        solimpfriction,
        actuatorgravcomp,
        actuatorfrclimited,
        actuatorfrcrange,
        margin,
        body: _,
        user,
    } = joint;
    let (element, type_written) = if *freejoint {
        (
            "mujoco/body/freejoint",
            // Free, written or not: the reader sets it (`parse_freejoint_attrs`).
            matches!(joint_type, Some(t) if *t != MjcfJointType::Free),
        )
    } else {
        ("mujoco/body/joint", joint_type.is_some())
    };
    check_attributes(
        element,
        &[
            ("name", !name.is_empty()),
            ("class", class.is_some()),
            ("type", type_written),
            ("align", align.is_some()),
            ("pos", pos.is_some()),
            ("axis", axis.is_some()),
            ("limited", limited.is_some()),
            ("range", range.is_some()),
            ("ref", ref_pos.is_some()),
            ("springref", spring_ref.is_some()),
            ("damping", damping.is_some()),
            ("stiffness", stiffness.is_some()),
            ("springdamper", springdamper.is_some()),
            ("armature", armature.is_some()),
            ("frictionloss", frictionloss.is_some()),
            ("group", group.is_some()),
            ("solreflimit", solref_limit.is_some()),
            ("solimplimit", solimp_limit.is_some()),
            ("solreffriction", solreffriction.is_some()),
            ("solimpfriction", solimpfriction.is_some()),
            ("actuatorgravcomp", actuatorgravcomp.is_some()),
            ("actuatorfrclimited", actuatorfrclimited.is_some()),
            ("actuatorfrcrange", actuatorfrcrange.is_some()),
            ("margin", margin.is_some()),
            ("user", !user.is_empty()),
        ],
    )
}

/// The schema path of a `<deformable>`'s `<flex>`.
const FLEX: &str = "mujoco/deformable/flex";

/// The schema path of a flexcomp, whose flex is a [`MjcfFlex`] too.
const FLEXCOMP: &str = "mujoco/body/flexcomp";

/// A flex's attributes its element (`element`, [`FLEX`] or [`FLEXCOMP`])
/// does not take: a `<flex>`'s `<edge>` takes no `equality`; a flexcomp
/// takes no `body`, `node`, `vertex` or `elemtexcoord`, and its
/// `<elasticity>` no `bending_model` (this crate's extension is a
/// `<flex>`'s). A flexcomp's flex holds no `name`, `dim`, `element` or
/// `texcoord` either: the builder makes its own from the flexcomp's
/// (`builder::flexcomp`). No flex holds a flexcomp
/// holder, which the builder sets on the flex it makes of a flexcomp. The
/// other fields are values both elements take.
fn flex_attributes(flex: &MjcfFlex, element: &str) -> Result<()> {
    let MjcfFlex {
        name,
        material: _,
        dim,
        radius: _,
        body,
        node,
        group: _,
        rgba: _,
        flatskin: _,
        priority: _,
        solmix: _,
        gap: _,
        friction: _,
        condim: _,
        margin: _,
        solref: _,
        solimp: _,
        contype: _,
        conaffinity: _,
        selfcollide: _,
        internal: _,
        activelayers: _,
        vertcollide: _,
        passive: _,
        young: _,
        poisson: _,
        damping: _,
        thickness: _,
        elastic2d: _,
        bending_model,
        edge_stiffness: _,
        edge_damping: _,
        edge_equality,
        vertices,
        elements,
        texcoord,
        elemtexcoord,
        flexcomp_holder,
    } = flex;
    check_attributes(
        element,
        &[
            ("body", !body.is_empty()),
            ("node", !node.is_empty()),
            ("vertex", !vertices.is_empty()),
            ("elemtexcoord", elemtexcoord.is_some()),
        ],
    )?;
    check_attributes(
        &format!("{element}/edge"),
        &[("equality", edge_equality.is_some())],
    )?;
    check_attributes(
        &format!("{element}/elasticity"),
        &[(
            "bending_model",
            *bending_model != FlexBendingType::Cotangent,
        )],
    )?;
    if element == FLEXCOMP {
        let unwritten = MjcfFlex::default();
        let made = [
            ("name", *name != unwritten.name),
            ("dim", *dim != unwritten.dim),
            ("element", !elements.is_empty()),
            ("texcoord", texcoord.is_some()),
        ];
        if let Some(&(attribute, _)) = made.iter().find(|&&(_, held)| held) {
            return Err(MjcfError::invalid_value(
                "flexcomp",
                attribute,
                format!("a flexcomp's flex takes its {attribute} from the flexcomp"),
            ));
        }
    }
    if flexcomp_holder.is_some() {
        return Err(MjcfError::invalid_model(
            "a flex's flexcomp holder is set by the builder, on the flex it makes of a flexcomp",
        ));
    }
    Ok(())
}

/// An attribute a tendon's kind does not take (`mujoco/tendon/<kind>`: a
/// fixed tendon no `width`, `rgba` or `material`). Its path is checked with
/// the compiler's checks (`builder::tendon`).
fn tendon_attributes(tendon: &MjcfTendon) -> Result<()> {
    let MjcfTendon {
        name,
        class,
        tendon_type,
        range,
        limited,
        actuatorfrclimited,
        actuatorfrcrange,
        stiffness,
        damping,
        armature,
        frictionloss,
        width,
        rgba,
        group,
        solref_limit,
        solimp_limit,
        solreffriction,
        solimpfriction,
        margin,
        material,
        springlength,
        path_elements: _,
        joints: _,
        user,
    } = tendon;
    check_attributes(
        &format!("mujoco/tendon/{}", tendon_type.as_str()),
        &[
            ("name", !name.is_empty()),
            ("class", class.is_some()),
            ("range", range.is_some()),
            ("limited", limited.is_some()),
            ("actuatorfrclimited", actuatorfrclimited.is_some()),
            ("actuatorfrcrange", actuatorfrcrange.is_some()),
            ("stiffness", stiffness.is_some()),
            ("damping", damping.is_some()),
            ("armature", armature.is_some()),
            ("frictionloss", frictionloss.is_some()),
            ("width", width.is_some()),
            ("rgba", rgba.is_some()),
            ("group", group.is_some()),
            ("solreflimit", solref_limit.is_some()),
            ("solimplimit", solimp_limit.is_some()),
            ("solreffriction", solreffriction.is_some()),
            ("solimpfriction", solimpfriction.is_some()),
            ("margin", margin.is_some()),
            ("material", material.is_some()),
            ("springlength", springlength.is_some()),
            ("user", !user.is_empty()),
        ],
    )
}

/// An attribute an actuator's kind does not take, as an element
/// (`parent` "actuator") or a class's ("default"): MuJoCo's schema with
/// this crate's extensions (a `<muscle>`'s `actearly`, D-MUSCLE-ACTEARLY; a
/// position's or muscle's `actlimited` and `actrange`,
/// D-ACTUATOR-ACTLIMITED). A `timeconst` is held as one value but on a
/// muscle, whose reader reads two: one held in the other kind's form on a kind
/// that takes a `timeconst` (a `<position>`, `<cylinder>` or `<muscle>`) is
/// refused as the reader refuses that count written, and on another kind as
/// the attribute it does not take.
fn actuator_attributes(actuator: &MjcfActuator, parent: &str) -> Result<()> {
    let MjcfActuator {
        name,
        class,
        actuator_type,
        joint,
        site,
        tendon,
        body,
        refsite,
        jointinparent,
        cranksite,
        slidersite,
        cranklength,
        gear,
        ctrlrange,
        forcerange,
        ctrllimited,
        forcelimited,
        kp,
        kv,
        dampratio,
        inheritrange,
        group,
        actlimited,
        actrange,
        actearly,
        lengthrange,
        nsample,
        interp,
        delay,
        area,
        diameter,
        timeconst,
        bias,
        muscle_timeconst,
        range,
        force,
        scale,
        lmin,
        lmax,
        vmax,
        fpmax,
        fvmax,
        tausmooth,
        gain,
        gaintype,
        biastype,
        dyntype,
        gainprm,
        biasprm,
        dynprm,
        user,
    } = actuator;
    let element = actuator_type.as_str();
    let path = format!("mujoco/{parent}/{element}");
    let muscle = *actuator_type == MjcfActuatorType::Muscle;
    if takes_attribute_at(&path, "timeconst") == Some(true)
        && ((muscle && timeconst.is_some()) || (!muscle && muscle_timeconst.is_some()))
    {
        let (expected, found) = if muscle { (2, 1) } else { (1, 2) };
        return Err(MjcfError::wrong_count_in(
            element,
            "timeconst",
            ValueCount::Exactly(expected),
            found,
        ));
    }
    check_attributes(
        &path,
        &[
            ("name", !name.is_empty()),
            ("class", class.is_some()),
            ("joint", joint.is_some()),
            ("jointinparent", jointinparent.is_some()),
            ("tendon", tendon.is_some()),
            ("cranksite", cranksite.is_some()),
            ("site", site.is_some()),
            ("body", body.is_some()),
            ("refsite", refsite.is_some()),
            ("slidersite", slidersite.is_some()),
            ("cranklength", cranklength.is_some()),
            ("group", group.is_some()),
            ("nsample", nsample.is_some()),
            ("interp", interp.is_some()),
            ("delay", delay.is_some()),
            ("ctrllimited", ctrllimited.is_some()),
            ("forcelimited", forcelimited.is_some()),
            ("actlimited", actlimited.is_some()),
            ("ctrlrange", ctrlrange.is_some()),
            ("forcerange", forcerange.is_some()),
            ("actrange", actrange.is_some()),
            ("lengthrange", lengthrange.is_some()),
            ("gear", gear.is_some()),
            ("kp", kp.is_some()),
            ("kv", kv.is_some()),
            ("dampratio", dampratio.is_some()),
            ("inheritrange", inheritrange.is_some()),
            (
                "timeconst",
                timeconst.is_some() || muscle_timeconst.is_some(),
            ),
            ("area", area.is_some()),
            ("diameter", diameter.is_some()),
            ("bias", bias.is_some()),
            ("range", range.is_some()),
            ("force", force.is_some()),
            ("scale", scale.is_some()),
            ("lmin", lmin.is_some()),
            ("lmax", lmax.is_some()),
            ("vmax", vmax.is_some()),
            ("fpmax", fpmax.is_some()),
            ("fvmax", fvmax.is_some()),
            ("tausmooth", tausmooth.is_some()),
            ("gain", gain.is_some()),
            ("gaintype", gaintype.is_some()),
            ("biastype", biastype.is_some()),
            ("dyntype", dyntype.is_some()),
            ("gainprm", gainprm.is_some()),
            ("biasprm", biasprm.is_some()),
            ("dynprm", dynprm.is_some()),
            ("actearly", actearly.is_some()),
            ("user", !user.is_empty()),
        ],
    )
}

/// An attribute a sensor's kind does not take (`mujoco/sensor/<kind>`, with
/// this crate's `class`, D-SENSOR-DEFAULTS). Its object is held as one name
/// whatever attribute wrote it (`parser::sensor`), so it counts only on a
/// kind that takes none of them; its `objtype` but on a rangefinder, whose
/// reader holds "camera" there for its `camera`.
fn sensor_attributes(sensor: &MjcfSensor) -> Result<()> {
    let MjcfSensor {
        name,
        class,
        sensor_type,
        objname,
        objtype,
        reftype,
        refname,
        noise,
        cutoff,
        user,
        geom1,
        geom2,
        body1,
        body2,
        nsample,
        interp,
        delay,
        interval,
        dim,
        needstage,
        datatype,
    } = sensor;
    let path = format!("mujoco/sensor/{}", sensor_type.as_str());
    let objects = [
        "joint", "site", "body", "geom", "tendon", "actuator", "objname", "camera",
    ];
    let names_an_object = objects
        .iter()
        .any(|attribute| takes_attribute_at(&path, attribute) == Some(true));
    let camera =
        *sensor_type == MjcfSensorType::Rangefinder && objtype.as_deref() == Some("camera");
    check_attributes(
        &path,
        &[
            ("name", !name.is_empty()),
            ("class", class.is_some()),
            ("objname", objname.is_some() && !names_an_object),
            ("objtype", objtype.is_some() && !camera),
            ("reftype", reftype.is_some()),
            ("refname", refname.is_some()),
            ("noise", noise.is_some()),
            ("cutoff", cutoff.is_some()),
            ("user", !user.is_empty()),
            ("geom1", geom1.is_some()),
            ("geom2", geom2.is_some()),
            ("body1", body1.is_some()),
            ("body2", body2.is_some()),
            ("nsample", nsample.is_some()),
            ("interp", interp.is_some()),
            ("delay", delay.is_some()),
            ("interval", interval.is_some()),
            ("dim", dim.is_some()),
            ("needstage", needstage.is_some()),
            ("datatype", datatype.is_some()),
        ],
    )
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
/// geom's orientation, its site's type and orientation, its camera's
/// orientation and `fovy` beside `sensorsize`, its mesh's `maxhullvert`, its
/// material's texture role, an actuator element written twice (MuJoCo's
/// schema takes each once in a class), then each actuator's keywords
/// ([`actuator_keywords`]).
fn class(class: &MjcfDefault, i: usize) -> Result<()> {
    let at = || class_location(class, i);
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
        keyword(
            "site",
            "type",
            site.site_type.as_deref(),
            MjcfGeomType::from_str,
        )
        .map_err(|e| e.at(at()))?;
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
    if let Some(material) = &class.material {
        user_role(material).map_err(|e| e.at(at()))?;
    }
    let mut tags = HashSet::new();
    for actuator in &class.actuators {
        let tag = actuator.actuator_type.as_str();
        if !tags.insert(tag) {
            return Err(MjcfError::repeated_element(tag, "default").at(at()));
        }
    }
    for actuator in &class.actuators {
        actuator_keywords(actuator).map_err(|e| e.at(at()))?;
    }
    Ok(())
}

/// Where a class's fault is: at its name; the unnamed top class at MuJoCo's
/// name for it, "main", as the builder names it (`defaults`); a nested class
/// without a name, which only code makes and the builder refuses later
/// (`DefaultResolver::new`), at its place `i` among the classes.
pub fn class_location(class: &MjcfDefault, i: usize) -> Location {
    match (class.class.is_empty(), &class.parent_class) {
        (false, _) => Location::named(ElementKind::DefaultClass, &class.class),
        (true, None) => Location::named(ElementKind::DefaultClass, MAIN),
        (true, Some(_)) => Location::nth(ElementKind::DefaultClass, None, i),
    }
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
/// `maxhullvert`, a texture's `gridlayout`, then a material's texture role.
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
    for material in &mjcf.materials {
        user_role(material)
            .map_err(|e| e.at(Location::named(ElementKind::Material, &material.name)))?;
    }
    Ok(())
}

/// A material's texture in role 0, `user`, which no document can give it:
/// the reader refuses that `<layer>` role, and the material's `texture`
/// gives role 1 (`parser::view`).
fn user_role(material: &MjcfMaterial) -> Result<()> {
    match material.textures[0] {
        Some(_) => Err(unknown_texture_role(TEXTURE_ROLES[0])),
        None => Ok(()),
    }
}

/// The world body as MuJoCo's reader takes it: no attribute
/// (`xml_native_reader.cc:3508`) and no inertial (`:3527`); and as this
/// crate's reader takes it, no `<plugin>`, which it does not read
/// (`parser::body`, registry `D-UNREAD-ELEMENT`). Its joints are refused
/// where MuJoCo's compiler refuses them, in its words (`builder::front_end`).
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
        || !world.user.is_empty();
    if attribute {
        return Err(MjcfError::invalid_model(
            "World body cannot have attributes",
        ));
    }
    if world.inertial.is_some() {
        return Err(MjcfError::invalid_model("World body cannot have inertia"));
    }
    if world.plugin.is_some() {
        // The words of `parser::attrs::unread_child_of` for the world body's
        // `<plugin>`, which MuJoCo's schema gives a body.
        return Err(MjcfError::unsupported(
            "<plugin> in <worldbody> (registry D-UNREAD-ELEMENT)",
        ));
    }
    Ok(())
}

/// `body`'s orientation, `sleep`, inertial and plugin, then what it holds.
fn body(body: &MjcfBody) -> Result<()> {
    let at = || Location::named(ElementKind::Body, &body.name);
    let alternatives = [
        body.axisangle.is_some(),
        body.xyaxes.is_some(),
        body.zaxis.is_some(),
        body.euler.is_some(),
    ];
    orientation("body", held(body.quat), true, alternatives).map_err(|e| e.at(at()))?;
    keyword("body", "sleep", body.sleep.as_deref(), keywords::body_sleep)
        .map_err(|e| e.at(at()))?;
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
/// its geoms, sites (their type and orientation), cameras, frames,
/// flexcomps, then its bodies.
fn holdings(b: &MjcfBody, holder: &str) -> Result<()> {
    contents(Contents::of_body(b), holder)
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

impl<'a> Contents<'a> {
    /// What body `b` holds.
    fn of_body(b: &'a MjcfBody) -> Self {
        Self {
            geoms: &b.geoms,
            sites: &b.sites,
            cameras: &b.cameras,
            frames: &b.frames,
            flexcomps: &b.flexcomps,
            bodies: &b.children,
        }
    }

    /// What frame `frame` holds.
    fn of_frame(frame: &'a MjcfFrame) -> Self {
        Self {
            geoms: &frame.geoms,
            sites: &frame.sites,
            cameras: &frame.cameras,
            frames: &frame.frames,
            flexcomps: &frame.flexcomps,
            bodies: &frame.bodies,
        }
    }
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
        let at = || Location::named(ElementKind::Site, &site.name).in_body(holder);
        keyword(
            "site",
            "type",
            site.site_type.as_deref(),
            MjcfGeomType::from_str,
        )
        .map_err(|e| e.at(at()))?;
        let alternatives = [
            site.axisangle.is_some(),
            site.xyaxes.is_some(),
            site.zaxis.is_some(),
            site.euler.is_some(),
        ];
        orientation("site", site.quat, true, alternatives).map_err(|e| e.at(at()))?;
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
        contents(Contents::of_frame(frame), holder)?;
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
/// with `ReadAttr`, not `ReadQuat`: a zero one is not refused), its
/// `<contact>`'s `selfcollide`, then a stretch elasticity beside an edge
/// equality.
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
    selfcollide(&flexcomp.flex)?;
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

/// A deformable flex as the reader reads it (`parser::deformable`): its
/// `<contact>`'s `selfcollide`, then a bending model other than the default
/// without a bending `elastic2d` (the reader refuses one written; a model
/// holds the default where none is).
fn flex(flex: &MjcfFlex) -> Result<()> {
    selfcollide(flex).map_err(|e| e.at(Location::named(ElementKind::Flex, &flex.name)))?;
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

/// A flex's `selfcollide`, which the reader reads on its `<contact>`
/// (`parser::deformable`).
fn selfcollide(flex: &MjcfFlex) -> Result<()> {
    keyword(
        "contact",
        "selfcollide",
        flex.selfcollide.as_deref(),
        keywords::flex_selfcollide,
    )
}

/// The actuators' and sensors' keywords as the reader reads them
/// (`parser::actuator`, `parser::sensor`): an actuator's ([`actuator_keywords`]),
/// then a sensor's `interp`, each located as the builder locates it.
fn actuators_and_sensors(mjcf: &MjcfModel) -> Result<()> {
    for (i, actuator) in mjcf.actuators.iter().enumerate() {
        actuator_keywords(actuator).map_err(|e| {
            e.at(Location::nth(
                ElementKind::Actuator,
                Some(&actuator.name),
                i,
            ))
        })?;
    }
    for (i, sensor) in mjcf.sensors.iter().enumerate() {
        keyword(
            sensor.sensor_type.as_str(),
            "interp",
            sensor.interp.as_deref(),
            keywords::interp,
        )
        .map_err(|e| e.at(Location::nth(ElementKind::Sensor, Some(&sensor.name), i)))?;
    }
    Ok(())
}

/// An actuator's keywords the reader reads as text, in MuJoCo's reader's
/// order: its `interp` (`xml_native_reader.cc:2290-2307`), then a
/// `<general>`'s `dyntype`, `gaintype` and `biastype` (`:2375`, `:2378`,
/// `:2381`; another kind holding one is refused as an attribute it does not
/// take, [`actuator_attributes`]).
fn actuator_keywords(actuator: &MjcfActuator) -> Result<()> {
    let element = actuator.actuator_type.as_str();
    keyword(
        element,
        "interp",
        actuator.interp.as_deref(),
        keywords::interp,
    )?;
    if actuator.actuator_type == MjcfActuatorType::General {
        keyword(
            element,
            "dyntype",
            actuator.dyntype.as_deref(),
            keywords::dyn_type,
        )?;
        keyword(
            element,
            "gaintype",
            actuator.gaintype.as_deref(),
            keywords::gain_type,
        )?;
        keyword(
            element,
            "biastype",
            actuator.biastype.as_deref(),
            keywords::bias_type,
        )?;
    }
    Ok(())
}

/// A keyword the reader reads as text (`Attrs::keyword_text`), refused where
/// `parse` does not know it.
fn keyword<T>(
    element: &str,
    attribute: &str,
    word: Option<&str>,
    parse: impl Fn(&str) -> Option<T>,
) -> Result<()> {
    match word {
        Some(word) if parse(word).is_none() => {
            Err(MjcfError::invalid_keyword(element, attribute, word))
        }
        _ => Ok(()),
    }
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
