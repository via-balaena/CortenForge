//! The reader's checks of a number, made on every number a model holds
//! (ledger L531): a model built in code, or read from `.mjb`, reaches the
//! builder holding numbers no reader checked, and a read one holds the
//! vertices the reader makes for a built-in mesh.
//!
//! Each number is refused as the reader refuses it written
//! (`parser::attrs`): a NaN or an infinity (registry `D-NONFINITE`), a
//! number other than zero below the smallest normal double, and, for an
//! attribute MuJoCo 3.5.0 reads as a `float` ([`read_as_float`]), one past a
//! float's range or, other than zero, below its smallest normal float — the
//! last two in the reader's words for a number out of range, the value
//! printed where the reader prints the text written. A mesh's `vertex` below
//! the smallest normal float is taken: the reader makes a built-in mesh's
//! vertices, MuJoCo's own floats, some that small, and the model holds no
//! record of which are written (ledger L532).
//!
//! Three numbers MuJoCo's compiler checks itself are refused in its words
//! where it meets them:
//! - a geom's `size` that is not a number, which MuJoCo checks once the
//!   geom's `fromto`, fit or asset has set the places its type sets
//!   (`user_objects.cc:3677-3776`): passed here and refused with the geom's
//!   size (`validation`, `builder::geom::resolve_geom_fromto`), in MuJoCo's
//!   words where the geom keeps it, in the reader's where one of those, or a
//!   cable's segment (a box's first, `builder::composite`), sets its place or
//!   where it is a class's that no geom keeps;
//! - a mesh's `vertex` that is not finite (`user_mesh.cc:559`): passed here
//!   and refused where this crate checks a mesh's counts, after the names
//!   (`builder::mesh::check_written_counts`, ledger L353), as MuJoCo's
//!   compiler refuses a built-in mesh's made one after its reader's checks;
//! - a height field's `size` that is not a number, which MuJoCo checks on a
//!   geom that takes the field: passed here for the geoms to refuse
//!   (`builder::geom`), and refused in the reader's words where no geom takes
//!   it, once the fields compile (`compile_hfields`).
//!
//! A geom's `fromto` keeps the reader's words: MuJoCo's spec refuses a NaN
//! past its first number in the size it sets ("nan size in geom") and reads
//! a NaN first number as no `fromto` (registry `D-CODE-BUILT`).
//!
//! A geom's or a height field's size is checked here up to its first number
//! that is not a number, a mesh's vertices up to the first that is not
//! finite.
//!
//! Each struct the model holds is taken apart field by field, so a field
//! added to the model is a compile error here until it is checked or passed
//! over. Each element's numbers are checked in the order its reader reads
//! them, and the elements in MuJoCo's schema's order of sections: the
//! compiler, option and statistic, the classes, the numerics, the assets,
//! the world body and its tree (a body, then what it holds kind by kind),
//! the flexes and skins, the contact pairs, the equalities, the tendons, the
//! actuators, the sensors and the keyframes. A number the reader does not
//! read is checked too, named by its field: an option this crate keeps of
//! its own (`regularization`, `friction_smoothing`), and the poses frame
//! expansion fills (a geom's `frame`, a body's `pose_as_written` and
//! `quat_as_written`).
//!
//! A number the front end makes from finite ones can overflow — the size a
//! `fromto` gives a geom or a site, a composite's `fromto`, a cable box's
//! size, a flexcomp point body's inertia, and the `qpos` a keyframe is
//! padded with from a flexcomp point body's position — and is checked where
//! it is made or taken (`builder::geom`, `validation`,
//! `builder::resolve_keyframe`).

use nalgebra::{Vector3, Vector4};

use super::class_location;
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::parser::read_as_float;
use crate::types::{
    CompositeGeom, CompositeJoint, CompositeSite, MjcfActuator, MjcfBody, MjcfCamera, MjcfCompiler,
    MjcfComposite, MjcfConnect, MjcfContact, MjcfContactPair, MjcfDefault, MjcfDistance,
    MjcfEqualityDefaults, MjcfFlex, MjcfFlexEquality, MjcfFlexcomp, MjcfFlexcompEdgeEquality,
    MjcfFrame, MjcfGeom, MjcfGeomDefaults, MjcfHfield, MjcfInertial, MjcfJoint, MjcfJointDefaults,
    MjcfJointEquality, MjcfKeyframe, MjcfLight, MjcfMaterial, MjcfMesh, MjcfMeshDefaults,
    MjcfModel, MjcfNumeric, MjcfOption, MjcfPairDefaults, MjcfSensor, MjcfSensorDefaults, MjcfSite,
    MjcfSiteDefaults, MjcfSkin, MjcfSkinBone, MjcfStatistic, MjcfTendon, MjcfTendonDefaults,
    MjcfTendonEquality, MjcfWeld, Prefix, SpatialPathElement,
};

/// The first number of `mjcf` the reader refuses written, in its words.
pub(super) fn check(mjcf: &MjcfModel) -> Result<()> {
    let MjcfModel {
        name: _,
        option,
        compiler,
        defaults,
        meshes,
        hfields,
        textures: _,
        materials,
        worldbody,
        actuators,
        tendons,
        sensors,
        equality,
        contact,
        skins,
        flex,
        keyframes,
        nkey: _,
        nuserdata: _,
        nuser_cam: _,
        nuser_body: _,
        nuser_jnt: _,
        nuser_geom: _,
        nuser_site: _,
        nuser_tendon: _,
        nuser_actuator: _,
        nuser_sensor: _,
        extensions: _,
        numerics,
        texts: _,
        tuples: _,
        statistic,
    } = mjcf;
    compiler_numbers(compiler)?;
    option_numbers(option)?;
    statistic_numbers(statistic)?;
    for (i, class) in defaults.iter().enumerate() {
        class_numbers(class).map_err(|e| e.at(class_location(class, i)))?;
    }
    for numeric in numerics {
        let MjcfNumeric { name, data } = numeric;
        numbers("numeric", "data", data)
            .map_err(|e| e.at(Location::named(ElementKind::Numeric, name)))?;
    }
    for mesh in meshes {
        mesh_numbers(mesh).map_err(|e| e.at(Location::named(ElementKind::Mesh, &mesh.name)))?;
    }
    for hfield in hfields {
        hfield_numbers(hfield)
            .map_err(|e| e.at(Location::named(ElementKind::Hfield, &hfield.name)))?;
    }
    for material in materials {
        material_numbers(material)
            .map_err(|e| e.at(Location::named(ElementKind::Material, &material.name)))?;
    }
    // The world body's attributes, inertial and joints are not checked here:
    // the reader refuses each before reading a number of it (`parser`,
    // `parser::body`), and a model's are refused so after the numbers
    // (`reader_checks::world_body`, `builder::front_end`). Its numbers no
    // attribute writes, and what else it holds, are checked here.
    body_and(worldbody, false)?;
    for flex in flex {
        flex_numbers(flex, "flex", "vertex")
            .map_err(|e| e.at(Location::named(ElementKind::Flex, &flex.name)))?;
    }
    for skin in skins {
        skin_numbers(skin).map_err(|e| e.at(Location::named(ElementKind::Skin, &skin.name)))?;
    }
    let MjcfContact { pairs, excludes: _ } = contact;
    for (i, pair) in pairs.iter().enumerate() {
        pair_numbers(pair)
            .map_err(|e| e.at(Location::nth(ElementKind::Pair, pair.name.as_deref(), i)))?;
    }
    equality_numbers(equality)?;
    for (i, tendon) in tendons.iter().enumerate() {
        tendon_numbers(tendon, i)?;
    }
    for (i, actuator) in actuators.iter().enumerate() {
        actuator_numbers(actuator).map_err(|e| {
            e.at(Location::nth(
                ElementKind::Actuator,
                Some(&actuator.name),
                i,
            ))
        })?;
    }
    for (i, sensor) in sensors.iter().enumerate() {
        sensor_numbers(sensor)
            .map_err(|e| e.at(Location::nth(ElementKind::Sensor, Some(&sensor.name), i)))?;
    }
    for (i, key) in keyframes.iter().enumerate() {
        key_numbers(key)
            .map_err(|e| e.at(Location::nth(ElementKind::Keyframe, Some(&key.name), i)))?;
    }
    Ok(())
}

/// The numbers a field holds, in the order the reader read them.
trait Numbers {
    fn values(&self) -> impl Iterator<Item = f64> + '_;
}

impl Numbers for f64 {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        std::iter::once(*self)
    }
}

impl Numbers for (f64, f64) {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        [self.0, self.1].into_iter()
    }
}

impl<const N: usize> Numbers for [f64; N] {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.iter().copied()
    }
}

impl Numbers for Vec<f64> {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.iter().copied()
    }
}

impl Numbers for Vector3<f64> {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.iter().copied()
    }
}

impl Numbers for Vector4<f64> {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.iter().copied()
    }
}

impl Numbers for Vec<Vector3<f64>> {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.iter().flat_map(|v| v.iter().copied())
    }
}

impl Numbers for (Vector3<f64>, Vector4<f64>) {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.0.iter().chain(self.1.iter()).copied()
    }
}

impl<const N: usize> Numbers for Prefix<N> {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.given().iter().copied()
    }
}

impl<T: Numbers> Numbers for Option<T> {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.iter().flat_map(Numbers::values)
    }
}

#[cfg(test)]
thread_local! {
    /// Each element and attribute [`numbers`] names, where a test collects
    /// them.
    static NAMED: std::cell::RefCell<Option<Vec<(String, String)>>> =
        const { std::cell::RefCell::new(None) };
}

/// Each number of `attribute` on `element` as the reader checks it written
/// (`parser::attrs`'s `real_token`).
fn numbers(element: &str, attribute: &str, field: &impl Numbers) -> Result<()> {
    checked(element, attribute, field, true)
}

/// `field`'s numbers before its first that is not a number, which is refused
/// where MuJoCo's compiler meets it (a geom's or a height field's size; the
/// module doc).
fn up_to_nan(field: &impl Numbers) -> Vec<f64> {
    field.values().take_while(|x| !x.is_nan()).collect()
}

/// A mesh's vertices before its first that is not finite, as [`numbers`]
/// checks them but a number below the smallest normal float taken: the reader
/// makes a built-in mesh's vertices (`parser::asset`), MuJoCo's own `float`s,
/// some that small, which MuJoCo keeps, and the model holds no record of which
/// vertices are written (ledger L532). One that is not finite is refused
/// where this crate checks a mesh's counts, after the names
/// (`builder::mesh::check_written_counts`), as MuJoCo's compiler refuses a
/// made one after its reader's checks.
fn vertices(field: &impl Numbers) -> Result<()> {
    let finite: Vec<f64> = field.values().take_while(|x| x.is_finite()).collect();
    checked("mesh", "vertex", &finite, false)
}

/// [`numbers`]'s rule; where `small_floats` is false, a float below the
/// smallest normal float is taken.
fn checked(element: &str, attribute: &str, field: &impl Numbers, small_floats: bool) -> Result<()> {
    #[cfg(test)]
    NAMED.with_borrow_mut(|named| {
        if let Some(named) = named {
            named.push((element.to_owned(), attribute.to_owned()));
        }
    });
    let float = read_as_float(element, attribute);
    for x in field.values() {
        if !x.is_finite() {
            return Err(MjcfError::non_finite(element, attribute, x));
        }
        let subnormal = x != 0.0 && x.abs() < f64::MIN_POSITIVE;
        // `as` rounds to the nearest float, past its range to an infinity.
        #[allow(clippy::cast_possible_truncation)]
        let single = x as f32;
        let past_float = float
            && x != 0.0
            && (single.is_infinite() || (small_floats && single.abs() < f32::MIN_POSITIVE));
        if subnormal || past_float {
            return Err(MjcfError::out_of_range_in(
                element,
                attribute,
                format!("{x:?}"),
            ));
        }
    }
    Ok(())
}

fn compiler_numbers(compiler: &MjcfCompiler) -> Result<()> {
    let MjcfCompiler {
        angle: _,
        eulerseq: _,
        meshdir: _,
        texturedir: _,
        assetdir: _,
        autolimits: _,
        inertiafromgeom: _,
        inertiagrouprange: _,
        boundmass,
        boundinertia,
        balanceinertia: _,
        settotalmass,
        strippath: _,
        discardvisual: _,
        fusestatic: _,
        fitaabb: _,
        lengthrange,
        alignfree: _,
        usethread: _,
    } = compiler;
    numbers("compiler", "boundmass", boundmass)?;
    numbers("compiler", "boundinertia", boundinertia)?;
    numbers("compiler", "settotalmass", settotalmass)?;
    let sim_core::LengthRangeOpt {
        mode: _,
        useexisting: _,
        uselimit: _,
        accel,
        maxforce,
        timeconst,
        timestep,
        inttotal,
        interval,
        tolrange,
    } = lengthrange;
    numbers("lengthrange", "accel", accel)?;
    numbers("lengthrange", "maxforce", maxforce)?;
    numbers("lengthrange", "timeconst", timeconst)?;
    numbers("lengthrange", "timestep", timestep)?;
    numbers("lengthrange", "inttotal", inttotal)?;
    numbers("lengthrange", "interval", interval)?;
    numbers("lengthrange", "tolrange", tolrange)
}

fn option_numbers(option: &MjcfOption) -> Result<()> {
    let MjcfOption {
        timestep,
        integrator: _,
        solver: _,
        iterations: _,
        tolerance,
        ls_iterations: _,
        ls_tolerance,
        noslip_iterations: _,
        noslip_tolerance,
        ccd_iterations: _,
        ccd_tolerance,
        sdf_iterations: _,
        sdf_initpoints: _,
        cone: _,
        jacobian: _,
        impratio,
        regularization,
        friction_smoothing,
        gravity,
        wind,
        magnetic,
        density,
        viscosity,
        o_margin,
        o_solimp,
        o_solref,
        o_friction,
        sleep_tolerance,
        actuatorgroupdisable: _,
        flag: _,
    } = option;
    let o = "option";
    numbers(o, "timestep", timestep)?;
    numbers(o, "tolerance", tolerance)?;
    numbers(o, "ls_tolerance", ls_tolerance)?;
    numbers(o, "noslip_tolerance", noslip_tolerance)?;
    numbers(o, "ccd_tolerance", ccd_tolerance)?;
    numbers(o, "impratio", impratio)?;
    numbers(o, "gravity", gravity)?;
    numbers(o, "wind", wind)?;
    numbers(o, "magnetic", magnetic)?;
    numbers(o, "density", density)?;
    numbers(o, "viscosity", viscosity)?;
    numbers(o, "o_margin", o_margin)?;
    numbers(o, "o_solimp", o_solimp)?;
    numbers(o, "o_solref", o_solref)?;
    numbers(o, "o_friction", o_friction)?;
    numbers(o, "sleep_tolerance", sleep_tolerance)?;
    numbers(o, "regularization", regularization)?;
    numbers(o, "friction_smoothing", friction_smoothing)
}

fn statistic_numbers(statistic: &MjcfStatistic) -> Result<()> {
    let MjcfStatistic {
        meaninertia,
        meanmass,
        meansize,
        extent,
        center,
    } = statistic;
    let s = "statistic";
    numbers(s, "meaninertia", meaninertia)?;
    numbers(s, "meanmass", meanmass)?;
    numbers(s, "meansize", meansize)?;
    numbers(s, "extent", extent)?;
    numbers(s, "center", center)
}

/// A class's elements, each as the element it gives values to.
fn class_numbers(class: &MjcfDefault) -> Result<()> {
    let MjcfDefault {
        class: _,
        parent_class: _,
        joint,
        geom,
        actuators,
        tendon,
        sensor,
        mesh,
        site,
        pair,
        equality,
        camera,
        light,
        material,
    } = class;
    joint.as_ref().map_or(Ok(()), joint_class_numbers)?;
    geom.as_ref().map_or(Ok(()), geom_class_numbers)?;
    site.as_ref().map_or(Ok(()), site_class_numbers)?;
    camera.as_ref().map_or(Ok(()), camera_numbers)?;
    light.as_ref().map_or(Ok(()), light_numbers)?;
    mesh.as_ref().map_or(Ok(()), mesh_class_numbers)?;
    material.as_ref().map_or(Ok(()), material_numbers)?;
    pair.as_ref().map_or(Ok(()), pair_class_numbers)?;
    equality.as_ref().map_or(Ok(()), equality_class_numbers)?;
    tendon.as_ref().map_or(Ok(()), tendon_class_numbers)?;
    sensor.as_ref().map_or(Ok(()), sensor_class_numbers)?;
    actuators.iter().try_for_each(actuator_numbers)
}

fn joint_class_numbers(joint: &MjcfJointDefaults) -> Result<()> {
    let MjcfJointDefaults {
        joint_type: _,
        pos,
        limited: _,
        axis,
        ref_pos,
        spring_ref,
        damping,
        stiffness,
        springdamper,
        armature,
        frictionloss,
        group: _,
        range,
        solref_limit,
        solimp_limit,
        solreffriction,
        solimpfriction,
        actuatorgravcomp: _,
        actuatorfrclimited: _,
        actuatorfrcrange,
        margin,
        user,
    } = joint;
    let j = "joint";
    numbers(j, "pos", pos)?;
    numbers(j, "axis", axis)?;
    numbers(j, "springdamper", springdamper)?;
    numbers(j, "ref", ref_pos)?;
    numbers(j, "springref", spring_ref)?;
    numbers(j, "damping", damping)?;
    numbers(j, "stiffness", stiffness)?;
    numbers(j, "armature", armature)?;
    numbers(j, "frictionloss", frictionloss)?;
    numbers(j, "range", range)?;
    numbers(j, "actuatorfrcrange", actuatorfrcrange)?;
    numbers(j, "solreflimit", solref_limit)?;
    numbers(j, "solimplimit", solimp_limit)?;
    numbers(j, "solreffriction", solreffriction)?;
    numbers(j, "solimpfriction", solimpfriction)?;
    numbers(j, "margin", margin)?;
    numbers(j, "user", user)
}

fn geom_class_numbers(geom: &MjcfGeomDefaults) -> Result<()> {
    let MjcfGeomDefaults {
        geom_type: _,
        friction,
        density,
        mass,
        rgba,
        contype: _,
        conaffinity: _,
        condim: _,
        priority: _,
        solmix,
        margin,
        gap,
        solref,
        solimp,
        group: _,
        pos,
        quat,
        euler,
        axisangle,
        xyaxes,
        zaxis,
        size,
        fromto,
        mesh: _,
        hfield: _,
        fitscale,
        material: _,
        fluidshape: _,
        fluidcoef,
        user,
        shellinertia: _,
    } = geom;
    let g = "geom";
    numbers(g, "friction", friction)?;
    numbers(g, "density", density)?;
    numbers(g, "mass", mass)?;
    numbers(g, "rgba", rgba)?;
    numbers(g, "solmix", solmix)?;
    numbers(g, "margin", margin)?;
    numbers(g, "gap", gap)?;
    numbers(g, "solref", solref)?;
    numbers(g, "solimp", solimp)?;
    numbers(g, "pos", pos)?;
    numbers(g, "quat", quat)?;
    numbers(g, "euler", euler)?;
    numbers(g, "axisangle", axisangle)?;
    numbers(g, "xyaxes", xyaxes)?;
    numbers(g, "zaxis", zaxis)?;
    numbers(g, "size", &up_to_nan(size))?;
    numbers(g, "fromto", fromto)?;
    numbers(g, "fitscale", fitscale)?;
    numbers(g, "fluidcoef", fluidcoef)?;
    numbers(g, "user", user)
}

fn site_class_numbers(site: &MjcfSiteDefaults) -> Result<()> {
    let MjcfSiteDefaults {
        site_type: _,
        size,
        rgba,
        group: _,
        pos,
        quat,
        euler,
        axisangle,
        xyaxes,
        zaxis,
        fromto,
        material: _,
        user,
    } = site;
    let s = "site";
    numbers(s, "size", size)?;
    numbers(s, "rgba", rgba)?;
    numbers(s, "pos", pos)?;
    numbers(s, "quat", quat)?;
    numbers(s, "euler", euler)?;
    numbers(s, "axisangle", axisangle)?;
    numbers(s, "xyaxes", xyaxes)?;
    numbers(s, "zaxis", zaxis)?;
    numbers(s, "fromto", fromto)?;
    numbers(s, "user", user)
}

fn mesh_class_numbers(mesh: &MjcfMeshDefaults) -> Result<()> {
    let MjcfMeshDefaults {
        scale,
        maxhullvert: _,
        inertia: _,
    } = mesh;
    numbers("mesh", "scale", scale)
}

fn pair_class_numbers(pair: &MjcfPairDefaults) -> Result<()> {
    let MjcfPairDefaults {
        condim: _,
        friction,
        solref,
        solreffriction,
        solimp,
        margin,
        gap,
    } = pair;
    let p = "pair";
    numbers(p, "margin", margin)?;
    numbers(p, "gap", gap)?;
    numbers(p, "friction", friction)?;
    numbers(p, "solref", solref)?;
    numbers(p, "solreffriction", solreffriction)?;
    numbers(p, "solimp", solimp)
}

fn equality_class_numbers(equality: &MjcfEqualityDefaults) -> Result<()> {
    let MjcfEqualityDefaults {
        active: _,
        solref,
        solimp,
    } = equality;
    numbers("equality", "solref", solref)?;
    numbers("equality", "solimp", solimp)
}

fn tendon_class_numbers(tendon: &MjcfTendonDefaults) -> Result<()> {
    let MjcfTendonDefaults {
        range,
        limited: _,
        stiffness,
        damping,
        frictionloss,
        springlength,
        width,
        rgba,
        group: _,
        solref_limit,
        solimp_limit,
        solreffriction,
        solimpfriction,
        margin,
        material: _,
        user,
    } = tendon;
    let t = "tendon";
    numbers(t, "range", range)?;
    numbers(t, "stiffness", stiffness)?;
    numbers(t, "damping", damping)?;
    numbers(t, "frictionloss", frictionloss)?;
    numbers(t, "springlength", springlength)?;
    numbers(t, "width", width)?;
    numbers(t, "rgba", rgba)?;
    numbers(t, "solreflimit", solref_limit)?;
    numbers(t, "solimplimit", solimp_limit)?;
    numbers(t, "margin", margin)?;
    numbers(t, "solreffriction", solreffriction)?;
    numbers(t, "solimpfriction", solimpfriction)?;
    numbers(t, "user", user)
}

fn sensor_class_numbers(sensor: &MjcfSensorDefaults) -> Result<()> {
    let MjcfSensorDefaults {
        noise,
        cutoff,
        user,
    } = sensor;
    numbers("sensor", "noise", noise)?;
    numbers("sensor", "cutoff", cutoff)?;
    numbers("sensor", "user", user)
}

fn mesh_numbers(mesh: &MjcfMesh) -> Result<()> {
    let MjcfMesh {
        name: _,
        class: _,
        file: _,
        content_type: _,
        scale,
        refpos,
        refquat,
        vertex,
        normal,
        texcoord,
        face: _,
        maxhullvert: _,
        inertia: _,
        plugin: _,
        material: _,
    } = mesh;
    let m = "mesh";
    numbers(m, "refpos", refpos)?;
    numbers(m, "refquat", refquat)?;
    numbers(m, "scale", scale)?;
    vertices(vertex)?;
    numbers(m, "normal", normal)?;
    numbers(m, "texcoord", texcoord)
}

fn hfield_numbers(hfield: &MjcfHfield) -> Result<()> {
    let MjcfHfield {
        name: _,
        size,
        nrow: _,
        ncol: _,
        elevation,
        file: _,
        content_type: _,
    } = hfield;
    numbers("hfield", "size", &up_to_nan(size))?;
    numbers("hfield", "elevation", elevation)
}

fn material_numbers(material: &MjcfMaterial) -> Result<()> {
    let MjcfMaterial {
        name: _,
        class: _,
        textures: _,
        rgba,
    } = material;
    numbers("material", "rgba", rgba)
}

fn camera_numbers(camera: &MjcfCamera) -> Result<()> {
    let MjcfCamera {
        name: _,
        class: _,
        target: _,
        euler,
        axisangle,
        xyaxes,
        zaxis,
        fovy,
        sensorsize,
        resolution: _,
        focal,
        focalpixel,
        principal,
        principalpixel,
        user,
    } = camera;
    let c = "camera";
    numbers(c, "euler", euler)?;
    numbers(c, "axisangle", axisangle)?;
    numbers(c, "xyaxes", xyaxes)?;
    numbers(c, "zaxis", zaxis)?;
    numbers(c, "principalpixel", principalpixel)?;
    numbers(c, "principal", principal)?;
    numbers(c, "focalpixel", focalpixel)?;
    numbers(c, "focal", focal)?;
    numbers(c, "sensorsize", sensorsize)?;
    numbers(c, "fovy", fovy)?;
    numbers(c, "user", user)
}

fn light_numbers(light: &MjcfLight) -> Result<()> {
    let MjcfLight {
        name: _,
        class: _,
        target: _,
        texture: _,
        dir,
    } = light;
    numbers("light", "dir", dir)
}

/// A body's numbers, then what it holds, kind by kind.
fn body_numbers(body: &MjcfBody) -> Result<()> {
    body_and(body, true)
}

/// What `body` holds, kind by kind, after its own numbers, its inertial's and
/// its joints' where `own`.
fn body_and(body: &MjcfBody, own: bool) -> Result<()> {
    let MjcfBody {
        name,
        pos,
        quat,
        axisangle,
        euler,
        xyaxes,
        zaxis,
        pose_as_written,
        quat_as_written,
        cameras,
        lights,
        inertial,
        joints,
        geoms,
        sites,
        frames,
        composites,
        flexcomps,
        children,
        items: _,
        parent: _,
        childclass: _,
        mocap: _,
        sleep: _,
        gravcomp,
        user,
        plugin: _,
        child_classes: _,
    } = body;
    let b = "body";
    let written = || -> Result<()> {
        numbers(b, "pos", pos)?;
        numbers(b, "quat", quat)?;
        numbers(b, "euler", euler)?;
        numbers(b, "axisangle", axisangle)?;
        numbers(b, "xyaxes", xyaxes)?;
        numbers(b, "zaxis", zaxis)?;
        numbers(b, "gravcomp", gravcomp)?;
        numbers(b, "user", user)
    };
    let at = |e: MjcfError| e.at(Location::named(ElementKind::Body, name));
    if own {
        written().map_err(at)?;
    }
    // No attribute writes these, so no reader refuses them at the world
    // body's tag: they are checked on every body.
    numbers(b, "pose_as_written", pose_as_written).map_err(at)?;
    numbers(b, "quat_as_written", quat_as_written).map_err(at)?;
    if let Some(inertial) = inertial.as_ref().filter(|_| own) {
        inertial_numbers(inertial)
            .map_err(|e| e.at(Location::named(ElementKind::Inertial, "").in_body(name)))?;
    }
    for joint in joints.iter().filter(|_| own) {
        joint_numbers(joint)
            .map_err(|e| e.at(Location::named(ElementKind::Joint, &joint.name).in_body(name)))?;
    }
    holdings(
        Holdings {
            geoms,
            sites,
            cameras,
            lights,
            frames,
            composites,
            flexcomps,
            bodies: children,
        },
        name,
    )
}

/// What a body or a frame holds, but a body's joints and inertial, which a
/// frame does not hold.
struct Holdings<'a> {
    geoms: &'a [MjcfGeom],
    sites: &'a [MjcfSite],
    cameras: &'a [MjcfCamera],
    lights: &'a [MjcfLight],
    frames: &'a [MjcfFrame],
    composites: &'a [MjcfComposite],
    flexcomps: &'a [MjcfFlexcomp],
    bodies: &'a [MjcfBody],
}

/// What `body`, the name of the body holding it, holds, kind by kind.
fn holdings(h: Holdings<'_>, body: &str) -> Result<()> {
    for geom in h.geoms {
        geom_numbers(geom).map_err(|e| {
            e.at(
                Location::named(ElementKind::Geom, geom.name.as_deref().unwrap_or(""))
                    .in_body(body),
            )
        })?;
    }
    for site in h.sites {
        site_numbers(site)
            .map_err(|e| e.at(Location::named(ElementKind::Site, &site.name).in_body(body)))?;
    }
    for camera in h.cameras {
        camera_numbers(camera)
            .map_err(|e| e.at(Location::named(ElementKind::Camera, &camera.name).in_body(body)))?;
    }
    for light in h.lights {
        light_numbers(light)
            .map_err(|e| e.at(Location::named(ElementKind::Light, &light.name).in_body(body)))?;
    }
    for frame in h.frames {
        frame_numbers(frame, body)?;
    }
    for composite in h.composites {
        composite_numbers(composite).map_err(|e| {
            e.at(Location::named(ElementKind::Composite, &composite.prefix).in_body(body))
        })?;
    }
    for flexcomp in h.flexcomps {
        flexcomp_numbers(flexcomp)
            .map_err(|e| e.at(Location::named(ElementKind::Flex, &flexcomp.name).in_body(body)))?;
    }
    h.bodies.iter().try_for_each(body_numbers)
}

fn inertial_numbers(inertial: &MjcfInertial) -> Result<()> {
    let MjcfInertial {
        pos,
        quat,
        euler,
        axisangle,
        xyaxes,
        zaxis,
        mass,
        diaginertia,
        fullinertia,
    } = inertial;
    let i = "inertial";
    numbers(i, "pos", pos)?;
    numbers(i, "quat", quat)?;
    numbers(i, "euler", euler)?;
    numbers(i, "axisangle", axisangle)?;
    numbers(i, "xyaxes", xyaxes)?;
    numbers(i, "zaxis", zaxis)?;
    numbers(i, "mass", mass)?;
    numbers(i, "diaginertia", diaginertia)?;
    numbers(i, "fullinertia", fullinertia)
}

fn joint_numbers(joint: &MjcfJoint) -> Result<()> {
    let MjcfJoint {
        name: _,
        class: _,
        joint_type: _,
        freejoint: _,
        align: _,
        pos,
        axis,
        limited: _,
        range,
        ref_pos,
        spring_ref,
        damping,
        stiffness,
        springdamper,
        armature,
        frictionloss,
        group: _,
        solref_limit,
        solimp_limit,
        solreffriction,
        solimpfriction,
        actuatorgravcomp: _,
        actuatorfrclimited: _,
        actuatorfrcrange,
        margin,
        body: _,
        user,
    } = joint;
    let j = "joint";
    numbers(j, "pos", pos)?;
    numbers(j, "axis", axis)?;
    numbers(j, "springdamper", springdamper)?;
    numbers(j, "range", range)?;
    numbers(j, "actuatorfrcrange", actuatorfrcrange)?;
    numbers(j, "ref", ref_pos)?;
    numbers(j, "springref", spring_ref)?;
    numbers(j, "damping", damping)?;
    numbers(j, "stiffness", stiffness)?;
    numbers(j, "armature", armature)?;
    numbers(j, "frictionloss", frictionloss)?;
    numbers(j, "solreflimit", solref_limit)?;
    numbers(j, "solimplimit", solimp_limit)?;
    numbers(j, "solreffriction", solreffriction)?;
    numbers(j, "solimpfriction", solimpfriction)?;
    numbers(j, "margin", margin)?;
    numbers(j, "user", user)
}

fn geom_numbers(geom: &MjcfGeom) -> Result<()> {
    let MjcfGeom {
        name: _,
        class: _,
        geom_type: _,
        pos,
        quat,
        euler,
        axisangle,
        xyaxes,
        zaxis,
        frame,
        size,
        fromto,
        friction,
        density,
        mass,
        rgba,
        contype: _,
        conaffinity: _,
        condim: _,
        mesh: _,
        hfield: _,
        fitscale,
        solref,
        solimp,
        priority: _,
        solmix,
        margin,
        gap,
        group: _,
        material: _,
        fluidshape: _,
        fluidcoef,
        user,
        shellinertia: _,
        plugin: _,
    } = geom;
    let g = "geom";
    numbers(g, "pos", pos)?;
    numbers(g, "quat", quat)?;
    numbers(g, "euler", euler)?;
    numbers(g, "axisangle", axisangle)?;
    numbers(g, "xyaxes", xyaxes)?;
    numbers(g, "zaxis", zaxis)?;
    numbers(g, "size", &up_to_nan(size))?;
    numbers(g, "fromto", fromto)?;
    numbers(g, "friction", friction)?;
    numbers(g, "density", density)?;
    numbers(g, "mass", mass)?;
    numbers(g, "rgba", rgba)?;
    numbers(g, "solref", solref)?;
    numbers(g, "solimp", solimp)?;
    numbers(g, "solmix", solmix)?;
    numbers(g, "margin", margin)?;
    numbers(g, "gap", gap)?;
    numbers(g, "fluidcoef", fluidcoef)?;
    numbers(g, "user", user)?;
    numbers(g, "fitscale", fitscale)?;
    numbers(g, "frame", frame)
}

fn site_numbers(site: &MjcfSite) -> Result<()> {
    let MjcfSite {
        name: _,
        class: _,
        site_type: _,
        pos,
        quat,
        euler,
        axisangle,
        xyaxes,
        zaxis,
        fromto,
        size,
        rgba,
        group: _,
        material: _,
        user,
    } = site;
    let s = "site";
    numbers(s, "pos", pos)?;
    numbers(s, "quat", quat)?;
    numbers(s, "euler", euler)?;
    numbers(s, "axisangle", axisangle)?;
    numbers(s, "xyaxes", xyaxes)?;
    numbers(s, "zaxis", zaxis)?;
    numbers(s, "fromto", fromto)?;
    numbers(s, "size", size)?;
    numbers(s, "rgba", rgba)?;
    numbers(s, "user", user)
}

/// A frame's numbers, then what it holds, of the body `body`.
fn frame_numbers(frame: &MjcfFrame, body: &str) -> Result<()> {
    let MjcfFrame {
        name,
        pos,
        quat,
        axisangle,
        euler,
        xyaxes,
        zaxis,
        childclass: _,
        bodies,
        geoms,
        sites,
        frames,
        composites,
        flexcomps,
        child_classes: _,
        items: _,
        cameras,
        lights,
    } = frame;
    let own = || -> Result<()> {
        let f = "frame";
        numbers(f, "pos", pos)?;
        numbers(f, "quat", quat)?;
        numbers(f, "euler", euler)?;
        numbers(f, "axisangle", axisangle)?;
        numbers(f, "xyaxes", xyaxes)?;
        numbers(f, "zaxis", zaxis)
    };
    own().map_err(|e| {
        e.at(Location::named(ElementKind::Frame, name.as_deref().unwrap_or("")).in_body(body))
    })?;
    holdings(
        Holdings {
            geoms,
            sites,
            cameras,
            lights,
            frames,
            composites,
            flexcomps,
            bodies,
        },
        body,
    )
}

fn composite_numbers(composite: &MjcfComposite) -> Result<()> {
    let MjcfComposite {
        prefix: _,
        comp_type: _,
        count: _,
        offset,
        quat,
        initial: _,
        curve: _,
        size,
        uservert,
        joint,
        geom,
        site,
        skin_material: _,
    } = composite;
    let c = "composite";
    numbers(c, "offset", offset)?;
    numbers(c, "quat", quat)?;
    numbers(c, "size", size)?;
    numbers(c, "vertex", uservert)?;
    joint.as_ref().map_or(Ok(()), composite_joint_numbers)?;
    geom.as_ref().map_or(Ok(()), composite_geom_numbers)?;
    site.as_ref().map_or(Ok(()), composite_site_numbers)
}

fn composite_joint_numbers(joint: &CompositeJoint) -> Result<()> {
    let CompositeJoint {
        group: _,
        stiffness,
        damping,
        armature,
        frictionloss,
        limited: _,
        range,
        solreflimit,
        solimplimit,
        solreffriction,
        solimpfriction,
        margin,
        joint_type: _,
    } = joint;
    let j = "joint";
    numbers(j, "solreflimit", solreflimit)?;
    numbers(j, "solimplimit", solimplimit)?;
    numbers(j, "solreffriction", solreffriction)?;
    numbers(j, "solimpfriction", solimpfriction)?;
    numbers(j, "stiffness", stiffness)?;
    numbers(j, "range", range)?;
    numbers(j, "margin", margin)?;
    numbers(j, "armature", armature)?;
    numbers(j, "damping", damping)?;
    numbers(j, "frictionloss", frictionloss)
}

fn composite_geom_numbers(geom: &CompositeGeom) -> Result<()> {
    let CompositeGeom {
        geom_type: _,
        size,
        rgba,
        contype: _,
        conaffinity: _,
        condim: _,
        group: _,
        friction,
        mass,
        density,
        solmix,
        solref,
        solimp,
        margin,
        gap,
        material: _,
        priority: _,
    } = geom;
    let g = "geom";
    numbers(g, "size", &up_to_nan(size))?;
    numbers(g, "rgba", rgba)?;
    numbers(g, "friction", friction)?;
    numbers(g, "mass", mass)?;
    numbers(g, "density", density)?;
    numbers(g, "solmix", solmix)?;
    numbers(g, "solref", solref)?;
    numbers(g, "solimp", solimp)?;
    numbers(g, "margin", margin)?;
    numbers(g, "gap", gap)
}

fn composite_site_numbers(site: &CompositeSite) -> Result<()> {
    let CompositeSite {
        size,
        group: _,
        material: _,
        rgba,
    } = site;
    numbers("site", "size", size)?;
    numbers("site", "rgba", rgba)
}

fn flexcomp_numbers(flexcomp: &MjcfFlexcomp) -> Result<()> {
    let MjcfFlexcomp {
        name: _,
        kind: _,
        count: _,
        spacing,
        scale,
        mass,
        inertiabox,
        file: _,
        origin,
        pos,
        quat,
        axisangle,
        euler,
        xyaxes,
        zaxis,
        rigid: _,
        point,
        element: _,
        texcoord,
        dof: _,
        pins: _,
        dim: _,
        flex,
        plugin: _,
        class: _,
    } = flexcomp;
    let f = "flexcomp";
    numbers(f, "spacing", spacing)?;
    numbers(f, "scale", scale)?;
    numbers(f, "mass", mass)?;
    numbers(f, "inertiabox", inertiabox)?;
    // Its flex's rgba and radius, where the reader reads them
    // (`flex_numbers` checks them again, and passes them).
    numbers(f, "rgba", &flex.rgba)?;
    numbers(f, "radius", &flex.radius)?;
    numbers(f, "origin", origin)?;
    numbers(f, "pos", pos)?;
    numbers(f, "quat", quat)?;
    numbers(f, "axisangle", axisangle)?;
    numbers(f, "xyaxes", xyaxes)?;
    numbers(f, "zaxis", zaxis)?;
    numbers(f, "euler", euler)?;
    numbers(f, "point", point)?;
    numbers(f, "texcoord", texcoord)?;
    // A flexcomp's vertices the builder makes from its points; any it holds
    // are named by their field.
    flex_numbers(flex, f, "vertices")
}

/// A flex's numbers, its `radius`, `rgba`, vertices, named `vertex`, and
/// `texcoord`, on `element` (`<flex>`, or the `<flexcomp>` that makes it),
/// the others on the child that holds them.
fn flex_numbers(flex: &MjcfFlex, element: &str, vertex: &str) -> Result<()> {
    let MjcfFlex {
        name: _,
        material: _,
        dim: _,
        radius,
        body: _,
        node: _,
        group: _,
        rgba,
        flatskin: _,
        priority: _,
        solmix,
        gap,
        friction,
        condim: _,
        margin,
        solref,
        solimp,
        contype: _,
        conaffinity: _,
        selfcollide: _,
        internal: _,
        activelayers: _,
        vertcollide: _,
        passive: _,
        young,
        poisson,
        damping,
        thickness,
        elastic2d: _,
        bending_model: _,
        edge_stiffness,
        edge_damping,
        edge_equality,
        vertices,
        elements: _,
        texcoord,
        elemtexcoord: _,
        flexcomp_holder: _,
    } = flex;
    numbers(element, "radius", radius)?;
    numbers(element, "rgba", rgba)?;
    numbers(element, vertex, vertices)?;
    numbers(element, "texcoord", texcoord)?;
    let c = "contact";
    numbers(c, "friction", friction)?;
    numbers(c, "solmix", solmix)?;
    numbers(c, "solref", solref)?;
    numbers(c, "solimp", solimp)?;
    numbers(c, "margin", margin)?;
    numbers(c, "gap", gap)?;
    if let Some(edge) = edge_equality {
        let MjcfFlexcompEdgeEquality {
            solref,
            solimp,
            vertices: _,
        } = edge;
        numbers("edge", "solref", solref)?;
        numbers("edge", "solimp", solimp)?;
    }
    numbers("edge", "stiffness", edge_stiffness)?;
    numbers("edge", "damping", edge_damping)?;
    let e = "elasticity";
    numbers(e, "young", young)?;
    numbers(e, "poisson", poisson)?;
    numbers(e, "damping", damping)?;
    numbers(e, "thickness", thickness)
}

fn skin_numbers(skin: &MjcfSkin) -> Result<()> {
    let MjcfSkin {
        name: _,
        file: _,
        material: _,
        bones,
        vertex_positions,
        texcoord,
        faces: _,
        rgba,
        inflate,
        from_cable: _,
    } = skin;
    let s = "skin";
    numbers(s, "rgba", rgba)?;
    numbers(s, "inflate", inflate)?;
    numbers(s, "vertex", vertex_positions)?;
    numbers(s, "texcoord", texcoord)?;
    for bone in bones {
        let MjcfSkinBone {
            body: _,
            bindpos,
            bindquat,
            vertid: _,
            vertweight,
        } = bone;
        numbers("bone", "bindpos", bindpos)?;
        numbers("bone", "bindquat", bindquat)?;
        numbers("bone", "vertweight", vertweight)?;
    }
    Ok(())
}

fn pair_numbers(pair: &MjcfContactPair) -> Result<()> {
    let MjcfContactPair {
        name: _,
        class: _,
        geom1: _,
        geom2: _,
        condim: _,
        friction,
        solref,
        solreffriction,
        solimp,
        margin,
        gap,
    } = pair;
    let p = "pair";
    numbers(p, "friction", friction)?;
    numbers(p, "solref", solref)?;
    numbers(p, "solreffriction", solreffriction)?;
    numbers(p, "solimp", solimp)?;
    numbers(p, "margin", margin)?;
    numbers(p, "gap", gap)
}

/// The equalities kind by kind, each located by its name.
fn equality_numbers(equality: &crate::types::MjcfEquality) -> Result<()> {
    let crate::types::MjcfEquality {
        connects,
        welds,
        joints,
        distances,
        tendons,
        flexes,
        order: _,
    } = equality;
    let at = |name: &Option<String>| {
        Location::named(ElementKind::Equality, name.as_deref().unwrap_or(""))
    };
    for connect in connects {
        let MjcfConnect {
            name,
            class: _,
            body1: _,
            body2: _,
            anchor,
            site1: _,
            site2: _,
            solimp,
            solref,
            active: _,
        } = connect;
        (|| {
            numbers("connect", "anchor", anchor)?;
            numbers("connect", "solimp", solimp)?;
            numbers("connect", "solref", solref)
        })()
        .map_err(|e| e.at(at(name)))?;
    }
    for weld in welds {
        let MjcfWeld {
            name,
            class: _,
            body1: _,
            body2: _,
            site1: _,
            site2: _,
            anchor,
            relpose,
            torquescale,
            solimp,
            solref,
            active: _,
        } = weld;
        (|| {
            numbers("weld", "anchor", anchor)?;
            numbers("weld", "relpose", relpose)?;
            numbers("weld", "torquescale", torquescale)?;
            numbers("weld", "solimp", solimp)?;
            numbers("weld", "solref", solref)
        })()
        .map_err(|e| e.at(at(name)))?;
    }
    for joint in joints {
        let MjcfJointEquality {
            name,
            class: _,
            joint1: _,
            joint2: _,
            polycoef,
            solimp,
            solref,
            active: _,
        } = joint;
        (|| {
            numbers("joint", "polycoef", polycoef)?;
            numbers("joint", "solimp", solimp)?;
            numbers("joint", "solref", solref)
        })()
        .map_err(|e| e.at(at(name)))?;
    }
    for distance in distances {
        let MjcfDistance {
            name,
            class: _,
            geom1: _,
            geom2: _,
            distance,
            solimp,
            solref,
            active: _,
        } = distance;
        (|| {
            numbers("distance", "distance", distance)?;
            numbers("distance", "solimp", solimp)?;
            numbers("distance", "solref", solref)
        })()
        .map_err(|e| e.at(at(name)))?;
    }
    for tendon in tendons {
        let MjcfTendonEquality {
            name,
            class: _,
            tendon1: _,
            tendon2: _,
            polycoef,
            solimp,
            solref,
            active: _,
        } = tendon;
        (|| {
            numbers("tendon", "polycoef", polycoef)?;
            numbers("tendon", "solimp", solimp)?;
            numbers("tendon", "solref", solref)
        })()
        .map_err(|e| e.at(at(name)))?;
    }
    for flex in flexes {
        let MjcfFlexEquality {
            name,
            class: _,
            flex: _,
            solimp,
            solref,
            active: _,
            vertices,
        } = flex;
        let element = if *vertices { "flexvert" } else { "flex" };
        (|| {
            numbers(element, "solimp", solimp)?;
            numbers(element, "solref", solref)
        })()
        .map_err(|e| e.at(at(name)))?;
    }
    Ok(())
}

/// Tendon `i`'s numbers on its element, then its path's: a fixed tendon's
/// joint's `coef`, located at the joint in the tendon, and a pulley's
/// `divisor`.
fn tendon_numbers(tendon: &MjcfTendon, i: usize) -> Result<()> {
    let MjcfTendon {
        name,
        class: _,
        tendon_type,
        range,
        limited: _,
        actuatorfrclimited: _,
        actuatorfrcrange,
        stiffness,
        damping,
        armature,
        frictionloss,
        width,
        rgba,
        group: _,
        solref_limit,
        solimp_limit,
        solreffriction,
        solimpfriction,
        margin,
        material: _,
        springlength,
        path_elements,
        joints,
        user,
    } = tendon;
    let at = || Location::nth(ElementKind::Tendon, Some(name), i);
    let own = || -> Result<()> {
        let t = tendon_type.as_str();
        numbers(t, "range", range)?;
        numbers(t, "actuatorfrcrange", actuatorfrcrange)?;
        numbers(t, "stiffness", stiffness)?;
        numbers(t, "damping", damping)?;
        numbers(t, "armature", armature)?;
        numbers(t, "frictionloss", frictionloss)?;
        numbers(t, "springlength", springlength)?;
        numbers(t, "width", width)?;
        numbers(t, "rgba", rgba)?;
        numbers(t, "solreflimit", solref_limit)?;
        numbers(t, "solimplimit", solimp_limit)?;
        numbers(t, "margin", margin)?;
        numbers(t, "solreffriction", solreffriction)?;
        numbers(t, "solimpfriction", solimpfriction)?;
        numbers(t, "user", user)
    };
    own().map_err(|e| e.at(at()))?;
    for (joint, coef) in joints {
        numbers("joint", "coef", coef).map_err(|e| {
            e.at(Location::named(ElementKind::Joint, joint).within_nth(
                ElementKind::Tendon,
                Some(name),
                i,
            ))
        })?;
    }
    for element in path_elements {
        match element {
            SpatialPathElement::Site { site: _ }
            | SpatialPathElement::Geom {
                geom: _,
                sidesite: _,
            } => {}
            SpatialPathElement::Pulley { divisor } => {
                numbers("pulley", "divisor", divisor).map_err(|e| e.at(at()))?;
            }
        }
    }
    Ok(())
}

/// An actuator's numbers on its element (`<motor>`, `<general>`, …), in its
/// reader's order (`parser::actuator`).
fn actuator_numbers(actuator: &MjcfActuator) -> Result<()> {
    let MjcfActuator {
        name: _,
        class: _,
        actuator_type,
        joint: _,
        site: _,
        tendon: _,
        body: _,
        refsite: _,
        jointinparent: _,
        cranksite: _,
        slidersite: _,
        cranklength,
        gear,
        ctrlrange,
        forcerange,
        ctrllimited: _,
        forcelimited: _,
        kp,
        kv,
        dampratio,
        inheritrange,
        group: _,
        actlimited: _,
        actrange,
        actearly: _,
        lengthrange,
        nsample: _,
        interp: _,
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
        gaintype: _,
        biastype: _,
        dyntype: _,
        gainprm,
        biasprm,
        dynprm,
        user,
    } = actuator;
    let a = actuator_type.as_str();
    numbers(a, "delay", delay)?;
    numbers(a, "ctrlrange", ctrlrange)?;
    numbers(a, "forcerange", forcerange)?;
    numbers(a, "actrange", actrange)?;
    numbers(a, "lengthrange", lengthrange)?;
    numbers(a, "gear", gear)?;
    numbers(a, "cranklength", cranklength)?;
    numbers(a, "kp", kp)?;
    numbers(a, "kv", kv)?;
    numbers(a, "dampratio", dampratio)?;
    numbers(a, "inheritrange", inheritrange)?;
    numbers(a, "gainprm", gainprm)?;
    numbers(a, "biasprm", biasprm)?;
    numbers(a, "dynprm", dynprm)?;
    numbers(a, "tausmooth", tausmooth)?;
    numbers(a, "area", area)?;
    numbers(a, "diameter", diameter)?;
    numbers(a, "timeconst", timeconst)?;
    numbers(a, "timeconst", muscle_timeconst)?;
    numbers(a, "bias", bias)?;
    numbers(a, "range", range)?;
    numbers(a, "force", force)?;
    numbers(a, "scale", scale)?;
    numbers(a, "lmin", lmin)?;
    numbers(a, "lmax", lmax)?;
    numbers(a, "vmax", vmax)?;
    numbers(a, "fpmax", fpmax)?;
    numbers(a, "fvmax", fvmax)?;
    numbers(a, "gain", gain)?;
    numbers(a, "user", user)
}

fn sensor_numbers(sensor: &MjcfSensor) -> Result<()> {
    let MjcfSensor {
        name: _,
        class: _,
        sensor_type,
        objname: _,
        objtype: _,
        reftype: _,
        refname: _,
        noise,
        cutoff,
        user,
        geom1: _,
        geom2: _,
        body1: _,
        body2: _,
        nsample: _,
        interp: _,
        delay,
        interval,
        dim: _,
        needstage: _,
        datatype: _,
    } = sensor;
    let s = sensor_type.as_str();
    numbers(s, "noise", noise)?;
    numbers(s, "cutoff", cutoff)?;
    numbers(s, "user", user)?;
    numbers(s, "delay", delay)?;
    numbers(s, "interval", interval)
}

fn key_numbers(key: &MjcfKeyframe) -> Result<()> {
    let MjcfKeyframe {
        name: _,
        qpos,
        qvel,
        act,
        ctrl,
        mpos,
        mquat,
        time,
    } = key;
    let k = "key";
    numbers(k, "time", time)?;
    numbers(k, "qpos", qpos)?;
    numbers(k, "qvel", qvel)?;
    numbers(k, "act", act)?;
    numbers(k, "ctrl", ctrl)?;
    numbers(k, "mpos", mpos)?;
    numbers(k, "mquat", mquat)
}

#[cfg(test)]
#[allow(clippy::expect_used)]
mod tests {
    use std::collections::{BTreeMap, HashMap, HashSet};

    use super::*;
    use crate::types::{CompositeShape, CompositeType, MjcfEquality, MjcfGeomType, MjcfTendonType};

    /// MuJoCo 3.5.0's schema as `mj_printSchema` prints it: the attributes
    /// of each element by its path (`mujoco/body/geom`).
    fn schema() -> BTreeMap<String, HashSet<&'static str>> {
        let text = include_str!("../../tests/assets/mujoco_schema_3.5.0.txt");
        let mut attrs: BTreeMap<String, HashSet<&str>> = BTreeMap::new();
        let (mut path, mut at) = (Vec::new(), String::new());
        for line in text.lines().filter(|l| !l.trim().is_empty()) {
            let words: Vec<&str> = line.split_whitespace().collect();
            let starts_element = words
                .get(1)
                .is_some_and(|w| w.len() == 3 && w.starts_with('('));
            let rest = if starts_element {
                path.truncate((line.len() - line.trim_start().len()) / 3);
                path.push(words[0].trim_start_matches("(world)"));
                at = path.join("/");
                &words[2..]
            } else {
                &words[..]
            };
            attrs.entry(at.clone()).or_default().extend(rest);
        }
        attrs
    }

    /// A model holding one of each struct the walk takes apart.
    #[allow(clippy::too_many_lines)]
    fn one_of_each() -> MjcfModel {
        let mut class = MjcfDefault::default();
        class.joint = Some(MjcfJointDefaults::default());
        class.geom = Some(MjcfGeomDefaults::default());
        class.site = Some(MjcfSiteDefaults::default());
        class.camera = Some(MjcfCamera::default());
        class.light = Some(MjcfLight::default());
        class.mesh = Some(MjcfMeshDefaults::default());
        class.material = Some(MjcfMaterial::default());
        class.pair = Some(MjcfPairDefaults::default());
        class.equality = Some(MjcfEqualityDefaults::default());
        class.tendon = Some(MjcfTendonDefaults::default());
        class.sensor = Some(MjcfSensorDefaults::default());
        class.actuators = vec![MjcfActuator::default()];
        let composite = MjcfComposite {
            prefix: String::new(),
            comp_type: CompositeType::Grid,
            count: [1; 3],
            offset: [0.0; 3],
            quat: [1.0, 0.0, 0.0, 0.0],
            initial: String::new(),
            curve: [CompositeShape::Line; 3],
            size: [0.0; 3],
            uservert: vec![],
            joint: Some(CompositeJoint {
                group: None,
                stiffness: None,
                damping: None,
                armature: None,
                frictionloss: None,
                limited: None,
                range: None,
                solreflimit: None,
                solimplimit: None,
                solreffriction: None,
                solimpfriction: None,
                margin: None,
                joint_type: None,
            }),
            geom: Some(CompositeGeom {
                geom_type: MjcfGeomType::Sphere,
                size: [0.0; 3],
                rgba: None,
                contype: None,
                conaffinity: None,
                condim: None,
                group: None,
                friction: None,
                mass: None,
                density: None,
                solmix: None,
                solref: None,
                solimp: None,
                margin: None,
                gap: None,
                material: None,
                priority: None,
            }),
            site: Some(CompositeSite {
                size: [0.0; 3],
                group: None,
                material: None,
                rgba: None,
            }),
            skin_material: None,
        };
        let mut flex = MjcfFlex::default();
        flex.edge_equality = Some(MjcfFlexcompEdgeEquality::default());
        let mut flexcomp = MjcfFlexcomp::default();
        flexcomp.flex = flex.clone();
        let mut frame = MjcfFrame::default();
        frame.geoms = vec![MjcfGeom::default()];
        let mut body = MjcfBody::default();
        body.inertial = Some(MjcfInertial::default());
        body.joints = vec![MjcfJoint::default()];
        body.geoms = vec![MjcfGeom::default()];
        body.sites = vec![MjcfSite::default()];
        body.cameras = vec![MjcfCamera::default()];
        body.lights = vec![MjcfLight::default()];
        body.frames = vec![frame];
        body.composites = vec![composite];
        body.flexcomps = vec![flexcomp];
        let mut skin = MjcfSkin::default();
        skin.bones = vec![MjcfSkinBone::default()];
        let mut fixed = MjcfTendon::default();
        fixed.joints = vec![(String::new(), 1.0)];
        let mut spatial = MjcfTendon::default();
        spatial.tendon_type = MjcfTendonType::Spatial;
        spatial.path_elements = vec![SpatialPathElement::Pulley { divisor: 1.0 }];
        let mut on_vertices = MjcfFlexEquality::default();
        on_vertices.vertices = true;
        let mut mjcf = MjcfModel::default();
        mjcf.defaults = vec![class];
        mjcf.numerics = vec![MjcfNumeric::default()];
        mjcf.meshes = vec![MjcfMesh::default()];
        mjcf.hfields = vec![MjcfHfield {
            name: String::new(),
            size: [1.0; 4],
            nrow: 0,
            ncol: 0,
            elevation: None,
            file: None,
            content_type: None,
        }];
        mjcf.materials = vec![MjcfMaterial::default()];
        mjcf.worldbody.children = vec![body];
        mjcf.contact.pairs = vec![MjcfContactPair {
            name: None,
            class: None,
            geom1: String::new(),
            geom2: String::new(),
            condim: None,
            friction: None,
            solref: None,
            solreffriction: None,
            solimp: None,
            margin: None,
            gap: None,
        }];
        mjcf.flex = vec![flex];
        mjcf.skins = vec![skin];
        mjcf.equality = MjcfEquality {
            connects: vec![MjcfConnect::default()],
            welds: vec![MjcfWeld::default()],
            joints: vec![MjcfJointEquality::default()],
            distances: vec![MjcfDistance::default()],
            tendons: vec![MjcfTendonEquality::default()],
            flexes: vec![MjcfFlexEquality::default(), on_vertices],
            order: vec![],
        };
        mjcf.tendons = vec![fixed, spatial];
        mjcf.actuators = vec![MjcfActuator::default()];
        mjcf.sensors = vec![MjcfSensor::default()];
        mjcf.keyframes = vec![MjcfKeyframe::default()];
        mjcf
    }

    /// Each number the walk checks is named by an attribute MuJoCo 3.5.0's
    /// schema gives an element of the name it names (an actuator's, a
    /// sensor's or a tendon's, any kind's: this crate's reader refuses one
    /// its kind does not take before the walk, `reader_checks::attributes`),
    /// but the fields this crate keeps of its own.
    #[test]
    fn each_number_is_named_by_an_attribute_of_mujocos_schema() {
        let schema = schema();
        // An element's attributes are those of every element of its name;
        // an actuator's, a sensor's or a tendon's, any kind's.
        let mut attrs: HashMap<&str, HashSet<&str>> = HashMap::new();
        let mut any_kind: HashSet<&str> = HashSet::new();
        for (path, taken) in &schema {
            let (parent, name) = path.rsplit_once('/').unwrap_or(("", path));
            attrs.entry(name).or_default().extend(taken);
            if ["mujoco/actuator", "mujoco/sensor", "mujoco/tendon"].contains(&parent) {
                any_kind.extend(taken);
            }
        }
        let kinds: HashSet<&str> = schema
            .keys()
            .filter_map(|p| p.rsplit_once('/'))
            .filter(|(parent, _)| {
                ["mujoco/actuator", "mujoco/sensor", "mujoco/tendon"].contains(parent)
            })
            .map(|(_, name)| name)
            .collect();
        NAMED.with_borrow_mut(|named| *named = Some(Vec::new()));
        check(&one_of_each()).expect("a model of defaults holds no number the reader refuses");
        let named = NAMED.with_borrow_mut(Option::take).expect("collected");
        // The fields this crate keeps of its own or fills from others; a
        // frame's, which the printed schema does not hold
        // (`xml_native_reader.cc:3628-3655`); and the elements this crate's
        // reader reads that MuJoCo 3.5.0's does not: a class's `<sensor>`
        // and an `<equality>`'s `<distance>`.
        let unprinted = [
            ("option", "regularization"),
            ("option", "friction_smoothing"),
            ("body", "pose_as_written"),
            ("body", "quat_as_written"),
            ("geom", "frame"),
            ("flexcomp", "vertices"),
            ("frame", "pos"),
            ("frame", "quat"),
            ("frame", "euler"),
            ("frame", "axisangle"),
            ("frame", "xyaxes"),
            ("frame", "zaxis"),
            ("sensor", "noise"),
            ("sensor", "cutoff"),
            ("sensor", "user"),
            ("distance", "distance"),
            ("distance", "solimp"),
            ("distance", "solref"),
        ];
        let unknown: Vec<_> = named
            .iter()
            .filter(|(e, a)| {
                let (e, a) = (e.as_str(), a.as_str());
                let taken = attrs.get(e).is_some_and(|t| t.contains(a))
                    || (kinds.contains(e) && any_kind.contains(a));
                !taken && !unprinted.contains(&(e, a))
            })
            .collect();
        assert!(unknown.is_empty(), "{unknown:?}");
        // Each struct's walk was taken: one of its numbers was named.
        for pair in [
            ("lengthrange", "tolrange"),
            ("statistic", "center"),
            ("numeric", "data"),
            ("mesh", "texcoord"),
            ("hfield", "elevation"),
            ("material", "rgba"),
            ("light", "dir"),
            ("inertial", "fullinertia"),
            ("frame", "zaxis"),
            ("composite", "vertex"),
            ("flexcomp", "point"),
            ("contact", "gap"),
            ("edge", "solimp"),
            ("elasticity", "thickness"),
            ("bone", "vertweight"),
            ("pair", "gap"),
            ("connect", "solref"),
            ("weld", "relpose"),
            ("distance", "distance"),
            ("flexvert", "solref"),
            ("joint", "coef"),
            ("pulley", "divisor"),
            ("key", "mquat"),
        ] {
            assert!(
                named.iter().any(|(e, a)| (e.as_str(), a.as_str()) == pair),
                "{pair:?} not named"
            );
        }
    }
}
