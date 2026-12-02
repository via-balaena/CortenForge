//! `<camera>` and `<light>`, read as MuJoCo 3.5.0's reader reads them
//! (`OneCamera`, `OneLight`, `xml_native_reader.cc:1949-2058`), in a body, a
//! frame, the world body and a `<default>`: each attribute in MuJoCo's order,
//! with its type and count, what the compiler checks kept ([`MjcfCamera`],
//! [`MjcfLight`]) and the rest dropped (book L47's accepted-with-no-effect
//! kinds; registries `D-CAMERA`, `D-LIGHT`).

use quick_xml::events::BytesStart;

use crate::error::{MjcfError, Result};
use crate::types::{MjcfCamera, MjcfLight};

use super::attrs::Attrs;

/// MuJoCo's tracking modes (`camlight_map`, `xml_native_reader.cc:601-607`).
const MODES: [&str; 5] = ["fixed", "track", "trackcom", "targetbody", "targetbodycom"];

/// A `<camera>`. Refused as MuJoCo refuses it: a
/// keyword outside its map, a number list of another count, a zero `quat`,
/// two orientations, an `output` keyword unknown or repeated, and `fovy`
/// beside `sensorsize` ("either 'fovy' or 'sensorsize' attribute can be
/// specified, not both", where both are written on the element: one from its
/// class and one its own load).
///
/// `in_class`: a class's camera (`<default><camera>`), whose schema takes no
/// name, class or target.
pub(super) fn read_camera(e: &BytesStart, in_class: bool) -> Result<MjcfCamera> {
    let path = if in_class {
        "mujoco/default/camera"
    } else {
        "mujoco/body/camera"
    };
    Attrs::read(e, path, |a| {
        let mut camera = MjcfCamera::default();
        if !in_class {
            camera.name = a.string("name").unwrap_or_default();
            camera.class = a.string("class");
            camera.target = a.string("target").filter(|t| !t.is_empty());
        }
        a.keyword("mode", |m| MODES.contains(&m).then_some(()))?;
        a.vec3("pos")?;
        a.quat("quat")?;
        a.one_orientation()?;
        camera.euler = a.vec3("euler")?;
        camera.axisangle = a.vec4("axisangle")?;
        camera.xyaxes = a.array("xyaxes")?;
        camera.zaxis = a.vec3("zaxis")?;
        a.real("ipd")?;
        a.keyword("projection", |p| {
            matches!(p, "perspective" | "orthographic").then_some(())
        })?;
        camera.principalpixel = a.array("principalpixel")?;
        camera.principal = a.array("principal")?;
        camera.focalpixel = a.array("focalpixel")?;
        camera.focal = a.array("focal")?;
        camera.resolution = a.int_array("resolution")?;
        a.keywords(
            "output",
            &["rgb", "depth", "distance", "normal", "segmentation"],
        )?;
        camera.sensorsize = a.array("sensorsize")?;
        camera.fovy = a.real("fovy")?;
        if camera.fovy.is_some() && camera.sensorsize.is_some() {
            return Err(MjcfError::invalid_value(
                "camera",
                "fovy",
                "either 'fovy' or 'sensorsize' attribute can be specified, not both",
            ));
        }
        camera.user = a.vector("user")?;
        Ok(camera)
    })
}

/// A `<light>`. Refused as MuJoCo refuses it: a
/// keyword outside its map, a number list of another count, and
/// `directional` beside `type` ("type and directional cannot both be
/// defined", whatever their values, where both are written on the element).
///
/// `in_class`: a class's light (`<default><light>`), whose schema takes no
/// name, class, target or texture.
pub(super) fn read_light(e: &BytesStart, in_class: bool) -> Result<MjcfLight> {
    let path = if in_class {
        "mujoco/default/light"
    } else {
        "mujoco/body/light"
    };
    Attrs::read(e, path, |a| {
        let mut light = MjcfLight::default();
        if !in_class {
            light.name = a.string("name").unwrap_or_default();
            light.class = a.string("class");
            light.texture = a.string("texture").filter(|t| !t.is_empty());
            light.target = a.string("target").filter(|t| !t.is_empty());
        }
        a.keyword("mode", |m| MODES.contains(&m).then_some(()))?;
        let directional = a.boolean("directional")?.is_some();
        let kind = a.keyword("type", |t| {
            matches!(t, "spot" | "directional" | "point" | "image").then_some(())
        })?;
        if directional && kind.is_some() {
            return Err(MjcfError::invalid_value(
                "light",
                "type",
                "type and directional cannot both be defined",
            ));
        }
        a.boolean("castshadow")?;
        a.boolean("active")?;
        a.vec3("pos")?;
        let dir = a.vec3("dir")?;
        for one in ["bulbradius", "intensity", "range"] {
            a.real(one)?;
        }
        a.vec3("attenuation")?;
        a.real("cutoff")?;
        a.real("exponent")?;
        for colour in ["ambient", "diffuse", "specular"] {
            a.vec3(colour)?;
        }
        Ok(MjcfLight { dir, ..light })
    })
}
