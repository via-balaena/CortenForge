//! `<camera>` and `<light>`, read as MuJoCo 3.5.0's reader reads them
//! (`OneCamera`, `OneLight`, `xml_native_reader.cc:1949-2058`), in a body, a
//! frame, the world body and a `<default>`, and `<material>`
//! (`OneMaterial`, `:1740-1785`) in `<asset>` and a `<default>`: each
//! attribute in MuJoCo's order, with its type and count, what the compiler
//! checks kept ([`MjcfCamera`], [`MjcfLight`], [`MjcfMaterial`]) and the rest
//! dropped (book L47's accepted-with-no-effect kinds; registries `D-CAMERA`,
//! `D-LIGHT`, `D-MATERIAL`).

use std::io::BufRead;

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};

use crate::error::{MjcfError, Result};
use crate::types::{MjcfCamera, MjcfLight, MjcfMaterial, TEXTURE_ROLES};

use super::attrs::{Attrs, skip_element};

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

/// A `<material>` and its `<layer>`s, through its end tag (nothing more when
/// it closed itself, `empty`). Refused as MuJoCo refuses it: a `<layer>`
/// beside a `texture` attribute ("A material with a texture attribute cannot
/// have layer sub-elements", an empty `texture` too), a `<layer>` without a
/// `role` or a `texture`, a `role` outside MuJoCo's map (MuJoCo's
/// `mjs_setInStringVec` stops the load: "Requested index in
/// mjs_setInStringVec is out of bounds"), a keyword outside its map and a
/// number list of another count. It reads the name and the `texture`, then
/// the layers, then the values, as MuJoCo does.
///
/// `in_class`: a class's material (`<default><material>`), whose schema takes
/// no name or class.
pub(super) fn read_material<R: BufRead>(
    reader: &mut Reader<R>,
    e: &BytesStart,
    empty: bool,
    in_class: bool,
) -> Result<MjcfMaterial> {
    let (path, layer_path) = if in_class {
        ("mujoco/default/material", "mujoco/default/material/layer")
    } else {
        ("mujoco/asset/material", "mujoco/asset/material/layer")
    };
    Attrs::read(e, path, |a| {
        let mut material = MjcfMaterial::default();
        if !in_class {
            material.name = a.string("name").unwrap_or_default();
            material.class = a.string("class");
        }
        material.textures[1] = a.string("texture");
        let texture_written = material.textures[1].is_some();
        if !empty {
            let mut buf = Vec::new();
            loop {
                match reader.read_event_into(&mut buf) {
                    Ok(ref event @ (Event::Start(ref layer) | Event::Empty(ref layer))) => {
                        let layer_empty = matches!(event, Event::Empty(_));
                        if texture_written {
                            return Err(MjcfError::invalid_value(
                                "material",
                                "texture",
                                "A material with a texture attribute cannot have layer \
                                 sub-elements",
                            ));
                        }
                        let (role, texture) = read_layer(layer, layer_path)?;
                        material.textures[role] = Some(texture);
                        skip_element(reader, layer.name().as_ref(), layer_empty)?;
                    }
                    Ok(Event::End(ref end)) if end.name().as_ref() == b"material" => break,
                    Ok(Event::Eof) => return Err(MjcfError::eof_in("material")),
                    Ok(_) => {}
                    Err(error) => return Err(MjcfError::xml(error)),
                }
                buf.clear();
            }
        }
        a.boolean("texuniform")?;
        a.array::<2>("texrepeat")?;
        for value in [
            "emission",
            "specular",
            "shininess",
            "reflectance",
            "metallic",
            "roughness",
        ] {
            a.real(value)?;
        }
        a.array::<4>("rgba")?;
        Ok(material)
    })
}

/// A `<layer>`'s role, as an index of [`TEXTURE_ROLES`], and the texture it
/// names. MuJoCo reads its `role`, looks it up, reads its `texture`, then
/// stores it in the role it found, so of an unknown role and a missing
/// texture the texture is named.
fn read_layer(layer: &BytesStart, path: &str) -> Result<(usize, String)> {
    Attrs::read(layer, path, |a| {
        let role = a
            .string("role")
            .ok_or_else(|| MjcfError::missing_attribute("layer", "role"))?;
        let found = TEXTURE_ROLES[1..]
            .iter()
            .position(|known| *known == role)
            .map(|k| k + 1);
        let texture = a
            .string("texture")
            .ok_or_else(|| MjcfError::missing_attribute("layer", "texture"))?;
        let role = found.ok_or_else(|| {
            MjcfError::invalid_value(
                "layer",
                "role",
                format!(
                    "'{role}' is no texture role: Requested index in mjs_setInStringVec is out \
                     of bounds"
                ),
            )
        })?;
        Ok((role, texture))
    })
}
