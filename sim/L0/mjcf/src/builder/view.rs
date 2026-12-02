//! MuJoCo 3.5.0's compiler's checks of a camera and a light
//! (`mjCCamera::Compile`, `user_objects.cc:4087-4161`; `mjCLight::Compile`,
//! `:4262-4282`). This crate makes no camera or light (book L47's
//! accepted-with-no-effect kinds; registries `D-CAMERA`, `D-LIGHT`): it reads
//! them as MuJoCo's reader does (`parser::view`), gives each its class
//! (`resolve`), and refuses a document whose camera or light MuJoCo's
//! compiler refuses.

use std::collections::{HashMap, HashSet};

use nalgebra::Vector4;

use super::orientation::{MJ_EPS, resolve_orientation};
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{MjcfBody, MjcfCamera, MjcfCompiler, MjcfLight};

/// The first camera or light MuJoCo 3.5.0's compiler refuses, in the tree's
/// preorder, a body's cameras in the order written (a frame's where the frame
/// is) before its lights ([`check_camera`], [`check_light`]). `bodies` is the
/// tree's body name map, `textures` the textures' names; `nuser_cam` is
/// `<size nuser_cam>`. MuJoCo checks each in the turn of the body holding it
/// (`user_objects.cc:2555`); this crate after every body's own checks, so of
/// one and another body's fault it can name the other (ledger L353).
pub fn camera_light_fault(
    world: &MjcfBody,
    bodies: &HashMap<String, usize>,
    textures: &HashSet<&str>,
    compiler: &MjcfCompiler,
    nuser_cam: i32,
) -> Option<MjcfError> {
    let mut stack = vec![world];
    while let Some(body) = stack.pop() {
        let at = |kind, name: &str| Location::named(kind, name).in_body(&body.name);
        for camera in &body.cameras {
            if let Err(e) = check_camera(camera, bodies, compiler, nuser_cam) {
                return Some(e.at(at(ElementKind::Camera, &camera.name)));
            }
        }
        for light in &body.lights {
            if let Err(e) = check_light(light, bodies, textures) {
                return Some(e.at(at(ElementKind::Light, &light.name)));
            }
        }
        stack.extend(body.children.iter().rev());
    }
    None
}

/// A camera, with its class applied, as `mjCCamera::Compile` checks it, in
/// its order: its user data longer than `nuser_cam` where `<size>` writes it
/// (-1, unwritten, takes the longest); its alternative orientation, which
/// `ResolveOrientation` refuses where it cannot make it unit; a target naming
/// no body ("unknown target body in camera"); a `fovy` of 180 or more ("fovy
/// too large"); a focal length or principal point, in length or in pixels,
/// with any component not 0, with no `sensorsize` above 0 in both components
/// ("focal/principal require sensorsize"); and such a `sensorsize` with a
/// `resolution` (1 by 1 unwritten) not above 0 in either ("sensorsize
/// requires positive resolution").
fn check_camera(
    camera: &MjcfCamera,
    bodies: &HashMap<String, usize>,
    compiler: &MjcfCompiler,
    nuser_cam: i32,
) -> Result<()> {
    let user = camera.user.as_ref().map_or(0, Vec::len);
    if usize::try_from(nuser_cam).is_ok_and(|n| user > n) {
        return Err(MjcfError::invalid_value(
            "camera",
            "user",
            format!("user data exceeds nuser_cam={nuser_cam}"),
        ));
    }
    resolve_orientation(
        Vector4::new(1.0, 0.0, 0.0, 0.0),
        camera.euler,
        camera.axisangle,
        camera.xyaxes,
        camera.zaxis,
        compiler,
    )
    .map_err(|e| e.on("camera"))?;
    if camera
        .target
        .as_ref()
        .is_some_and(|t| !bodies.contains_key(t))
    {
        return Err(MjcfError::invalid_model("unknown target body in camera"));
    }
    if camera.fovy.is_some_and(|fovy| fovy >= 180.0) {
        return Err(MjcfError::invalid_value(
            "camera",
            "fovy",
            "fovy too large in camera",
        ));
    }
    let [w, h] = camera.sensorsize.unwrap_or([0.0, 0.0]);
    let has_sensorsize = w > 0.0 && h > 0.0;
    let has_intrinsic = [
        camera.focal,
        camera.focalpixel,
        camera.principal,
        camera.principalpixel,
    ]
    .into_iter()
    .flatten()
    .flatten()
    .any(|x| x != 0.0);
    if has_intrinsic && !has_sensorsize {
        return Err(MjcfError::invalid_value(
            "camera",
            "sensorsize",
            "focal/principal require sensorsize in camera",
        ));
    }
    let [x, y] = camera.resolution.unwrap_or([1, 1]);
    if has_sensorsize && (x <= 0 || y <= 0) {
        return Err(MjcfError::invalid_value(
            "camera",
            "resolution",
            "sensorsize requires positive resolution in camera",
        ));
    }
    Ok(())
}

/// A light, with its class applied, as `mjCLight::Compile` checks it, in its
/// order: its direction ((0, 0, -1) unwritten) with a squared length below
/// `mjEPS`, 1e-14 ("zero direction in light"; a frame holding the light
/// turns it, keeping its length but for rounding), then a target naming no
/// body ("unknown target body in light"), then a texture naming no texture
/// (`mjCLight::ResolveReferences`, `user_objects.cc:4240-4256`).
fn check_light(
    light: &MjcfLight,
    bodies: &HashMap<String, usize>,
    textures: &HashSet<&str>,
) -> Result<()> {
    if let Some(dir) = light.dir
        && dir.x * dir.x + dir.y * dir.y + dir.z * dir.z < MJ_EPS
    {
        return Err(MjcfError::invalid_value(
            "light",
            "dir",
            "zero direction in light",
        ));
    }
    if light
        .target
        .as_ref()
        .is_some_and(|t| !bodies.contains_key(t))
    {
        return Err(MjcfError::invalid_model("unknown target body in light"));
    }
    // One the document defines is taken where `discardvisual` deleted it
    // (registry `D-DISCARDVISUAL-REFERENCE`).
    if let Some(texture) = light
        .texture
        .as_deref()
        .filter(|t| !t.is_empty() && !textures.contains(t))
    {
        return Err(MjcfError::undefined(ElementKind::Texture, texture));
    }
    Ok(())
}
