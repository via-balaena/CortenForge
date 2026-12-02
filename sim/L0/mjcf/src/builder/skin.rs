//! Each skin as MuJoCo 3.5.0's compiler checks one written in the document
//! (`mjCSkin::Compile`, `user_mesh.cc:3157-3305`), after the bodies and the
//! flexes and before the height fields (`user_model.cc:4948-4950`). A skin's
//! `.skn` file is not opened (ledger L501): of a skin with one, only what
//! MuJoCo checks before opening it is checked.

use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{MjcfCompiler, MjcfSkin};

/// MuJoCo's `mjMINVAL`: each vertex's total weight must exceed it.
const MINVAL: f64 = 1e-15;

/// The first skin MuJoCo's compiler refuses, in order, with its words;
/// `has_body` tells whether the model has a body of a name ("world"
/// included), `has_material` a material.
pub fn check_skins(
    skins: &[MjcfSkin],
    compiler: &MjcfCompiler,
    has_body: impl Fn(&str) -> bool,
    has_material: impl Fn(&str) -> bool,
) -> Result<()> {
    for (i, skin) in skins.iter().enumerate() {
        skin_fault(skin, compiler, &has_body, &has_material).map_err(|reason| {
            let name = Some(skin.name.as_str()).filter(|n| !n.is_empty());
            MjcfError::invalid_model(reason).at(Location::nth(ElementKind::Skin, name, i))
        })?;
    }
    Ok(())
}

/// What MuJoCo refuses of `skin`, in its order: with a file, data beside it,
/// then a file other than `.skn` (any case; `strippath` strips its
/// directories first); without one, data missing (vertices, faces or a
/// bone), vertices not in threes, texture coordinates not two a vertex, faces
/// not in threes, a bone's body the model does not have, a material it does
/// not have, then bone by bone
/// vertex ids and weights of two counts or none, an id the skin does not
/// have, and last a vertex whose weights sum, as `float`s, to 1e-15 or less.
fn skin_fault(
    skin: &MjcfSkin,
    compiler: &MjcfCompiler,
    has_body: &impl Fn(&str) -> bool,
    has_material: &impl Fn(&str) -> bool,
) -> std::result::Result<(), String> {
    let unknown_material = skin
        .material
        .as_deref()
        .filter(|m| !m.is_empty() && !has_material(m));
    // A cable's skin, whose data MuJoCo makes: its bones' bodies, then its
    // material, in the order below.
    if skin.from_cable {
        if let Some(bone) = skin.bones.iter().find(|bone| !has_body(&bone.body)) {
            return Err(format!("unknown body '{}' in skin", bone.body));
        }
        return unknown_material.map_or(Ok(()), |m| Err(format!("unknown material '{m}' in skin")));
    }
    let vertex = skin.vertex_positions.as_deref().unwrap_or_default();
    let texcoord = skin.texcoord.as_deref().unwrap_or_default();
    let face = skin.faces.as_deref().unwrap_or_default();
    if let Some(file) = skin.file.as_deref().filter(|f| !f.is_empty()) {
        if !vertex.is_empty() || !texcoord.is_empty() || !face.is_empty() || !skin.bones.is_empty()
        {
            return Err(format!("Both skin data and file were specified: {file}"));
        }
        let file = if compiler.strippath {
            file.rsplit(['/', '\\']).next().unwrap_or(file)
        } else {
            file
        };
        let extension = file.rfind('.').map_or("", |dot| &file[dot..]);
        if !extension.eq_ignore_ascii_case(".skn") {
            return Err(format!("Unknown skin file type: {file}"));
        }
        return Ok(());
    }
    if vertex.is_empty() || face.is_empty() || skin.bones.is_empty() {
        return Err("Missing data in skin".to_owned());
    }
    if !vertex.len().is_multiple_of(3) {
        return Err("Vertex data must be multiple of 3".to_owned());
    }
    if !texcoord.is_empty() && texcoord.len() != 2 * (vertex.len() / 3) {
        return Err("Vertex and texcoord data incompatible size".to_owned());
    }
    if !face.len().is_multiple_of(3) {
        return Err("Face data must be multiple of 3".to_owned());
    }
    if let Some(bone) = skin.bones.iter().find(|bone| !has_body(&bone.body)) {
        return Err(format!("unknown body '{}' in skin", bone.body));
    }
    // Met here only where `discardvisual` deleted the materials, which the
    // look-up before the bodies then skips (`validation`); one the document
    // defines is taken (registry `D-DISCARDVISUAL-REFERENCE`).
    if let Some(material) = unknown_material {
        return Err(format!("unknown material '{material}' in skin"));
    }
    let mut total = vec![0.0_f32; vertex.len() / 3];
    for bone in &skin.bones {
        if bone.vertid.len() != bone.vertweight.len() || bone.vertid.is_empty() {
            return Err("vertid and vertweight must have same non-zero size in skin".to_owned());
        }
        for (&id, &weight) in bone.vertid.iter().zip(&bone.vertweight) {
            let sum = usize::try_from(id)
                .ok()
                .and_then(|k| total.get_mut(k))
                .ok_or_else(|| format!("vertid {id} out of range in skin"))?;
            // The weight was read as a `float`; MuJoCo sums them as `float`s.
            #[allow(clippy::cast_possible_truncation)]
            {
                *sum += weight as f32;
            }
        }
    }
    match total.iter().position(|&sum| f64::from(sum) <= MINVAL) {
        Some(k) => Err(format!(
            "vertex {k} must have positive total weight in skin"
        )),
        None => Ok(()),
    }
}
