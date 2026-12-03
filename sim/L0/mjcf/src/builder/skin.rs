//! Each skin as MuJoCo 3.5.0's compiler compiles one (`mjCSkin::Compile`,
//! `user_mesh.cc:3157-3305`), after the bodies and the flexes and before the
//! height fields (`user_model.cc:4948-4950`): its `.skn` file opened and read
//! (`mjCSkin::LoadSKN`, `:3315-3430`), then its data checked, the file's as
//! the document's. This crate makes no skin (registry `D-SKIN`).

use std::path::Path;

use super::asset::{AssetKind, read_asset, resolve_asset_path, stripped_file};
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{MjcfCompiler, MjcfSkin};

/// MuJoCo's `mjMINVAL`: each vertex's total weight must exceed it.
const MINVAL: f64 = 1e-15;

/// The first skin MuJoCo's compiler refuses, in order, with its words;
/// `has_body` tells whether the model has a body of a name ("world"
/// included), `has_material` a material; `base_path` is the model's
/// directory, a `.skn` file's read from it.
pub fn check_skins(
    skins: &[MjcfSkin],
    compiler: &MjcfCompiler,
    base_path: Option<&Path>,
    has_body: impl Fn(&str) -> bool,
    has_material: impl Fn(&str) -> bool,
) -> Result<()> {
    for (i, skin) in skins.iter().enumerate() {
        skin_fault(skin, compiler, base_path, &has_body, &has_material).map_err(|reason| {
            let name = Some(skin.name.as_str()).filter(|n| !n.is_empty());
            MjcfError::invalid_model(reason).at(Location::nth(ElementKind::Skin, name, i))
        })?;
    }
    Ok(())
}

/// A skin's data as MuJoCo checks it, from the document or from its file:
/// the counts of its vertex values, texture coordinates and face indices, and
/// its bones.
struct SkinData {
    vertex: usize,
    texcoord: usize,
    face: usize,
    bones: Vec<Bone>,
}

/// A bone: its body's name (`named` false where a file's bytes are not
/// UTF-8, so it names no body), its vertex ids and their weights, each
/// weight a `float` as MuJoCo holds it.
struct Bone {
    body: String,
    named: bool,
    vertid: Vec<i32>,
    vertweight: Vec<f32>,
}

/// What MuJoCo refuses of `skin`, in its order: with a file, data beside it,
/// then a file other than `.skn` (any case; `strippath` strips its
/// directories first), then the file's own faults ([`read_skn`]); then its
/// data, the file's or the document's ([`data_fault`]). A cable's skin,
/// whose data MuJoCo makes: its bones' bodies, then its material.
fn skin_fault(
    skin: &MjcfSkin,
    compiler: &MjcfCompiler,
    base_path: Option<&Path>,
    has_body: &impl Fn(&str) -> bool,
    has_material: &impl Fn(&str) -> bool,
) -> std::result::Result<(), String> {
    let unknown_material = skin
        .material
        .as_deref()
        .filter(|m| !m.is_empty() && !has_material(m));
    if skin.from_cable {
        if let Some(bone) = skin.bones.iter().find(|bone| !has_body(&bone.body)) {
            return Err(format!("unknown body '{}' in skin", bone.body));
        }
        return unknown_material.map_or(Ok(()), |m| Err(format!("unknown material '{m}' in skin")));
    }
    let vertex = skin.vertex_positions.as_deref().unwrap_or_default();
    let texcoord = skin.texcoord.as_deref().unwrap_or_default();
    let face = skin.faces.as_deref().unwrap_or_default();
    let data = if let Some(file) = skin.file.as_deref().filter(|f| !f.is_empty()) {
        if !vertex.is_empty() || !texcoord.is_empty() || !face.is_empty() || !skin.bones.is_empty()
        {
            return Err(format!("Both skin data and file were specified: {file}"));
        }
        let stripped = stripped_file(file, compiler);
        let extension = stripped.rfind('.').map_or("", |dot| &stripped[dot..]);
        if !extension.eq_ignore_ascii_case(".skn") {
            return Err(format!("Unknown skin file type: {stripped}"));
        }
        // From `meshdir`, else `assetdir` (`user_mesh.cc:3187-3194`).
        let path = resolve_asset_path(file, base_path, compiler, AssetKind::Mesh)?;
        let bytes = read_asset(&path);
        read_skn(&bytes, &path.display().to_string())?
    } else {
        SkinData {
            vertex: vertex.len(),
            texcoord: texcoord.len(),
            face: face.len(),
            bones: skin
                .bones
                .iter()
                .map(|bone| Bone {
                    body: bone.body.clone(),
                    named: true,
                    vertid: bone.vertid.clone(),
                    // The weight was read as a `float`, as MuJoCo reads it.
                    #[allow(clippy::cast_possible_truncation)]
                    vertweight: bone.vertweight.iter().map(|&w| w as f32).collect(),
                })
                .collect(),
        }
    };
    data_fault(&data, has_body, unknown_material)
}

/// What MuJoCo refuses of a skin's data, in its order: data missing
/// (vertices, faces or a bone), vertices not in threes, texture coordinates
/// not two a vertex, faces not in threes, a bone's body the model does not
/// have, a material it does not have (`unknown_material`), then bone by bone
/// vertex ids and weights of two counts or none, an id the skin does not
/// have, and last a vertex whose weights sum, as `float`s, to 1e-15 or less.
fn data_fault(
    data: &SkinData,
    has_body: &impl Fn(&str) -> bool,
    unknown_material: Option<&str>,
) -> std::result::Result<(), String> {
    if data.vertex == 0 || data.face == 0 || data.bones.is_empty() {
        return Err("Missing data in skin".to_owned());
    }
    if !data.vertex.is_multiple_of(3) {
        return Err("Vertex data must be multiple of 3".to_owned());
    }
    if data.texcoord != 0 && data.texcoord != 2 * (data.vertex / 3) {
        return Err("Vertex and texcoord data incompatible size".to_owned());
    }
    if !data.face.is_multiple_of(3) {
        return Err("Face data must be multiple of 3".to_owned());
    }
    if let Some(bone) = data
        .bones
        .iter()
        .find(|bone| !bone.named || !has_body(&bone.body))
    {
        return Err(format!("unknown body '{}' in skin", bone.body));
    }
    // Met here only where `discardvisual` deleted the materials, which the
    // look-up before the bodies then skips (`validation`); one the document
    // defines is taken (registry `D-DISCARDVISUAL-REFERENCE`).
    if let Some(material) = unknown_material {
        return Err(format!("unknown material '{material}' in skin"));
    }
    let mut total = vec![0.0_f32; data.vertex / 3];
    for bone in &data.bones {
        if bone.vertid.len() != bone.vertweight.len() || bone.vertid.is_empty() {
            return Err("vertid and vertweight must have same non-zero size in skin".to_owned());
        }
        for (&id, &weight) in bone.vertid.iter().zip(&bone.vertweight) {
            let sum = usize::try_from(id)
                .ok()
                .and_then(|k| total.get_mut(k))
                .ok_or_else(|| format!("vertid {id} out of range in skin"))?;
            *sum += weight;
        }
    }
    match total.iter().position(|&sum| f64::from(sum) <= MINVAL) {
        Some(k) => Err(format!(
            "vertex {k} must have positive total weight in skin"
        )),
        None => Ok(()),
    }
}

/// A `.skn` file's data, as MuJoCo's `LoadSKN` reads it
/// (`user_mesh.cc:3315-3430`), each number 4 bytes in the machine's byte
/// order: four `int` counts (vertices, texture coordinates, faces, bones),
/// then three `float`s a vertex, two a texture coordinate and three `int`s a
/// face; then each bone: its body's name in 40 bytes (to the first 0 of its
/// first 39), three and four `float`s (its bind position and quaternion), its
/// vertex count, that many `int` ids and that many `float` weights. `name` is
/// the file's path from the model's directory, as MuJoCo names the resource.
///
/// # Errors
///
/// MuJoCo's words: an empty file; one shorter than its 16-byte header; a
/// count below 0; a file shorter than the vertices, texture coordinates and
/// faces; a bone's record cut short, its vertex count below 1, its ids and
/// weights cut short; a length other than the counts give. MuJoCo sums the
/// header's counts, and doubles a bone's vertex count, as `int`s, which
/// overflow for a large enough count (undefined in C); such a file is
/// refused here as short of data (registry `D-SKIN`).
fn read_skn(bytes: &[u8], name: &str) -> std::result::Result<SkinData, String> {
    if bytes.is_empty() {
        return Err(format!("SKN file '{name}' is empty"));
    }
    if bytes.len() < 16 {
        return Err(format!("missing header in SKN file '{name}'"));
    }
    // The file's 4-byte words; a word past its end reads as none. The sizes
    // below are counted in 64 bits, past what any count or file reaches.
    let word = |k: u64| {
        let k = usize::try_from(k).ok()?;
        bytes
            .get(4 * k..4 * k + 4)
            .map(|b| [b[0], b[1], b[2], b[3]])
    };
    let int = |k: u64| word(k).map_or(0, i32::from_ne_bytes);
    let counts = [int(0), int(1), int(2), int(3)];
    if counts.iter().any(|&n| n < 0) {
        return Err(format!("negative size in header of SKN file '{name}'"));
    }
    let [nvert, ntexcoord, nface, nbone] = counts.map(|n| u64::from(n.unsigned_abs()));
    let len = bytes.len() as u64;
    if len < 16 + 12 * nvert + 8 * ntexcoord + 12 * nface {
        return Err(format!("insufficient data in SKN file '{name}'"));
    }
    // The words past the header the file holds, and those read so far.
    let words = len / 4 - 4;
    let mut read = 3 * nvert + 2 * ntexcoord + 3 * nface;
    let mut bones = Vec::new();
    for i in 0..nbone {
        if words - read < 18 {
            return Err(format!("insufficient data in SKN file '{name}', bone {i}"));
        }
        let at = 4 + read;
        let raw: Vec<u8> = (at..at + 10).filter_map(word).flatten().collect();
        let text = &raw[..39];
        let text = &text[..text.iter().position(|&b| b == 0).unwrap_or(39)];
        // MuJoCo compares the name's bytes: one that is not UTF-8 names no
        // body of a document.
        let (body, named) = match std::str::from_utf8(text) {
            Ok(body) => (body.to_owned(), true),
            Err(_) => (String::from_utf8_lossy(text).into_owned(), false),
        };
        let vcount = int(at + 17);
        read += 18;
        if vcount < 1 {
            return Err(format!(
                "vertex count must be positive in SKN file '{name}', bone {i}"
            ));
        }
        let vcount = u64::from(vcount.unsigned_abs());
        if words - read < 2 * vcount {
            return Err(format!(
                "insufficient vertex data in SKN file '{name}', bone {i}"
            ));
        }
        let at = 4 + read;
        let vertid = (at..at + vcount).map(int).collect();
        let vertweight = (at + vcount..at + 2 * vcount)
            .map(|k| word(k).map_or(0.0, f32::from_ne_bytes))
            .collect();
        read += 2 * vcount;
        bones.push(Bone {
            body,
            named,
            vertid,
            vertweight,
        });
    }
    if len != 16 + 4 * read {
        return Err(format!("unexpected buffer size in SKN file '{name}'"));
    }
    let count = |n: u64| usize::try_from(n).unwrap_or(usize::MAX);
    Ok(SkinData {
        vertex: count(3 * nvert),
        texcoord: count(2 * ntexcoord),
        face: count(3 * nface),
        bones,
    })
}
