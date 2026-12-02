//! A texture as MuJoCo 3.5.0's compiler compiles it (`mjCTexture::Compile`,
//! `user_objects.cc:5339-5450`): a builtin's size checked, else its file or
//! its cube files opened and read as their format, and checked as MuJoCo
//! checks them. This crate draws nothing (registry `D-TEXTURE`): nothing a
//! file holds reaches the model.

use std::path::Path;

use super::asset::{AssetKind, in_type_dir, read_asset, resolve_asset_path, stripped_file};
use super::mesh_file::asset_content_type;
use crate::types::{MjcfCompiler, MjcfTexture, MjcfTextureType};

/// What MuJoCo refuses of `texture`, the texture `id` of the model's list,
/// in `mjCTexture::Compile`'s order: a builtin's size ([`builtin_fault`]);
/// else its `file`, a 2d texture's image ([`load_flip`]; one of no bytes, as
/// MuJoCo's format gives where its pixels' bytes counted in 32 bits are 0,
/// refused as "not specified", `user_objects.cc:5443-5444`) or a cube's or
/// skybox's from one file ([`cube_from_one_file`]); else a 2d texture, and a
/// cube or skybox with no cube file; else its cube files
/// ([`cube_from_files`]). `base_path` is the model's directory.
pub fn texture_fault(
    texture: &MjcfTexture,
    id: usize,
    base_path: Option<&Path>,
    compiler: &MjcfCompiler,
) -> Option<String> {
    let two_d = texture.texture_type == MjcfTextureType::TwoD;
    if texture.builtin {
        return builtin_fault(texture, two_d).map(str::to_owned);
    }
    let named = |file: &Option<String>| file.clone().filter(|f| !f.is_empty());
    if let Some(file) = named(&texture.file) {
        return if two_d {
            match load_flip(texture, &file, base_path, compiler) {
                Err(reason) => Some(reason),
                Ok(image) if image.bytes == 0 => Some(format!(
                    "texture '{}' (id {id}) was not specified",
                    texture.name
                )),
                Ok(_) => None,
            }
        } else {
            cube_from_one_file(texture, &file, id, base_path, compiler).err()
        };
    }
    if two_d {
        Some("Cannot load 2D texture from separate files, texture".to_owned())
    } else if !texture.cubefiles.iter().any(|f| named(f).is_some()) {
        Some("No cubefiles_ defined in cube or skybox texture".to_owned())
    } else {
        cube_from_files(texture, id, base_path, compiler).err()
    }
}

/// What MuJoCo refuses of a builtin: its width below 1 (a cube's or
/// skybox's, whose height is six widths, at `i32::MAX / 6` or above), a 2d
/// builtin's height below 1, and its size at or past `i64::MAX` over its
/// channels (MuJoCo divides by a `nchannel` of 0, which reads as too large
/// on arm64, measured: refused here wherever it is not positive). A builtin
/// is not made, so one too large to allocate, which MuJoCo refuses, loads
/// here (registry `D-TEXTURE`).
fn builtin_fault(texture: &MjcfTexture, two_d: bool) -> Option<&'static str> {
    if texture.width < 1 || (!two_d && texture.width >= i32::MAX / 6) {
        return Some("Invalid width of builtin texture");
    }
    if two_d && texture.height < 1 {
        return Some("Invalid height of builtin texture");
    }
    let height = if two_d {
        texture.height
    } else {
        6 * texture.width
    };
    let size = i64::from(texture.width) * i64::from(height);
    let too_large = texture.nchannel <= 0 || size >= i64::MAX / i64::from(texture.nchannel);
    too_large.then_some("Builtin texture too large")
}

/// An image MuJoCo read: its width, its height, and the count of bytes it
/// holds.
struct Image {
    width: u32,
    height: u32,
    bytes: u64,
}

/// The image `file` holds, read as MuJoCo's `LoadFlip`
/// reads it (`user_objects.cc:5056-5124`): its content type, of `file`
/// after `texturedir` ([`asset_content_type`]), MuJoCo's own format where
/// it names none, refused unless PNG, KTX or MuJoCo's format, before the
/// file is opened; the file opened ([`read_asset`]); then a PNG
/// ([`png_size`]), a KTX (refused where flipped, then where empty; as wide
/// as its bytes, one high) or MuJoCo's format ([`custom_size`]), each named
/// by its path from the model's directory, as MuJoCo names the resource. A
/// flip changes no size.
///
/// # Errors
///
/// MuJoCo's words, but a file not found (this crate's asset words).
fn load_flip(
    texture: &MjcfTexture,
    file: &str,
    base_path: Option<&Path>,
    compiler: &MjcfCompiler,
) -> Result<Image, String> {
    let in_dir = in_type_dir(&stripped_file(file, compiler), compiler, AssetKind::Texture);
    let kind = asset_content_type(&in_dir, texture.content_type.as_deref())
        .unwrap_or_else(|| "image/vnd.mujoco.texture".to_owned());
    if !matches!(
        kind.as_str(),
        "image/png" | "image/ktx" | "image/vnd.mujoco.texture"
    ) {
        return Err(format!("unsupported content type: '{kind}'"));
    }
    let path = resolve_asset_path(file, base_path, compiler, AssetKind::Texture)?;
    let bytes = read_asset(&path);
    let name = path.display().to_string();
    match kind.as_str() {
        "image/png" => png_size(&bytes, texture.nchannel, &name),
        "image/ktx" => {
            if texture.hflip || texture.vflip {
                return Err("cannot flip KTX textures".to_owned());
            }
            if bytes.is_empty() {
                return Err(format!("texture file is empty: '{name}'"));
            }
            // At most `i32::MAX` bytes ([`read_asset`]).
            let width = u32::try_from(bytes.len()).unwrap_or(u32::MAX);
            Ok(Image {
                width,
                height: 1,
                bytes: u64::from(width),
            })
        }
        _ => custom_size(&bytes, &name),
    }
}

/// A PNG, as MuJoCo's `LoadPNG` and `PNGImage::Load` read it
/// (`user_objects.cc:4930-4951`, `:79-131`): a `nchannel` other than 1, 3
/// or 4 refused before the file is read, then an empty file, then what
/// lodepng refuses before it decodes the image: its header
/// (`png::inspect`), then too many pixels for `nchannel` bytes a pixel
/// (`png::pixel_overflow`). Its image data is not decoded, so one whose
/// header lodepng takes and whose data it does not decode loads here
/// (registry `D-TEXTURE`).
///
/// # Errors
///
/// MuJoCo's words, lodepng's after "error decoding PNG file '…': ".
fn png_size(bytes: &[u8], nchannel: i32, name: &str) -> Result<Image, String> {
    let channels = match nchannel {
        1 => 1,
        3 => 3,
        4 => 4,
        _ => return Err(format!("Unsupported number of channels: {nchannel}")),
    };
    if bytes.is_empty() {
        return Err(format!("empty PNG file '{name}'"));
    }
    let decoding = |reason: &str| format!("error decoding PNG file '{name}': {reason}");
    let header = super::png::inspect(bytes).map_err(decoding)?;
    if super::png::pixel_overflow(&header, channels) {
        return Err(decoding("integer overflow due to too many pixels"));
    }
    Ok(Image {
        width: header.width,
        height: header.height,
        bytes: u64::from(header.width) * u64::from(header.height) * u64::from(channels),
    })
}

/// A texture in MuJoCo's own format, as its `LoadCustom` reads it
/// (`user_objects.cc:4975-5011`): two `int`s in the machine's byte order,
/// the width and the height, held as `unsigned int`s, then three bytes a
/// pixel, their count taken in 32 bits as MuJoCo takes it (so 0 where it
/// wraps to 0). MuJoCo reads the two from a file shorter than
/// 8 bytes past its end; such a file is refused here as of an unexpected size
/// (registry `D-TEXTURE`).
///
/// # Errors
///
/// MuJoCo's words: an empty file; a width or height of 0; a length other
/// than 8 bytes and three a pixel, the pixels' bytes counted in 32 bits as
/// MuJoCo counts them.
fn custom_size(bytes: &[u8], name: &str) -> Result<Image, String> {
    const CUSTOM: &str = "Non-PNG texture, assuming custom binary file format,\n";
    if bytes.is_empty() {
        return Err(format!("texture file is empty: '{name}'"));
    }
    let word = |at: usize| {
        bytes
            .get(at..at + 4)
            .map(|b| u32::from_ne_bytes([b[0], b[1], b[2], b[3]]))
    };
    let unexpected = || format!("{CUSTOM}unexpected file size in file '{name}'");
    let (Some(width), Some(height)) = (word(0), word(4)) else {
        return Err(unexpected());
    };
    if width < 1 || height < 1 {
        return Err(format!(
            "{CUSTOM}non-positive texture dimensions in file '{name}'"
        ));
    }
    let pixels = width.wrapping_mul(height).wrapping_mul(3);
    if bytes.len() as u64 != 8 + u64::from(pixels) {
        return Err(unexpected());
    }
    Ok(Image {
        width,
        height,
        bytes: u64::from(pixels),
    })
}

/// A cube or skybox from one file, as MuJoCo's `LoadCubeSingle` reads it
/// (`user_objects.cc:5143-5248`): its `gridsize`, each at least 1 and their
/// product at most 12, checked before the file is opened; the image
/// ([`load_flip`]), whose width over the grid's columns equals its height
/// over its rows, each divided exactly; for a grid of more than one square
/// a face's width below `i32::MAX / 6`; the cube's size within `i64`; then
/// each of the grid's squares named by a symbol of `.RLUDFB`. `file` is
/// named as MuJoCo names it, and `id` the texture's place in the model's
/// list. MuJoCo then allocates the cube; this crate makes none, so a cube too
/// large to allocate loads here (registry `D-TEXTURE`).
///
/// # Errors
///
/// MuJoCo's words, but a file not found (this crate's asset words).
fn cube_from_one_file(
    texture: &MjcfTexture,
    file: &str,
    id: usize,
    base_path: Option<&Path>,
    compiler: &MjcfCompiler,
) -> Result<(), String> {
    let [rows, columns] = texture.gridsize;
    // MuJoCo multiplies the two as `int`s, which wraps where it overflows.
    let squares = rows.wrapping_mul(columns);
    if rows < 1 || columns < 1 || squares > 12 {
        return Err("gridsize must be non-zero and no more than 12 squares in texture".to_owned());
    }
    let Image {
        width: w,
        height: h,
        ..
    } = load_flip(texture, file, base_path, compiler)?;
    // MuJoCo divides the `unsigned int` size by the `int` counts, each held
    // as unsigned.
    let (rows, columns) = (rows.unsigned_abs(), columns.unsigned_abs());
    if w / columns != h / rows || w % columns != 0 || h % rows != 0 {
        return Err(format!(
            "PNG size must be integer multiple of gridsize in texture '{}' (id {id})",
            stripped_file(file, compiler)
        ));
    }
    // MuJoCo holds the face's width in an `int`: an image wider than
    // `i32::MAX` wraps.
    let one = rows == 1 && columns == 1;
    let (width, height) = if one {
        (w.cast_signed(), w.cast_signed())
    } else {
        let width = (w / columns).cast_signed();
        if width >= i32::MAX / 6 {
            return Err("Invalid width of cube texture".to_owned());
        }
        (width, 6 * width)
    };
    let size = i64::from(width) * i64::from(height);
    if size >= i64::MAX / 3 || size <= 0 {
        return Err("Cube texture too large".to_owned());
    }
    if !one {
        let layout = texture.gridlayout.as_bytes();
        let bad = (0..usize::try_from(squares).unwrap_or(0)).any(|k| {
            !matches!(
                layout.get(k),
                Some(b'.' | b'R' | b'L' | b'U' | b'D' | b'F' | b'B')
            )
        });
        if bad {
            return Err("gridlayout symbol is not among '.RLUDFB' in texture".to_owned());
        }
    }
    Ok(())
}

/// A cube or skybox from its cube files, as MuJoCo's `LoadCubeSeparate`
/// reads them (`user_objects.cc:5253-5334`), in MuJoCo's order (right,
/// left, up, down, front, back), each named one opened as a 2d texture's
/// file is ([`load_flip`]): its image square; the first's width below
/// `i32::MAX / 6` and the cube's size within `i64`; each other's width the
/// first's. `id` is the texture's place in the model's list. MuJoCo then
/// allocates the cube; this crate makes none, so a cube too large to
/// allocate loads here (registry `D-TEXTURE`).
///
/// # Errors
///
/// MuJoCo's words, but a file not found (this crate's asset words).
fn cube_from_files(
    texture: &MjcfTexture,
    id: usize,
    base_path: Option<&Path>,
    compiler: &MjcfCompiler,
) -> Result<(), String> {
    let mut first: Option<u32> = None;
    for file in texture.cubefiles.iter().flatten().filter(|f| !f.is_empty()) {
        let Image {
            width: w,
            height: h,
            ..
        } = load_flip(texture, file, base_path, compiler)?;
        let named = stripped_file(file, compiler);
        if w != h {
            return Err(format!(
                "Non-square PNG file '{named}' in cube or skybox id {id}"
            ));
        }
        match first {
            None => {
                // MuJoCo holds the width in an `int`: an image wider than
                // `i32::MAX` wraps.
                let width = w.cast_signed();
                if width >= i32::MAX / 6 {
                    return Err("Invalid width of builtin texture".to_owned());
                }
                let size = i64::from(width) * i64::from(width.wrapping_mul(6));
                if size >= i64::MAX / 3 || size <= 0 {
                    return Err("PNG texture too large".to_owned());
                }
                first = Some(w);
            }
            Some(width) if width != w => {
                return Err(format!(
                    "PNG file '{named}' has incompatible size in texture id {id}"
                ));
            }
            Some(_) => {}
        }
    }
    Ok(())
}
