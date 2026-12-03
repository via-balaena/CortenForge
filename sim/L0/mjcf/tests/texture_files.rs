//! A texture's files, opened and read as MuJoCo 3.5.0's compiler opens and
//! reads them (`mjCTexture::Compile`, `user_objects.cc:5339-5450`; ledger
//! L501): its `file`, a 2d texture's image or a cube's from one image, else
//! its cube files; each a PNG, a KTX or MuJoCo's own format by its content
//! type; refused in MuJoCo's words. Each document, in a directory this test
//! writes, was measured on MuJoCo 3.5.0 (Rigid-loading PR RL-12a3b2's start
//! catalog, TEX-19 and TEX-22 to TEX-37, its review's documents, and this
//! file's own, 2026-12-02); a missing file is refused in this crate's asset
//! words, and a PNG read only to its header (registry `D-TEXTURE`).

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_core::Model;
use sim_mjcf::{MjcfError, load_model_from_file};
use std::path::Path;

/// The CRC-32 a PNG chunk carries.
fn crc32(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(u32::MAX, |crc, &byte| {
        (0..8).fold(crc ^ u32::from(byte), |c, _| {
            if c & 1 == 1 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            }
        })
    })
}

/// A `width` × `height` grey PNG of 8 bits ([`png_typed`]).
fn png(width: u32, height: u32) -> Vec<u8> {
    png_typed(width, height, 0, 8, 0)
}

/// A `width` × `height` PNG of colour type `colour` and bit depth `depth`,
/// interlaced (Adam7) where `interlace` is 1, its pixels 0 (a palette PNG's
/// one entry black), its image data in stored (uncompressed) deflate blocks:
/// a PNG lodepng decodes, written without the `hfields` feature.
fn png_typed(width: u32, height: u32, colour: u8, depth: u8, interlace: u8) -> Vec<u8> {
    fn chunk(out: &mut Vec<u8>, kind: [u8; 4], data: &[u8]) {
        out.extend(u32::try_from(data.len()).unwrap().to_be_bytes());
        let start = out.len();
        out.extend(kind);
        out.extend(data);
        let crc = crc32(&out[start..]);
        out.extend(crc.to_be_bytes());
    }
    let channels: u32 = match colour {
        2 => 3,
        4 => 2,
        6 => 4,
        _ => 1,
    };
    let bits = channels * u32::from(depth);
    // Each pass's scanlines (the whole image's where not interlaced), a
    // filter byte before each.
    let passes: &[(u32, u32, u32, u32)] = if interlace == 1 {
        &[
            (0, 0, 8, 8),
            (4, 0, 8, 8),
            (0, 4, 4, 8),
            (2, 0, 4, 4),
            (0, 2, 2, 4),
            (1, 0, 2, 2),
            (0, 1, 1, 2),
        ]
    } else {
        &[(0, 0, 1, 1)]
    };
    let mut raw = Vec::new();
    for &(x0, y0, dx, dy) in passes {
        let w = if width > x0 {
            (width - x0).div_ceil(dx)
        } else {
            0
        };
        let h = if height > y0 {
            (height - y0).div_ceil(dy)
        } else {
            0
        };
        if w == 0 || h == 0 {
            continue;
        }
        let row = usize::try_from((w * bits).div_ceil(8)).unwrap();
        for _ in 0..h {
            raw.extend(vec![0; row + 1]);
        }
    }
    let (mut a, mut b) = (1_u32, 0_u32);
    for &byte in &raw {
        a = (a + u32::from(byte)) % 65_521;
        b = (b + a) % 65_521;
    }
    let mut zlib = vec![0x78, 0x01];
    let blocks: Vec<&[u8]> = raw.chunks(65_535).collect();
    for (k, block) in blocks.iter().enumerate() {
        let len = u16::try_from(block.len()).unwrap();
        zlib.push(u8::from(k + 1 == blocks.len()));
        zlib.extend(len.to_le_bytes());
        zlib.extend((!len).to_le_bytes());
        zlib.extend(*block);
    }
    zlib.extend(((b << 16) | a).to_be_bytes());
    let mut header = Vec::new();
    header.extend(width.to_be_bytes());
    header.extend(height.to_be_bytes());
    header.extend([depth, colour, 0, 0, interlace]);
    let mut out = vec![137, 80, 78, 71, 13, 10, 26, 10];
    chunk(&mut out, *b"IHDR", &header);
    if colour == 3 {
        chunk(&mut out, *b"PLTE", &[0, 0, 0]);
    }
    chunk(&mut out, *b"IDAT", &zlib);
    chunk(&mut out, *b"IEND", &[]);
    out
}

/// A PNG's 33-byte header alone, of `width` × `height`, colour type
/// `colour` and bit depth `depth`.
fn png_header(width: u32, height: u32, colour: u8, depth: u8) -> Vec<u8> {
    let mut bytes = png_typed(1, 1, colour, depth, 0)[..33].to_vec();
    bytes[16..20].copy_from_slice(&width.to_be_bytes());
    bytes[20..24].copy_from_slice(&height.to_be_bytes());
    let crc = crc32(&bytes[12..29]);
    bytes[29..33].copy_from_slice(&crc.to_be_bytes());
    bytes
}

/// A texture in MuJoCo's own format: its width and height as `int`s in the
/// machine's byte order, then `pixels` bytes.
fn custom(width: i32, height: i32, pixels: usize) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend(width.to_ne_bytes());
    out.extend(height.to_ne_bytes());
    out.extend(vec![0; pixels]);
    out
}

/// `files` written into `dir`, each with its directories, then `xml` as
/// `dir/model.xml`, loaded from there, so the model's directory is `dir`.
fn load_in(dir: &Path, files: &[(&str, Vec<u8>)], xml: &str) -> Result<Model, MjcfError> {
    for (name, bytes) in files {
        let path = dir.join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, bytes).unwrap();
    }
    let path = dir.join("model.xml");
    std::fs::write(&path, xml).unwrap();
    load_model_from_file(&path)
}

/// `xml`'s outcome with `files`, in a fresh directory: `None` where it
/// loads, else its error's words.
fn outcome(files: &[(&str, Vec<u8>)], xml: &str) -> Option<String> {
    let dir = tempfile::tempdir().unwrap();
    load_in(dir.path(), files, xml).err().map(|e| e.to_string())
}

/// One `<asset>` holding `textures`.
fn assets(textures: &str) -> String {
    format!("<mujoco><asset>{textures}</asset></mujoco>")
}

#[test]
fn a_texture_file_of_each_format_loads() {
    let ktx = vec![1, 2, 3, 4, 5];
    let cases: Vec<(Vec<(&str, Vec<u8>)>, &str)> = vec![
        // A 2d PNG, read with 1, 3 or 4 channels whatever its own.
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="2d" file="t.png" nchannel="1"/>"#,
        ),
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="2d" file="t.png"/>"#,
        ),
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="2d" file="t.png" nchannel="4"/>"#,
        ),
        // A `.PNG` is a PNG; a `content_type` with a parameter is read.
        (
            vec![("t.PNG", png(4, 4))],
            r#"<texture name="t" type="2d" file="t.PNG"/>"#,
        ),
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="2d" file="t.png" content_type="image/png;x=y"/>"#,
        ),
        // A KTX, by its content type only; any bytes.
        (
            vec![("t.ktx", ktx)],
            r#"<texture name="t" type="2d" file="t.ktx" content_type="image/ktx"/>"#,
        ),
        // MuJoCo's format: an extension other than `.png` and a model's
        // (refused), or a malformed
        // type.
        (
            vec![("t.bin", custom(2, 3, 18))],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
        ),
        (
            vec![("t.bin", custom(2, 3, 18))],
            r#"<texture name="t" type="2d" file="t.bin" content_type="garbage"/>"#,
        ),
        // A cube from one square image; from a grid of 3 rows and 4
        // columns, faces 4 wide; a skybox the same.
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="cube" file="t.png"/>"#,
        ),
        (
            vec![("t.png", png(16, 12))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="3 4" gridlayout=".U..LFRB.D.."/>"#,
        ),
        (
            vec![("t.png", png(16, 12))],
            r#"<texture name="t" type="skybox" file="t.png" gridsize="3 4"/>"#,
        ),
        // Cube files, all six or one.
        (
            vec![("a.png", png(4, 4))],
            r#"<texture name="t" type="cube" fileright="a.png" fileleft="a.png" fileup="a.png" filedown="a.png" filefront="a.png" fileback="a.png"/>"#,
        ),
        (
            vec![("a.png", png(4, 4))],
            r#"<texture name="t" type="skybox" fileup="a.png"/>"#,
        ),
        // A flipped PNG.
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="2d" file="t.png" hflip="true" vflip="true"/>"#,
        ),
    ];
    for (files, texture) in cases {
        let xml = assets(texture);
        assert_eq!(outcome(&files, &xml), None, "{xml}");
    }
}

/// Each of `cases`, its files and its texture, refused with its words.
fn refused_with(cases: Vec<(Vec<(&str, Vec<u8>)>, &str, &str)>) {
    for (files, texture, words) in cases {
        let xml = assets(texture);
        let error = outcome(&files, &xml).unwrap_or_else(|| panic!("{xml} loads"));
        assert!(error.contains(words), "{xml}: {error}");
    }
}

#[test]
fn a_files_format_fault_is_refused_in_mujocos_words() {
    let png4 = || png(4, 4);
    refused_with(vec![
        // TEX-19: a PNG's channels.
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="2d" file="t.png" nchannel="2"/>"#,
            "Unsupported number of channels: 2",
        ),
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="2d" file="t.png" nchannel="0"/>"#,
            "Unsupported number of channels: 0",
        ),
        // TEX-22: a content type outside the three, its case kept.
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="2d" file="t.png" content_type="image/jpeg"/>"#,
            "unsupported content type: 'image/jpeg'",
        ),
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="2d" file="t.png" content_type="IMAGE/PNG"/>"#,
            "unsupported content type: 'IMAGE/PNG'",
        ),
        (
            vec![("t.stl", png4())],
            r#"<texture name="t" type="2d" file="t.stl"/>"#,
            "unsupported content type: 'model/stl'",
        ),
        // TEX-24, TEX-25: an empty PNG; one that does not decode.
        (
            vec![("t.png", Vec::new())],
            r#"<texture name="t" type="2d" file="t.png"/>"#,
            "empty PNG file '",
        ),
        (
            vec![("t.png", b"not a png".to_vec())],
            r#"<texture name="t" type="2d" file="t.png"/>"#,
            "error decoding PNG file '",
        ),
        (
            vec![("t.bin", custom(2, 3, 18))],
            r#"<texture name="t" type="2d" file="t.bin" content_type="image/png"/>"#,
            "error decoding PNG file '",
        ),
        // TEX-26, TEX-27: a KTX empty; flipped.
        (
            vec![("t.ktx", Vec::new())],
            r#"<texture name="t" type="2d" file="t.ktx" content_type="image/ktx"/>"#,
            "texture file is empty: '",
        ),
        (
            vec![("t.ktx", vec![1])],
            r#"<texture name="t" type="2d" file="t.ktx" content_type="image/ktx" vflip="true"/>"#,
            "cannot flip KTX textures",
        ),
        // TEX-28 to TEX-30: MuJoCo's format empty, of a size 0, of a length
        // its size does not give; a PNG not named one, a `.ktx` with no
        // content type and a malformed content type read as it.
        (
            vec![("t.bin", Vec::new())],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
            "texture file is empty: '",
        ),
        (
            vec![("t.bin", custom(0, 3, 0))],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
            "Non-PNG texture, assuming custom binary file format,\nnon-positive texture dimensions in file '",
        ),
        (
            vec![("t.bin", custom(2, 3, 17))],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
            "Non-PNG texture, assuming custom binary file format,\nunexpected file size in file '",
        ),
        (
            vec![("t.bin", custom(2, 3, 19))],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
            "Non-PNG texture, assuming custom binary file format,\nunexpected file size in file '",
        ),
        (
            vec![("t", png4())],
            r#"<texture name="t" type="2d" file="t"/>"#,
            "unexpected file size in file '",
        ),
        (
            vec![("t.ktx", png4())],
            r#"<texture name="t" type="2d" file="t.ktx"/>"#,
            "unexpected file size in file '",
        ),
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="2d" file="t.png" content_type="image/png;bad"/>"#,
            "unexpected file size in file '",
        ),
    ]);
}

/// A cube's image or its cube files, and a file not found.
#[test]
fn a_cubes_image_fault_is_refused_in_mujocos_words() {
    let png4 = || png(4, 4);
    refused_with(vec![
        // TEX-31: a grid of no square or of more than 12.
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="cube" file="t.png" gridsize="0 0" gridlayout=""/>"#,
            "gridsize must be non-zero and no more than 12 squares in texture",
        ),
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="cube" file="t.png" gridsize="-1 -1" gridlayout="."/>"#,
            "gridsize must be non-zero and no more than 12 squares in texture",
        ),
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="cube" file="t.png" gridsize="4 4"/>"#,
            "gridsize must be non-zero and no more than 12 squares in texture",
        ),
        // TEX-32: an image the grid does not divide into squares; a grid of
        // one, an image not square; a KTX, one high.
        (
            vec![("t.png", png4())],
            r#"<texture name="t" type="cube" file="t.png" gridsize="2 3" gridlayout="......"/>"#,
            "PNG size must be integer multiple of gridsize in texture 't.png' (id 0)",
        ),
        (
            vec![("t.png", png(4, 8))],
            r#"<texture name="t" type="cube" file="t.png"/>"#,
            "PNG size must be integer multiple of gridsize in texture 't.png' (id 0)",
        ),
        (
            vec![("t.ktx", vec![1, 2, 3, 4])],
            r#"<texture name="t" type="cube" file="t.ktx" content_type="image/ktx"/>"#,
            "PNG size must be integer multiple of gridsize in texture 't.ktx' (id 0)",
        ),
        // TEX-34: a grid's symbol outside `.RLUDFB`, its case kept.
        (
            vec![("t.png", png(16, 12))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="3 4" gridlayout=".U..LFRB.X.."/>"#,
            "gridlayout symbol is not among '.RLUDFB' in texture",
        ),
        (
            vec![("t.png", png(16, 12))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="3 4" gridlayout=".u..LFRB.D.."/>"#,
            "gridlayout symbol is not among '.RLUDFB' in texture",
        ),
        // TEX-35, TEX-36: a cube file not square; of another size than the
        // first's.
        (
            vec![("a.png", png(4, 8))],
            r#"<texture name="t" type="cube" fileright="a.png"/>"#,
            "Non-square PNG file 'a.png' in cube or skybox id 0",
        ),
        (
            vec![("a.png", png4()), ("b.png", png(8, 8))],
            r#"<texture name="t" type="cube" fileright="a.png" fileback="b.png"/>"#,
            "PNG file 'b.png' has incompatible size in texture id 0",
        ),
        // TEX-23: a file not found, an unused texture's too.
        (
            Vec::new(),
            r#"<texture name="t" type="2d" file="missing.png"/>"#,
            "asset file not found: 'missing.png'",
        ),
        (
            vec![("a.png", png4())],
            r#"<texture name="t" type="cube" fileright="a.png" fileleft="missing.png"/>"#,
            "asset file not found: 'missing.png'",
        ),
        (
            Vec::new(),
            r#"<texture type="2d" file="missing.png"/>"#,
            "asset file not found: 'missing.png'",
        ),
    ]);
}

/// MuJoCo names a texture by its place in the model's list, and of two
/// textures with a fault, compiling them one by one (`usethread="false"`),
/// the first's, as this crate does. With its threads (its default), it
/// names whichever fault a thread records first: of 20 runs of this
/// document without `usethread`, the first's 6 times, the later's 14
/// (registry `D-TEXTURE`).
#[test]
fn a_texture_is_named_by_its_place() {
    let files = vec![("t.png", png(4, 8)), ("a.png", png(4, 8))];
    let error = outcome(
        &files,
        r#"<mujoco><compiler usethread="false"/><asset><texture name="s" type="2d" file="t.png"/><texture name="t" type="cube" file="t.png"/><texture name="u" type="cube" fileright="a.png"/></asset></mujoco>"#,
    )
    .unwrap();
    assert!(error.contains("in texture 't.png' (id 1)"), "{error}");
}

/// Each check MuJoCo makes before the file is read comes before the file's
/// own: the grid, the content type, a PNG's channels, a KTX's flip.
#[test]
fn what_is_checked_before_the_file_is_read_comes_first() {
    let cases = [
        (
            r#"<texture name="t" type="cube" file="missing.png" gridsize="0 1" gridlayout=""/>"#,
            "gridsize must be non-zero",
        ),
        (
            r#"<texture name="t" type="2d" file="missing.png" content_type="image/jpeg"/>"#,
            "unsupported content type: 'image/jpeg'",
        ),
        (
            r#"<texture name="t" type="2d" file="e.png" nchannel="2"/>"#,
            "Unsupported number of channels: 2",
        ),
        (
            r#"<texture name="t" type="2d" file="e.ktx" content_type="image/ktx" hflip="true"/>"#,
            "cannot flip KTX textures",
        ),
    ];
    for (texture, words) in cases {
        let xml = assets(texture);
        let files = vec![("e.png", Vec::new()), ("e.ktx", Vec::new())];
        let error = outcome(&files, &xml).unwrap_or_else(|| panic!("{xml} loads"));
        assert!(error.contains(words), "{xml}: {error}");
    }
}

/// A builtin opens no file, nor does a texture with a `file` open its cube
/// files; `discardvisual` deletes every texture before any is compiled.
#[test]
fn a_file_no_texture_takes_is_not_opened() {
    for texture in [
        r#"<texture name="t" type="2d" builtin="checker" width="4" height="4" file="missing.png"/>"#,
        r#"<texture name="t" type="cube" file="t.png" fileright="missing.png"/>"#,
    ] {
        let xml = assets(texture);
        assert_eq!(outcome(&[("t.png", png(4, 4))], &xml), None, "{xml}");
    }
    let xml = r#"<mujoco><compiler discardvisual="true"/><asset><texture name="t" type="2d" file="missing.png"/></asset></mujoco>"#;
    assert_eq!(outcome(&[], xml), None, "{xml}");
}

/// A texture's file and cube files are read from `texturedir`, else
/// `assetdir`, never `meshdir`; under `strippath` from their last part.
#[test]
fn a_texture_file_is_found_as_mujoco_finds_it() {
    let files = || vec![("tex/t.png", png(4, 4))];
    for compiler in [
        r#"texturedir="tex""#,
        r#"texturedir="tex/""#,
        r#"assetdir="tex""#,
        r#"assetdir="nowhere" texturedir="tex""#,
    ] {
        for texture in [
            r#"<texture name="t" type="2d" file="t.png"/>"#,
            r#"<texture name="t" type="cube" fileright="t.png"/>"#,
        ] {
            let xml = format!("<mujoco><compiler {compiler}/><asset>{texture}</asset></mujoco>");
            assert_eq!(outcome(&files(), &xml), None, "{xml}");
        }
    }
    for compiler in [r#"meshdir="tex""#, r#"assetdir="tex" texturedir="nowhere""#] {
        let xml = format!(
            r#"<mujoco><compiler {compiler}/><asset><texture name="t" type="2d" file="t.png"/></asset></mujoco>"#
        );
        let error = outcome(&files(), &xml).unwrap_or_else(|| panic!("{xml} loads"));
        assert!(
            error.contains("asset file not found: 't.png'"),
            "{xml}: {error}"
        );
    }
    for texture in [
        r#"<texture name="t" type="2d" file="elsewhere/t.png"/>"#,
        r#"<texture name="t" type="cube" fileright="elsewhere/t.png"/>"#,
    ] {
        let xml = format!(
            r#"<mujoco><compiler strippath="true" texturedir="tex"/><asset>{texture}</asset></mujoco>"#
        );
        assert_eq!(outcome(&files(), &xml), None, "{xml}");
    }
}

/// A file found that cannot be read reads as empty: a directory, read as
/// MuJoCo's format; on unix a file the process may not read, as a PNG.
#[test]
fn a_file_that_cannot_be_read_is_empty() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir(dir.path().join("d.bin")).unwrap();
    let error = load_in(
        dir.path(),
        &[],
        &assets(r#"<texture name="t" type="2d" file="d.bin"/>"#),
    )
    .unwrap_err()
    .to_string();
    assert!(error.contains("texture file is empty: '"), "{error}");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let path = dir.path().join("u.png");
        std::fs::write(&path, png(4, 4)).unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o000)).unwrap();
        // A process that may read it anyway (root) reads the image.
        if std::fs::read(&path).is_err() {
            let error = load_in(
                dir.path(),
                &[],
                &assets(r#"<texture name="t" type="2d" file="u.png"/>"#),
            )
            .unwrap_err()
            .to_string();
            assert!(error.contains("empty PNG file '"), "{error}");
        }
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o644)).unwrap();
    }
}

/// A texture with no name takes its file's stem, which a material names:
/// `t4x4.png`'s texture is `t4x4`, not `t4x4.png`.
#[test]
fn a_texture_named_by_its_file_is_named_by_its_stem() {
    let files = vec![("res/t4x4.png", png(4, 4))];
    let named = r#"<mujoco><asset><texture type="2d" file="res/t4x4.png"/><material name="m" texture="t4x4"/></asset></mujoco>"#;
    assert_eq!(outcome(&files, named), None);
    let error = outcome(
        &files,
        r#"<mujoco><asset><texture type="2d" file="res/t4x4.png"/><material name="m" texture="t4x4.png"/></asset></mujoco>"#,
    )
    .unwrap();
    assert!(error.contains("unknown texture 't4x4.png'"), "{error}");
}

/// `png(4, 4)` with `edit` made to its header, its header's CRC written
/// again unless `keep_crc`.
fn png_edited(edit: impl FnOnce(&mut Vec<u8>), keep_crc: bool) -> Vec<u8> {
    let mut bytes = png(4, 4);
    edit(&mut bytes);
    if !keep_crc && bytes.len() >= 33 {
        let crc = crc32(&bytes[12..29]);
        bytes[29..33].copy_from_slice(&crc.to_be_bytes());
    }
    bytes
}

/// What lodepng refuses of a PNG before its image data, in its words,
/// words, after MuJoCo's "error decoding PNG file '…': " (`lodepng_inspect`,
/// `lodepng_pixel_overflow`; MuJoCo 3.5.0 measured on each, 2026-12-02).
#[test]
fn a_pngs_header_fault_is_refused_in_lodepngs_words() {
    let set = |at: usize, value: u8| move |b: &mut Vec<u8>| b[at] = value;
    let cases: Vec<(Vec<u8>, &str)> = vec![
        (
            png(4, 4)[..20].to_vec(),
            "PNG file is smaller than a PNG header",
        ),
        (
            png_edited(set(1, b'Q'), true),
            "incorrect PNG signature, it's no PNG or corrupted",
        ),
        (
            png_edited(set(0, 0x88), true),
            "incorrect PNG signature, it's no PNG or corrupted",
        ),
        (
            png_edited(set(11, 12), true),
            "header chunk must have a size of 13 bytes",
        ),
        (
            png_edited(set(15, b'X'), false),
            "first chunk is not the header chunk",
        ),
        (
            png_edited(|b| b[16..20].copy_from_slice(&[0; 4]), false),
            "zero width or height is invalid",
        ),
        (
            png_edited(|b| b[20..24].copy_from_slice(&[0; 4]), false),
            "zero width or height is invalid",
        ),
        (
            png_edited(set(25, 5), false),
            "illegal PNG color type or bpp",
        ),
        (
            png_edited(
                |b| {
                    b[24] = 4;
                    b[25] = 2;
                },
                false,
            ),
            "illegal bit depth for this color type given",
        ),
        (
            png_edited(set(26, 1), false),
            "illegal PNG compression method",
        ),
        (png_edited(set(27, 1), false), "illegal PNG filter method"),
        (
            png_edited(set(28, 2), false),
            "illegal PNG interlace method",
        ),
        (
            png_edited(set(29, 0), true),
            "invalid CRC encountered (checking CRC can be disabled)",
        ),
        // Its pixels counted 8 times past 64 bits, before anything is
        // allocated.
        (
            png_edited(
                |b| {
                    b[16..20].copy_from_slice(&(1_u32 << 31).to_be_bytes());
                    b[20..24].copy_from_slice(&(1_u32 << 31).to_be_bytes());
                },
                false,
            ),
            "integer overflow due to too many pixels",
        ),
    ];
    for (bytes, words) in cases {
        let error = outcome(
            &[("t.png", bytes)],
            &assets(r#"<texture name="t" type="2d" file="t.png"/>"#),
        )
        .unwrap_or_else(|| panic!("{words}: loads"));
        assert!(error.contains(&format!("': {words}")), "{words}: {error}");
    }
}

/// A PNG's image data is not decoded: one whose header lodepng takes and
/// whose data it does not decode loads here, where MuJoCo 3.5.0 refuses it
/// ("error decoding PNG file"; registry `D-TEXTURE`; review RB-1 measured
/// the decoding's cost).
#[test]
fn a_pngs_image_data_is_not_decoded() {
    let mut bytes = png(4, 4);
    // The first 8 bytes of the image data, past the IDAT chunk's 8-byte head.
    bytes[41..49].copy_from_slice(&[0; 8]);
    let xml = assets(r#"<texture name="t" type="2d" file="t.png"/>"#);
    assert_eq!(outcome(&[("t.png", bytes)], &xml), None);
}

/// A 2d texture of MuJoCo's format whose pixels' bytes, counted in 32 bits,
/// are 0 (65536 by 65536 in an 8-byte file) holds no image, which MuJoCo
/// refuses as not specified, the texture named as the model names it.
#[test]
fn a_2d_texture_of_no_bytes_is_not_specified() {
    let files = vec![("w.bin", custom(65_536, 65_536, 0))];
    for (texture, words) in [
        (
            r#"<texture name="t" type="2d" file="w.bin"/>"#,
            "texture 't' (id 0) was not specified",
        ),
        (
            r#"<texture type="2d" file="w.bin"/>"#,
            "texture 'w' (id 0) was not specified",
        ),
    ] {
        let xml = assets(texture);
        let error = outcome(&files, &xml).unwrap_or_else(|| panic!("{xml} loads"));
        assert!(error.contains(words), "{xml}: {error}");
    }
}

/// A file of more than `i32::MAX` bytes reads as empty, as MuJoCo's file
/// provider reads it ("File size over 2GB is not supported", measured on a
/// sparse file), so it is not read at all.
#[cfg(unix)]
#[test]
fn a_file_past_2_gib_reads_as_empty() {
    let dir = tempfile::tempdir().unwrap();
    let file = std::fs::File::create(dir.path().join("big.ktx")).unwrap();
    file.set_len(1 << 31).unwrap();
    let error = load_in(
        dir.path(),
        &[],
        &assets(r#"<texture name="t" type="2d" file="big.ktx" content_type="image/ktx"/>"#),
    )
    .unwrap_err()
    .to_string();
    assert!(error.contains("texture file is empty: '"), "{error}");
}

/// A document read from a string has no directory: a texture's relative
/// file is refused, as a mesh's is, even where it lies in the process's
/// working directory, from which MuJoCo 3.5.0 opens and loads it
/// (registry `D-TEXTURE`).
#[test]
fn a_string_loaded_texture_names_no_relative_file() {
    let error = sim_mjcf::load_model(&assets(r#"<texture name="t" type="2d" file="t.png"/>"#))
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("is relative but no base path provided"),
        "{error}"
    );
}

/// Each check of a cube's image and of MuJoCo's format the first round of
/// review found no test reaching (review RA-5): a height of 0; a grid of no
/// column; an image the grid's columns, or its rows, do not divide; a symbol
/// outside `.RLUDFB` in a grid of one row or one column; a cube file wider
/// than high; a cube file smaller than the first. MuJoCo 3.5.0 measured on
/// each (review RA's documents, and this test's).
#[test]
fn a_cubes_every_check_is_reached() {
    refused_with(vec![
        (
            vec![("t.bin", custom(2, 0, 0))],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
            "non-positive texture dimensions in file '",
        ),
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="1 0" gridlayout=""/>"#,
            "gridsize must be non-zero and no more than 12 squares in texture",
        ),
        (
            vec![("t.png", png(5, 4))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="2 2" gridlayout="...."/>"#,
            "PNG size must be integer multiple of gridsize in texture 't.png' (id 0)",
        ),
        (
            vec![("t.png", png(4, 5))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="2 2" gridlayout="...."/>"#,
            "PNG size must be integer multiple of gridsize in texture 't.png' (id 0)",
        ),
        (
            vec![("t.png", png(24, 4))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="1 6" gridlayout="..X..."/>"#,
            "gridlayout symbol is not among '.RLUDFB' in texture",
        ),
        (
            vec![("t.png", png(4, 24))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="6 1" gridlayout="..X..."/>"#,
            "gridlayout symbol is not among '.RLUDFB' in texture",
        ),
        (
            vec![("a.png", png(8, 4))],
            r#"<texture name="t" type="cube" fileright="a.png"/>"#,
            "Non-square PNG file 'a.png' in cube or skybox id 0",
        ),
        (
            vec![("a.png", png(8, 8)), ("b.png", png(4, 4))],
            r#"<texture name="t" type="cube" fileright="a.png" fileback="b.png"/>"#,
            "PNG file 'b.png' has incompatible size in texture id 0",
        ),
    ]);
    // A grid of one square reads no symbol; a cube file written empty is not
    // opened.
    for (files, texture) in [
        (
            vec![("t.png", png(4, 4))],
            r#"<texture name="t" type="cube" file="t.png" gridsize="1 1" gridlayout="X"/>"#,
        ),
        (
            vec![("a.png", png(4, 4))],
            r#"<texture name="t" type="cube" fileright="a.png" fileleft=""/>"#,
        ),
    ] {
        let xml = assets(texture);
        assert_eq!(outcome(&files, &xml), None, "{xml}");
    }
}

/// A cube's sizes against MuJoCo's `int` and `int64` bounds, each from a
/// file of MuJoCo's format of 8 or 10 bytes whose pixels' bytes, counted in
/// 32 bits, are 0 or 2 (MuJoCo 3.5.0 names each the same, measured): a grid
/// face's width at `i32::MAX / 6` exactly, and above it; a cube file's above
/// it; a cube file of 2^31, whose width wraps negative; one image of 2^31 for
/// a grid of one.
#[test]
fn a_cubes_size_is_checked_against_mujocos_bounds() {
    let face = 357_957_632;
    let wide: u32 = 1 << 31;
    let edge = [
        2_147_483_646_u32.to_ne_bytes(),
        357_913_941_u32.to_ne_bytes(),
    ]
    .concat();
    refused_with(vec![
        (
            vec![("t.bin", [edge, vec![0; 2]].concat())],
            r#"<texture name="t" type="cube" file="t.bin" gridsize="1 6" gridlayout="......"/>"#,
            "Invalid width of cube texture",
        ),
        (
            vec![("a.bin", custom(face, face, 0))],
            r#"<texture name="t" type="cube" fileright="a.bin"/>"#,
            "Invalid width of builtin texture",
        ),
        (
            vec![("t.bin", custom(2 * face, face, 0))],
            r#"<texture name="t" type="cube" file="t.bin" gridsize="1 2" gridlayout=".."/>"#,
            "Invalid width of cube texture",
        ),
        (
            vec![("a.bin", [wide.to_ne_bytes(), wide.to_ne_bytes()].concat())],
            r#"<texture name="t" type="cube" fileright="a.bin"/>"#,
            "PNG texture too large",
        ),
        (
            vec![("t.bin", [wide.to_ne_bytes(), wide.to_ne_bytes()].concat())],
            r#"<texture name="t" type="cube" file="t.bin"/>"#,
            "Cube texture too large",
        ),
    ]);
}

/// A file of MuJoCo's format shorter than its 8-byte header: MuJoCo reads
/// its size past the file's end (undefined in C; 4 bytes read a height of 0
/// there, measured by review RA); refused here as of an unexpected size
/// (registry `D-TEXTURE`).
#[test]
fn a_custom_file_shorter_than_its_header_is_refused() {
    refused_with(vec![
        (
            vec![("t.bin", 2_i32.to_ne_bytes().to_vec())],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
            "unexpected file size in file '",
        ),
        (
            vec![("t.bin", vec![1; 7])],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
            "unexpected file size in file '",
        ),
    ]);
}

/// A texture next to an included file in another directory is not looked for
/// there: refused, where MuJoCo 3.5.0 finds it in the include's directory and
/// loads it (the start catalog's `tex_file_in_include_dir`; ledger L426,
/// registry `D-TEXTURE`).
#[test]
fn a_texture_next_to_an_included_file_is_not_found() {
    let files = vec![
        ("sub/t.png", png(4, 4)),
        (
            "sub/inc.xml",
            br#"<mujoco><asset><texture name="t" type="2d" file="t.png"/></asset></mujoco>"#
                .to_vec(),
        ),
    ];
    let error = outcome(&files, r#"<mujoco><include file="sub/inc.xml"/></mujoco>"#).unwrap();
    assert!(error.contains("asset file not found: 't.png'"), "{error}");
}

/// Every colour type and bit depth lodepng takes, plain and interlaced,
/// read with 1, 3 or 4 channels, loads (review FA-2, MuJoCo 3.5.0 measured
/// on each).
#[test]
fn every_colour_type_and_depth_lodepng_takes_loads() {
    let taken: [(u8, &[u8]); 5] = [
        (0, &[1, 2, 4, 8, 16]),
        (2, &[8, 16]),
        (3, &[1, 2, 4, 8]),
        (4, &[8, 16]),
        (6, &[8, 16]),
    ];
    for (colour, depths) in taken {
        for &depth in depths {
            for interlace in [0, 1] {
                for nchannel in [1, 3, 4] {
                    let files = vec![("t.png", png_typed(5, 3, colour, depth, interlace))];
                    let xml = assets(&format!(
                        r#"<texture name="t" type="2d" file="t.png" nchannel="{nchannel}"/>"#
                    ));
                    assert_eq!(
                        outcome(&files, &xml),
                        None,
                        "{colour} {depth} {interlace} {xml}"
                    );
                }
            }
        }
    }
}

/// What lodepng's header refuses beyond the header test's single faults
/// (review FA-2 to FA-4, MuJoCo 3.5.0 measured on each): each of the
/// signature's bytes; a palette of 16 bits; a compression method of 2; 64
/// bits a pixel whose scanlines' bytes pass 64 bits though its pixels do not.
#[test]
fn lodepngs_header_checks_are_each_reached() {
    let mut cases: Vec<(Vec<u8>, &str)> = (0..8)
        .map(|at| {
            let mut bytes = png(4, 4);
            bytes[at] ^= 0x40;
            (bytes, "incorrect PNG signature, it's no PNG or corrupted")
        })
        .collect();
    cases.push((
        png_typed(4, 4, 3, 16, 0),
        "illegal bit depth for this color type given",
    ));
    let mut compression = png_header(4, 4, 0, 8);
    compression[26] = 2;
    let crc = crc32(&compression[12..29]);
    compression[29..33].copy_from_slice(&crc.to_be_bytes());
    cases.push((compression, "illegal PNG compression method"));
    cases.push((
        png_header(536_870_912, 4_294_967_295, 6, 16),
        "integer overflow due to too many pixels",
    ));
    for (bytes, words) in cases {
        let error = outcome(
            &[("t.png", bytes)],
            &assets(r#"<texture name="t" type="2d" file="t.png"/>"#),
        )
        .unwrap_or_else(|| panic!("{words}: loads"));
        assert!(error.contains(&format!("': {words}")), "{words}: {error}");
    }
}

/// A header lodepng takes loads here whatever follows it, where MuJoCo
/// 3.5.0 refuses what it then fails to decode (registry `D-TEXTURE`): the
/// header alone, 33 bytes; one at the edge of lodepng's overflow, its
/// scanlines' bytes `2^64 - 1` (review FA-3, measured: MuJoCo takes the
/// header and refuses the missing image).
#[test]
fn a_header_lodepng_takes_loads_without_its_image() {
    for bytes in [
        png_header(4, 4, 0, 8),
        png_header(1_076_254_480, 2_142_470_067, 6, 16),
    ] {
        let xml = assets(r#"<texture name="t" type="2d" file="t.png"/>"#);
        assert_eq!(outcome(&[("t.png", bytes)], &xml), None);
    }
}

/// A 2d texture of no bytes is named by its place, here the second (review
/// FA-5).
#[test]
fn a_2d_texture_of_no_bytes_is_named_by_its_place() {
    let files = vec![("w.bin", custom(65_536, 65_536, 0))];
    let xml = assets(
        r#"<texture name="s" type="2d" builtin="flat" width="4" height="4"/><texture name="t" type="2d" file="w.bin"/>"#,
    );
    let error = outcome(&files, &xml).unwrap();
    assert!(
        error.contains("texture 't' (id 1) was not specified"),
        "{error}"
    );
}

/// Differences the registry names (`D-TEXTURE`; review FW-1), each loading
/// here where MuJoCo 3.5.0 refuses the model or allocates: a negative
/// `nchannel` on a KTX and on a file of MuJoCo's format (MuJoCo measured:
/// "ntexdata is negative"); a file of MuJoCo's format whose pixels' bytes,
/// counted in 32 bits, wrap to 2 (`0x55555556` by 1; MuJoCo allocates for
/// its claimed size).
#[test]
fn what_the_registry_names_of_a_textures_size_loads() {
    let wrap = [0x5555_5556_u32.to_ne_bytes(), 1_u32.to_ne_bytes()].concat();
    for (files, texture) in [
        (
            vec![("t.ktx", vec![1, 2])],
            r#"<texture name="t" type="2d" file="t.ktx" content_type="image/ktx" nchannel="-1"/>"#,
        ),
        (
            vec![("t.bin", custom(1, 1, 3))],
            r#"<texture name="t" type="2d" file="t.bin" nchannel="-1"/>"#,
        ),
        (
            vec![("t.bin", [wrap, vec![0; 2]].concat())],
            r#"<texture name="t" type="2d" file="t.bin"/>"#,
        ),
    ] {
        let xml = assets(texture);
        assert_eq!(outcome(&files, &xml), None, "{xml}");
    }
}
