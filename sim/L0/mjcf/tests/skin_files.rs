//! A skin's `.skn` file, opened and read as MuJoCo 3.5.0's compiler opens and
//! reads it (`mjCSkin::Compile`, `mjCSkin::LoadSKN`,
//! `user_mesh.cc:3157-3430`; ledger L501), then its data checked as a skin's
//! written in the document. Each document, in a directory this test writes,
//! was measured on MuJoCo 3.5.0 (Rigid-loading PR RL-12a3b2's start catalog,
//! SKN-13 to SKN-21 and SKN-27, its review's documents, and this file's own,
//! 2026-12-02), but a header past an `int`, on which MuJoCo allocates; a
//! missing file is refused in this crate's asset words (registry `D-SKIN`).

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_core::Model;
use sim_mjcf::{MjcfError, load_model_from_file};
use std::path::Path;

/// A bone of a `.skn` file: its body's name, its vertex ids and weights.
type Bone<'a> = (&'a str, &'a [i32], &'a [f32]);

/// A `.skn` file, each number 4 bytes in the machine's byte order: its four
/// counts (`nvert` vertices, `ntexcoord` texture coordinates, `nface` faces,
/// the bones), then the vertices' and texture coordinates' `float`s (0) and
/// each face's `int`s (0 1 2); then each bone: its name in 40 bytes (0 past
/// it), its bind position (0 0 0) and quaternion (1 0 0 0), its vertex count,
/// its ids and its weights.
fn skn(nvert: i32, ntexcoord: i32, nface: i32, bones: &[Bone<'_>]) -> Vec<u8> {
    let mut out = Vec::new();
    for n in [nvert, ntexcoord, nface, i32::try_from(bones.len()).unwrap()] {
        out.extend(n.to_ne_bytes());
    }
    out.extend(vec![
        0;
        4 * usize::try_from(3 * nvert + 2 * ntexcoord).unwrap()
    ]);
    for _ in 0..nface {
        for v in [0_i32, 1, 2] {
            out.extend(v.to_ne_bytes());
        }
    }
    for (body, ids, weights) in bones {
        let mut name = [0_u8; 40];
        name[..body.len()].copy_from_slice(body.as_bytes());
        out.extend(name);
        for x in [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0] {
            out.extend(x.to_ne_bytes());
        }
        out.extend(i32::try_from(ids.len()).unwrap().to_ne_bytes());
        for id in *ids {
            out.extend(id.to_ne_bytes());
        }
        for weight in *weights {
            out.extend(weight.to_ne_bytes());
        }
    }
    out
}

/// A skin of three vertices, one face and one bone on body `b`, each vertex
/// weighed 1.
fn good() -> Vec<u8> {
    skn(3, 0, 1, &[("b", &[0, 1, 2], &[1.0, 1.0, 1.0])])
}

/// `bytes` less its last `n`.
fn cut(mut bytes: Vec<u8>, n: usize) -> Vec<u8> {
    bytes.truncate(bytes.len() - n);
    bytes
}

/// The four counts alone.
fn header(counts: [i32; 4]) -> Vec<u8> {
    counts.iter().flat_map(|n| n.to_ne_bytes()).collect()
}

/// `files` written into a fresh directory, each with its directories, then a
/// model of body `b` with `<compiler {compiler}/>` and `<skin {skin}/>` as
/// `model.xml`, loaded from there: `None` where it loads, else its error's
/// words.
fn outcome(files: &[(&str, Vec<u8>)], compiler: &str, skin: &str) -> Option<String> {
    let dir = tempfile::tempdir().unwrap();
    let xml = format!(
        r#"<mujoco><compiler {compiler}/><asset><skin {skin}/></asset><worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#
    );
    load_in(dir.path(), files, &xml)
        .err()
        .map(|e| e.to_string())
}

/// `files` written into `dir`, then `xml` as `dir/model.xml`, loaded from
/// there, so the model's directory is `dir`.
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

#[test]
fn a_skin_file_loads() {
    assert_eq!(
        outcome(&[("s.skn", good())], "", r#"name="s" file="s.skn""#),
        None
    );
    // Texture coordinates, two a vertex; a vertex weighed by two bones; a
    // `.SKN`; a skin named by its file's stem.
    let two = skn(
        3,
        3,
        2,
        &[("b", &[0, 1], &[0.5, 1.0]), ("world", &[0, 2], &[0.5, 1.0])],
    );
    assert_eq!(
        outcome(&[("s.SKN", two)], "", r#"name="s" file="s.SKN""#),
        None
    );
    assert_eq!(outcome(&[("s.skn", good())], "", r#"file="s.skn""#), None);
}

#[test]
fn a_skin_files_fault_is_refused_in_mujocos_words() {
    let bone: Bone<'_> = ("b", &[0, 1, 2], &[1.0, 1.0, 1.0]);
    let cases: Vec<(Vec<u8>, &str)> = vec![
        // SKN-14 to SKN-21.
        (Vec::new(), "' is empty"),
        (vec![0; 8], "missing header in SKN file '"),
        (vec![0; 12], "missing header in SKN file '"),
        (
            header([3, 0, -1, 1]),
            "negative size in header of SKN file '",
        ),
        (header([3, 0, 1, 1]), "insufficient data in SKN file '"),
        // Its vertices, not its face.
        (
            [header([3, 0, 1, 1]), vec![0; 36]].concat(),
            "insufficient data in SKN file '…' (skin",
        ),
        // A bone's record short of its 18 words, its vertex count among them.
        (cut(good(), 40), "insufficient data in SKN file '…', bone 0"),
        (
            skn(3, 0, 1, &[("b", &[], &[])]),
            "vertex count must be positive in SKN file '",
        ),
        (cut(good(), 4), "insufficient vertex data in SKN file '"),
        (
            [good(), vec![0; 4]].concat(),
            "unexpected buffer size in SKN file '",
        ),
        // The file's data checked as a written skin's: SKN-22, SKN-24,
        // SKN-27, SKN-29, SKN-30.
        (skn(3, 0, 0, &[bone]), "Missing data in skin"),
        (skn(0, 0, 1, &[bone]), "Missing data in skin"),
        (skn(3, 0, 1, &[]), "Missing data in skin"),
        (
            skn(3, 2, 1, &[bone]),
            "Vertex and texcoord data incompatible size",
        ),
        (
            skn(3, 0, 1, &[("nobody", &[0, 1, 2], &[1.0, 1.0, 1.0])]),
            "unknown body 'nobody' in skin",
        ),
        (
            skn(3, 0, 1, &[("b", &[0, 1, 5], &[1.0, 1.0, 1.0])]),
            "vertid 5 out of range in skin",
        ),
        (
            skn(3, 0, 1, &[("b", &[0, 1, 2], &[1.0, 1.0, 0.0])]),
            "vertex 2 must have positive total weight in skin",
        ),
    ];
    // Each part of `words` between `…` in the error, in order.
    for (bytes, words) in cases {
        let error = outcome(&[("s.skn", bytes)], "", r#"name="s" file="s.skn""#)
            .unwrap_or_else(|| panic!("{words}: loads"));
        let mut rest = error.as_str();
        for part in words.split('…') {
            let at = rest
                .find(part)
                .unwrap_or_else(|| panic!("{words}: {error}"));
            rest = &rest[at + part.len()..];
        }
    }
    let error = outcome(&[], "", r#"name="s" file="missing.skn""#).unwrap();
    assert!(
        error.contains("asset file not found: 'missing.skn'"),
        "{error}"
    );
}

/// A bone's name is the first 39 of its 40 bytes, to the first 0.
#[test]
fn a_bones_name_is_its_first_39_bytes() {
    let name = "x".repeat(39);
    let long = format!("{name}y");
    let bytes = skn(3, 0, 1, &[(&long, &[0, 1, 2], &[1.0, 1.0, 1.0])]);
    let xml = format!(
        r#"<mujoco><asset><skin name="s" file="s.skn"/></asset><worldbody><body name="{name}"><geom size=".1"/></body></worldbody></mujoco>"#
    );
    let dir = tempfile::tempdir().unwrap();
    assert!(load_in(dir.path(), &[("s.skn", bytes)], &xml).is_ok());
}

/// A skin's file is read from `meshdir`, else `assetdir`, never
/// `texturedir`; and `discardvisual` keeps the skins, so their files are
/// read.
#[test]
fn a_skin_file_is_found_as_mujoco_finds_it() {
    let files = || vec![("m/s.skn", good())];
    for compiler in [
        r#"meshdir="m""#,
        r#"assetdir="m""#,
        r#"assetdir="nowhere" meshdir="m""#,
    ] {
        assert_eq!(
            outcome(&files(), compiler, r#"name="s" file="s.skn""#),
            None,
            "{compiler}"
        );
    }
    for compiler in [r#"texturedir="m""#, r#"assetdir="m" meshdir="nowhere""#] {
        let error = outcome(&files(), compiler, r#"name="s" file="s.skn""#)
            .unwrap_or_else(|| panic!("{compiler} loads"));
        assert!(
            error.contains("asset file not found: 's.skn'"),
            "{compiler}: {error}"
        );
    }
    let error = outcome(
        &[("s.skn", Vec::new())],
        r#"discardvisual="true""#,
        r#"name="s" file="s.skn""#,
    )
    .unwrap();
    assert!(error.contains("' is empty"), "{error}");
}

/// A file found that cannot be read reads as empty: a directory named as
/// the skin's file (MuJoCo 3.5.0, measured 2026-12-02: "SKN file '…' is
/// empty").
#[test]
fn a_skin_file_that_cannot_be_read_is_empty() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir(dir.path().join("s.skn")).unwrap();
    let xml = r#"<mujoco><asset><skin name="s" file="s.skn"/></asset><worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#;
    let error = load_in(dir.path(), &[], xml).unwrap_err().to_string();
    assert!(error.contains("' is empty"), "{error}");
}

/// A bone's name is compared as bytes: one that is not UTF-8 names no body,
/// though the model has a body of the name it reads as (MuJoCo 3.5.0,
/// measured through its error buffer: "unknown body '\xff' in skin"; this
/// crate prints the byte as U+FFFD).
#[test]
fn a_bones_name_not_utf8_names_no_body() {
    let mut bytes = good();
    // The bone's name, past the header, vertices and face: "b" made 0xFF.
    bytes[64] = 0xFF;
    let xml = r#"<mujoco><asset><skin name="s" file="s.skn"/></asset><worldbody><body name="&#xFFFD;"><geom size=".1"/></body></worldbody></mujoco>"#;
    let dir = tempfile::tempdir().unwrap();
    let error = load_in(dir.path(), &[("s.skn", bytes)], xml)
        .unwrap_err()
        .to_string();
    assert!(error.contains("unknown body '"), "{error}");
}

/// A file of more than `i32::MAX` bytes reads as empty, as MuJoCo's file
/// provider reads it (measured on a sparse file).
#[cfg(unix)]
#[test]
fn a_skn_past_2_gib_reads_as_empty() {
    let dir = tempfile::tempdir().unwrap();
    let file = std::fs::File::create(dir.path().join("big.skn")).unwrap();
    file.set_len(1 << 31).unwrap();
    let xml = r#"<mujoco><asset><skin name="s" file="big.skn"/></asset><worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#;
    let error = load_in(dir.path(), &[], xml).unwrap_err().to_string();
    assert!(error.contains("' is empty"), "{error}");
}

/// Each check of `LoadSKN` and of a skin's file the first round of review
/// found no test reaching (review RA-5, RA-6), MuJoCo 3.5.0 measured on each:
/// a 15-byte header; a negative bone count, a negative texture coordinate
/// count; a file short of its texture coordinates alone; a bone's record of
/// 17 words; 1 and 3 trailing bytes; a file beside texture coordinates or
/// faces.
#[test]
fn a_skin_files_every_check_is_reached() {
    let cases: Vec<(Vec<u8>, &str)> = vec![
        (vec![0; 15], "missing header in SKN file '"),
        (
            header([3, 0, 1, -1]),
            "negative size in header of SKN file '",
        ),
        (
            header([3, -1, 1, 1]),
            "negative size in header of SKN file '",
        ),
        (
            [header([3, 3, 1, 1]), vec![0; 56]].concat(),
            "insufficient data in SKN file '…' (skin",
        ),
        (cut(good(), 28), "insufficient data in SKN file '…', bone 0"),
        (
            [good(), vec![0; 1]].concat(),
            "unexpected buffer size in SKN file '",
        ),
        (
            [good(), vec![0; 3]].concat(),
            "unexpected buffer size in SKN file '",
        ),
    ];
    for (bytes, words) in cases {
        let error = outcome(&[("s.skn", bytes)], "", r#"name="s" file="s.skn""#)
            .unwrap_or_else(|| panic!("{words}: loads"));
        let mut rest = error.as_str();
        for part in words.split('…') {
            let at = rest
                .find(part)
                .unwrap_or_else(|| panic!("{words}: {error}"));
            rest = &rest[at + part.len()..];
        }
    }
    for skin in [
        r#"name="s" file="s.skn" texcoord="0 0""#,
        r#"name="s" file="s.skn" face="0 1 2""#,
    ] {
        let error = outcome(&[("s.skn", good())], "", skin).unwrap();
        assert!(
            error.contains("Both skin data and file were specified"),
            "{skin}: {error}"
        );
    }
    // Its extension is from the last `.`.
    assert_eq!(
        outcome(&[("a.b.skn", good())], "", r#"name="s" file="a.b.skn""#),
        None
    );
}

/// A `.skn` header whose counts MuJoCo sums past an `int` (undefined in C):
/// refused here as short of data (registry `D-SKIN`).
#[test]
fn a_skn_header_past_an_int_is_short_of_data() {
    let error = outcome(
        &[("s.skn", header([i32::MAX, 0, 1, 1]))],
        "",
        r#"name="s" file="s.skn""#,
    )
    .unwrap();
    assert!(error.contains("insufficient data in SKN file '"), "{error}");
}

/// A negative vertex count in a `.skn` header is refused (review FA-7,
/// MuJoCo 3.5.0 measured: "negative size in header").
#[test]
fn a_negative_vertex_count_is_refused() {
    let error = outcome(
        &[("s.skn", header([-3, 0, 1, 1]))],
        "",
        r#"name="s" file="s.skn""#,
    )
    .unwrap();
    assert!(
        error.contains("negative size in header of SKN file '"),
        "{error}"
    );
}

/// A document read from a string has no directory: a skin's relative file
/// is refused, as a mesh's is, where MuJoCo 3.5.0 opens it from the
/// process's working directory (registry `D-SKIN`; review FW-1).
#[test]
fn a_string_loaded_skin_names_no_relative_file() {
    let error = sim_mjcf::load_model(
        r#"<mujoco><asset><skin name="s" file="s.skn"/></asset><worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#,
    )
    .unwrap_err()
    .to_string();
    assert!(
        error.contains("is relative but no base path provided"),
        "{error}"
    );
}
