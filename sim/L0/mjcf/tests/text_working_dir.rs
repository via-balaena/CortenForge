//! A model loaded from text finds a relative asset file and an `<include>`
//! from the process's working directory, as MuJoCo 3.5.0's `from_xml_string`
//! and `MjSpec.from_string` find them: the text is read as a model file named
//! `model_.xml` there (ledger L467). Each case was measured on MuJoCo 3.5.0,
//! each in its own process, on a twin of this test's tree (RL-12c5's
//! `twin_t.py`, `twin_t2.py`, C5's twins): which tetrahedron a mesh is read from (its
//! edge), an include's timestep, a texture or skin read from the working
//! directory where one of its kind's directory is empty, a refusal. A refusal
//! is pinned in this crate's words: MuJoCo's for an include and an empty file;
//! for an asset file not there, this crate's asset words, where MuJoCo's are
//! "Error opening file 'nope.stl'".
//!
//! One test: it sets the process's working directory, which every thread of
//! the process shares, and this file is its own test binary.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::path::Path;

use sim_mjcf::{load_model, model_from_mjcf, parse_mjcf_str};

/// A binary STL of the tetrahedron of edge `edge` along each axis: a geom of
/// density 1000 made from it has mass `1000 edge³ / 6`, which names the file.
fn tetrahedron(edge: f32) -> Vec<u8> {
    let corner = [
        [0.0, 0.0, 0.0],
        [edge, 0.0, 0.0],
        [0.0, edge, 0.0],
        [0.0, 0.0, edge],
    ];
    let mut stl = vec![0; 80];
    stl.extend(4_u32.to_le_bytes());
    for face in [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]] {
        let points = face.into_iter().flat_map(|i| corner[i]);
        stl.extend(
            [0.0_f32; 3]
                .into_iter()
                .chain(points)
                .flat_map(f32::to_le_bytes),
        );
        stl.extend([0_u8; 2]);
    }
    stl
}

/// A texture in MuJoCo's own format of 2 by 3 pixels: its width and height
/// as `int`s, then 3 bytes a pixel.
fn texture() -> Vec<u8> {
    let mut out = [2_i32, 3].map(i32::to_le_bytes).concat();
    out.extend([0; 18]);
    out
}

/// A skin of three vertices, one face and one bone on body `b`, each vertex
/// weighed 1: its counts, the vertices' `float`s, the face's `int`s, then the
/// bone's name in 40 bytes, bind position and quaternion, ids and weights.
fn skin() -> Vec<u8> {
    let mut out: Vec<u8> = [3_i32, 0, 1, 1]
        .iter()
        .flat_map(|n| n.to_le_bytes())
        .collect();
    out.extend([0; 36]);
    out.extend([0_i32, 1, 2].iter().flat_map(|n| n.to_le_bytes()));
    out.extend(b"b".iter().copied().chain([0; 39]));
    out.extend(
        [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
            .iter()
            .flat_map(|x| x.to_le_bytes()),
    );
    out.extend(3_i32.to_le_bytes());
    out.extend([0_i32, 1, 2].iter().flat_map(|n| n.to_le_bytes()));
    out.extend([1.0_f32; 3].iter().flat_map(|x| x.to_le_bytes()));
    out
}

/// `root/q_outside.stl` (edge 3) and `root/cwd`, the working directory: its
/// tetrahedra (edge 1, `sub/` 2, `sub/deeper/` 4), included files, a texture
/// and a skin (`sub/`'s each empty).
fn write_tree(root: &Path) {
    let cwd = root.join("cwd");
    for (file, edge) in [
        ("q_outside.stl", 3.0),
        ("cwd/tet.stl", 1.0),
        ("cwd/sub/tet.stl", 2.0),
        ("cwd/sub/deeper/tet.stl", 4.0),
    ] {
        let path = root.join(file);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, tetrahedron(edge)).unwrap();
    }
    for (file, text) in [
        (
            "inc.xml",
            &br#"<mujoco><option timestep="0.004"/></mujoco>"#[..],
        ),
        (
            "model_.xml/x.xml",
            br#"<mujoco><option timestep="0.007"/></mujoco>"#,
        ),
        (
            "sub/nest.xml",
            br#"<mujoco><include file="deeper/leaf.xml"/></mujoco>"#,
        ),
        (
            "sub/deeper/leaf.xml",
            br#"<mujoco><option timestep="0.003"/></mujoco>"#,
        ),
        (
            "sub/inc_mesh.xml",
            br#"<mujoco><asset><mesh name="m" file="tet.stl"/></asset></mujoco>"#,
        ),
        (
            "sub/model_.xml",
            br#"<mujoco><option timestep="0.006"/></mujoco>"#,
        ),
        (
            "sub/inc_case.xml",
            br#"<mujoco><include file="Model_.Xml"/></mujoco>"#,
        ),
        (
            "inc_latin1_comment.xml",
            b"<mujoco><!-- \xE9 --><option timestep=\"0.004\"/></mujoco>",
        ),
        ("t.bin", &texture()),
        ("s.skn", &skin()),
        ("sub/t.bin", b""),
        ("sub/s.skn", b""),
    ] {
        let path = cwd.join(file);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, text).unwrap();
    }
}

/// What a case makes: the edge of the tetrahedron its mesh is read from, or
/// its timestep, or a model (a texture's or skin's case), or a refusal in
/// this crate's words.
#[derive(Debug, PartialEq)]
enum Made {
    Edge(f64),
    Timestep(f64),
    Loads,
    Refused(String),
}

/// A body with a mesh geom of mesh `m`, and the root's end.
const MESH_BODY: &str = r#"<worldbody><body name="b" pos="0 0 1"><freejoint/><geom type="mesh" mesh="m"/></body></worldbody></mujoco>"#;
/// A body with a sphere, and the root's end.
const BODY: &str = r#"<worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#;
/// A body `b` with a sphere and no joint, and the root's end.
const STILL_BODY: &str =
    r#"<worldbody><body name="b"><geom size=".1"/></body></worldbody></mujoco>"#;

/// The case's model, read as `want` names what it makes.
fn made(model: Result<sim_core::Model, sim_mjcf::MjcfError>, want: &Made) -> Made {
    match (model, want) {
        (Err(e), _) => Made::Refused(e.to_string()),
        (Ok(m), Made::Edge(_)) => {
            // To a millionth: the mass is the mesh's volume computed.
            Made::Edge(((6.0 * m.body_mass[1] / 1000.0).cbrt() * 1e6).round() / 1e6)
        }
        (Ok(_), Made::Loads) => Made::Loads,
        (Ok(m), _) => Made::Timestep(m.timestep),
    }
}

/// A case: its name, its document, what it makes.
type Case = (&'static str, String, Made);

/// The cases of an asset file named in the text: a mesh, a texture, a skin.
fn asset_cases() -> Vec<Case> {
    vec![
        (
            "a mesh",
            format!(r#"<mujoco><asset><mesh name="m" file="tet.stl"/></asset>{MESH_BODY}"#),
            Made::Edge(1.0),
        ),
        (
            "a mesh's path reduced",
            format!(r#"<mujoco><asset><mesh name="m" file="sub/../tet.stl"/></asset>{MESH_BODY}"#),
            Made::Edge(1.0),
        ),
        (
            "a mesh above the directory",
            format!(
                r#"<mujoco><asset><mesh name="m" file="../q_outside.stl"/></asset>{MESH_BODY}"#
            ),
            Made::Edge(3.0),
        ),
        (
            "a mesh beside a texturedir",
            format!(
                r#"<mujoco><compiler texturedir="sub"/><asset><mesh name="m" file="tet.stl"/></asset>{MESH_BODY}"#
            ),
            Made::Edge(1.0),
        ),
        (
            "a mesh not there",
            format!(r#"<mujoco><asset><mesh name="m" file="nope.stl"/></asset>{MESH_BODY}"#),
            Made::Refused(
                "mesh 'm': asset file not found: 'nope.stl' (resolved to 'nope.stl')".into(),
            ),
        ),
        (
            "a texture",
            format!(
                r#"<mujoco><asset><texture name="t" type="2d" file="t.bin"/></asset>{STILL_BODY}"#
            ),
            Made::Loads,
        ),
        (
            "a texture under a texturedir",
            format!(
                r#"<mujoco><compiler texturedir="sub"/><asset><texture name="t" type="2d" file="t.bin"/></asset>{STILL_BODY}"#
            ),
            Made::Refused("texture file is empty: 'sub/t.bin' (texture 't')".into()),
        ),
        (
            "a texture not there",
            format!(
                r#"<mujoco><asset><texture name="t" type="2d" file="nope.bin"/></asset>{STILL_BODY}"#
            ),
            Made::Refused(
                "asset file not found: 'nope.bin' (resolved to 'nope.bin') (texture 't')".into(),
            ),
        ),
        (
            "a skin",
            format!(r#"<mujoco><asset><skin name="s" file="s.skn"/></asset>{STILL_BODY}"#),
            Made::Loads,
        ),
        (
            "a skin under a meshdir",
            format!(
                r#"<mujoco><compiler meshdir="sub"/><asset><skin name="s" file="s.skn"/></asset>{STILL_BODY}"#
            ),
            Made::Refused("SKN file 'sub/s.skn' is empty (skin 's')".into()),
        ),
        (
            "a skin not there",
            format!(r#"<mujoco><asset><skin name="s" file="nope.skn"/></asset>{STILL_BODY}"#),
            Made::Refused(
                "asset file not found: 'nope.skn' (resolved to 'nope.skn') (skin 's')".into(),
            ),
        ),
    ]
}

/// The cases of an `<include>`, a mesh in an included file among them.
fn include_cases() -> Vec<Case> {
    vec![
        (
            "an include",
            format!(r#"<mujoco><include file="inc.xml"/>{BODY}"#),
            Made::Timestep(0.004),
        ),
        (
            "a nested include",
            format!(r#"<mujoco><include file="sub/nest.xml"/>{BODY}"#),
            Made::Timestep(0.003),
        ),
        (
            "an included mesh",
            format!(r#"<mujoco><include file="sub/inc_mesh.xml"/>{MESH_BODY}"#),
            Made::Edge(1.0),
        ),
        (
            "an include not UTF-8 in a comment",
            format!(r#"<mujoco><include file="inc_latin1_comment.xml"/>{BODY}"#),
            Made::Timestep(0.004),
        ),
        (
            "a meshdir, an include, a mesh",
            format!(
                r#"<mujoco><compiler meshdir="sub"/><include file="inc.xml"/><asset><mesh name="m" file="deeper/tet.stl"/></asset>{MESH_BODY}"#
            ),
            Made::Edge(4.0),
        ),
        (
            "an include not there",
            format!(r#"<mujoco><include file="nope.xml"/>{BODY}"#),
            Made::Refused("include error: Error opening file 'nope.xml' (line 1: include)".into()),
        ),
        (
            "the text's own name",
            format!(r#"<mujoco><include file="model_.xml"/>{BODY}"#),
            Made::Refused(
                "include error: File 'model_.xml' already included (line 1: include)".into(),
            ),
        ),
        (
            "an include twice",
            format!(r#"<mujoco><include file="inc.xml"/><include file="inc.xml"/>{BODY}"#),
            Made::Refused(
                "include error: File 'inc.xml' already included (line 1: include)".into(),
            ),
        ),
    ]
}

/// The includes MuJoCo's virtual file system answers, or does not, with the
/// text itself: ahead of the disk, an include whose path begins `model_.xml/`
/// or whose last part is that name in any case, the text's copy then repeating
/// an include.
fn text_name_cases() -> Vec<Case> {
    vec![
        (
            "an include named as the text, in a directory",
            format!(r#"<mujoco><include file="sub/model_.xml"/>{BODY}"#),
            Made::Refused(
                "include error: File 'sub/model_.xml' already included (line 0: include)".into(),
            ),
        ),
        (
            "an include named as the text, in another case",
            format!(r#"<mujoco><include file="sub/MODEL_.XML"/>{BODY}"#),
            Made::Refused(
                "include error: File 'sub/MODEL_.XML' already included (line 0: include)".into(),
            ),
        ),
        (
            "an include named as the text, naming nothing on disk",
            format!(r#"<mujoco><include file="nowhere/model_.xml"/>{BODY}"#),
            Made::Refused(
                "include error: File 'nowhere/model_.xml' already included (line 0: include)"
                    .into(),
            ),
        ),
        (
            "an included file's include named as the text",
            format!(r#"<mujoco><include file="sub/inc_case.xml"/>{BODY}"#),
            Made::Refused(
                "include error: File 'sub/inc_case.xml' already included (line 0: include)".into(),
            ),
        ),
        (
            "an include under the text's name, a file there on disk",
            format!(r#"<mujoco><include file="model_.xml/x.xml"/>{BODY}"#),
            Made::Refused(
                "include error: File 'model_.xml/x.xml' already included (line 0: include)".into(),
            ),
        ),
        (
            "an include under the text's name, through a backslash",
            format!(r#"<mujoco><include file="model_.xml\x.xml"/>{BODY}"#),
            Made::Refused(
                "include error: File 'model_.xml/x.xml' already included (line 0: include)".into(),
            ),
        ),
        (
            "an include named as the text, past a leading backslash",
            format!(r#"<mujoco><include file="\model_.xml"/>{BODY}"#),
            Made::Refused(
                r"include error: File '\model_.xml' already included (line 0: include)".into(),
            ),
        ),
        // The text's own name begins a path only in its own case, and only
        // followed by a separator.
        (
            "an include under the text's name in another case",
            format!(r#"<mujoco><include file="MODEL_.XML/y.xml"/>{BODY}"#),
            Made::Refused(
                "include error: Error opening file 'MODEL_.XML/y.xml' (line 1: include)".into(),
            ),
        ),
        (
            "an include named the text's name and more",
            format!(r#"<mujoco><include file="model_.xmlx.xml"/>{BODY}"#),
            Made::Refused(
                "include error: Error opening file 'model_.xmlx.xml' (line 1: include)".into(),
            ),
        ),
    ]
}

#[test]
fn a_model_from_text_reads_its_files_from_the_working_directory() {
    let root = tempfile::tempdir().unwrap();
    write_tree(root.path());
    let cases: Vec<Case> = asset_cases()
        .into_iter()
        .chain(include_cases())
        .chain(text_name_cases())
        .collect();
    let before = std::env::current_dir().unwrap();
    std::env::set_current_dir(root.path().join("cwd")).unwrap();
    let wrong: Vec<String> = cases
        .iter()
        .flat_map(|(case, text, want)| {
            // `load_model`, and `parse_mjcf_str` then `model_from_mjcf` with
            // no directory, alike.
            let loaded = made(load_model(text), want);
            let parsed = made(
                parse_mjcf_str(text).and_then(|mjcf| model_from_mjcf(&mjcf, None)),
                want,
            );
            [("load_model", loaded), ("parse_mjcf_str", parsed)]
                .into_iter()
                .filter(|(_, got)| got != want)
                .map(|(how, got)| format!("{case} ({how}): {got:?}, pinned {want:?}"))
                .collect::<Vec<_>>()
        })
        .collect();
    std::env::set_current_dir(before).unwrap();
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
    // By path no virtual file system holds the model: an include named
    // `model_.xml` opens its file (measured on MuJoCo 3.5.0; a guard, as
    // before RL-12c5's C5).
    let by_path = root.path().join("cwd/by_path.xml");
    std::fs::write(
        &by_path,
        format!(r#"<mujoco><include file="sub/model_.xml"/>{BODY}"#),
    )
    .unwrap();
    let model = sim_mjcf::load_model_from_file(&by_path).unwrap();
    assert_eq!(model.timestep.to_bits(), 0.006_f64.to_bits());
}
