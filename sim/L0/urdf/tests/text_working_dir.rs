//! A URDF loaded from text finds a mesh's relative file from the process's
//! working directory, as MuJoCo 3.5.0's `from_xml_string` finds it (ledger
//! L467). Each case was measured on MuJoCo 3.5.0, each in its own process, on
//! a twin of this test's tree (RL-12c5's `twin_t.py`): which tetrahedron a
//! mesh is read from (its geom's bounding radius), a refusal, pinned in this
//! crate's asset words (MuJoCo's: "Error opening file 'nope.stl'").
//!
//! One test: it sets the process's working directory, which every thread of
//! the process shares, and this file is its own test binary.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::path::PathBuf;

use sim_urdf::load_urdf_model;

/// A fresh directory under the system's temporary directory, removed when
/// dropped.
struct ScratchDir(PathBuf);

impl ScratchDir {
    fn new() -> Self {
        let dir = std::env::temp_dir().join(format!("sim-urdf-text-cwd-{}", std::process::id()));
        // A directory left by a run killed before its drop.
        std::fs::remove_dir_all(&dir).ok();
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }
}

impl Drop for ScratchDir {
    fn drop(&mut self) {
        std::fs::remove_dir_all(&self.0).ok();
    }
}

/// A binary STL of the tetrahedron of edge `edge` along each axis.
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

/// What a case makes: its mesh geom's bounding radius, to a millionth, or a
/// refusal in this crate's words.
#[derive(Debug, PartialEq)]
enum Made {
    Rbound(f64),
    Refused(String),
}

/// A link of one mesh collision geom, its file `file`.
fn link(file: &str) -> String {
    format!(
        r#"<link name="a"><inertial><mass value="1"/><inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><mesh filename="{file}"/></geometry></collision></link>"#
    )
}

#[test]
fn a_urdf_from_text_reads_its_meshes_from_the_working_directory() {
    let root = ScratchDir::new();
    for (file, edge) in [("tet.stl", 1.0), ("sub/tet.stl", 2.0)] {
        let path = root.0.join(file);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, tetrahedron(edge)).unwrap();
    }
    // MuJoCo's radii: 1.16368667031408 (edge 1), 2.32737334062816 (edge 2).
    let cases = [
        (
            "a mesh",
            format!(r#"<robot name="r">{}</robot>"#, link("tet.stl")),
            Made::Rbound(1.163_687),
        ),
        (
            "a mesh under a meshdir",
            format!(
                r#"<robot name="r"><mujoco><compiler meshdir="sub"/></mujoco>{}</robot>"#,
                link("tet.stl")
            ),
            Made::Rbound(2.327_373),
        ),
        (
            "a mesh not there",
            format!(r#"<robot name="r">{}</robot>"#, link("nope.stl")),
            Made::Refused("the model is refused: mesh 'nope': asset file not found: 'nope.stl' (resolved to 'nope.stl')".into()),
        ),
    ];
    let before = std::env::current_dir().unwrap();
    std::env::set_current_dir(&root.0).unwrap();
    let wrong: Vec<String> = cases
        .iter()
        .filter_map(|(case, urdf, want)| {
            let got = match load_urdf_model(urdf) {
                Err(e) => Made::Refused(e.to_string()),
                Ok(m) => Made::Rbound((m.geom_rbound[0] * 1e6).round() / 1e6),
            };
            (got != *want).then(|| format!("{case}: {got:?}, pinned {want:?}"))
        })
        .collect();
    std::env::set_current_dir(before).unwrap();
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
