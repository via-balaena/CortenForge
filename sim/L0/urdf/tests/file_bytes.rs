//! A URDF file opened, read and its bytes read as MuJoCo 3.5.0 opens and
//! reads them (sim-mjcf's [`sim_mjcf::read_model_file`] and
//! [`sim_mjcf::xml::read_bytes`]; ledger L509, L466): its path reduced as
//! text, read to its size, a relative mesh found from the reduced path's
//! directory, a path naming nothing refused in MuJoCo's words, and a byte
//! that is not UTF-8 read past where MuJoCo's XML reader drops it. Each
//! document is RL-12c5's start set's (`uu`, `vu`, `r`, `w` rows), measured on
//! MuJoCo 3.5.0, each in its own process.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::path::{Path, PathBuf};

use sim_urdf::{UrdfError, load_urdf_model_from_file};

/// A directory of the system's temporary one, removed when dropped.
struct ScratchDir(PathBuf);

impl ScratchDir {
    fn new(name: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("sim-urdf-file-bytes-{}-{name}", std::process::id()));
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

/// A link of mass 1.
const LINK: &str = r#"<link name="a"><inertial><mass value="1"/><inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial></link>"#;

/// `text` as bytes, each `#` the byte 0xE9 (é in Latin-1, not UTF-8) and
/// each `~` 0xE8 (è).
fn latin1(text: &str) -> Vec<u8> {
    text.bytes()
        .map(|b| match b {
            b'#' => 0xE9,
            b'~' => 0xE8,
            _ => b,
        })
        .collect()
}

/// A binary STL of the tetrahedron of unit edges along the axes.
fn tetrahedron() -> Vec<u8> {
    let corner = [
        [0.0_f32, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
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

/// `path`'s words, refused.
fn refused(path: &Path) -> String {
    load_urdf_model_from_file(path).unwrap_err().to_string()
}

/// A byte that is not UTF-8 where MuJoCo 3.5.0's XML reader drops it — a
/// comment, after the root, text in the root — is read past (measured:
/// MuJoCo loads each, `uu01`, `vu01`, `vu02`): the model is the one without it.
#[test]
fn a_byte_not_utf8_where_mujocos_reader_drops_it_is_read_past() {
    let dir = ScratchDir::new("dropped");
    let clean = dir.0.join("clean.urdf");
    std::fs::write(&clean, format!(r#"<robot name="r">{LINK}</robot>"#)).unwrap();
    let want = load_urdf_model_from_file(&clean).unwrap();
    for (case, text) in [
        (
            "a comment",
            format!(r#"<robot name="r"><!-- caf# -->{LINK}</robot>"#),
        ),
        (
            "after the root",
            format!(r#"<robot name="r">{LINK}</robot><!-- caf# -->"#),
        ),
        ("text", format!(r#"<robot name="r">caf#{LINK}</robot>"#)),
    ] {
        let path = dir.0.join("robot.urdf");
        std::fs::write(&path, latin1(&text)).unwrap();
        let model = load_urdf_model_from_file(&path).unwrap_or_else(|e| panic!("{case}: {e}"));
        assert_eq!(
            (model.nbody, model.ngeom, &model.body_name),
            (want.nbody, want.ngeom, &want.body_name),
            "{case}"
        );
    }
}

/// A byte that is not UTF-8 in a tag is refused at its element (registry
/// D-XML-NOT-UTF8): where MuJoCo 3.5.0 reads it, a link's or the robot's
/// name, a `<mujoco>` section's value (`uu02`, `uu03`, `vu03`: MuJoCo loads
/// each), and where it refuses it in its own words, a mesh's file name and a
/// joint's type (`vu04`, `vu05`).
#[test]
fn a_byte_not_utf8_in_a_tag_is_refused_at_its_element() {
    let dir = ScratchDir::new("kept");
    let mut wrong = Vec::new();
    let joint = r#"<link name="c"><inertial><mass value="1"/><inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial></link><joint name="j" type="revol#"><parent link="a"/><child link="c"/></joint>"#;
    for (case, text, words) in [
        (
            "a link's name",
            format!(r#"<robot name="r">{}</robot>"#, LINK.replacen(r#""a""#, r#""a#""#, 1)),
            "a tag holds byte 0xE9, which is not UTF-8 (line 1: robot 'r' > link 'a?')",
        ),
        ("the robot's name", format!(r#"<robot name="r#">{LINK}</robot>"#), "a tag holds byte 0xE9, which is not UTF-8 (line 1: robot 'r?')"),
        (
            "a section's value",
            format!(r#"<robot name="r">{LINK}<mujoco><compiler meshdir="d#"/></mujoco></robot>"#),
            "a tag holds byte 0xE9, which is not UTF-8 (line 1: robot 'r' > mujoco > compiler)",
        ),
        (
            "a mesh's file name",
            format!(
                r#"<robot name="r">{}</robot>"#,
                LINK.replacen(
                    "</inertial>",
                    r#"</inertial><collision><geometry><mesh filename="t#t.stl"/></geometry></collision>"#,
                    1
                )
            ),
            "a tag holds byte 0xE9, which is not UTF-8 (line 1: robot 'r' > link 'a' > collision > geometry > mesh)",
        ),
        ("a joint's type", format!(r#"<robot name="r">{LINK}{joint}</robot>"#), "a tag holds byte 0xE9, which is not UTF-8 (line 1: robot 'r' > joint 'j')"),
    ] {
        let path = dir.0.join("robot.urdf");
        std::fs::write(&path, latin1(&text)).unwrap();
        match load_urdf_model_from_file(&path) {
            Err(e @ UrdfError::NotUtf8(_)) if e.to_string() == words => {}
            other => wrong.push(format!("{case}: {other:?}")),
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The file opened by its path reduced as text and its meshes found from
/// that path's directory (measured: MuJoCo loads `m/nowhere/../g.urdf`, its
/// mesh beside it, `r06`, where this crate could not open the file).
#[test]
fn a_urdf_file_is_opened_by_its_path_as_text() {
    let dir = ScratchDir::new("reduced");
    std::fs::create_dir_all(dir.0.join("m")).unwrap();
    std::fs::write(dir.0.join("m/tet.stl"), tetrahedron()).unwrap();
    let urdf = LINK.replacen(
        "</inertial>",
        r#"</inertial><collision><geometry><mesh filename="tet.stl"/></geometry></collision>"#,
        1,
    );
    std::fs::write(
        dir.0.join("m/g.urdf"),
        format!(r#"<robot name="g">{urdf}</robot>"#),
    )
    .unwrap();
    let model = load_urdf_model_from_file(dir.0.join("m/nowhere/../g.urdf")).unwrap();
    assert_eq!((model.nmesh, model.ngeom), (1, 1));
}

/// On Unix, `lnk/../f.urdf` is `f.urdf` beside `lnk` whatever `lnk` links to
/// (measured: MuJoCo loads `beside_lnk`, `r03`, where this crate followed the
/// link), and a file is read to its size: a link to `/dev/zero` and a
/// directory read as empty (measured: MuJoCo `ParseXML: empty file '…'`,
/// `r01`, `r05`, where this crate read the device until killed).
#[cfg(unix)]
#[test]
fn a_urdf_file_is_opened_by_its_path_as_text_and_read_to_its_size() {
    let dir = ScratchDir::new("unix");
    std::fs::create_dir_all(dir.0.join("other/sub")).unwrap();
    for (file, name) in [("f.urdf", "beside_lnk"), ("other/f.urdf", "in_other")] {
        std::fs::write(
            dir.0.join(file),
            format!(r#"<robot name="{name}">{LINK}</robot>"#),
        )
        .unwrap();
    }
    std::os::unix::fs::symlink(dir.0.join("other/sub"), dir.0.join("lnk")).unwrap();
    let model = load_urdf_model_from_file(dir.0.join("lnk/../f.urdf")).unwrap();
    assert_eq!(model.name, "beside_lnk");
    std::os::unix::fs::symlink("/dev/zero", dir.0.join("zero.urdf")).unwrap();
    std::fs::create_dir_all(dir.0.join("dir.urdf")).unwrap();
    for name in ["zero.urdf", "dir.urdf"] {
        let path = dir.0.join(name);
        assert_eq!(
            refused(&path),
            format!("ParseXML: empty file '{}'", path.display()),
            "{name}"
        );
    }
}

/// A path naming nothing is refused in MuJoCo 3.5.0's words, the path as
/// given (measured: `ParseXML: Error opening file 'nope.urdf'`, `w01`; and,
/// on Unix, for a file named as a directory, `w06`).
#[test]
fn a_urdf_path_naming_nothing_is_refused_in_mujocos_words() {
    let dir = ScratchDir::new("nothing");
    std::fs::write(
        dir.0.join("g.urdf"),
        format!(r#"<robot name="g">{LINK}</robot>"#),
    )
    .unwrap();
    let names: &[&str] = if cfg!(unix) {
        &["nope.urdf", "g.urdf/"]
    } else {
        &["nope.urdf"]
    };
    for name in names {
        let path = format!("{}/{name}", dir.0.display());
        let error = load_urdf_model_from_file(&path).unwrap_err();
        assert!(matches!(error, UrdfError::Document(_)), "{name}: {error}");
        assert_eq!(
            error.to_string(),
            format!("ParseXML: Error opening file '{path}'"),
            "{name}"
        );
    }
}

#[test]
fn an_end_tags_name_is_compared_with_its_elements_by_their_bytes() {
    // MuJoCo 3.5.0 refuses both, in these words, the byte where U+FFFD is
    // (RL-12c5 C5's twins).
    let dir = ScratchDir::new("end-tags");
    let path = dir.0.join("robot.urdf");
    for text in [
        format!(r#"<robot name="r">{LINK}<x#></x~></robot>"#),
        format!(r#"<robot name="r">{LINK}</robot><x#></x~>"#),
    ] {
        std::fs::write(&path, latin1(&text)).unwrap();
        assert_eq!(
            refused(&path),
            "XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) \
             Line number=1: XMLElement name=x\u{fffd}",
            "{text}"
        );
    }
}

#[test]
fn a_byte_beginning_an_elements_name_is_refused_at_that_element() {
    // MuJoCo 3.5.0 loads it, its URDF reader not reading the element
    // (registry D-XML-NOT-UTF8; RL-12c5 C5's twin).
    let dir = ScratchDir::new("name-start");
    let path = dir.0.join("robot.urdf");
    std::fs::write(
        &path,
        latin1(&format!("<robot name=\"r\">\n{LINK}\n<#a/>\n</robot>")),
    )
    .unwrap();
    assert_eq!(
        refused(&path),
        "a tag holds byte 0xE9, which is not UTF-8 (line 3: robot 'r' > _a)"
    );
}
