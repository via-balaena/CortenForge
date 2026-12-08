//! The files MuJoCo 3.5.0's reader opens, opened and read as it opens and
//! reads them. An `<include>` read as its `IncludeXML` reads it
//! (`xml.cc:101-240`; ledger L426, L490, L315, L302): its name in any case,
//! no children, its `file` taken from the model's directory else the
//! including file's, each file once by its path's text, read to its size,
//! refused in MuJoCo's words at the `<include>` (line 0 where an included
//! file writes it); and an included element's asset file taken from that
//! file's directory where MuJoCo's reader does not find it first
//! (`ResolveFilePath`, `xml_util.cc:79-107`). Each document of [`CASES`] was
//! measured on MuJoCo 3.5.0 with these files (Rigid-loading PR RL-12a4c's
//! start set, 2026-12-04): it loads where MuJoCo loads it, and is refused in
//! the words written here where MuJoCo refuses it: for an include's own fault
//! MuJoCo's message less "XML Error: " after this crate's "include error: ",
//! its line breaks spaces, a missing `file` in this crate's words for a
//! required attribute. Each is opened by its absolute path (a self-include's
//! line, 0, is the absolute path's: opened as its bare name from its own
//! directory, both MuJoCo and this crate refuse it at line 1). A mesh's and a height
//! field's file read to its size, as MuJoCo's file provider reads it
//! (`FileToMemory`, `user_util.cc:1118-1175`; ledger L504).

#![allow(clippy::unwrap_used, clippy::panic, clippy::too_many_lines)]

#[path = "reader_trees/mod.rs"]
mod reader_trees;

use reader_trees::{Entry, Tree, write_tree};
use sim_mjcf::load_model_from_file;
use std::path::Path;

/// A binary STL tetrahedron.
fn stl() -> Vec<u8> {
    let v = [
        [0.0_f32, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let faces = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
    let mut out = vec![0_u8; 80];
    out.extend(4_u32.to_le_bytes());
    for face in faces {
        out.extend([0_u8; 12]);
        for i in face {
            for c in v[i] {
                out.extend(c.to_le_bytes());
            }
        }
        out.extend([0_u8; 2]);
    }
    out
}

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

/// A `size` × `size` grey PNG of 8 bits, its pixels 0, its data in one stored
/// deflate block.
fn png(size: u32) -> Vec<u8> {
    fn chunk(out: &mut Vec<u8>, kind: [u8; 4], data: &[u8]) {
        out.extend(u32::try_from(data.len()).unwrap().to_be_bytes());
        let start = out.len();
        out.extend(kind);
        out.extend(data);
        let crc = crc32(&out[start..]);
        out.extend(crc.to_be_bytes());
    }
    let raw = vec![0_u8; usize::try_from(size * (size + 1)).unwrap()];
    let (mut a, mut b) = (1_u32, 0_u32);
    for &byte in &raw {
        a = (a + u32::from(byte)) % 65_521;
        b = (b + a) % 65_521;
    }
    let len = u16::try_from(raw.len()).unwrap();
    let mut zlib = vec![0x78, 0x01, 1];
    zlib.extend(len.to_le_bytes());
    zlib.extend((!len).to_le_bytes());
    zlib.extend(&raw);
    zlib.extend(((b << 16) | a).to_be_bytes());
    let mut header = Vec::new();
    header.extend(size.to_be_bytes());
    header.extend(size.to_be_bytes());
    header.extend([8, 0, 0, 0, 0]);
    let mut out = vec![137, 80, 78, 71, 13, 10, 26, 10];
    chunk(&mut out, *b"IHDR", &header);
    chunk(&mut out, *b"IDAT", &zlib);
    chunk(&mut out, *b"IEND", &[]);
    out
}

/// A 2 × 2 height field in MuJoCo's own format: its rows and columns as
/// `int`s in the machine's byte order, then its heights.
fn hfield() -> Vec<u8> {
    let mut out = Vec::new();
    out.extend(2_i32.to_ne_bytes());
    out.extend(2_i32.to_ne_bytes());
    for h in [0.1_f32, 0.2, 0.3, 0.4] {
        out.extend(h.to_ne_bytes());
    }
    out
}

const G: &str = r#"<geom size=".1"/>"#;
const WB: &str = r#"<worldbody><geom size=".1"/></worldbody>"#;

/// The files [`CASES`] include, under the models' directory `dir`.
fn tree(dir: &Path) {
    let mesh_part = |name: &str, file: &str| {
        format!(
            r#"<mujoco><asset><mesh name="{name}" file="{file}"/></asset><worldbody><geom type="mesh" mesh="{name}"/></worldbody></mujoco>"#
        )
    };
    let files: Vec<(&str, Vec<u8>)> = vec![
        ("inc/geom_part.xml", format!("<mujoco>{G}</mujoco>").into()),
        ("inc/world_part.xml", format!("<mujoco>{WB}</mujoco>").into()),
        ("inc/asset_part.xml", r#"<mujoco><asset><material name="mi"/></asset></mujoco>"#.into()),
        ("inc/asset_part2.xml", r#"<mujoco><asset><material name="mj"/></asset></mujoco>"#.into()),
        ("inc/empty_bytes.xml", Vec::new()),
        ("inc/selfclosing_root.xml", "<mujoco/>".into()),
        ("inc/text_root.xml", "<mujoco>text only<!-- c --></mujoco>".into()),
        ("inc/comment_only.xml", "<!-- nothing here -->".into()),
        ("inc/decl_only.xml", r#"<?xml version="1.0"?>"#.into()),
        ("inc/foo_root.xml", format!("<foo>{WB}</foo>").into()),
        ("inc/bad_xml.xml", "<mujoco><worldbody></mujoco>".into()),
        ("nest/outer.xml", r#"<mujoco><include file="inner.xml"/></mujoco>"#.into()),
        ("nest/inner.xml", format!("<mujoco>{WB}</mujoco>").into()),
        ("nest/outer_absent.xml", r#"<mujoco><include file="nope.xml"/></mujoco>"#.into()),
        ("nest/outer_empty.xml", r#"<mujoco><include file="empty.xml"/></mujoco>"#.into()),
        ("nest/empty.xml", Vec::new()),
        ("nest/outer_child.xml", format!(r#"<mujoco><include file="inner.xml">{G}</include></mujoco>"#).into()),
        ("nest/outer_noroot.xml", r#"<mujoco><include file="noroot.xml"/></mujoco>"#.into()),
        ("nest/noroot.xml", "<!-- c -->".into()),
        ("nest/outer_emptyroot.xml", r#"<mujoco><include file="emptyroot.xml"/></mujoco>"#.into()),
        ("nest/emptyroot.xml", "<mujoco/>".into()),
        ("nest/outer_badxml.xml", r#"<mujoco><include file="bad.xml"/></mujoco>"#.into()),
        ("nest/bad.xml", "<mujoco><worldbody></mujoco>".into()),
        ("nest/outer_twice.xml", r#"<mujoco><include file="inner.xml"/><include file="inner.xml"/></mujoco>"#.into()),
        ("nest/outer_main_name.xml", r#"<mujoco><include file="../inc/world_part.xml"/></mujoco>"#.into()),
        ("nest/outer_upper.xml", r#"<mujoco><worldbody><INCLUDE file="nope.xml"/></worldbody></mujoco>"#.into()),
        ("nest/outer_zero.xml", r#"<mujoco><include file="zero.xml"/></mujoco>"#.into()),
        ("dup.xml", format!("<mujoco>{WB}</mujoco>").into()),
        ("nest/dup.xml", r#"<mujoco><worldbody><geom type="bogus" size=".1"/></worldbody></mujoco>"#.into()),
        ("nest/outer_dup.xml", r#"<mujoco><include file="dup.xml"/></mujoco>"#.into()),
        ("sub/inc.xml", format!("<mujoco>{WB}</mujoco>").into()),
        ("parts/arm_inc.stl", stl()),
        ("parts/arm.xml", mesh_part("arm", "arm_inc.stl").into()),
        ("same_inc.stl", stl()),
        ("parts/same.xml", mesh_part("s", "same_inc.stl").into()),
        ("both.stl", stl()),
        ("parts/both.stl", Vec::new()),
        ("parts/both.xml", mesh_part("b", "both.stl").into()),
        ("parts/tex.png", png(2)),
        ("parts/tex.xml", r#"<mujoco><asset><texture name="t" type="2d" file="tex.png"/><material name="m" texture="t"/></asset><worldbody><geom size=".1" material="m"/></worldbody></mujoco>"#.into()),
        ("parts/hf.bin", hfield()),
        ("parts/hf.xml", r#"<mujoco><asset><hfield name="h" file="hf.bin" size="1 1 1 1"/></asset><worldbody><geom type="hfield" hfield="h"/></worldbody></mujoco>"#.into()),
        ("parts/hf.png", png(3)),
        ("parts/hfpng.xml", r#"<mujoco><asset><hfield name="h" file="hf.png" size="1 1 1 1"/></asset><worldbody><geom type="hfield" hfield="h"/></worldbody></mujoco>"#.into()),
        ("parts/flex.xml", r#"<mujoco><worldbody><flexcomp name="f" type="mesh" file="arm_inc.stl" dim="2"/></worldbody></mujoco>"#.into()),
        ("parts/cube.xml", r#"<mujoco><asset><texture name="c" type="cube" fileright="tex.png" fileleft="tex.png" fileup="tex.png" filedown="tex.png" filefront="tex.png" fileback="tex.png"/><material name="m" texture="c"/></asset><worldbody><geom size=".1" material="m"/></worldbody></mujoco>"#.into()),
        ("parts/meshdir.xml", r#"<mujoco><compiler meshdir="meshes"/><asset><mesh name="arm" file="arm_inc.stl"/></asset><worldbody><geom type="mesh" mesh="arm"/></worldbody></mujoco>"#.into()),
        ("parts/deeper/arm2.xml", mesh_part("arm2", "../arm_inc.stl").into()),
        ("parts/nested_outer.xml", r#"<mujoco><include file="deep2/inner.xml"/></mujoco>"#.into()),
        ("parts/deep2/inner.xml", mesh_part("d", "d.stl").into()),
        ("parts/deep2/d.stl", stl()),
    ];
    for (name, bytes) in files {
        let path = dir.join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, bytes).unwrap();
    }
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink("/dev/zero", dir.join("inc/zero.xml")).unwrap();
        std::os::unix::fs::symlink("/dev/zero", dir.join("nest/zero.xml")).unwrap();
        std::fs::create_dir_all(dir.join("inc/a_dir.xml")).unwrap();
    }
}

/// A document of RL-12a4c's start set: its name (its file is `name.xml`),
/// its text, and this crate's words for MuJoCo's refusal (`None` where both
/// load), `{D}` the models' directory; `unix` where it needs a link or a
/// directory read as a file, or names the directory (a Windows path's
/// separators read otherwise).
struct Case {
    name: &'static str,
    xml: &'static str,
    words: Option<&'static str>,
    unix: bool,
}

/// RL-12a4c's start documents each loaded or refused as MuJoCo 3.5.0 loads or
/// refuses it: the include's own faults in MuJoCo's words, at its line or at
/// line 0.
const CASES: &[Case] = &[
    Case {
        name: "a_cube_beside_include",
        xml: r#"<mujoco><include file="parts/cube.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_dotdot_in_deeper",
        xml: r#"<mujoco><include file="parts/deeper/arm2.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_flexcomp_beside_include",
        xml: r#"<mujoco><include file="parts/flex.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_hfield_beside_include",
        xml: r#"<mujoco><include file="parts/hf.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_hfield_png_beside_include",
        xml: r#"<mujoco><include file="parts/hfpng.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_mesh_beside_include",
        xml: r#"<mujoco><include file="parts/arm.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_mesh_beside_model",
        xml: r#"<mujoco><include file="parts/same.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_mesh_both_places",
        xml: r#"<mujoco><include file="parts/both.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_meshdir_in_include",
        xml: r#"<mujoco><include file="parts/meshdir.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_meshdir_in_main",
        xml: r#"<mujoco><compiler meshdir="meshes"/><include file="parts/arm.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_nested_beside_inner",
        xml: r#"<mujoco><include file="parts/nested_outer.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "a_texture_beside_include",
        xml: r#"<mujoco><include file="parts/tex.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_absent",
        xml: r#"<mujoco><include file="inc/nope.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file 'inc/nope.xml' (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_absent_line4",
        xml: r#"<mujoco>
<worldbody/>

<include file="inc/nope.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file 'inc/nope.xml' (line 4: include)"),
        unix: false,
    },
    Case {
        name: "i_absolute",
        xml: r#"<mujoco><include file="{D}/sub/inc.xml"/></mujoco>"#,
        words: None,
        unix: true,
    },
    Case {
        name: "i_after_body_fault",
        xml: r#"<mujoco><worldbody><geom type="bogus" size=".1"/></worldbody><include file="inc/nope.xml"/></mujoco>"#,
        words: Some(r"include error: Error opening file 'inc/nope.xml' (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_backslash",
        xml: r#"<mujoco><include file="sub\inc.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_bad_xml",
        xml: r#"<mujoco><include file="inc/bad_xml.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: 'XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=worldbody' (line 1: include)",
        ),
        unix: false,
    },
    Case {
        name: "i_child",
        xml: r#"<mujoco><include file="inc/asset_part.xml"><geom size=".1"/></include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_child_absent_file",
        xml: r#"<mujoco><include file="inc/nope.xml"><geom size=".1"/></include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_child_cdata",
        xml: r#"<mujoco><include file="inc/asset_part.xml"><![CDATA[x]]></include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_child_comment",
        xml: r#"<mujoco><include file="inc/asset_part.xml"><!-- c --></include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_child_empty_pair",
        xml: r#"<mujoco><include file="inc/asset_part.xml"></include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_child_line3",
        xml: r#"<mujoco>
<worldbody/>
<include file="inc/asset_part.xml"><geom size=".1"/></include>
<worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 3: include)"),
        unix: false,
    },
    Case {
        name: "i_child_no_file",
        xml: r#"<mujoco><include><geom size=".1"/></include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_child_pi_free_ref",
        xml: r#"<mujoco><include file="inc/asset_part.xml">&amp;</include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_child_text",
        xml: r#"<mujoco><include file="inc/asset_part.xml">text</include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_child_ws",
        xml: r#"<mujoco><include file="inc/asset_part.xml">
  </include><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_comment_only",
        xml: r#"<mujoco><include file="inc/comment_only.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: Root element missing in file 'inc/comment_only.xml' (line 1: include)",
        ),
        unix: false,
    },
    Case {
        name: "i_decl_only",
        xml: r#"<mujoco><include file="inc/decl_only.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: Root element missing in file 'inc/decl_only.xml' (line 1: include)",
        ),
        unix: false,
    },
    Case {
        name: "i_dev_zero",
        xml: r#"<mujoco><include file="inc/zero.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file 'inc/zero.xml' (line 1: include)"),
        unix: true,
    },
    Case {
        name: "i_dir_file_attr",
        xml: r#"<mujoco><include file="inc"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file 'inc' (line 1: include)"),
        unix: true,
    },
    Case {
        name: "i_dir_named_xml",
        xml: r#"<mujoco><include file="inc/a_dir.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file 'inc/a_dir.xml' (line 1: include)"),
        unix: true,
    },
    Case {
        name: "i_dot",
        xml: r#"<mujoco><include file="./sub/./inc.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_dotdot",
        xml: r#"<mujoco><include file="sub/nowhere/../inc.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_double_slash",
        xml: r#"<mujoco><include file="sub//inc.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_empty_bytes",
        xml: r#"<mujoco><include file="inc/empty_bytes.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file 'inc/empty_bytes.xml' (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_empty_file_attr",
        // The model's directory opened as a file: on Windows not measured.
        xml: r#"<mujoco><include file=""/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file '' (line 1: include)"),
        unix: true,
    },
    Case {
        name: "i_foo_root",
        xml: r#"<mujoco><include file="inc/foo_root.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_in_asset_absent",
        xml: r#"<mujoco><asset><include file="inc/nope.xml"/></asset><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file 'inc/nope.xml' (line 1: asset > include)"),
        unix: false,
    },
    Case {
        name: "i_in_default",
        xml: r#"<mujoco><default><include file="inc/nope.xml"/></default></mujoco>"#,
        words: Some(
            r"include error: Error opening file 'inc/nope.xml' (line 1: default > include)",
        ),
        unix: false,
    },
    Case {
        name: "i_lower_after_schema_fault",
        xml: r#"<mujoco><bogus/><include file="inc/nope.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file 'inc/nope.xml' (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_lower_present",
        xml: r#"<mujoco><include file="inc/world_part.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_mixed_frame_absent",
        xml: r#"<mujoco><worldbody><frame><Include file="inc/nope.xml"/></frame></worldbody></mujoco>"#,
        words: Some(
            r"include error: Error opening file 'inc/nope.xml' (line 1: worldbody > frame > Include)",
        ),
        unix: false,
    },
    Case {
        name: "i_no_file",
        xml: r#"<mujoco><include/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"required attribute missing: 'file' on <include> (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_self",
        xml: r#"<mujoco><include file="i_self.xml"/></mujoco>"#,
        words: Some(r"include error: File 'i_self.xml' already included (line 0: include)"),
        unix: false,
    },
    Case {
        name: "i_selfclosing_root",
        xml: r#"<mujoco><include file="inc/selfclosing_root.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: Empty include file 'inc/selfclosing_root.xml' (line 1: include)",
        ),
        unix: false,
    },
    Case {
        name: "i_text_root",
        xml: r#"<mujoco><include file="inc/text_root.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty include file 'inc/text_root.xml' (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_twice",
        xml: r#"<mujoco><include file="inc/asset_part.xml"/><include file="inc/asset_part.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: File 'inc/asset_part.xml' already included (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_twice_backslash",
        xml: r#"<mujoco><include file="inc/asset_part.xml"/><include file="inc\asset_part.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: File 'inc/asset_part.xml' already included (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_twice_dot",
        xml: r#"<mujoco><include file="inc/asset_part.xml"/><include file="./inc/asset_part.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: File 'inc/asset_part.xml' already included (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_twice_dotdot",
        xml: r#"<mujoco><include file="inc/asset_part.xml"/><include file="sub/../inc/asset_part.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: File 'inc/asset_part.xml' already included (line 1: include)"),
        unix: false,
    },
    Case {
        name: "i_two_files",
        xml: r#"<mujoco><include file="inc/asset_part.xml"/><include file="inc/asset_part2.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "i_upper_after_schema_fault",
        xml: r#"<mujoco><bogus/><INCLUDE file="inc/nope.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file 'inc/nope.xml' (line 1: INCLUDE)"),
        unix: false,
    },
    Case {
        name: "i_upper_badxml",
        xml: r#"<mujoco><INCLUDE file="inc/bad_xml.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: 'XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=worldbody' (line 1: INCLUDE)",
        ),
        unix: false,
    },
    Case {
        name: "i_upper_body_empty",
        xml: r#"<mujoco><worldbody><body><INCLUDE file="inc/empty_bytes.xml"/></body></worldbody></mujoco>"#,
        words: Some(
            r"include error: Empty file 'inc/empty_bytes.xml' (line 1: worldbody > body > INCLUDE)",
        ),
        unix: false,
    },
    Case {
        name: "i_upper_child",
        xml: r#"<mujoco><INCLUDE file="inc/asset_part.xml"><geom size=".1"/></INCLUDE><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 1: INCLUDE)"),
        unix: false,
    },
    Case {
        name: "i_upper_noroot",
        xml: r#"<mujoco><INCLUDE file="inc/comment_only.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: Root element missing in file 'inc/comment_only.xml' (line 1: INCLUDE)",
        ),
        unix: false,
    },
    Case {
        name: "i_upper_root_absent",
        xml: r#"<mujoco><INCLUDE file="inc/nope.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file 'inc/nope.xml' (line 1: INCLUDE)"),
        unix: false,
    },
    Case {
        name: "n_absent",
        xml: r#"<mujoco><include file="nest/outer_absent.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file '{D}/nest/nope.xml' (line 0: include)"),
        unix: true,
    },
    Case {
        name: "n_absent_line3",
        xml: r#"<mujoco>

<include file="nest/outer_absent.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Error opening file '{D}/nest/nope.xml' (line 0: include)"),
        unix: true,
    },
    Case {
        name: "n_badxml",
        xml: r#"<mujoco><include file="nest/outer_badxml.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: 'XML parse error 14: Error=XML_ERROR_MISMATCHED_ELEMENT ErrorID=14 (0xe) Line number=1: XMLElement name=worldbody' (line 0: include)",
        ),
        unix: false,
    },
    Case {
        name: "n_child",
        xml: r#"<mujoco><include file="nest/outer_child.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Include element cannot have children (line 0: include)"),
        unix: false,
    },
    Case {
        name: "n_dup_model_first",
        xml: r#"<mujoco><include file="nest/outer_dup.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "n_empty",
        xml: r#"<mujoco><include file="nest/outer_empty.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file '{D}/nest/empty.xml' (line 0: include)"),
        unix: true,
    },
    Case {
        name: "n_emptyroot",
        xml: r#"<mujoco><include file="nest/outer_emptyroot.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: Empty include file '{D}/nest/emptyroot.xml' (line 0: include)",
        ),
        unix: true,
    },
    Case {
        name: "n_found_beside_outer",
        xml: r#"<mujoco><include file="nest/outer.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "n_main_name_twice",
        xml: r#"<mujoco><include file="inc/world_part.xml"/><include file="nest/outer_main_name.xml"/></mujoco>"#,
        words: None,
        unix: false,
    },
    Case {
        name: "n_noroot",
        xml: r#"<mujoco><include file="nest/outer_noroot.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(
            r"include error: Root element missing in file '{D}/nest/noroot.xml' (line 0: include)",
        ),
        unix: true,
    },
    Case {
        name: "n_twice",
        xml: r#"<mujoco><include file="nest/outer_twice.xml"/></mujoco>"#,
        words: Some(r"include error: File '{D}/nest/inner.xml' already included (line 0: include)"),
        unix: true,
    },
    Case {
        name: "n_upper_absent",
        xml: r#"<mujoco><include file="nest/outer_upper.xml"/></mujoco>"#,
        words: Some(r"include error: Error opening file '{D}/nest/nope.xml' (line 0: INCLUDE)"),
        unix: true,
    },
    Case {
        name: "n_zero",
        xml: r#"<mujoco><include file="nest/outer_zero.xml"/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file '{D}/nest/zero.xml' (line 0: include)"),
        unix: true,
    },
];

/// Each of [`CASES`], written beside the others in one directory (a document
/// may include itself by its name), loads or is refused in its words.
#[test]
fn each_document_loads_or_is_refused_as_mujoco_does() {
    let dir = tempfile::tempdir().unwrap();
    tree(dir.path());
    let d = dir.path().to_str().unwrap();
    let mut checked = 0;
    for case in CASES {
        if case.unix && !cfg!(unix) {
            continue;
        }
        let path = dir.path().join(format!("{}.xml", case.name));
        std::fs::write(&path, case.xml.replace("{D}", d)).unwrap();
        let got = load_model_from_file(&path).err().map(|e| e.to_string());
        let want = case.words.map(|w| w.replace("{D}", d));
        assert_eq!(got, want, "{}", case.name);
        checked += 1;
    }
    assert!(checked >= CASES.iter().filter(|c| !c.unix).count());
}

/// Two files that include each other, reached through an include whose
/// directory is not the model's, the model opened by its absolute path:
/// MuJoCo's set of included files, by path text, never meets the cycle, and
/// MuJoCo recurses until it crashes (measured: SIGSEGV); this crate expands
/// as MuJoCo does and refuses an include nested deeper than 1000 (registry
/// D-INCLUDE-CYCLE).
#[test]
fn a_cycle_of_includes_is_refused_past_its_depth() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    std::fs::create_dir_all(d.join("sub")).unwrap();
    for (name, xml) in [
        (
            "sub/top.xml",
            r#"<mujoco><include file="hb.xml"/></mujoco>"#,
        ),
        ("hb.xml", r#"<mujoco><include file="hc.xml"/></mujoco>"#),
        ("hc.xml", r#"<mujoco><include file="hb.xml"/></mujoco>"#),
    ] {
        std::fs::write(d.join(name), xml).unwrap();
    }
    let path = d.join("model.xml");
    std::fs::write(&path, r#"<mujoco><include file="sub/top.xml"/></mujoco>"#).unwrap();
    let err = load_model_from_file(&path).unwrap_err().to_string();
    assert_eq!(err, "nested deeper than 1000 (line 0: include)");
}

/// A mesh's, a mesh flexcomp's and a height field's file read to its size, as
/// MuJoCo 3.5.0's file provider reads it (`FileToMemory`,
/// `user_util.cc:1118-1175`): a device whose size reads 0 and a file past
/// `i32::MAX` bytes are empty, each refused as its format refuses an empty
/// file, where this crate read them to their end (measured: killed past
/// 2,500 MB). MuJoCo names the file it opened; this crate a mesh's and a
/// flexcomp's file as written, a height field's as opened; a PLY, which MuJoCo
/// 3.5.0 does not read ("unsupported mesh type", registry D-MESH-FORMAT), is
/// refused before mesh-io reads it.
#[cfg(unix)]
#[test]
fn a_mesh_or_height_field_file_is_read_to_its_size() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    for ext in ["stl", "obj", "msh", "ply", "bin", "png"] {
        std::os::unix::fs::symlink("/dev/zero", d.join(format!("zero.{ext}"))).unwrap();
    }
    // A sparse file of 3 GiB: its size past `i32::MAX`, no block written.
    for name in ["big.stl", "big.bin"] {
        std::fs::File::create(d.join(name))
            .unwrap()
            .set_len(3 << 30)
            .unwrap();
    }
    let mesh = |file: &str| {
        format!(
            r#"<mujoco><asset><mesh name="z" file="{file}"/></asset><worldbody><geom type="mesh" mesh="z"/></worldbody></mujoco>"#
        )
    };
    let hfield = |file: &str| {
        format!(
            r#"<mujoco><asset><hfield name="h" file="{file}" size="1 1 1 1"/></asset><worldbody><geom type="hfield" hfield="h"/></worldbody></mujoco>"#
        )
    };
    let p = d.to_str().unwrap();
    for (xml, words) in [
        (mesh("zero.stl"), "mesh 'z': STL file 'zero.stl' is empty".to_owned()),
        (mesh("zero.msh"), "mesh 'z': MSH file 'zero.msh' is empty".to_owned()),
        (mesh("zero.obj"), "mesh 'z': at least 4 vertices required".to_owned()),
        (mesh("zero.ply"), "mesh 'z': PLY file 'zero.ply' is empty".to_owned()),
        (mesh("big.stl"), "mesh 'z': STL file 'big.stl' is empty".to_owned()),
        (hfield("zero.bin"), format!("could not read hfield file '{p}/zero.bin' (hfield 'h')")),
        (hfield("zero.png"), format!("empty PNG file '{p}/zero.png' (hfield 'h')")),
        (hfield("big.bin"), format!("could not read hfield file '{p}/big.bin' (hfield 'h')")),
        (
            r#"<mujoco><worldbody><flexcomp name="f" type="mesh" file="zero.stl" dim="2"/></worldbody></mujoco>"#.to_owned(),
            "invalid file on <flexcomp>: STL file 'zero.stl' is empty (flex 'f')".to_owned(),
        ),
    ] {
        let path = d.join("model.xml");
        std::fs::write(&path, &xml).unwrap();
        let got = load_model_from_file(&path).unwrap_err().to_string();
        assert_eq!(got, words, "{xml}");
    }
}

/// A file a `meshdir` holds not, written beside the model and beside the
/// included file that names it: MuJoCo's reader looks in the mesh directory
/// first, misses, and takes the included file's copy, so the model loads
/// (measured on MuJoCo 3.5.0, the `meshdir` set in the included file or in the
/// model's); the model's own copy, under a `meshdir` that misses it, is not
/// found (measured: "Error opening file 'meshes/x.stl'").
#[test]
fn a_mesh_its_meshdir_misses_is_taken_from_the_included_files_directory() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    std::fs::create_dir_all(d.join("parts")).unwrap();
    std::fs::write(d.join("x.stl"), stl()).unwrap();
    std::fs::write(d.join("parts/x.stl"), stl()).unwrap();
    let mesh = r#"<asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody>"#;
    std::fs::write(
        d.join("parts/md.xml"),
        format!(r#"<mujoco><compiler meshdir="meshes"/>{mesh}</mujoco>"#),
    )
    .unwrap();
    std::fs::write(d.join("parts/md2.xml"), format!("<mujoco>{mesh}</mujoco>")).unwrap();
    for (xml, loads) in [
        (
            r#"<mujoco><include file="parts/md.xml"/></mujoco>"#.to_owned(),
            true,
        ),
        (
            r#"<mujoco><compiler meshdir="meshes"/><include file="parts/md2.xml"/></mujoco>"#
                .to_owned(),
            true,
        ),
        (
            format!(r#"<mujoco><compiler meshdir="meshes"/>{mesh}</mujoco>"#),
            false,
        ),
    ] {
        let path = d.join("model.xml");
        std::fs::write(&path, &xml).unwrap();
        assert_eq!(load_model_from_file(&path).is_ok(), loads, "{xml}");
    }
}

/// An include in another case whose file reads is expanded, then refused for
/// its name where MuJoCo refuses it, at the same element (measured: MuJoCo's
/// schema, "Schema violation: unrecognized element", in the root; its reader,
/// "unrecognized model element 'Include'", in a frame; this crate's words).
#[test]
fn an_include_in_another_case_whose_file_reads_is_refused_for_its_name() {
    let dir = tempfile::tempdir().unwrap();
    tree(dir.path());
    for (xml, words) in [
        (
            r#"<mujoco><INCLUDE file="inc/world_part.xml"/></mujoco>"#,
            "unrecognized element <INCLUDE> in <mujoco> (line 1: INCLUDE)",
        ),
        (
            r#"<mujoco><worldbody><frame><Include file="inc/geom_part.xml"/></frame></worldbody></mujoco>"#,
            "unrecognized element <Include> in <frame> (line 1: worldbody > frame > Include)",
        ),
    ] {
        let path = dir.path().join("model.xml");
        std::fs::write(&path, xml).unwrap();
        assert_eq!(
            load_model_from_file(&path).unwrap_err().to_string(),
            words,
            "{xml}"
        );
    }
}

/// `files` written under a fresh directory, then the model `model.xml` there
/// loaded by its absolute path: `None` where it loads, else its words, the
/// directory written `{D}`.
fn outcome_in(files: &[(&str, &[u8])]) -> (Option<String>, Option<sim_core::Model>) {
    let dir = tempfile::tempdir().unwrap();
    for (name, bytes) in files {
        let path = dir.path().join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, bytes).unwrap();
    }
    match load_model_from_file(dir.path().join("model.xml")) {
        Ok(model) => (None, Some(model)),
        Err(e) => (
            Some(e.to_string().replace(dir.path().to_str().unwrap(), "{D}")),
            None,
        ),
    }
}

/// An `<include>` written over several lines keeps its line ends after the
/// content spliced in its place on one line, so an element the model's file
/// writes after it is located at its own line, as MuJoCo locates it
/// (measured: line 5 for a tag or an element pair over two lines, line 4 for
/// a one-line include of a file of five; review RW-4).
#[test]
fn an_include_of_several_lines_keeps_the_lines_after_it() {
    let world = br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#;
    let five = b"<mujoco>\n<worldbody>\n<geom size=\".1\"/>\n</worldbody>\n</mujoco>";
    let bad = r#"<worldbody><geom type="bogus" size=".1"/></worldbody>"#;
    for (model, inc, line) in [
        (
            format!("<mujoco>\n<include\n file=\"inc.xml\"/>\n<worldbody/>\n{bad}\n</mujoco>"),
            &world[..],
            5,
        ),
        (
            format!(
                "<mujoco>\n<include file=\"inc.xml\">\n</include>\n<worldbody/>\n{bad}\n</mujoco>"
            ),
            &world[..],
            5,
        ),
        (
            format!("<mujoco>\n<include file=\"inc.xml\"/>\n<worldbody/>\n{bad}\n</mujoco>"),
            &five[..],
            4,
        ),
    ] {
        let (words, _) = outcome_in(&[("model.xml", model.as_bytes()), ("inc.xml", inc)]);
        assert_eq!(
            words.as_deref(),
            Some(format!(r#"invalid keyword "bogus" in attribute 'type' on <geom> (line {line}: worldbody > geom)"#).as_str()),
            "{model}"
        );
    }
}

/// A line end inside an included element's attribute keeps the line end
/// tinyxml2 keeps there (a CR LF one line feed): a body named over two lines
/// is that body, referred to from the model's file (measured: MuJoCo 3.5.0
/// loads each; review RB-1).
#[test]
fn a_line_end_in_an_included_name_is_kept() {
    for end in ["\n", "\r\n"] {
        let model = format!(
            "<mujoco>{end}<include file=\"inc.xml\"/>{end}<sensor><framepos objtype=\"body\" objname=\"a{end}b\"/></sensor>{end}</mujoco>{end}"
        );
        let inc = format!(
            "<mujoco><worldbody><body name=\"a{end}b\"><joint/><geom size=\".1\"/></body></worldbody></mujoco>{end}"
        );
        let (words, model) =
            outcome_in(&[("model.xml", model.as_bytes()), ("inc.xml", inc.as_bytes())]);
        assert_eq!(words, None, "{end:?}");
        assert_eq!(
            model.unwrap().body_name[1].as_deref(),
            Some("a\nb"),
            "{end:?}"
        );
    }
}

/// An include's `file` read as tinyxml2 reads it: a tab or a line end in it
/// kept, a CR LF one line feed (measured: MuJoCo 3.5.0 opens each file so
/// named and loads; review RA-6). Unix only: Windows names no file so.
#[cfg(unix)]
#[test]
fn an_includes_file_is_read_as_tinyxml2_reads_it() {
    let world: &[u8] = br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#;
    for (written, name) in [
        ("a\tb.xml", "a\tb.xml"),
        ("a\nb.xml", "a\nb.xml"),
        ("a\r\nb.xml", "a\nb.xml"),
    ] {
        let model = format!(r#"<mujoco><include file="{written}"/></mujoco>"#);
        let (words, _) = outcome_in(&[("model.xml", model.as_bytes()), (name, world)]);
        assert_eq!(words, None, "{written:?}");
    }
}

/// The model's file opened as MuJoCo 3.5.0's loader opens it (`ParseXML`):
/// its path reduced as text, so `lnk/../x.xml` is `x.xml` whatever `lnk`
/// links to (measured: MuJoCo loads `./x.xml`, two geoms, where this crate
/// read `real/x.xml`, one); read to its size, so a link to `/dev/zero` and a
/// directory read as empty, `ParseXML: empty file` (measured on MuJoCo, where
/// this crate read the device to its end; review RW-6, RB-3).
#[cfg(unix)]
#[test]
fn the_model_file_is_opened_by_its_path_as_text_and_read_to_its_size() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    std::fs::create_dir_all(d.join("real/deep")).unwrap();
    std::fs::write(
        d.join("real/x.xml"),
        r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#,
    )
    .unwrap();
    std::fs::write(
        d.join("x.xml"),
        r#"<mujoco><worldbody><geom size=".1"/><geom size=".2"/></worldbody></mujoco>"#,
    )
    .unwrap();
    std::os::unix::fs::symlink("real/deep", d.join("lnk")).unwrap();
    let model = load_model_from_file(d.join("lnk/../x.xml")).unwrap();
    assert_eq!(model.ngeom, 2);
    std::os::unix::fs::symlink("/dev/zero", d.join("zero.xml")).unwrap();
    std::fs::create_dir_all(d.join("dir.xml")).unwrap();
    for name in ["zero.xml", "dir.xml"] {
        let path = d.join(name);
        let err = load_model_from_file(&path).unwrap_err().to_string();
        assert_eq!(
            err,
            format!("ParseXML: empty file '{}'", path.display()),
            "{name}"
        );
    }
}

/// The model's file opened by its path reduced as text, so a directory the
/// path names but that is not there is passed over (measured: MuJoCo 3.5.0
/// loads `m/nowhere/../f.xml`, RL-12c5's start row r08). A guard: this crate
/// read it so before RL-12c5 too.
#[test]
fn a_model_path_through_a_directory_not_there_is_reduced_as_text() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir_all(dir.path().join("m")).unwrap();
    std::fs::write(
        dir.path().join("m/f.xml"),
        r#"<mujoco model="in_m"><worldbody><body name="b" pos="0 0 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
    )
    .unwrap();
    let model = load_model_from_file(dir.path().join("m/nowhere/../f.xml")).unwrap();
    assert_eq!(model.name, "in_m");
}

/// Review round 1 RA's trees, each opened by its absolute path, each measured
/// on MuJoCo 3.5.0 (RA's documents, rerun): an include in another case whose
/// file includes one beside it, or none; a file this process may not read
/// (found, then read as empty, as MuJoCo's provider finds it by `stat`); a
/// tab or a line end in an include's `file`; the model's own name in the set;
/// the set by text where a cycle is met one level down, or not at all
/// (MuJoCo loads, through a chain of links); each look of an included asset (`texturedir`,
/// `assetdir`, a skin in `<asset>` and in `<deformable>`, a flexcomp in a
/// `<frame>` and under a `meshdir` that misses, a cube, a height field); a
/// directory named with a quote, an ampersand, UTF-8. Where both refuse, the
/// words are this crate's: MuJoCo's for an include's fault, its own for a
/// flexcomp's missing file, a mesh named as written, a texture's element, an
/// include in another case refused by its name.
const TREES: &[Tree] = &[
    Tree {
        name: r"I01_upper_nested_beside",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><INCLUDE file="sub/x.xml"/></mujoco>"#)),
            (r"sub/x.xml", Entry::Text(r#"<mujoco><include file="y.xml"/></mujoco>"#)),
            (r"sub/y.xml", Entry::Text(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#)),
        ],
        words: Some(r"unrecognized element <INCLUDE> in <mujoco> (line 1: INCLUDE)"),
        unix: false,
    },
    Tree {
        name: r"I02_upper_nested_absent",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><INCLUDE file="sub/x.xml"/></mujoco>"#)),
            (r"sub/x.xml", Entry::Text(r#"<mujoco><include file="y.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: Error opening file '{CASE}/sub/y.xml' (line 0: include)"),
        unix: true,
    },
    Tree {
        name: r"I03_perm_denied",
        entries: &[
            (r"inc.xml", Entry::Locked(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#.as_bytes())),
            (r"m.xml", Entry::Text(r#"<mujoco><include file="inc.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: Empty file 'inc.xml' (line 1: include)"),
        unix: true,
    },
    Tree {
        name: r"I04_perm_denied_nested",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="sub/x.xml"/></mujoco>"#)),
            (r"sub/x.xml", Entry::Text(r#"<mujoco><include file="y.xml"/></mujoco>"#)),
            (r"sub/y.xml", Entry::Locked(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#.as_bytes())),
        ],
        words: Some(r"include error: Empty file '{CASE}/sub/y.xml' (line 0: include)"),
        unix: true,
    },
    Tree {
        name: r"I12_literal_tab_in_file",
        entries: &[
            (r"a	b.xml", Entry::Text(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#)),
            (r"m.xml", Entry::Text(r#"<mujoco><include file="a	b.xml"/></mujoco>"#)),
        ],
        words: None,
        unix: true,
    },
    Tree {
        name: r"I14_literal_newline_in_file",
        entries: &[
            (r"a
b.xml", Entry::Text(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#)),
            (r"m.xml", Entry::Text(r#"<mujoco><include file="a
b.xml"/></mujoco>"#)),
        ],
        words: None,
        unix: true,
    },
    Tree {
        name: r"I20_model_self_abs",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="{CASE}/m.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: File '{CASE}/m.xml' already included (line 1: include)"),
        unix: true,
    },
    Tree {
        name: r"I29_cycle_other_file_named",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="sub/X.xml"/></mujoco>"#)),
            (r"sub/A.xml", Entry::Text(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#)),
            (r"sub/X.xml", Entry::Text(r#"<mujoco><include file="A.xml"/><include file="X.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: File '{CASE}/sub/A.xml' already included (line 0: include)"),
        unix: true,
    },
    Tree {
        name: r"I31_guard_vs_mujoco_load",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="sub/X.xml"/></mujoco>"#)),
            (r"sub/L", Entry::Link(r"../sub2")),
            (r"sub/X.xml", Entry::Text(r#"<mujoco><include file="L/X.xml"/></mujoco>"#)),
            (r"sub2/L", Entry::Link(r"../sub3")),
            (r"sub2/X.xml", Entry::Link(r"../sub/X.xml")),
            (r"sub3/X.xml", Entry::Text(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#)),
        ],
        words: None,
        unix: true,
    },
    Tree {
        name: r"I45_cycle_three_in_sub_rel",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="sub/x.xml"/></mujoco>"#)),
            (r"sub/x.xml", Entry::Text(r#"<mujoco><include file="y.xml"/></mujoco>"#)),
            (r"sub/y.xml", Entry::Text(r#"<mujoco><include file="z.xml"/></mujoco>"#)),
            (r"sub/z.xml", Entry::Text(r#"<mujoco><include file="y.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: File '{CASE}/sub/y.xml' already included (line 0: include)"),
        unix: true,
    },
    Tree {
        name: r"A03_texture_ignores_meshdir",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><compiler meshdir="m"/><include file="parts/t.xml"/></mujoco>"#)),
            (r"parts/t.png", Entry::Bytes(b"\x89PNG\x0d\x0a\x1a\x0a\x00\x00\x00\x0dIHDR\x00\x00\x00\x02\x00\x00\x00\x02\x08\x00\x00\x00\x00W\xddR\xf8\x00\x00\x00\x0eIDATx\x9cc\x10P`0p\x00\x00\x01v\x00\xa1\xec0\x8a\xf4\x00\x00\x00\x00IEND\xaeB`\x82")),
            (r"parts/t.xml", Entry::Text(r#"<mujoco><asset><texture name="t" type="2d" file="t.png"/><material name="mt" texture="t"/></asset><worldbody><geom size=".1" material="mt"/></worldbody></mujoco>"#)),
            (r"m/t.png", Entry::Bytes(b"\x89PNG\x0d\x0a\x1a\x0a\x00\x00\x00\x0dIHDR\x00\x00\x00\x02\x00\x00\x00\x02\x08\x00\x00\x00\x00W\xddR\xf8\x00\x00\x00\x0eIDATx\x9cc\x10P`0p\x00\x00\x01v\x00\xa1\xec0\x8a\xf4\x00\x00\x00\x00IEND\xaeB`\x82")),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A04_assetdir_first_look_hit",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><compiler assetdir="ad"/><include file="parts/a.xml"/></mujoco>"#)),
            (r"ad/x.stl", Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
            (r"parts/a.xml", Entry::Text(r#"<mujoco><asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#)),
            (r"parts/x.stl", Entry::Text(r"")),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A06_skin_beside_include",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><worldbody><body name="b"><geom size=".1"/></body></worldbody><include file="parts/s.xml"/></mujoco>"#)),
            (r"parts/s.skn", Entry::Bytes(b"\x03\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\x02\x00\x00\x00b\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x03\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\x02\x00\x00\x00\x00\x00\x80?\x00\x00\x80?\x00\x00\x80?")),
            (r"parts/s.xml", Entry::Text(r#"<mujoco><deformable><skin name="s" file="s.skn"/></deformable></mujoco>"#)),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A06b_skin_in_asset_beside_include",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><worldbody><body name="b"><geom size=".1"/></body></worldbody><include file="parts/s.xml"/></mujoco>"#)),
            (r"parts/s.skn", Entry::Bytes(b"\x03\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\x02\x00\x00\x00b\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x03\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\x02\x00\x00\x00\x00\x00\x80?\x00\x00\x80?\x00\x00\x80?")),
            (r"parts/s.xml", Entry::Text(r#"<mujoco><asset><skin name="s" file="s.skn"/></asset></mujoco>"#)),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A07_flexcomp_in_frame",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="parts/f.xml"/></mujoco>"#)),
            (r"parts/f.xml", Entry::Text(r#"<mujoco><worldbody><frame><flexcomp name="f" type="mesh" file="x.stl" dim="2"/></frame></worldbody></mujoco>"#)),
            (r"parts/x.stl", Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A08_flexcomp_model_first_meshdir_misses",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><compiler meshdir="m"/><include file="parts/f.xml"/></mujoco>"#)),
            (r"x.stl", Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
            (r"parts/f.xml", Entry::Text(r#"<mujoco><worldbody><body name="fb"><flexcomp name="f" type="mesh" file="x.stl" dim="2"/></body></worldbody></mujoco>"#)),
            (r"parts/x.stl", Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
        ],
        words: Some(r"invalid file on <flexcomp>: asset file not found: 'x.stl' (resolved to '{CASE}/m/x.stl') (flex 'f')"),
        unix: true,
    },
    Tree {
        name: r"A09_dir_quot",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="q&quot;u/part.xml"/></mujoco>"#)),
            (r#"q"u/part.xml"#, Entry::Text(r#"<mujoco><asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#)),
            (r#"q"u/x.stl"#, Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
        ],
        words: None,
        unix: true,
    },
    Tree {
        name: r"A09_dir_amp",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="p&amp;q/part.xml"/></mujoco>"#)),
            (r"p&q/part.xml", Entry::Text(r#"<mujoco><asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#)),
            (r"p&q/x.stl", Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A09_dir_utf8",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="été/part.xml"/></mujoco>"#)),
            (r"été/part.xml", Entry::Text(r#"<mujoco><asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#)),
            (r"été/x.stl", Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A15_first_look_perm_denied",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="parts/a.xml"/></mujoco>"#)),
            (r"x.stl", Entry::Locked(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
            (r"parts/a.xml", Entry::Text(r#"<mujoco><asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#)),
            (r"parts/x.stl", Entry::Bytes(b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x80?\x00\x00")),
        ],
        words: Some(r"mesh 'x': STL file 'x.stl' is empty"),
        unix: true,
    },
    Tree {
        name: r"A19_cube_with_file_and_texturedir",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><compiler texturedir="td"/><include file="parts/c.xml"/></mujoco>"#)),
            (r"td/r.png", Entry::Text(r"")),
            (r"parts/c.xml", Entry::Text(r#"<mujoco><asset><texture name="c" type="cube" fileright="r.png" fileleft="r.png" fileup="r.png" filedown="r.png" filefront="r.png" fileback="r.png"/><material name="m" texture="c"/></asset><worldbody><geom size=".1" material="m"/></worldbody></mujoco>"#)),
            (r"parts/r.png", Entry::Bytes(b"\x89PNG\x0d\x0a\x1a\x0a\x00\x00\x00\x0dIHDR\x00\x00\x00\x02\x00\x00\x00\x02\x08\x00\x00\x00\x00W\xddR\xf8\x00\x00\x00\x0eIDATx\x9cc\x10P`0p\x00\x00\x01v\x00\xa1\xec0\x8a\xf4\x00\x00\x00\x00IEND\xaeB`\x82")),
        ],
        words: Some(r"empty PNG file '{CASE}/td/r.png' (texture 'c')"),
        unix: true,
    },
    Tree {
        name: r"A20_hfield_assetdir_hit",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><compiler assetdir="ad" meshdir="md"/><include file="parts/h.xml"/></mujoco>"#)),
            (r"ad/h.bin", Entry::Bytes(b"\x02\x00\x00\x00\x02\x00\x00\x00\xcd\xcc\xcc=\xcd\xccL>\x9a\x99\x99>\xcd\xcc\xcc>")),
            (r"md/h.bin", Entry::Bytes(b"\x02\x00\x00\x00\x02\x00\x00\x00\xcd\xcc\xcc=\xcd\xccL>\x9a\x99\x99>\xcd\xcc\xcc>")),
            (r"parts/h.bin", Entry::Text(r"")),
            (r"parts/h.xml", Entry::Text(r#"<mujoco><asset><hfield name="h" file="h.bin" size="1 1 1 1"/></asset><worldbody><geom type="hfield" hfield="h"/></worldbody></mujoco>"#)),
        ],
        words: None,
        unix: false,
    },
    Tree {
        name: r"A28_texture_in_asset_include_in_asset_texturedir_hit",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><compiler texturedir="td"/><asset><include file="parts/t.xml"/><material name="mt" texture="t"/></asset><worldbody><geom size=".1" material="mt"/></worldbody></mujoco>"#)),
            (r"td/t.png", Entry::Bytes(b"\x89PNG\x0d\x0a\x1a\x0a\x00\x00\x00\x0dIHDR\x00\x00\x00\x02\x00\x00\x00\x02\x08\x00\x00\x00\x00W\xddR\xf8\x00\x00\x00\x0eIDATx\x9cc\x10P`0p\x00\x00\x01v\x00\xa1\xec0\x8a\xf4\x00\x00\x00\x00IEND\xaeB`\x82")),
            (r"parts/t.png", Entry::Text(r"")),
            (r"parts/t.xml", Entry::Text(r#"<mujoco><texture name="t" type="2d" file="t.png"/></mujoco>"#)),
        ],
        words: None,
        unix: false,
    },
];

/// Each of [`TREES`] loads or is refused in its words.
#[test]
fn each_tree_loads_or_is_refused_as_mujoco_does() {
    let mut measured = 0;
    for tree in TREES {
        if tree.unix && !cfg!(unix) {
            continue;
        }
        let dir = tempfile::tempdir().unwrap();
        if !write_tree(dir.path(), tree) {
            continue;
        }
        let case = dir.path().to_str().unwrap();
        let got = load_model_from_file(dir.path().join("m.xml"))
            .err()
            .map(|e| e.to_string());
        assert_eq!(
            got,
            tree.words.map(|w| w.replace("{CASE}", case)),
            "{}",
            tree.name
        );
        measured += 1;
    }
    assert!(measured >= TREES.iter().filter(|t| !t.unix).count());
}

/// An included file's end tag holding an attribute over two lines, which the
/// reader's text blanks and the file's own text keeps, then an include whose
/// content is a line end alone: the include has no child, and the model loads
/// (measured on MuJoCo 3.5.0) — the two texts, of different lengths once the
/// attribute's line end is kept, are not read side by side.
#[test]
fn an_end_tags_attribute_over_two_lines_leaves_the_next_include_read() {
    let (words, model) = outcome_in(&[
        ("model.xml", br#"<mujoco><include file="inc.xml"/></mujoco>"#),
        (
            "inc.xml",
            b"<mujoco><worldbody><body name=\"b\"><geom size=\".1\"/></body x=\"1\n2\"><include file=\"inner.xml\">\n</include></worldbody></mujoco>",
        ),
        ("inner.xml", br#"<mujoco><geom size=".2"/></mujoco>"#),
    ]);
    assert_eq!(words, None);
    assert_eq!(model.unwrap().ngeom, 2);
}

/// `files` written under a fresh directory, then `model` there loaded by its
/// absolute path: the model, or its words.
fn load_tree(files: &[(&str, &[u8])], model: &str) -> Result<sim_core::Model, String> {
    let dir = tempfile::tempdir().unwrap();
    for (name, bytes) in files {
        let path = dir.path().join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, bytes).unwrap();
    }
    load_model_from_file(dir.path().join(model)).map_err(|e| e.to_string())
}

/// A nested include whose child is a comment or text is refused, at line 0,
/// whatever an included file wrote before it: an end tag's attribute over two
/// lines, an `<!…>` node, a comment or CDATA holding a quote (each measured on
/// MuJoCo 3.5.0; review FW-2 = FA-2: C2 lost the child after the first two).
#[test]
fn a_nested_includes_child_is_seen_after_any_node() {
    let inner: &[u8] = br#"<mujoco><geom size=".2"/></mujoco>"#;
    for before in [
        "<body name=\"b\"><geom size=\".1\"/></body x=\"1\n2\">",
        "<!X \"a\nb\">",
        "<!-- it's -->\n",
        "<![CDATA[ it's ]]>\n",
    ] {
        for child in ["<!-- c -->", "t"] {
            let inc = format!(
                r#"<mujoco><worldbody>{before}<include file="inner.xml">{child}</include></worldbody></mujoco>"#
            );
            let got = load_tree(
                &[
                    ("m.xml", br#"<mujoco><include file="inc.xml"/></mujoco>"#),
                    ("inc.xml", inc.as_bytes()),
                    ("inner.xml", inner),
                ],
                "m.xml",
            )
            .err();
            assert_eq!(
                got.as_deref(),
                Some("include error: Include element cannot have children (line 0: include)"),
                "{before:?} {child:?}"
            );
        }
    }
}

/// An `&` that starts no entity is kept, as tinyxml2 keeps it: in an
/// include's `file`, a `<compiler>`'s `meshdir` read with the includes, an
/// included mesh's `file` found beside the model or beside the included file
/// (each measured: MuJoCo 3.5.0 loads; review FW-4 = FA-3: C1 and C2 refused
/// each, main loaded the second and third).
#[test]
fn an_ampersand_starting_no_entity_is_kept_in_a_file() {
    let world: &[u8] = br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#;
    let mesh: &[u8] = br#"<mujoco><asset><mesh name="x" file="a&b.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#;
    let plain: &[u8] = br#"<mujoco><asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#;
    let tet = stl();
    for (files, name) in [
        (
            vec![
                (
                    "m.xml",
                    &br#"<mujoco><include file="a&b.xml"/></mujoco>"#[..],
                ),
                ("a&b.xml", world),
            ],
            "file",
        ),
        (
            vec![
                (
                    "m.xml",
                    &br#"<mujoco><compiler meshdir="m&d"/><include file="inc.xml"/></mujoco>"#[..],
                ),
                ("inc.xml", plain),
                ("m&d/x.stl", &tet[..]),
            ],
            "meshdir",
        ),
        (
            vec![
                (
                    "m.xml",
                    &br#"<mujoco><include file="parts/inc.xml"/></mujoco>"#[..],
                ),
                ("parts/inc.xml", mesh),
                ("a&b.stl", &tet[..]),
            ],
            "mesh beside the model",
        ),
        (
            vec![
                (
                    "m.xml",
                    &br#"<mujoco><include file="parts/inc.xml"/></mujoco>"#[..],
                ),
                ("parts/inc.xml", mesh),
                ("parts/a&b.stl", &tet[..]),
            ],
            "mesh beside the included file",
        ),
    ] {
        assert!(load_tree(&files, "m.xml").is_ok(), "{name}");
    }
}

/// A `>` inside a quoted value does not end an included tag: a body named
/// `a>` and `b` over two lines is that body, referred to from the model's
/// file (measured: MuJoCo 3.5.0 loads; review FA-4 M15).
#[test]
fn a_greater_than_in_an_included_value_ends_no_tag() {
    let model = load_tree(
        &[
            (
                "m.xml",
                b"<mujoco>\n<include file=\"inc.xml\"/>\n<sensor><framepos objtype=\"body\" objname=\"a>\nb\"/></sensor>\n</mujoco>",
            ),
            (
                "inc.xml",
                b"<mujoco><worldbody><body name=\"a>\nb\"><joint/><geom size=\".1\"/></body></worldbody></mujoco>",
            ),
        ],
        "m.xml",
    )
    .unwrap();
    assert_eq!(model.body_name[1].as_deref(), Some("a>\nb"));
}

/// Lines a model's own element keeps after includes: a CR LF model with an
/// include over two lines (MuJoCo 3.5.0: line 5, each CR LF one line end),
/// and an include whose file writes a tag over two lines (line 3: an included
/// tag's line ends are not the model's; review FA-4 M05, M20).
#[test]
fn the_models_own_lines_are_kept_after_includes() {
    let world: &[u8] = br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#;
    let bad = r#"<worldbody><geom type="bogus" size=".1"/></worldbody>"#;
    let crlf = format!(
        "<mujoco>\r\n<include\r\n file=\"inc.xml\"/>\r\n<worldbody/>\r\n{bad}\r\n</mujoco>"
    );
    let split_tag = format!("<mujoco>\n<include file=\"inc.xml\"/>\n{bad}\n</mujoco>");
    let two_line_geom: &[u8] = b"<mujoco><worldbody><geom\nsize=\".1\"/></worldbody></mujoco>";
    for (model, inc, line) in [
        (crlf.as_bytes(), world, 5),
        (split_tag.as_bytes(), two_line_geom, 3),
    ] {
        let got = load_tree(&[("m.xml", model), ("inc.xml", inc)], "m.xml").err();
        assert_eq!(
            got.as_deref(),
            Some(format!(r#"invalid keyword "bogus" in attribute 'type' on <geom> (line {line}: worldbody > geom)"#).as_str())
        );
    }
}

/// The depth bound at its edge: a chain of 1000 nested includes loads, one of
/// 1001 is refused (MuJoCo 3.5.0 loads both: registry D-INCLUDE-CYCLE), and
/// 1001 includes side by side, never nested, load (review FW-5, FA-4 M06,
/// M07).
#[test]
fn the_include_depth_bound_holds_at_its_edge() {
    let world = br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#.to_vec();
    let chain = |n: usize| {
        let mut files = vec![(
            "m.xml".to_owned(),
            br#"<mujoco><include file="c/0.xml"/></mujoco>"#.to_vec(),
        )];
        for k in 0..n - 1 {
            files.push((
                format!("c/{k}.xml"),
                format!(r#"<mujoco><include file="{}.xml"/></mujoco>"#, k + 1).into_bytes(),
            ));
        }
        files.push((format!("c/{}.xml", n - 1), world.clone()));
        files
    };
    let load = |files: &[(String, Vec<u8>)]| {
        let refs: Vec<(&str, &[u8])> = files
            .iter()
            .map(|(n, b)| (n.as_str(), b.as_slice()))
            .collect();
        load_tree(&refs, "m.xml")
    };
    assert!(load(&chain(1000)).is_ok());
    assert_eq!(
        load(&chain(1001)).err().as_deref(),
        Some("nested deeper than 1000 (line 0: include)")
    );
    let includes: Vec<String> = (0..1001)
        .map(|k| format!(r#"<include file="s/{k}.xml"/>"#))
        .collect();
    let mut siblings = vec![(
        "m.xml".to_owned(),
        format!("<mujoco>{}</mujoco>", includes.concat()).into_bytes(),
    )];
    siblings.extend((0..1001).map(|k| (format!("s/{k}.xml"), world.clone())));
    assert_eq!(load(&siblings).unwrap().ngeom, 1001);
}

/// What tinyxml2 keeps in an attribute and a file name may hold, unix only
/// (Windows names no file so): a lone CR in an include's `file` read as a
/// line feed; a tab in a `<compiler>`'s `meshdir`; a line feed in an included
/// mesh's `file` (each measured: MuJoCo 3.5.0 loads; review FA-4 M22, M24,
/// M25).
#[cfg(unix)]
#[test]
fn what_tinyxml2_keeps_in_a_file_name_is_kept() {
    let world: &[u8] = br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#;
    let tet = stl();
    let plain: &[u8] = br#"<mujoco><asset><mesh name="x" file="x.stl"/></asset><worldbody><geom type="mesh" mesh="x"/></worldbody></mujoco>"#;
    let lf: &[u8] = b"<mujoco><asset><mesh name=\"x\" file=\"x\n.stl\"/></asset><worldbody><geom type=\"mesh\" mesh=\"x\"/></worldbody></mujoco>";
    for (files, name) in [
        (
            vec![
                (
                    "m.xml",
                    &b"<mujoco><include file=\"a\rb.xml\"/></mujoco>"[..],
                ),
                ("a\nb.xml", world),
            ],
            "CR",
        ),
        (
            vec![
                (
                    "m.xml",
                    &b"<mujoco><compiler meshdir=\"m\td\"/><include file=\"inc.xml\"/></mujoco>"[..],
                ),
                ("inc.xml", plain),
                ("m\td/x.stl", &tet[..]),
            ],
            "tab",
        ),
        (
            vec![
                (
                    "m.xml",
                    &br#"<mujoco><include file="parts/inc.xml"/></mujoco>"#[..],
                ),
                ("parts/inc.xml", lf),
                ("parts/x\n.stl", &tet[..]),
            ],
            "line feed",
        ),
    ] {
        assert!(load_tree(&files, "m.xml").is_ok(), "{name}");
    }
}

/// A model opened by a path written with `\`: MuJoCo 3.5.0 reads `\` as a
/// separator, so `a\x.xml` is `a/x.xml` and its assets are `a/`'s (measured:
/// three geoms and a mesh); this crate opens the file and resolves its assets
/// from the same directory (review FA-5). Unix only: on Windows `\` is the
/// separator already.
#[cfg(unix)]
#[test]
fn a_model_path_with_a_backslash_is_read_as_mujoco_reads_it() {
    let tet = stl();
    let model = load_tree(
        &[
            ("a\\x.xml", br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#),
            (
                "a/x.xml",
                br#"<mujoco><asset><mesh name="m" file="m.stl"/></asset><worldbody><geom size=".1"/><geom size=".2"/><geom type="mesh" mesh="m"/></worldbody></mujoco>"#,
            ),
            ("a/m.stl", &tet),
        ],
        "a\\x.xml",
    )
    .unwrap();
    assert_eq!((model.ngeom, model.nmesh), (3, 1));
}

/// A PLY, which MuJoCo 3.5.0 does not read (registry D-MESH-FORMAT), handed
/// to mesh-io only where it is a file of 1 to `i32::MAX` bytes: a directory, a
/// file of no bytes and a sparse file past `i32::MAX` are each "PLY file '…'
/// is empty", none read (review FA-4 M40, M41, M42). Unix only: the sparse
/// file.
#[cfg(unix)]
#[test]
fn a_ply_is_read_only_where_its_size_is_a_files() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    std::fs::create_dir_all(d.join("dir.ply")).unwrap();
    std::fs::write(d.join("empty.ply"), b"").unwrap();
    std::fs::File::create(d.join("big.ply"))
        .unwrap()
        .set_len(3 << 30)
        .unwrap();
    for name in ["dir.ply", "empty.ply", "big.ply"] {
        let path = d.join("m.xml");
        std::fs::write(
            &path,
            format!(r#"<mujoco><asset><mesh name="z" file="{name}"/></asset><worldbody><geom type="mesh" mesh="z"/></worldbody></mujoco>"#),
        )
        .unwrap();
        let err = load_model_from_file(&path).unwrap_err().to_string();
        assert_eq!(err, format!("mesh 'z': PLY file '{name}' is empty"));
    }
}

/// A line end inside an included start tag's value, before a nested include:
/// the include's content is read at its own place in the file's text, the
/// two texts edited alike — a line end alone is no child (MuJoCo 3.5.0
/// loads), a comment is (MuJoCo refuses, line 0; each measured).
#[test]
fn a_line_end_in_an_included_value_leaves_the_next_include_read() {
    let inner: &[u8] = br#"<mujoco><geom size=".2"/></mujoco>"#;
    for (child, loads) in [("\n", true), ("<!-- c -->", false)] {
        let inc = format!(
            "<mujoco><worldbody><body name=\"a\nb\"><geom size=\".1\"/></body><include file=\"inner.xml\">{child}</include></worldbody></mujoco>"
        );
        let got = load_tree(
            &[
                ("m.xml", br#"<mujoco><include file="inc.xml"/></mujoco>"#),
                ("inc.xml", inc.as_bytes()),
                ("inner.xml", inner),
            ],
            "m.xml",
        );
        assert_eq!(got.is_ok(), loads, "{child:?}: {:?}", got.err());
    }
}

/// A line feed then a carriage return inside an included value is one line
/// end, as tinyxml2 folds it (`StrPair::GetStr`): a body so named is the body
/// the model's file names with one line feed (measured: MuJoCo 3.5.0 loads;
/// review HC-1, where this crate made it two and refused it, as main did not).
#[test]
fn a_line_feed_then_a_return_in_an_included_value_is_one_line_end() {
    let model = load_tree(
        &[
            (
                "m.xml",
                b"<mujoco>\n<include file=\"inc.xml\"/>\n<sensor><framepos objtype=\"body\" objname=\"a\nb\"/></sensor>\n</mujoco>",
            ),
            (
                "inc.xml",
                b"<mujoco><worldbody><body name=\"a\n\rb\"><joint/><geom size=\".1\"/></body></worldbody></mujoco>",
            ),
        ],
        "m.xml",
    )
    .unwrap();
    assert_eq!(model.body_name[1].as_deref(), Some("a\nb"));
}

/// The same in an included mesh's `file` and an included include's `file`,
/// each naming a file with one line feed (measured: MuJoCo 3.5.0 loads).
/// Unix only: Windows names no file so.
#[cfg(unix)]
#[test]
fn a_line_feed_then_a_return_in_an_included_file_name_is_one_line_end() {
    let tet = stl();
    let world: &[u8] = br#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#;
    let mesh: &[u8] = b"<mujoco><asset><mesh name=\"x\" file=\"x\n\r.stl\"/></asset><worldbody><geom type=\"mesh\" mesh=\"x\"/></worldbody></mujoco>";
    for files in [
        vec![
            (
                "m.xml",
                &br#"<mujoco><include file="inc.xml"/></mujoco>"#[..],
            ),
            ("inc.xml", mesh),
            ("x\n.stl", &tet[..]),
        ],
        vec![
            (
                "m.xml",
                &br#"<mujoco><include file="inc.xml"/></mujoco>"#[..],
            ),
            (
                "inc.xml",
                &b"<mujoco><include file=\"a\n\rb.xml\"/></mujoco>"[..],
            ),
            ("a\nb.xml", world),
        ],
    ] {
        assert!(load_tree(&files, "m.xml").is_ok(), "{:?}", files[1].1);
    }
}

/// A line end the reader moved after a name that is not ASCII (`<⏎é/>`) lies
/// inside the file's character there: the file's byte is kept, the two texts
/// keep one length, and the include after it is read at its place — of a
/// space, no child (the schema refuses `é`, as MuJoCo's does); of `€x`, a
/// child (MuJoCo refuses the include first, line 0; each measured; review
/// HC-2).
#[test]
fn a_line_end_moved_after_a_name_not_ascii_leaves_the_next_include_read() {
    let inner: &[u8] = br#"<mujoco><geom size=".2"/></mujoco>"#;
    for (child, words) in [
        (
            " ",
            "unrecognized element <é> in <worldbody> (line 1: worldbody > é)",
        ),
        (
            "€x",
            "include error: Include element cannot have children (line 0: include)",
        ),
    ] {
        let inc = format!(
            r#"<mujoco><worldbody><{}é/><include file="inner.xml">{child}</include></worldbody></mujoco>"#,
            '\n'
        );
        let got = load_tree(
            &[
                ("m.xml", br#"<mujoco><include file="inc.xml"/></mujoco>"#),
                ("inc.xml", inc.as_bytes()),
                ("inner.xml", inner),
            ],
            "m.xml",
        )
        .err();
        assert_eq!(got.as_deref(), Some(words), "{child:?}");
    }
}
