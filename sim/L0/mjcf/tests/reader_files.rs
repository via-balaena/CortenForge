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
//! the words written here, MuJoCo's message less "XML Error: " after this
//! crate's "include error: ", where MuJoCo refuses it. A mesh's and a height
//! field's file read to its size, as MuJoCo's file provider reads it
//! (`FileToMemory`, `user_util.cc:1118-1175`; ledger L504).

#![allow(clippy::unwrap_used, clippy::panic, clippy::too_many_lines)]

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
        xml: r#"<mujoco><include file=""/><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: Some(r"include error: Empty file '' (line 1: include)"),
        unix: false,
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
/// directory is not the model's: MuJoCo's set, by path text, holds each as
/// the including file's directory with its name and looks it up by its name
/// alone, so it recurses until it crashes (measured: SIGSEGV); this crate
/// refuses the file met again inside its own expansion as a repeat (registry
/// D-INCLUDE-CYCLE).
#[test]
fn a_file_included_inside_its_own_expansion_is_refused() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    std::fs::create_dir_all(d.join("sub")).unwrap();
    std::fs::write(
        d.join("sub/top.xml"),
        r#"<mujoco><include file="hb.xml"/></mujoco>"#,
    )
    .unwrap();
    std::fs::write(
        d.join("hb.xml"),
        r#"<mujoco><include file="hc.xml"/></mujoco>"#,
    )
    .unwrap();
    std::fs::write(
        d.join("hc.xml"),
        r#"<mujoco><include file="hb.xml"/></mujoco>"#,
    )
    .unwrap();
    let path = d.join("model.xml");
    std::fs::write(&path, r#"<mujoco><include file="sub/top.xml"/></mujoco>"#).unwrap();
    let err = load_model_from_file(&path).unwrap_err().to_string();
    let hb = format!("{}/hb.xml", d.to_str().unwrap().replace('\\', "/"));
    assert!(
        err.starts_with("include error: File '")
            && err.ends_with("hb.xml' already included (line 0: include)"),
        "{err}"
    );
    // The repeat is the file, not its first include: `hb.xml` opened from
    // the model's directory, its name kept as written there.
    if cfg!(unix) {
        assert_eq!(
            err,
            format!("include error: File '{hb}' already included (line 0: include)")
        );
    }
}

/// A mesh's, a mesh flexcomp's and a height field's file read to its size, as
/// MuJoCo 3.5.0's file provider reads it (`FileToMemory`,
/// `user_util.cc:1118-1175`): a device whose size reads 0 and a file past
/// `i32::MAX` bytes are empty, each refused as its format refuses an empty
/// file, where this crate read them to their end (measured: killed past
/// 2,500 MB). MuJoCo names the file it opened, this crate the file as
/// written; a PLY, which MuJoCo 3.5.0 does not read ("unsupported mesh
/// type", registry D-MESH-FORMAT), is refused before mesh-io reads it.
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
