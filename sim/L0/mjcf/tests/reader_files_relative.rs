//! Review round 1 RA's trees of RL-12a4c opened by a RELATIVE path, `m.xml`
//! from the tree's own directory, each measured so on MuJoCo 3.5.0: MuJoCo
//! takes the model's directory and every path built from it as text, so a
//! nested include's directory and a self-include's line follow the path as
//! given. One test, as it moves the process's working directory.

#![allow(clippy::unwrap_used, clippy::panic, clippy::too_many_lines)]

#[path = "reader_trees/mod.rs"]
mod reader_trees;

use reader_trees::{Entry, Tree, write_tree};
use sim_mjcf::load_model_from_file;

/// The trees, each opened as `m.xml` from its directory.
const REL_TREES: &[Tree] = &[
    Tree {
        name: r"I02_upper_nested_absent",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><INCLUDE file="sub/x.xml"/></mujoco>"#)),
            (r"sub/x.xml", Entry::Text(r#"<mujoco><include file="y.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: Error opening file 'sub/y.xml' (line 0: include)"),
        unix: false,
    },
    Tree {
        name: r"I04_perm_denied_nested",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="sub/x.xml"/></mujoco>"#)),
            (r"sub/x.xml", Entry::Text(r#"<mujoco><include file="y.xml"/></mujoco>"#)),
            (r"sub/y.xml", Entry::Locked(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#.as_bytes())),
        ],
        words: Some(r"include error: Empty file 'sub/sub/y.xml' (line 0: include)"),
        unix: true,
    },
    Tree {
        name: r"I20_model_self_abs",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="{CASE}/m.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: File '{CASE}/m.xml' already included (line 0: include)"),
        unix: false,
    },
    Tree {
        name: r"I29_cycle_other_file_named",
        entries: &[
            (r"m.xml", Entry::Text(r#"<mujoco><include file="sub/X.xml"/></mujoco>"#)),
            (r"sub/A.xml", Entry::Text(r#"<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>"#)),
            (r"sub/X.xml", Entry::Text(r#"<mujoco><include file="A.xml"/><include file="X.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: File 'sub/X.xml' already included (line 0: include)"),
        unix: false,
    },
    Tree {
        name: r"I32_author_cycle_tree",
        entries: &[
            (r"hb.xml", Entry::Text(r#"<mujoco><include file="hc.xml"/></mujoco>"#)),
            (r"hc.xml", Entry::Text(r#"<mujoco><include file="hb.xml"/></mujoco>"#)),
            (r"m.xml", Entry::Text(r#"<mujoco><include file="sub/top.xml"/></mujoco>"#)),
            (r"sub/top.xml", Entry::Text(r#"<mujoco><include file="hb.xml"/></mujoco>"#)),
        ],
        words: Some(r"include error: File 'hc.xml' already included (line 0: include)"),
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

/// Each of [`REL_TREES`], opened as `m.xml` from its directory, loads or is
/// refused in its words.
#[test]
fn each_tree_opened_by_a_relative_path_is_read_as_mujoco_reads_it() {
    let start = std::env::current_dir().unwrap();
    for tree in REL_TREES {
        if tree.unix && !cfg!(unix) {
            continue;
        }
        let dir = tempfile::tempdir().unwrap();
        if !write_tree(dir.path(), tree) {
            continue;
        }
        std::env::set_current_dir(dir.path()).unwrap();
        let got = load_model_from_file("m.xml").err().map(|e| e.to_string());
        std::env::set_current_dir(&start).unwrap();
        let case = dir.path().to_str().unwrap();
        assert_eq!(
            got,
            tree.words.map(|w| w.replace("{CASE}", case)),
            "{}",
            tree.name
        );
    }
}
