//! Trees of files for `reader_files.rs` and `reader_files_relative.rs`:
//! review round 1 RA's documents of RL-12a4c, each measured on MuJoCo 3.5.0,
//! written under a fresh directory. Each binary takes the entries it needs.

#![allow(dead_code)]

use std::path::Path;

/// One file of a tree.
#[derive(Clone, Copy)]
pub enum Entry {
    /// A file of text, `{CASE}` the tree's directory.
    Text(&'static str),
    /// A file of bytes.
    Bytes(&'static [u8]),
    /// A link to the path given.
    Link(&'static str),
    /// An empty directory.
    Dir,
    /// A file this process may not read (mode 000).
    Locked(&'static [u8]),
}

/// A tree: its name, its files (the model `m.xml` among them), and this
/// crate's words for MuJoCo's refusal (`None` where both load), `{CASE}` the
/// tree's directory; `unix` where it needs a link, a locked file or a name
/// Windows does not take.
pub struct Tree {
    pub name: &'static str,
    pub entries: &'static [(&'static str, Entry)],
    pub words: Option<&'static str>,
    pub unix: bool,
}

/// `tree` written under `root`; `false` where a locked file stays readable
/// (the process reads any file: run as root), the tree then not measured.
pub fn write_tree(root: &Path, tree: &Tree) -> bool {
    let case = root.to_str().unwrap();
    let mut measured = true;
    for (rel, entry) in tree.entries {
        let path = root.join(rel);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        match *entry {
            Entry::Text(text) => std::fs::write(&path, text.replace("{CASE}", case)).unwrap(),
            Entry::Bytes(bytes) => std::fs::write(&path, bytes).unwrap(),
            Entry::Dir => std::fs::create_dir_all(&path).unwrap(),
            #[cfg(unix)]
            Entry::Link(target) => std::os::unix::fs::symlink(target, &path).unwrap(),
            #[cfg(unix)]
            Entry::Locked(bytes) => {
                use std::os::unix::fs::PermissionsExt;
                std::fs::write(&path, bytes).unwrap();
                std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o000)).unwrap();
                measured &= std::fs::read(&path).is_err();
            }
            #[cfg(not(unix))]
            Entry::Link(_) | Entry::Locked(_) => unreachable!("{}: unix only", tree.name),
        }
    }
    measured
}
