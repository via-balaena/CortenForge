//! Self-test: the crates that publish to crates.io are exactly the `cortenforge`
//! facade and everything it pulls in, at one version, each carrying its licence
//! texts, NOTICE and README.
//!
//! crates.io rejects an upload that names a dependency it does not have, and it
//! checks every dependency in the manifest, optional ones included
//! (`add_dependencies` in crates.io's `src/controllers/krate/publish.rs`, "no
//! known crate named"). So the facade cannot publish until every crate it
//! reaches through a normal or build dependency has. That closure is the
//! smallest set that can publish at all, and this check holds the workspace to
//! it exactly. [`LONG_ABOUT`] states the rules.
//!
//! ⚠ **It cannot see name OWNERSHIP.** Whether crates.io will accept each name
//! from us is a fact about the registry, not the workspace; neither this check
//! nor `cargo publish --dry-run` (which never uploads) can answer it.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};

use anyhow::{bail, Context, Result};
use serde_json::Value;

/// Shown by `cargo xtask publish-set --help`. The single statement of what this
/// asserts; CI's comment points here rather than restating it.
pub const LONG_ABOUT: &str = "\
Assert that the crates.io release set is exactly the `cortenforge` facade's
closure over normal and build dependencies (optional ones included):

  - no crate inside it is `publish = false` (crates.io needs every one);
  - every crate inside it but the facade is named `cortenforge-<name>`, so the
    set publishes under one prefix rather than taking bare names on crates.io;
  - no crate outside it is publishable (cargo makes a new crate publishable by
    default, and `cargo publish --workspace` ships every crate that is);
  - every crate inside it carries the facade's version, and every versioned
    requirement on a crate inside it, from any workspace member, is exactly
    `=X.Y.Z`. A caret lets the dry-run verify against someone else's
    same-named crate at a higher compatible version;
  - no crate inside it has a dev-dependency WITH a version on a crate outside
    it. cargo keeps such a dev-dependency in the published manifest (it strips
    only versionless ones), and crates.io rejects a manifest naming a crate it
    does not have;
  - every crate inside it has LICENSE-APACHE, LICENSE-MIT and NOTICE identical
    to the workspace root's, and a README.md. Each of the three is a symlink
    to the root's file, which cargo packages as the file itself. Every crate
    but the facade has exactly the README its name, library name, description
    and the upstream projects in `UPSTREAMS` it ports code from give (libc++,
    which is not one, gets no paragraph); the failure prints it;
  - a crate on `OWN_LICENCE`, under its upstream's licence rather than the
    workspace's, ships none of the root's files it names as not its own (for
    sim-qhull `LICENSE-MIT`), ships each of its upstream's licence files it
    names, and has a README of its own, in place of the README the rule above
    gives, that names each of them and holds, for each upstream whose `ports`
    it is on, a Markdown link to its URL and its licence's words as `UPSTREAMS`
    gives them, each anywhere in the README;
  - for each upstream project in `UPSTREAMS` (MuJoCo, OpenSim, tinyobjloader,
    Qhull, Apple's Libc qsort, TriangleMeshDistance; not LLVM's libc++, which
    sim-core also ports from: its files carry no copyright line for a NOTICE
    section to hold), every
    crate inside it whose `src` cites the project is on one of two closed
    lists: the crates holding code ported from it, each named in the first
    paragraph of the project's section of the root NOTICE and each README
    saying so, or the crates citing it only as a reference. A crate on either
    list whose `src` no longer cites it is a problem; so is a crate in the set
    that the section's first paragraph names and the first list does not, and
    a section that carries no `Copyright` line. A citation is what the
    project's `cited_by` in `UPSTREAMS` matches (for MuJoCo a source file
    named with its extension, for OpenSim a path into its source tree or its
    repository's name, for tinyobjloader its header's name, for Qhull a
    `libqhull_r` file named with its extension, for the qsort its two files'
    names, for TriangleMeshDistance its header's name), in a regular
    UTF-8 file under `src`; the tests,
    examples and benches cargo also packages are not read.
    This sees citations, not derivation: a port that cites nothing in those
    forms goes unseen. It does not check what the copyright lines say (they
    are read from the upstream's own tree, which it does not have). A crate
    on a list that leaves the set is the unit tests' to catch;
  - no crate inside it sets `include`, or a `readme` other than README.md, and
    each `exclude` entry is a plain path (letters, digits, `.`, `_`, `-` and
    `/` only) naming none of those four files. This reads the manifest, not
    cargo's own file list, so it refuses what it cannot read rather than guess.

`cargo publish --workspace --dry-run` checks the rest: that each crate packages
and builds from its own tarball. Neither can see name ownership.

Needs no build and no network: `cargo metadata --no-deps` and the files
themselves.";

/// The one crate users depend on. The release set is what it pulls in.
const FACADE: &str = "cortenforge";

/// The files every crate in the set holds as the workspace root's: the two
/// licence texts and the NOTICE that carries the disclaimer.
const ROOT_FILES: [&str; 3] = ["LICENSE-APACHE", "LICENSE-MIT", "NOTICE"];

/// The README every crate in the set ships.
const README: &str = "README.md";

/// What every crate in the set but the facade is named with.
const PREFIX: &str = "cortenforge-";

/// A crate in the set under its upstream's licence, not the workspace's choice
/// of Apache-2.0 or MIT (ledger L433 (b); Jon, 2026-11-21: a named exception,
/// its licence text as written, read with ledger L401's).
struct OwnLicence {
    /// The crate.
    name: &'static str,
    /// The root's files ([`ROOT_FILES`]) whose licence is not the crate's,
    /// which it must not ship.
    not_its_own: &'static [&'static str],
    /// Its upstream's licence files, which it ships and its README names.
    ships: &'static [&'static str],
}

/// The crates under their upstream's licence: sim-qhull, a port of Qhull
/// (`COPYING.txt`), with MuJoCo's `MakeGraph` (Apache-2.0) and Apple's Libc
/// `qsort` (BSD-3-Clause, in its header and the NOTICE).
const OWN_LICENCE: [OwnLicence; 1] = [OwnLicence {
    name: "cortenforge-sim-qhull",
    not_its_own: &["LICENSE-MIT"],
    ships: &["COPYING.txt"],
}];

/// A project the set ports code from, under that project's own licence
/// (ledger L401, L402): each crate holding its code says so in its README, and
/// the root NOTICE names the crate in the project's section.
struct Upstream {
    /// Its name, as the README paragraph gives it.
    name: &'static str,
    /// Where its source lives, which the README paragraph links.
    url: &'static str,
    /// Whom the README paragraph says CortenForge is not affiliated with.
    not_affiliated_with: &'static str,
    /// The licence its code is under, as the README paragraph names it.
    licence: &'static str,
    /// The heading line of its section in the root NOTICE.
    section: &'static str,
    /// What, in a crate's `src`, cites it: a regex.
    cited_by: &'static str,
    /// The crates in the set holding code ported from it.
    ports: &'static [&'static str],
    /// The crates in the set whose `src` cites it only as a reference.
    cites: &'static [&'static str],
}

/// The upstream projects, each with its two closed lists: every crate in the
/// set whose `src` matches `cited_by` is on `ports` or `cites`, and every crate
/// on either matches it.
const UPSTREAMS: [Upstream; 6] = [
    Upstream {
        name: "MuJoCo",
        url: "https://github.com/google-deepmind/mujoco",
        not_affiliated_with: "Google DeepMind",
        licence: "the Apache License, Version 2.0",
        section: "MUJOCO",
        // A MuJoCo source file named with its extension, as a port cites it:
        // a file of its `engine`, `user`, `xml`, `thread`, `render` or `ui`
        // sources, one of its `mj*.h` and `mujoco.h` headers, or a plugin's
        // source by its path (`plugin/elasticity/cable.cc`). The name MuJoCo
        // alone is no citation: crates that only read or write MJCF say it too.
        cited_by: r"\b(?:(?:engine|user|xml|thread|render|ui)(?:_[a-z0-9_]+)?\.(?:c|cc|h)|mj[a-z]+\.h|mujoco\.h|plugin/[a-z_]+/[a-z0-9_]+\.(?:cc|h))\b",
        ports: &[
            "cortenforge-geometry",
            "cortenforge-sim-core",
            "cortenforge-sim-mjcf",
            "cortenforge-sim-qhull",
            "cortenforge-sim-urdf",
        ],
        // mesh-io: a doc comment in `stl.rs` citing `user_mesh.cc`.
        // sim-thermostat: a test's comment giving the lines of
        // `engine_forward.c` whose behaviour the test asserts (`langevin.rs`).
        cites: &["cortenforge-mesh-io", "cortenforge-sim-thermostat"],
    },
    Upstream {
        name: "OpenSim",
        url: "https://github.com/opensim-org/opensim-core",
        not_affiliated_with: "Stanford University or the OpenSim project",
        licence: "the Apache License, Version 2.0",
        section: "OPENSIM",
        // A path into OpenSim's source tree (`OpenSim/Common`,
        // `OpenSim/Actuators`) or its repository's name. Neither the name
        // OpenSim alone (sim-core says it of the models it was checked
        // against) nor a file or class name alone is seen.
        cited_by: r"\b(?:OpenSim/[A-Z][A-Za-z]*|opensim-core)\b",
        // `forward/millard.rs`: OpenSim's `Millard2012EquilibriumMuscle`.
        ports: &["cortenforge-sim-core"],
        cites: &[],
    },
    Upstream {
        name: "tinyobjloader",
        url: "https://github.com/tinyobjloader/tinyobjloader",
        not_affiliated_with: "Syoyo Fujita, the tinyobjloader project or W. Randolph Franklin",
        licence: "the MIT license (the ear clipping's point-in-polygon test, \
                  W. Randolph Franklin's PNPOLY, under its own license as well)",
        section: "TINYOBJLOADER",
        // Its one header named, as a port cites it (`tiny_obj_loader.h:814`).
        // The name tinyobjloader alone is no citation.
        cited_by: r"\btiny_obj_loader\.h\b",
        // `builder/obj.rs`: its `LoadObj` as MuJoCo 3.5.0's `LoadOBJ` calls it.
        ports: &["cortenforge-sim-mjcf"],
        cites: &[],
    },
    Upstream {
        name: "Qhull",
        url: "http://www.qhull.org",
        not_affiliated_with: "C.B. Barber, The Geometry Center or the Qhull project",
        licence: "Qhull's licence",
        section: "QHULL",
        // A file of `libqhull_r` named with its extension (`poly2_r.c`,
        // `user_r.h`), as a port cites it. The name qhull alone is no
        // citation: sim-core and sim-mjcf say it of the hull they ask for.
        cited_by: r"\b[a-z0-9]+_r\.[ch]\b",
        ports: &["cortenforge-sim-qhull"],
        cites: &[],
    },
    Upstream {
        name: "the qsort of Apple's Libc",
        url: "https://github.com/apple-oss-distributions/Libc",
        not_affiliated_with: "the University of California or Apple",
        licence: "the 3-clause BSD licence",
        section: "QSORT",
        // Its two files named, as the port cites them (`qsort.c:265`).
        cited_by: r"\b(?:qsort|heapsort)\.c\b",
        ports: &["cortenforge-sim-qhull"],
        cites: &[],
    },
    Upstream {
        name: "TriangleMeshDistance",
        url: "https://github.com/InteractiveComputerGraphics/TriangleMeshDistance",
        not_affiliated_with: "José Antonio Fernández Fernández or the TriangleMeshDistance project",
        licence: "the MIT license",
        section: "TRIANGLEMESHDISTANCE",
        // Its one header named, as the port cites it. The name alone is no
        // citation.
        cited_by: r"\bTriangleMeshDistance\.h\b",
        // `mesh_octree/distance.rs`: its signed distance, for a mesh's octree.
        ports: &["cortenforge-sim-core"],
        cites: &[],
    },
];

/// Whether an `exclude` entry is a plain path: letters, digits, `.`, `_`, `-`
/// and `/`. Anything else (a glob, an escape, a brace, whitespace) is syntax
/// cargo may read as a pattern, so the check refuses it rather than list every
/// form.
fn is_plain_path(entry: &str) -> bool {
    entry
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-' | '/'))
}

/// One workspace package, reduced to what publishing depends on.
struct Package {
    version: String,
    /// The manifest's `description`, if it has one.
    description: Option<String>,
    /// The library target's name, which code uses, if the crate has one.
    lib: Option<String>,
    /// The crate's directory. `None` only for a test fixture.
    dir: Option<PathBuf>,
    /// `publish` unset or `true`, which `cargo metadata` both report as `null`.
    /// `publish = false` reads as `[]`.
    publishable: bool,
    /// Path dependencies on other workspace members, in manifest order.
    deps: Vec<Dep>,
}

struct Dep {
    name: String,
    /// `true` for a dev-dependency, `false` for a normal or build one.
    dev: bool,
    /// The version requirement as `cargo metadata` reports it: `=0.9.0` for
    /// `version = "=0.9.0"`, and `*` for a versionless path dependency. An
    /// explicit `version = "*"` also reads `*`; crates.io refuses that outright,
    /// and this check does not tell the two apart.
    req: String,
}

impl Dep {
    fn versioned(&self) -> bool {
        self.req != "*"
    }
}

/// Check the workspace in the current directory.
///
/// # Errors
///
/// When it finds a problem, or cannot read the workspace.
pub fn check() -> Result<()> {
    check_at(Path::new("."))
}

/// [`check`], rooted at an explicit workspace directory so the unit test can
/// point at the workspace without `set_current_dir`.
pub(crate) fn check_at(root: &Path) -> Result<()> {
    let metadata = workspace_metadata(root)?;
    let workspace_root = metadata["workspace_root"]
        .as_str()
        .map(Path::new)
        .context("`cargo metadata`: missing 'workspace_root'")?;
    let packages = packages(&metadata)?;
    let set = closure(&packages)?;
    let mut found = problems(&packages, &set);
    found.extend(prefix_problems(&set));
    let notice_path = workspace_root.join("NOTICE");
    let notice = std::fs::read_to_string(&notice_path)
        .with_context(|| format!("read {}", notice_path.display()))?;
    let symlinks = index_symlinks(workspace_root);
    for name in set.keys() {
        let pkg = &packages[name];
        let dir = pkg
            .dir
            .as_deref()
            .with_context(|| format!("`cargo metadata` gave no manifest path for `{name}`"))?;
        let packaging = packaging(workspace_root, dir, &symlinks)?;
        found.extend(packaging_problems(
            name,
            pkg.lib.as_deref(),
            pkg.description.as_deref(),
            &packaging,
        ));
        found.extend(upstream_problems(name, &packaging.citations, &notice));
    }
    found.extend(notice_problems(&notice));
    if !found.is_empty() {
        for problem in &found {
            eprintln!("  ✗ {problem}");
        }
        bail!(
            "{} problem(s) with the crates.io release set (see `cargo xtask publish-set --help`)",
            found.len()
        );
    }
    println!(
        "✓ {} crates publish, all at {}: `{FACADE}` and everything it pulls in",
        set.len(),
        packages[FACADE].version
    );
    Ok(())
}

/// The release set's crate names, for checks that walk what it builds. It is
/// the facade's closure whether or not the rules above hold.
pub(crate) fn release_set(root: &Path) -> Result<BTreeSet<String>> {
    let packages = packages(&workspace_metadata(root)?)?;
    Ok(closure(&packages)?.into_keys().collect())
}

/// [`release_set`], and the version every crate in it carries: the facade's.
pub(crate) fn release_set_and_version(root: &Path) -> Result<(BTreeSet<String>, String)> {
    let packages = packages(&workspace_metadata(root)?)?;
    let version = packages
        .get(FACADE)
        .map(|facade| facade.version.clone())
        .with_context(|| format!("the workspace has no `{FACADE}` package"))?;
    Ok((closure(&packages)?.into_keys().collect(), version))
}

/// `cargo metadata --no-deps` for the workspace at `root`.
fn workspace_metadata(root: &Path) -> Result<Value> {
    let out = std::process::Command::new("cargo")
        .args(["metadata", "--format-version", "1", "--no-deps"])
        .current_dir(root)
        .output()
        .context("run `cargo metadata`")?;
    if !out.status.success() {
        bail!(
            "`cargo metadata` failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
    }
    serde_json::from_slice(&out.stdout).context("parse `cargo metadata` JSON")
}

/// Workspace members keyed by name, with their path dependencies on each other.
fn packages(metadata: &Value) -> Result<BTreeMap<String, Package>> {
    let list = metadata["packages"]
        .as_array()
        .context("`cargo metadata`: missing 'packages' array")?;
    let members: BTreeSet<&str> = list.iter().filter_map(|p| p["name"].as_str()).collect();
    let mut out = BTreeMap::new();
    for pkg in list {
        let name = pkg["name"]
            .as_str()
            .context("`cargo metadata`: package missing 'name'")?;
        let publishable = match &pkg["publish"] {
            Value::Null => true,
            Value::Array(registries) if registries.is_empty() => false,
            // Any registry list, `["crates-io"]` included: fail closed rather
            // than guess which set it belongs to.
            other => {
                bail!("`{name}` has `publish = {other}`; this check knows only true and false")
            }
        };
        let mut deps = Vec::new();
        for dep in pkg["dependencies"].as_array().into_iter().flatten() {
            let dep_name = dep["name"].as_str().unwrap_or_default();
            // A registry dependency that happens to share a member's name is not
            // an edge inside the workspace; only a `path` makes it one. A path
            // outside the workspace (an `exclude`d or out-of-tree crate) has no
            // member entry to follow, so this check cannot vouch for it.
            if dep["path"].is_null() || !members.contains(dep_name) {
                continue;
            }
            deps.push(Dep {
                name: dep_name.to_string(),
                dev: dep["kind"].as_str() == Some("dev"),
                req: dep["req"].as_str().unwrap_or_default().to_string(),
            });
        }
        let version = pkg["version"]
            .as_str()
            .context("`cargo metadata`: package missing 'version'")?;
        out.insert(
            name.to_string(),
            Package {
                version: version.to_string(),
                description: pkg["description"].as_str().map(str::to_owned),
                lib: pkg["targets"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .find(|target| {
                        target["kind"]
                            .as_array()
                            .is_some_and(|kinds| kinds.iter().any(|kind| kind == "lib"))
                    })
                    .and_then(|target| target["name"].as_str())
                    .map(str::to_owned),
                dir: pkg["manifest_path"]
                    .as_str()
                    .and_then(|manifest| Path::new(manifest).parent())
                    .map(Path::to_path_buf),
                publishable,
                deps,
            },
        );
    }
    Ok(out)
}

/// The facade and every member it reaches through normal or build
/// dependencies, each mapped to the member that first reached it (the facade
/// maps to itself), so a report can name the path.
fn closure(packages: &BTreeMap<String, Package>) -> Result<BTreeMap<String, String>> {
    if !packages.contains_key(FACADE) {
        bail!("no workspace member named `{FACADE}`; the release set has no root");
    }
    let mut reached = BTreeMap::from([(FACADE.to_string(), FACADE.to_string())]);
    let mut queue = VecDeque::from([FACADE.to_string()]);
    while let Some(name) = queue.pop_front() {
        for dep in packages[&name].deps.iter().filter(|d| !d.dev) {
            if !reached.contains_key(&dep.name) {
                reached.insert(dep.name.clone(), name.clone());
                queue.push_back(dep.name.clone());
            }
        }
    }
    Ok(reached)
}

/// `cortenforge → sim → sim-coupling`, walking the closure's parent links.
fn chain(set: &BTreeMap<String, String>, name: &str) -> String {
    let mut links = vec![name.to_string()];
    let mut at = name;
    while at != FACADE {
        at = &set[at];
        links.push(at.to_string());
    }
    links.reverse();
    links.join(" → ")
}

/// Every way the workspace departs from the rules in [`LONG_ABOUT`], given the
/// facade's [`closure`].
fn problems(packages: &BTreeMap<String, Package>, set: &BTreeMap<String, String>) -> Vec<String> {
    let facade_version = &packages[FACADE].version;
    let wanted_req = format!("={facade_version}");
    let mut found = Vec::new();
    for (name, pkg) in packages {
        match (set.contains_key(name), pkg.publishable) {
            (true, false) => found.push(format!(
                "`{name}` is `publish = false`, but the facade pulls it in ({}) and \
                 crates.io needs every crate it names",
                chain(set, name)
            )),
            (false, true) => found.push(format!(
                "`{name}` is publishable but outside the facade's closure: add \
                 `publish = false`, or have the facade pull it in"
            )),
            _ => {}
        }
        for dep in &pkg.deps {
            if dep.versioned() && set.contains_key(&dep.name) && dep.req != wanted_req {
                found.push(format!(
                    "`{name}` asks for `{}` {}, but a requirement on a crate in the set must be \
                     exactly ={facade_version}: \
                     set `version = \"={facade_version}\"` on `{}`'s entry in \
                     `[workspace.dependencies]`",
                    dep.name, dep.req, dep.name
                ));
            }
        }
        if !set.contains_key(name) {
            continue;
        }
        if &pkg.version != facade_version {
            found.push(format!(
                "`{name}` is at {}, the facade at {facade_version}: use \
                 `version.workspace = true`",
                pkg.version
            ));
        }
        for dep in &pkg.deps {
            if dep.dev && dep.versioned() && !set.contains_key(&dep.name) {
                found.push(format!(
                    "`{name}` has a dev-dependency on `{}` WITH a version, and `{}` does \
                     not publish, so crates.io would reject `{name}`: keep `{}`'s entry \
                     path-only so cargo strips it",
                    dep.name, dep.name, dep.name
                ));
            }
        }
    }
    found
}

/// Every crate in the facade's [`closure`] but the facade itself that is not
/// named with [`PREFIX`].
fn prefix_problems(set: &BTreeMap<String, String>) -> Vec<String> {
    set.keys()
        .filter(|name| name.as_str() != FACADE && !name.starts_with(PREFIX))
        .map(|name| {
            format!(
                "`{name}` is in the release set but not named `{PREFIX}…` ({}): rename the \
                 package and keep its `[lib] name`",
                chain(set, name)
            )
        })
        .collect()
}

/// How a crate's copy of one of [`ROOT_FILES`] compares with the root's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Held {
    Missing,
    Differs,
    Same,
}

/// What a crate's directory and manifest say about what it packages.
struct Packaging {
    /// Each of [`ROOT_FILES`], held as the root's or not.
    root_files: Vec<(&'static str, Held)>,
    /// The crate's README.md, if it has one.
    readme: Option<String>,
    /// The manifest's `readme`, when set to anything but `"README.md"`.
    readme_key: Option<String>,
    /// Manifest keys this check cannot read: `include`, or an `exclude` that is
    /// not a list of strings.
    unreadable: Vec<&'static str>,
    /// The manifest's `exclude` entries.
    exclude: Vec<String>,
    /// For each of [`UPSTREAMS`], in order, the first citation of it in the
    /// crate's `src` ([`upstream_citations`]).
    citations: Vec<Option<String>>,
    /// The names of the files at the top of the crate's directory.
    files: BTreeSet<String>,
}

/// The paths git's index records as symlinks (mode 120000), relative to the
/// repository `root`, with `/` between components; empty outside a git
/// checkout.
///
/// ⚠ A checkout without symlink support writes each as a plain file holding
/// the link's target, as Git for Windows does by default
/// (`core.symlinks=false`). Read through, every crate's licence symlink then
/// held `../LICENSE-MIT` rather than the licence, and this check reported 98
/// of them as copies that differ (measured on a Windows checkout).
fn index_symlinks(root: &Path) -> BTreeSet<String> {
    let Ok(out) = std::process::Command::new("git")
        .args(["ls-files", "--stage", "-z"])
        .current_dir(root)
        .output()
    else {
        return BTreeSet::new();
    };
    if !out.status.success() {
        return BTreeSet::new();
    }
    out.stdout
        .split(|&byte| byte == 0)
        .filter_map(|entry| {
            let (meta, path) = std::str::from_utf8(entry).ok()?.split_once('\t')?;
            meta.starts_with("120000 ").then(|| path.to_owned())
        })
        .collect()
}

/// Whether `bytes`, read from `dir`'s `file`, is a symlink to the root's
/// `file` that was checked out as a plain file: git's index says the path is
/// a symlink, and the target it holds resolves to the root's file. A plain
/// file that merely holds such a path, which would ship as that text, is
/// not one.
fn checked_out_link_to_root(
    root: &Path,
    dir: &Path,
    file: &str,
    bytes: &[u8],
    symlinks: &BTreeSet<String>,
) -> bool {
    let path = dir.join(file);
    let Ok(relative) = path.strip_prefix(root) else {
        return false;
    };
    let relative: Vec<String> = relative
        .components()
        .map(|c| c.as_os_str().to_string_lossy().into_owned())
        .collect();
    if !symlinks.contains(&relative.join("/")) {
        return false;
    }
    let Ok(target) = std::str::from_utf8(bytes) else {
        return false;
    };
    match (
        std::fs::canonicalize(dir.join(target)),
        std::fs::canonicalize(root.join(file)),
    ) {
        (Ok(target), Ok(root_file)) => target == root_file,
        _ => false,
    }
}

/// Read a crate's packaging from its directory `dir`, against the workspace
/// `root`'s files; `symlinks` are the index's ([`index_symlinks`]).
fn packaging(root: &Path, dir: &Path, symlinks: &BTreeSet<String>) -> Result<Packaging> {
    let mut root_files = Vec::new();
    for file in ROOT_FILES {
        let wanted = std::fs::read(root.join(file))
            .with_context(|| format!("read the workspace root's `{file}`"))?;
        let held = match std::fs::read(dir.join(file)) {
            Ok(bytes) if bytes == wanted => Held::Same,
            Ok(bytes) if checked_out_link_to_root(root, dir, file, &bytes, symlinks) => Held::Same,
            Ok(_) => Held::Differs,
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => Held::Missing,
            Err(err) => {
                return Err(err).with_context(|| format!("read {}", dir.join(file).display()))
            }
        };
        root_files.push((file, held));
    }
    let readme = match std::fs::read_to_string(dir.join(README)) {
        // As committed: a checkout with `core.autocrlf=true` writes CRLF, and
        // every README then differed from its generated text on every line
        // (31 of them, measured on a Windows checkout).
        Ok(text) => Some(text.replace("\r\n", "\n")),
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => None,
        Err(err) => {
            return Err(err).with_context(|| format!("read {}", dir.join(README).display()))
        }
    };
    let manifest_path = dir.join("Cargo.toml");
    let manifest: toml::Value = toml::from_str(
        &std::fs::read_to_string(&manifest_path)
            .with_context(|| format!("read {}", manifest_path.display()))?,
    )
    .with_context(|| format!("parse {}", manifest_path.display()))?;
    let package = manifest.get("package");
    let mut unreadable = Vec::new();
    if package.and_then(|p| p.get("include")).is_some() {
        unreadable.push("include");
    }
    let mut exclude = Vec::new();
    match package.and_then(|p| p.get("exclude")) {
        None => {}
        Some(toml::Value::Array(entries)) => {
            for entry in entries {
                match entry.as_str() {
                    Some(path) => exclude.push(path.to_owned()),
                    None => unreadable.push("exclude"),
                }
            }
        }
        Some(_) => unreadable.push("exclude"),
    }
    unreadable.dedup();
    let readme_key = match package.and_then(|p| p.get("readme")) {
        None => None,
        Some(toml::Value::String(path)) if path == README => None,
        Some(other) => Some(other.to_string()),
    };
    let mut files = BTreeSet::new();
    for entry in std::fs::read_dir(dir).with_context(|| format!("read {}", dir.display()))? {
        let entry = entry.with_context(|| format!("read {}", dir.display()))?;
        if entry.path().is_file() {
            files.insert(entry.file_name().to_string_lossy().into_owned());
        }
    }
    Ok(Packaging {
        root_files,
        readme,
        readme_key,
        unreadable,
        exclude,
        citations: upstream_citations(&dir.join("src"))?,
        files,
    })
}

/// For each of [`UPSTREAMS`], in order, the first file under `src` (the files
/// walked in name order; one that is not UTF-8 skipped) that cites it, as
/// `src/<path>: <the citation>`; `None` where no file does, or there is no
/// `src`. It reads the regular files under `src` on disk.
fn upstream_citations(src: &Path) -> Result<Vec<Option<String>>> {
    let patterns = UPSTREAMS
        .iter()
        .map(|upstream| {
            regex::Regex::new(upstream.cited_by)
                .with_context(|| format!("{}'s `cited_by`", upstream.name))
        })
        .collect::<Result<Vec<_>>>()?;
    let mut found = vec![None; UPSTREAMS.len()];
    if !src.is_dir() {
        return Ok(found);
    }
    for entry in walkdir::WalkDir::new(src).sort_by_file_name() {
        let entry = entry.with_context(|| format!("walk {}", src.display()))?;
        let path = entry.path();
        if !entry.file_type().is_file() {
            continue;
        }
        let bytes = std::fs::read(path).with_context(|| format!("read {}", path.display()))?;
        let Ok(text) = String::from_utf8(bytes) else {
            continue;
        };
        let within = path
            .strip_prefix(src)
            .unwrap_or(path)
            .to_string_lossy()
            .replace('\\', "/");
        for (slot, pattern) in found.iter_mut().zip(&patterns) {
            if slot.is_none() {
                *slot = pattern
                    .find(&text)
                    .map(|cited| format!("src/{within}: `{}`", cited.as_str()));
            }
        }
    }
    Ok(found)
}

/// Crate `name` against each of [`UPSTREAMS`]' two lists, given the first
/// citation of each that its `src` holds (`citations`, in their order) and the
/// root `notice`.
fn upstream_problems(name: &str, citations: &[Option<String>], notice: &str) -> Vec<String> {
    let mut found = Vec::new();
    for (upstream, citation) in UPSTREAMS.iter().zip(citations) {
        let (project, section) = (upstream.name, upstream.section);
        let ports = upstream.ports.contains(&name);
        let cites = upstream.cites.contains(&name);
        match citation {
            Some(at) if !ports && !cites => found.push(format!(
                "`{name}`'s {at} cites {project}: put the crate on {project}'s `ports` in \
                 `UPSTREAMS` if it holds code ported from {project} (its README and the \
                 NOTICE's {section} section then name it), or on its `cites` if it only \
                 refers to it"
            )),
            None if ports || cites => found.push(format!(
                "`{name}` is on {project}'s `{}` in `UPSTREAMS`, but its `src` no longer \
                 cites {project}: take it off",
                if ports { "ports" } else { "cites" }
            )),
            _ => {}
        }
        let named = notice_section(notice, section).is_some_and(|s| s.names.contains(name));
        match (ports, named) {
            (true, false) => found.push(format!(
                "the root NOTICE's {section} section does not name `{name}`, which holds \
                 code ported from {project}"
            )),
            (false, true) => found.push(format!(
                "the root NOTICE's {section} section names `{name}`, which is not on \
                 {project}'s `ports` in `UPSTREAMS`"
            )),
            _ => {}
        }
    }
    found
}

/// A section of the root NOTICE, as [`notice_section`] reads it.
struct NoticeSection {
    /// The words of its first paragraph, split at anything but letters,
    /// digits, `-` and `_`, so a crate it names is one of them.
    names: BTreeSet<String>,
    /// Whether any of its lines starts with `Copyright`, or gives it after
    /// a name and a comma, as Qhull's notice does (`Qhull, Copyright (c)`).
    copyright: bool,
}

/// `notice`'s section headed `section`: the lines after the line that is the
/// heading alone, up to the next `---` rule. `None` when there is none.
fn notice_section(notice: &str, section: &str) -> Option<NoticeSection> {
    let mut lines = notice.lines().skip_while(|line| line.trim() != section);
    lines.next()?;
    let body: Vec<&str> = lines.take_while(|line| !line.starts_with("---")).collect();
    let names = body
        .iter()
        .skip_while(|line| line.trim().is_empty())
        .take_while(|line| !line.trim().is_empty())
        .flat_map(|line| line.split(|c: char| !(c.is_ascii_alphanumeric() || c == '-' || c == '_')))
        .filter(|word| !word.is_empty())
        .map(str::to_owned)
        .collect();
    let copyright = body.iter().any(|line| {
        let line = line.trim_start();
        line.starts_with("Copyright") || line.contains(", Copyright ")
    });
    Some(NoticeSection { names, copyright })
}

/// Each of [`UPSTREAMS`]' sections in the root `notice` that carries no
/// `Copyright` line. A section that is missing is the porting crates' problem
/// ([`upstream_problems`]).
fn notice_problems(notice: &str) -> Vec<String> {
    UPSTREAMS
        .iter()
        .filter(|upstream| notice_section(notice, upstream.section).is_some_and(|s| !s.copyright))
        .map(|upstream| {
            format!(
                "the root NOTICE's {} section carries no `Copyright` line",
                upstream.section
            )
        })
        .collect()
}

/// The README of every crate in the set but the facade: the crate's name and
/// description, the name code uses for it, then what it is part of and its
/// licence, and for each of [`UPSTREAMS`] it ports code from, that code's
/// licence.
fn member_readme(name: &str, lib: &str, description: &str) -> String {
    let ported: String = UPSTREAMS
        .iter()
        .filter(|upstream| upstream.ports.contains(&name))
        .map(|upstream| {
            format!(
                "\nPortions of this crate are ported from [{project}]({url}), translated to \
                 Rust and changed. Those portions are licensed under {licence}, whichever \
                 license you take for the rest; `NOTICE` carries {project}'s copyright \
                 notices. CortenForge is not affiliated with or endorsed by {whom}.\n",
                project = upstream.name,
                url = upstream.url,
                licence = upstream.licence,
                whom = upstream.not_affiliated_with,
            )
        })
        .collect();
    format!(
        "# {name}\n\n{description}\n\nIn code, this crate is `{lib}`.\n\n\
         This crate is part of [CortenForge](https://github.com/via-balaena/CortenForge), \
         a Rust SDK for mechatronics and simulation. Most applications depend on the \
         [`cortenforge`](https://crates.io/crates/cortenforge) crate instead, which brings \
         in the rest of the SDK.\n\n\
         Licensed under either of the Apache License, Version 2.0, or the MIT license, at \
         your option. Both texts ship with this crate, with a `NOTICE` that carries the \
         disclaimer.\n{ported}"
    )
}

/// Every way crate `name`'s packaging departs from the rules in [`LONG_ABOUT`].
fn packaging_problems(
    name: &str,
    lib: Option<&str>,
    description: Option<&str>,
    packaging: &Packaging,
) -> Vec<String> {
    let mut found = Vec::new();
    let own = OWN_LICENCE.iter().find(|own| own.name == name);
    for (file, held) in &packaging.root_files {
        if own.is_some_and(|own| own.not_its_own.contains(file)) {
            if *held != Held::Missing {
                found.push(format!(
                    "`{name}` ships `{file}`, whose licence is not its own: remove it"
                ));
            }
            continue;
        }
        match held {
            Held::Missing => found.push(format!(
                "`{name}` has no `{file}`: add a symlink to the workspace root's"
            )),
            Held::Differs => found.push(format!(
                "`{name}`'s `{file}` differs from the workspace root's: make it a symlink to \
                 the root's"
            )),
            Held::Same => {}
        }
    }
    for key in &packaging.unreadable {
        let what = if *key == "include" {
            "`include`, which"
        } else {
            "`exclude` in a form"
        };
        found.push(format!(
            "`{name}` sets {what} this check cannot read: name plain paths in `exclude` instead"
        ));
    }
    for entry in &packaging.exclude {
        let path = entry.trim_start_matches("./").trim_matches('/');
        if !is_plain_path(entry) {
            found.push(format!(
                "`{name}` excludes {entry:?}, which is not a plain path this check can read: \
                 use letters, digits, `.`, `_`, `-` and `/`"
            ));
        } else if path.is_empty() || path == "." {
            found.push(format!("`{name}` excludes `{entry}`, the whole crate"));
        } else if own.is_some_and(|own| own.ships.contains(&path)) {
            found.push(format!(
                "`{name}` excludes `{entry}`, its upstream's licence, which it must ship"
            ));
        } else if (ROOT_FILES.contains(&path)
            && !own.is_some_and(|own| own.not_its_own.contains(&path)))
            || path == README
        {
            found.push(format!(
                "`{name}` excludes `{entry}`, which every crate in the set ships"
            ));
        }
    }
    if let Some(key) = &packaging.readme_key {
        found.push(format!(
            "`{name}` sets `readme = {key}`: leave `readme` unset"
        ));
    }
    let Some(readme) = &packaging.readme else {
        found.push(format!("`{name}` has no {README}"));
        return found;
    };
    if name == FACADE {
        return found;
    }
    if let Some(own) = own {
        for file in own.ships {
            if !packaging.files.contains(*file) {
                found.push(format!(
                    "`{name}` has no `{file}`, its upstream's licence, which it must ship"
                ));
            }
            if !readme.contains(&format!("`{file}`")) {
                found.push(format!(
                    "`{name}`'s {README} does not name `{file}`, its upstream's licence"
                ));
            }
        }
        for upstream in UPSTREAMS.iter().filter(|u| u.ports.contains(&name)) {
            if !readme.contains(&format!("]({})", upstream.url)) {
                found.push(format!(
                    "`{name}`'s {README} does not link {}: {}",
                    upstream.name, upstream.url
                ));
            }
            if !readme.contains(upstream.licence) {
                found.push(format!(
                    "`{name}`'s {README} does not give the licence of {}: {}",
                    upstream.name, upstream.licence
                ));
            }
        }
        return found;
    }
    let Some(description) = description else {
        found.push(format!(
            "`{name}` has no `description`, which its README is made from"
        ));
        return found;
    };
    let Some(lib) = lib else {
        found.push(format!(
            "`{name}` has no library target, whose name its README gives"
        ));
        return found;
    };
    let wanted = member_readme(name, lib, description);
    if *readme != wanted {
        found.push(format!(
            "`{name}`'s {README} is not the one its name, library name, description and \
             ported code give; it should read:\n{wanted}"
        ));
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// A `cargo metadata` package. `deps` rows are `(name, kind, req, path)`,
    /// with `kind` as metadata spells it (`null`, `"build"` or `"dev"`).
    fn pkg(
        name: &str,
        version: &str,
        publishable: bool,
        deps: &[(&str, Value, &str, bool)],
    ) -> Value {
        let deps: Vec<Value> = deps
            .iter()
            .map(|(n, kind, req, path)| {
                let mut d = json!({ "name": n, "kind": kind, "req": req });
                if *path {
                    d["path"] = json!(format!("/ws/{n}"));
                }
                d
            })
            .collect();
        json!({
            "name": name,
            "version": version,
            "publish": if publishable { Value::Null } else { json!([]) },
            "dependencies": deps,
        })
    }

    fn found(list: Vec<Value>) -> Vec<String> {
        let packages = packages(&json!({ "packages": list })).unwrap();
        let set = closure(&packages).unwrap();
        problems(&packages, &set)
    }

    /// The facade reaching `a` through an optional edge (as all its real edges
    /// are), `a` reaching `b` through a build edge, and an unpublished helper
    /// `tool` that `b` uses only as a versionless dev-dependency.
    fn consistent_at(version: &str) -> Vec<Value> {
        let req = format!("={version}");
        let mut facade = pkg(FACADE, version, true, &[("a", Value::Null, &req, true)]);
        facade["dependencies"][0]["optional"] = json!(true);
        vec![
            facade,
            pkg("a", version, true, &[("b", json!("build"), &req, true)]),
            pkg("b", version, true, &[("tool", json!("dev"), "*", true)]),
            pkg("tool", version, false, &[]),
        ]
    }

    fn consistent() -> Vec<Value> {
        consistent_at("0.7.0")
    }

    #[test]
    fn a_consistent_workspace_has_no_problems() {
        assert_eq!(found(consistent()), Vec::<String>::new());
    }

    /// The rules compare against the facade's version, not a number baked in.
    #[test]
    fn a_consistent_workspace_at_another_version_has_no_problems() {
        assert_eq!(found(consistent_at("0.9.3")), Vec::<String>::new());
    }

    /// A caret lets `cargo publish --dry-run` verify against someone else's
    /// same-named crate at a higher patch (measured: `sim` at 0.9.0 resolved to
    /// another project's 0.9.2), so a requirement inside the set must be exact.
    #[test]
    fn a_caret_requirement_is_a_problem() {
        let mut ws = consistent();
        ws[1] = pkg("a", "0.7.0", true, &[("b", json!("build"), "^0.7.0", true)]);
        let got = found(ws);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(got[0].contains("`a` asks for `b` ^0.7.0"), "{got:?}");
    }

    /// A bump that moved the crates but missed a dependency entry.
    #[test]
    fn a_requirement_behind_the_set_version_is_a_problem() {
        let mut ws = consistent_at("0.7.1");
        ws[1] = pkg("a", "0.7.1", true, &[("b", json!("build"), "=0.7.0", true)]);
        let got = found(ws);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(got[0].contains("`a` asks for `b` =0.7.0"), "{got:?}");
    }

    /// The facade's own entry is consumed only from outside the set (by an app),
    /// so the requirement rule must look at every member, not only the set.
    #[test]
    fn a_stale_requirement_from_outside_the_set_is_a_problem() {
        let mut ws = consistent_at("0.7.1");
        ws[3] = pkg(
            "tool",
            "0.7.1",
            false,
            &[(FACADE, Value::Null, "=0.7.0", true)],
        );
        let got = found(ws);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(
            got[0].contains("`tool` asks for `cortenforge` =0.7.0"),
            "{got:?}"
        );
    }

    /// cargo strips a versionless dev-dependency, so one on a crate inside the
    /// set asks for nothing and is not held to the set's version.
    #[test]
    fn a_versionless_dev_dependency_inside_the_set_is_fine() {
        let mut ws = consistent();
        ws[1] = pkg(
            "a",
            "0.7.0",
            true,
            &[
                ("b", json!("build"), "=0.7.0", true),
                ("b", json!("dev"), "*", true),
            ],
        );
        assert_eq!(found(ws), Vec::<String>::new());
    }

    /// Optional and target-specific edges both pull a crate in: crates.io
    /// checks them like any other dependency.
    #[test]
    fn optional_and_target_specific_edges_extend_the_closure() {
        let mut ws = consistent();
        ws[1]["dependencies"][0]["optional"] = json!(true);
        ws[1]["dependencies"][0]["target"] = json!("cfg(unix)");
        let set = closure(&packages(&json!({ "packages": ws })).unwrap()).unwrap();
        assert!(set.contains_key("a") && set.contains_key("b"), "{set:?}");
    }

    /// A path dependency on a crate that is not a workspace member has no entry
    /// to follow: it must be skipped, not looked up.
    #[test]
    fn a_path_dependency_outside_the_workspace_is_not_followed() {
        let mut ws = consistent();
        ws[2] = pkg(
            "b",
            "0.7.0",
            true,
            &[
                ("tool", json!("dev"), "*", true),
                ("vendored", Value::Null, "^1", true),
            ],
        );
        assert_eq!(found(ws), Vec::<String>::new());
    }

    #[test]
    fn an_unpublished_crate_inside_the_closure_is_named_with_its_path() {
        let mut ws = consistent();
        ws[2] = pkg("b", "0.7.0", false, &[]);
        let got = found(ws);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(got[0].contains("`b` is `publish = false`"), "{got:?}");
        assert!(got[0].contains("cortenforge → a → b"), "{got:?}");
    }

    #[test]
    fn a_publishable_crate_outside_the_closure_is_a_problem() {
        let mut ws = consistent();
        ws[3] = pkg("tool", "0.7.0", true, &[]);
        let got = found(ws);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(
            got[0].contains("`tool` is publishable but outside"),
            "{got:?}"
        );
    }

    #[test]
    fn a_crate_off_the_version_line_is_a_problem() {
        let mut ws = consistent();
        ws[1] = pkg("a", "2.1.0", true, &[("b", json!("build"), "=0.7.0", true)]);
        let got = found(ws);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(got[0].contains("`a` is at 2.1.0"), "{got:?}");
    }

    /// Only the outside crate's version is off, so a check comparing every
    /// member instead of the release set would flag it.
    #[test]
    fn a_crate_outside_the_set_may_keep_its_own_version() {
        let mut ws = consistent();
        ws[3] = pkg("tool", "0.1.0", false, &[]);
        assert_eq!(found(ws), Vec::<String>::new());
    }

    #[test]
    fn a_versioned_dev_dependency_on_an_unpublished_crate_is_a_problem() {
        let mut ws = consistent();
        // `^1`, not the set's `=0.7.0`: the requirement rule covers only crates
        // inside the set, so this must draw the dev-dependency message alone.
        ws[2] = pkg("b", "0.7.0", true, &[("tool", json!("dev"), "^1", true)]);
        let got = found(ws);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(
            got[0].contains("dev-dependency on `tool` WITH a version"),
            "{got:?}"
        );
    }

    #[test]
    fn a_versioned_dev_dependency_inside_the_set_is_fine() {
        let mut ws = consistent();
        ws[1] = pkg(
            "a",
            "0.7.0",
            true,
            &[
                ("b", json!("build"), "=0.7.0", true),
                ("b", json!("dev"), "=0.7.0", true),
            ],
        );
        assert_eq!(found(ws), Vec::<String>::new());
    }

    /// A dev-dependency does not pull a crate into the release set: `tool`
    /// stays outside, so it may stay `publish = false`.
    #[test]
    fn a_dev_dependency_does_not_extend_the_closure() {
        let set = closure(&packages(&json!({ "packages": consistent() })).unwrap()).unwrap();
        assert!(!set.contains_key("tool"), "{set:?}");
        assert_eq!(set.len(), 3, "{set:?}");
    }

    /// A registry dependency sharing a member's name is not an edge: without a
    /// `path`, the facade's `tool` is some crates.io crate, not ours.
    #[test]
    fn a_registry_dependency_named_like_a_member_is_not_followed() {
        let mut ws = consistent();
        ws[0] = pkg(
            FACADE,
            "0.7.0",
            true,
            &[
                ("a", Value::Null, "=0.7.0", true),
                ("tool", Value::Null, "^1", false),
            ],
        );
        assert_eq!(found(ws), Vec::<String>::new());
    }

    #[test]
    fn a_registry_list_fails_closed() {
        let mut ws = consistent();
        ws[3]["publish"] = json!(["internal"]);
        let err = packages(&json!({ "packages": ws }))
            .err()
            .expect("must refuse");
        assert!(
            err.to_string().contains("knows only true and false"),
            "{err}"
        );
    }

    #[test]
    fn a_workspace_without_the_facade_is_refused() {
        let err = closure(&packages(&json!({ "packages": consistent()[1..].to_vec() })).unwrap())
            .expect_err("must refuse");
        assert!(
            err.to_string().contains("no workspace member named"),
            "{err}"
        );
    }

    /// ★ The real workspace passes. The fixtures above are what make a broken
    /// rule fail rather than pass; this makes a broken WORKSPACE fail. It runs
    /// from `xtask/`, so the root's files must be found through `cargo
    /// metadata`, not the directory it is given.
    #[test]
    fn the_workspace_publishes_exactly_the_facade_closure() {
        check_at(Path::new(env!("CARGO_MANIFEST_DIR")))
            .expect("the release set should be the facade's closure");
    }

    /// `check_at` applies the packaging rules to every crate in the set and to
    /// none outside it: the facade and its one dependency, both without the
    /// root's NOTICE, fail twice (an unpublished member with no licences,
    /// NOTICE or README adds nothing), once with only the facade's, pass with
    /// both, and fail again when the dependency's README is not the one its
    /// own name and description give, when it lacks the prefix, and when a
    /// section of the NOTICE carries no `Copyright` line.
    #[test]
    fn check_at_reads_each_crates_packaging() {
        let root = std::env::temp_dir().join(format!("cf-check-at-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let write = |path: std::path::PathBuf, text: &str| {
            std::fs::create_dir_all(path.parent().expect("a parent")).expect("make dirs");
            std::fs::write(&path, text).expect("write fixture file");
        };
        write(
            root.join("Cargo.toml"),
            "[workspace]\nmembers = [\"cortenforge\", \"member\", \"outsider\"]\n",
        );
        for file in ROOT_FILES {
            write(root.join(file), &format!("{file} text"));
        }
        let manifest = |name: &str, rest: &str| {
            format!("[package]\nname = \"{name}\"\nversion = \"0.9.0\"\nedition = \"2021\"\n{rest}")
        };
        write(
            root.join("cortenforge/Cargo.toml"),
            &manifest(
                FACADE,
                "description = \"The facade\"\n\
                 [dependencies]\ncortenforge-member = { path = \"../member\", version = \"=0.9.0\" }\n",
            ),
        );
        write(
            root.join("member/Cargo.toml"),
            &manifest("cortenforge-member", "description = \"Does one thing\"\n"),
        );
        write(
            root.join("outsider/Cargo.toml"),
            &manifest("outsider", "publish = false\n"),
        );
        for name in [FACADE, "member", "outsider"] {
            write(root.join(name).join("src/lib.rs"), "");
        }
        for name in [FACADE, "member"] {
            for file in ["LICENSE-APACHE", "LICENSE-MIT"] {
                write(root.join(name).join(file), &format!("{file} text"));
            }
        }
        write(root.join(FACADE).join(README), "# cortenforge\n");
        write(
            root.join("member").join(README),
            &member_readme("cortenforge-member", "cortenforge_member", "Does one thing"),
        );

        let neither = check_at(&root);
        write(root.join(FACADE).join("NOTICE"), "NOTICE text");
        let facade_only = check_at(&root);
        write(root.join("member").join("NOTICE"), "NOTICE text");
        let both = check_at(&root);
        write(
            root.join("member").join(README),
            &member_readme(
                "cortenforge-member",
                "cortenforge_member",
                "Does two things",
            ),
        );
        let stale_readme = check_at(&root);
        write(
            root.join("cortenforge/Cargo.toml"),
            &manifest(
                FACADE,
                "description = \"The facade\"\n\
                 [dependencies]\nmember = { path = \"../member\", version = \"=0.9.0\" }\n",
            ),
        );
        write(
            root.join("member/Cargo.toml"),
            &manifest("member", "description = \"Does one thing\"\n"),
        );
        write(
            root.join("member").join(README),
            &member_readme("member", "member", "Does one thing"),
        );
        let unprefixed = check_at(&root);
        let bare = "---\nMUJOCO\n\nnames no crate\n";
        for dir in [root.clone(), root.join(FACADE), root.join("member")] {
            write(dir.join("NOTICE"), bare);
        }
        let uncopyrighted = check_at(&root);
        let _ = std::fs::remove_dir_all(&root);
        let err = neither.expect_err("crates without the NOTICE must fail");
        assert!(err.to_string().starts_with("2 problem(s)"), "{err}");
        let err = facade_only.expect_err("the member without its NOTICE must fail");
        assert!(err.to_string().starts_with("1 problem(s)"), "{err}");
        both.expect("the same workspace with both NOTICEs should pass");
        let err = stale_readme.expect_err("the member's stale README must fail");
        assert!(err.to_string().starts_with("1 problem(s)"), "{err}");
        let err = unprefixed.expect_err("a member without the prefix must fail");
        assert!(err.to_string().starts_with("1 problem(s)"), "{err}");
        let err = uncopyrighted.expect_err("a NOTICE section with no Copyright line must fail");
        assert!(err.to_string().starts_with("2 problem(s)"), "{err}");
    }

    /// A crate whose packaging breaks no rule: the root's files, the README its
    /// description gives, and a plain `exclude`.
    fn packaged(name: &str) -> Packaging {
        Packaging {
            root_files: ROOT_FILES.iter().map(|file| (*file, Held::Same)).collect(),
            readme: Some(member_readme(
                name,
                &name.replace('-', "_"),
                "Does one thing",
            )),
            readme_key: None,
            unreadable: Vec::new(),
            exclude: vec!["COMPLETION.md".to_owned(), "docs/".to_owned()],
            citations: vec![None; UPSTREAMS.len()],
            files: BTreeSet::new(),
        }
    }

    /// A crate under its upstream's licence (`OWN_LICENCE`) is held to its own
    /// files: it ships its upstream's licence and no root file whose licence
    /// is not its own (excluding that file is no problem), and its own README,
    /// which the template rule does not ask for, names that licence's file and
    /// links each upstream it ports and gives its licence.
    #[test]
    fn a_crate_under_its_upstreams_licence_ships_that_licence() {
        let name = OWN_LICENCE[0].name;
        let mut packaging = packaged(name);
        packaging.root_files = ROOT_FILES
            .iter()
            .map(|file| {
                let held = if *file == "LICENSE-MIT" {
                    Held::Missing
                } else {
                    Held::Same
                };
                (*file, held)
            })
            .collect();
        packaging.files = ["COPYING.txt".to_owned()].into();
        let ported: Vec<_> = UPSTREAMS
            .iter()
            .filter(|u| u.ports.contains(&name))
            .collect();
        assert_eq!(ported.len(), 3, "MuJoCo's, Qhull's and the qsort's");
        let mut readme = "# Its own\n\nShips `COPYING.txt`.\n".to_owned();
        for upstream in &ported {
            readme.push_str(&format!(
                "[{}]({}), under {}.\n",
                upstream.name, upstream.url, upstream.licence
            ));
        }
        packaging.readme = Some(readme.clone());
        assert_eq!(packaging_found(name, &packaging), Vec::<String>::new());
        for upstream in &ported {
            let link = format!("[{}]({})", upstream.name, upstream.url);
            let unlinked = format!(
                "`{name}`'s {README} does not link {}: {}",
                upstream.name, upstream.url
            );
            for (how, text) in [
                ("as plain text", upstream.url.to_owned()),
                ("in code", format!("`{}`", upstream.url)),
                (
                    "to a longer URL",
                    format!("[{}]({}_more)", upstream.name, upstream.url),
                ),
            ] {
                packaging.readme = Some(readme.replace(&link, &text));
                assert_eq!(
                    packaging_found(name, &packaging),
                    std::slice::from_ref(&unlinked),
                    "{how}"
                );
            }
            packaging.readme = Some(readme.replace(upstream.licence, "another licence"));
            assert_eq!(
                packaging_found(name, &packaging),
                [format!(
                    "`{name}`'s {README} does not give the licence of {}: {}",
                    upstream.name, upstream.licence
                )]
            );
        }
        packaging.readme = Some(readme.clone());
        packaging.exclude.push("LICENSE-MIT".to_owned());
        assert_eq!(
            packaging_found(name, &packaging),
            Vec::<String>::new(),
            "excluding a root file whose licence is not its own"
        );
        packaging.exclude.pop();

        packaging.root_files[1].1 = Held::Same;
        assert_eq!(
            packaging_found(name, &packaging),
            [format!(
                "`{name}` ships `LICENSE-MIT`, whose licence is not its own: remove it"
            )]
        );
        packaging.root_files[1].1 = Held::Missing;
        packaging.files.clear();
        packaging.readme = Some(readme.replace("`COPYING.txt`", ""));
        packaging.exclude.push("COPYING.txt".to_owned());
        let found = packaging_found(name, &packaging);
        assert_eq!(found.len(), 3, "{found:?}");
        assert!(
            found[0].contains("excludes `COPYING.txt`, its upstream's licence, which it must ship"),
            "{found:?}"
        );
        assert!(found[1].contains("has no `COPYING.txt`"), "{found:?}");
        assert!(
            found[2].contains("does not name `COPYING.txt`"),
            "{found:?}"
        );

        let mut without_mit = packaged("a");
        without_mit.root_files[1].1 = Held::Missing;
        without_mit.files = ["COPYING.txt".to_owned()].into();
        assert_eq!(
            packaging_found("a", &without_mit),
            ["`a` has no `LICENSE-MIT`: add a symlink to the workspace root's"],
            "the exception is the named crate's alone"
        );
    }

    fn packaging_found(name: &str, packaging: &Packaging) -> Vec<String> {
        packaging_problems(
            name,
            Some(&name.replace('-', "_")),
            Some("Does one thing"),
            packaging,
        )
    }

    #[test]
    fn a_crate_packaged_by_the_rules_has_no_problems() {
        assert_eq!(packaging_found("a", &packaged("a")), Vec::<String>::new());
    }

    /// A missing file and a copy that drifted from the root's each fail.
    #[test]
    fn each_root_file_must_be_the_roots() {
        let mut packaging = packaged("a");
        packaging.root_files[0].1 = Held::Missing;
        packaging.root_files[2].1 = Held::Differs;
        let found = packaging_found("a", &packaging);
        assert_eq!(found.len(), 2, "{found:?}");
        assert!(
            found[0].contains("`a` has no `LICENSE-APACHE`"),
            "{found:?}"
        );
        assert!(found[1].contains("`a`'s `NOTICE` differs"), "{found:?}");
    }

    /// What it cannot read it refuses: `include`, an entry that is not a plain
    /// path, the whole crate, and a plain path naming a file every crate ships.
    #[test]
    fn an_exclude_it_cannot_vouch_for_fails() {
        let mut packaging = packaged("a");
        packaging.unreadable = vec!["include"];
        let unplain = ["*.md", "\\NOTICE", "{NOTICE,x}", "NOTICE\t", "LICENSE-MIT "];
        packaging.exclude = unplain
            .iter()
            .chain(&["./", "/NOTICE", "README.md/", "./LICENSE-MIT"])
            .map(|entry| (*entry).to_owned())
            .collect();
        let found = packaging_found("a", &packaging);
        assert_eq!(found.len(), 10, "{found:?}");
        assert!(found[0].contains("sets `include`, which"), "{found:?}");
        for (line, entry) in found[1..6].iter().zip(unplain) {
            assert!(
                line.contains(&format!("excludes {entry:?}, which is not a plain path")),
                "{line}"
            );
        }
        assert!(found[6].contains("`./`, the whole crate"), "{found:?}");
        for (line, entry) in found[7..]
            .iter()
            .zip(["/NOTICE", "README.md/", "./LICENSE-MIT"])
        {
            assert!(
                line.contains(&format!("excludes `{entry}`, which every crate")),
                "{line}"
            );
        }
    }

    /// Every crate needs a README; every one but the facade needs exactly the
    /// one its name and description give, so it cannot drift from them.
    #[test]
    fn the_readme_is_the_one_the_manifest_gives() {
        let mut packaging = packaged(FACADE);
        packaging.readme = Some("# Written by hand\n".to_owned());
        assert_eq!(packaging_found(FACADE, &packaging), Vec::<String>::new());

        packaging.readme = None;
        assert_eq!(packaging_found("a", &packaging), ["`a` has no README.md"]);
        assert_eq!(
            packaging_found(FACADE, &packaging),
            ["`cortenforge` has no README.md"]
        );

        let mut packaging = packaged("a");
        packaging.readme_key = Some("false".to_owned());
        assert_eq!(
            packaging_found("a", &packaging),
            ["`a` sets `readme = false`: leave `readme` unset"]
        );

        let mut packaging = packaged("a");
        let stale = packaging_problems("a", Some("a"), Some("Does two things"), &packaging);
        assert_eq!(stale.len(), 1, "{stale:?}");
        assert!(
            stale[0].ends_with(&member_readme("a", "a", "Does two things")),
            "{stale:?}"
        );

        packaging.readme = Some(member_readme("b", "b", "Does one thing"));
        assert_eq!(
            packaging_found("a", &packaging).len(),
            1,
            "another crate's README"
        );

        let undescribed = packaging_problems("a", Some("a"), None, &packaged("a"));
        assert!(
            undescribed[0].contains("no `description`"),
            "{undescribed:?}"
        );

        let other_library =
            packaging_problems("a", Some("b"), Some("Does one thing"), &packaged("a"));
        assert_eq!(other_library.len(), 1, "a README naming another library");
        let no_library = packaging_problems("a", None, Some("Does one thing"), &packaged("a"));
        assert!(
            no_library[0].contains("no library target"),
            "{no_library:?}"
        );
    }

    /// Every crate the facade pulls in carries the prefix; the facade itself
    /// does not need it.
    #[test]
    fn a_set_crate_without_the_prefix_is_named() {
        let set = closure(&packages(&json!({ "packages": consistent() })).unwrap()).unwrap();
        let bare = prefix_problems(&set);
        assert_eq!(bare.len(), 2, "{bare:?}");
        assert!(bare[0].starts_with("`a` is in the release set"), "{bare:?}");
        assert!(bare[1].starts_with("`b` is in the release set"), "{bare:?}");
        let prefixed: BTreeMap<String, String> = set
            .into_iter()
            .map(|(name, via)| {
                let rename = |n: String| {
                    if n == FACADE || n.is_empty() {
                        n
                    } else {
                        format!("{PREFIX}{n}")
                    }
                };
                (rename(name), rename(via))
            })
            .collect();
        assert_eq!(prefix_problems(&prefixed), Vec::<String>::new());
    }

    /// A symlink that a checkout without symlink support wrote as a plain file
    /// holding its target is the root's file where git's index records the
    /// path as a symlink. A plain file holding the same text is not: it would
    /// ship as that text. And a README checked out with CRLF reads as its
    /// committed text.
    #[test]
    fn a_symlink_checked_out_as_a_file_is_the_roots_only_where_the_index_says_so() {
        let root =
            std::env::temp_dir().join(format!("cf-publish-set-checkout-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let dir = root.join("crates/c");
        std::fs::create_dir_all(&dir).expect("make dirs");
        for file in ROOT_FILES {
            std::fs::write(root.join(file), format!("{file} text")).expect("write root file");
            std::fs::write(dir.join(file), format!("../../{file}")).expect("write link text");
        }
        std::fs::write(dir.join(README), "# c\r\n\r\nText.\r\n").expect("write readme");
        std::fs::write(dir.join("Cargo.toml"), "[package]\nname = \"c\"\n").expect("manifest");

        let links: BTreeSet<String> = ROOT_FILES
            .iter()
            .map(|file| format!("crates/c/{file}"))
            .collect();
        let as_links = packaging(&root, &dir, &links);
        let as_files = packaging(&root, &dir, &BTreeSet::new());
        let _ = std::fs::remove_dir_all(&root);
        let (as_links, as_files) = (as_links.expect("read"), as_files.expect("read"));
        assert!(
            as_links
                .root_files
                .iter()
                .all(|(_, held)| *held == Held::Same),
            "{:?}",
            as_links.root_files
        );
        assert!(
            as_files
                .root_files
                .iter()
                .all(|(_, held)| *held == Held::Differs),
            "{:?}",
            as_files.root_files
        );
        assert_eq!(as_links.readme.as_deref(), Some("# c\n\nText.\n"));
    }

    /// The reader follows a symlink, tells a drifted copy and a missing file
    /// apart, and refuses `include`, a `readme` naming another file, and an
    /// `exclude` that is not a list of paths.
    #[cfg(unix)]
    #[test]
    fn packaging_reads_links_copies_and_the_manifest() {
        let root = std::env::temp_dir().join(format!("cf-publish-set-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (a, b) = (root.join("crates/a"), root.join("crates/b"));
        for dir in [&a, &b] {
            std::fs::create_dir_all(dir).expect("make dirs");
        }
        for file in ROOT_FILES {
            std::fs::write(root.join(file), format!("{file} text")).expect("write root file");
        }
        std::os::unix::fs::symlink("../../LICENSE-APACHE", a.join("LICENSE-APACHE")).expect("link");
        std::fs::write(a.join("LICENSE-MIT"), "an old copy").expect("write copy");
        std::fs::write(a.join(README), "# a\n").expect("write readme");
        std::fs::write(
            a.join("Cargo.toml"),
            "[package]\nname = \"a\"\ninclude = [\"src/\"]\nreadme = \"docs/README.md\"\n\
             exclude = [\"COMPLETION.md\", 3]\n",
        )
        .expect("write manifest");
        std::fs::write(
            b.join("Cargo.toml"),
            "[package]\nname = \"b\"\nreadme = \"README.md\"\nexclude.workspace = true\n",
        )
        .expect("write manifest");

        let none = BTreeSet::new();
        let (read_a, read_b) = (packaging(&root, &a, &none), packaging(&root, &b, &none));
        let _ = std::fs::remove_dir_all(&root);
        let (read_a, read_b) = (read_a.expect("read a"), read_b.expect("read b"));
        assert_eq!(
            read_a.root_files,
            [
                ("LICENSE-APACHE", Held::Same),
                ("LICENSE-MIT", Held::Differs),
                ("NOTICE", Held::Missing)
            ]
        );
        assert_eq!(read_a.readme.as_deref(), Some("# a\n"));
        assert_eq!(read_a.readme_key.as_deref(), Some("\"docs/README.md\""));
        assert_eq!(read_a.unreadable, ["include", "exclude"]);
        assert_eq!(read_a.exclude, ["COMPLETION.md"]);
        assert_eq!(read_b.readme, None);
        assert_eq!(read_b.readme_key, None);
        assert_eq!(read_b.unreadable, ["exclude"]);
    }

    /// Each upstream's `cited_by` compiles, and its two lists hold crates of
    /// the set's prefix, none on both.
    #[test]
    fn each_upstreams_lists_are_apart_and_prefixed() {
        for upstream in &UPSTREAMS {
            regex::Regex::new(upstream.cited_by).expect("`cited_by` compiles");
            for name in upstream.ports.iter().chain(upstream.cites) {
                assert!(name.starts_with(PREFIX), "{name}");
            }
            for name in upstream.ports {
                assert!(
                    !upstream.cites.contains(name),
                    "`{name}` is on both of {}'s lists",
                    upstream.name
                );
            }
        }
    }

    /// Every crate on an upstream's lists is in the workspace's release set, so
    /// a renamed or dropped crate's old name cannot stay on one.
    #[test]
    fn every_crate_on_an_upstreams_lists_is_in_the_set() {
        let set = release_set(Path::new(env!("CARGO_MANIFEST_DIR"))).expect("the release set");
        for upstream in &UPSTREAMS {
            for name in upstream.ports.iter().chain(upstream.cites) {
                assert!(
                    set.contains(*name),
                    "{}'s `{name}` is not in the release set",
                    upstream.name
                );
            }
        }
    }

    /// A NOTICE with a section per upstream naming exactly its `ports`, a crate
    /// named before the first section, and one after a rule that ends the last.
    fn notice_naming_the_ports() -> String {
        let mut notice = String::from("CortenForge, with cortenforge-before\n");
        for upstream in &UPSTREAMS {
            notice.push_str(&format!(
                "---\n{}\n\n{} include portions ported.\n\n    Copyright 2021 A\n\n\
                 Not affiliated; cortenforge-later is named in a later paragraph.\n\n",
                upstream.section,
                upstream.ports.join(", ")
            ));
        }
        notice.push_str("---\nTHIRD-PARTY DATA\n\ncortenforge-after\n");
        notice
    }

    /// A crate whose `src` cites an upstream is on one of its lists, a crate
    /// on either still cites it, and the upstream's NOTICE section names
    /// exactly the crates on its `ports`.
    #[test]
    fn a_citation_and_the_notice_hold_a_crate_to_the_lists() {
        let notice = notice_naming_the_ports();
        let cited = |mujoco: bool, opensim: bool| {
            vec![
                mujoco.then(|| "src/a.rs: `engine_forward.c`".to_owned()),
                opensim.then(|| "src/a.rs: `OpenSim/Common`".to_owned()),
                None,
                None,
                None,
                None,
            ]
        };
        assert_eq!(cited(true, true).len(), UPSTREAMS.len(), "every upstream");
        // sim-core's: OpenSim's, TriangleMeshDistance's, and MuJoCo's where `mujoco`.
        let core = |mujoco: bool| {
            let mut found = cited(mujoco, true);
            found[5] = Some("src/d.rs: `TriangleMeshDistance.h`".to_owned());
            found
        };
        let qhull = |qsort: bool| {
            vec![
                Some("src/lib.rs: `user_mesh.cc`".to_owned()),
                None,
                None,
                Some("src/build.rs: `poly2_r.c`".to_owned()),
                qsort.then(|| "src/qsort.rs: `qsort.c`".to_owned()),
                None,
            ]
        };
        assert_eq!(qhull(true).len(), UPSTREAMS.len(), "every upstream");
        let none = Vec::<String>::new();
        assert_eq!(
            upstream_problems("cortenforge-sim-core", &core(true), &notice),
            none
        );
        assert_eq!(
            upstream_problems("cortenforge-sim-core", &cited(true, true), &notice),
            ["`cortenforge-sim-core` is on TriangleMeshDistance's `ports` in `UPSTREAMS`, but its \
              `src` no longer cites TriangleMeshDistance: take it off"]
        );
        assert_eq!(
            upstream_problems("cortenforge-sim-urdf", &cited(true, false), &notice),
            none
        );
        assert_eq!(
            upstream_problems("cortenforge-sim-thermostat", &cited(true, false), &notice),
            none
        );
        assert_eq!(
            upstream_problems("cortenforge-a", &cited(false, false), &notice),
            none
        );
        assert_eq!(
            upstream_problems("cortenforge-sim-qhull", &qhull(true), &notice),
            none
        );
        assert_eq!(
            upstream_problems("cortenforge-sim-qhull", &qhull(false), &notice),
            ["`cortenforge-sim-qhull` is on the qsort of Apple's Libc's `ports` in `UPSTREAMS`, \
              but its `src` no longer cites the qsort of Apple's Libc: take it off"]
        );

        let found = upstream_problems("cortenforge-a", &cited(true, true), &notice);
        assert_eq!(found.len(), 2, "{found:?}");
        assert!(
            found[0].starts_with(
                "`cortenforge-a`'s src/a.rs: `engine_forward.c` cites MuJoCo: put the crate on \
                 MuJoCo's `ports`"
            ),
            "{found:?}"
        );
        assert!(
            found[1].contains("`OpenSim/Common` cites OpenSim: put"),
            "{found:?}"
        );

        assert_eq!(
            upstream_problems("cortenforge-sim-core", &core(false), &notice),
            [
                "`cortenforge-sim-core` is on MuJoCo's `ports` in `UPSTREAMS`, but its `src` no \
              longer cites MuJoCo: take it off"
            ]
        );
        let found = upstream_problems("cortenforge-sim-thermostat", &cited(false, false), &notice);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(found[0].contains("on MuJoCo's `cites`"), "{found:?}");

        let without = notice.replacen("cortenforge-sim-urdf", "", 1);
        assert_eq!(
            upstream_problems("cortenforge-sim-urdf", &cited(true, false), &without),
            ["the root NOTICE's MUJOCO section does not name `cortenforge-sim-urdf`, which holds \
              code ported from MuJoCo"]
        );
        let with = notice.replacen(
            "cortenforge-geometry",
            "cortenforge-geometry, cortenforge-sim-thermostat",
            1,
        );
        assert_eq!(
            upstream_problems("cortenforge-sim-thermostat", &cited(true, false), &with),
            ["the root NOTICE's MUJOCO section names `cortenforge-sim-thermostat`, which is not \
              on MuJoCo's `ports` in `UPSTREAMS`"]
        );
        assert_eq!(
            upstream_problems("cortenforge-geometry", &cited(true, false), "no sections\n").len(),
            1
        );
        let words = notice_section(&notice, "OPENSIM")
            .expect("the section")
            .names;
        assert!(words.contains("cortenforge-sim-core"), "{words:?}");
        for outside in [
            "cortenforge-sim-mjcf",
            "cortenforge-before",
            "cortenforge-after",
            "cortenforge-later",
        ] {
            assert!(!words.contains(outside), "{outside} in {words:?}");
        }
        assert_eq!(notice_problems(&notice), Vec::<String>::new());
        let line = "    Copyright 2021 A\n";
        for (k, upstream) in UPSTREAMS.iter().enumerate() {
            let (at, _) = notice.match_indices(line).nth(k).expect("its line");
            let mut bare = notice.clone();
            bare.replace_range(at..at + line.len(), "");
            assert_eq!(
                notice_problems(&bare),
                [format!(
                    "the root NOTICE's {} section carries no `Copyright` line",
                    upstream.section
                )]
            );
        }
        assert_eq!(notice_problems("no sections\n"), Vec::<String>::new());
        let named = notice.replacen(line, "    Qhull, Copyright (c) 1993 A\n", 1);
        assert_eq!(
            notice_problems(&named),
            Vec::<String>::new(),
            "after a name"
        );
        let word = notice.replacen(line, "    not a Copyright line\n", 1);
        assert_eq!(notice_problems(&word).len(), 1, "the word alone is none");
    }

    /// Each upstream's `cited_by` finds every form its comment names, and none
    /// of the others listed with it.
    #[test]
    fn each_upstreams_pattern_finds_its_citation_forms() {
        let cases: [(&str, &[&str], &[&str]); 6] = [
            (
                "MuJoCo",
                &[
                    "engine_forward.c:288",
                    "engine_util_sparse.h",
                    "user_mesh.cc",
                    "user_init.c",
                    "xml.cc",
                    "xml_util.h",
                    "thread_pool.cc",
                    "render_gl3.c",
                    "ui_main.c",
                    "mjmodel.h",
                    "mujoco.h",
                    "plugin/elasticity/cable.cc",
                ],
                &[
                    "self.h",
                    "test.c",
                    "user_meshes",
                    "engine_passive",
                    "mjmodel",
                    "MuJoCo",
                ],
            ),
            (
                "OpenSim",
                &[
                    "OpenSim/Common",
                    "OpenSim/Actuators",
                    "opensim-org/opensim-core",
                ],
                &[
                    "OpenSim",
                    "validated vs OpenSim 4.6",
                    "OpenSim-validated",
                    "SmoothSegmentedFunction.cpp",
                ],
            ),
            (
                "tinyobjloader",
                &["tiny_obj_loader.h", "tiny_obj_loader.h:814-938"],
                &[
                    "tinyobjloader",
                    "tiny_obj_loader",
                    "my_tiny_obj_loader.hpp",
                    "my_tiny_obj_loader.h",
                    "tiny_obj_loader.hpp",
                ],
            ),
            (
                "Qhull",
                &["poly2_r.c", "merge_r.c:1739", "libqhull_r.h", "user_r.h"],
                &[
                    "qhull",
                    "libqhull_r",
                    "user_mesh.cc",
                    "merge.rs",
                    "poly2_r.cc",
                ],
            ),
            (
                "the qsort of Apple's Libc",
                &["qsort.c", "qsort.c:265", "heapsort.c"],
                &["qsort", "qsort_r.c", "qsort.rs", "psort.c"],
            ),
            (
                "TriangleMeshDistance",
                &["TriangleMeshDistance.h", "TriangleMeshDistance.h:269-313"],
                &[
                    "TriangleMeshDistance",
                    "TriangleMeshDistance.hpp",
                    "tmd::TriangleMeshDistance",
                    "MyTriangleMeshDistance.h",
                ],
            ),
        ];
        for (name, seen, unseen) in cases {
            let upstream = UPSTREAMS.iter().find(|u| u.name == name).expect(name);
            let pattern = regex::Regex::new(upstream.cited_by).expect("compiles");
            for text in seen {
                assert!(pattern.is_match(text), "{name} should see {text:?}");
            }
            for text in unseen {
                assert!(!pattern.is_match(text), "{name} should not see {text:?}");
            }
        }
    }

    /// Citations are read from every UTF-8 file under `src`, the first in name
    /// order; a file that is not UTF-8 is skipped, and names like a citation's
    /// that are none are not citations.
    #[test]
    fn upstream_citations_reads_the_utf8_files_under_src() {
        let root = std::env::temp_dir().join(format!("cf-citations-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let src = root.join("src");
        std::fs::create_dir_all(src.join("b")).expect("make dirs");
        std::fs::create_dir_all(root.join("empty/src")).expect("make dirs");
        let write = |path: &str, text: &str| std::fs::write(src.join(path), text).expect("write");
        write(
            "a.rs",
            "// self.h made.h filled.h test.c user_meshes OpenSim, validated vs OpenSim, \
             tinyobjloader, TriangleMeshDistance, tmd::TriangleMeshDistance\n",
        );
        write("c.rs", "// tinyobjloader's `tiny_obj_loader.h:814`\n");
        write(
            "s.wgsl",
            "// MuJoCo skips it (`engine_forward.c:288-292`).\n",
        );
        let mut bytes = vec![0xff, 0xfe];
        bytes.extend_from_slice(b" OpenSim/Common\n");
        std::fs::write(src.join("b/d.bin"), bytes).expect("write");
        write("notes.md", "OpenSim/Actuators\n");
        write(
            "t.rs",
            "// TriangleMeshDistance's `TriangleMeshDistance.h:344`\n",
        );
        write("z.rs", "// user_mesh.cc\n");
        write(
            "q.rs",
            "// qhull's `poly2_r.c:3910`, sorted as `qsort.c:265` sorts\n",
        );

        let read = upstream_citations(&src);
        let missing = upstream_citations(&root.join("missing"));
        let empty = upstream_citations(&root.join("empty/src"));
        let _ = std::fs::remove_dir_all(&root);
        assert_eq!(
            read.expect("read src"),
            [
                Some("src/s.wgsl: `engine_forward.c`".to_owned()),
                Some("src/notes.md: `OpenSim/Actuators`".to_owned()),
                Some("src/c.rs: `tiny_obj_loader.h`".to_owned()),
                Some("src/q.rs: `poly2_r.c`".to_owned()),
                Some("src/q.rs: `qsort.c`".to_owned()),
                Some("src/t.rs: `TriangleMeshDistance.h`".to_owned())
            ]
        );
        assert_eq!(
            missing.expect("no src"),
            [None, None, None, None, None, None]
        );
        assert_eq!(
            empty.expect("an empty src"),
            [None, None, None, None, None, None]
        );
    }

    /// A crate's README carries a paragraph for each upstream it ports code
    /// from, in [`UPSTREAMS`]' order, and none for any other.
    #[test]
    fn a_crates_readme_says_where_its_ported_code_is_from() {
        let plain = member_readme("cortenforge-a", "cortenforge_a", "Does one thing");
        let mjcf = member_readme("cortenforge-sim-mjcf", "sim_mjcf", "Does one thing");
        let core = member_readme("cortenforge-sim-core", "sim_core", "Does one thing");
        assert!(!plain.contains("Portions of this crate"), "{plain}");
        assert_eq!(mjcf.matches("Portions of this crate").count(), 2, "{mjcf}");
        let mujoco = mjcf
            .find("[MuJoCo](https://github.com/google-deepmind/mujoco)")
            .expect("MuJoCo's paragraph");
        let tinyobj = mjcf
            .find("[tinyobjloader](https://github.com/tinyobjloader/tinyobjloader)")
            .expect("tinyobjloader's paragraph");
        assert!(mujoco < tinyobj, "{mjcf}");
        assert!(
            mjcf[mujoco..tinyobj].contains("licensed under the Apache License, Version 2.0,"),
            "{mjcf}"
        );
        assert!(
            mjcf[tinyobj..].contains(
                "licensed under the MIT license (the ear clipping's point-in-polygon test, \
                 W. Randolph Franklin's PNPOLY, under its own license as well),"
            ),
            "{mjcf}"
        );
        assert!(
            mjcf.ends_with(
                "not affiliated with or endorsed by Syoyo Fujita, the tinyobjloader project or \
                 W. Randolph Franklin.\n"
            ),
            "{mjcf}"
        );
        assert!(!mjcf.contains("OpenSim"), "{mjcf}");
        let at = |what: &str| {
            core.find(what)
                .unwrap_or_else(|| panic!("{what} not in {core}"))
        };
        let tmd = at("[TriangleMeshDistance](https://github.com/InteractiveComputerGraphics/TriangleMeshDistance)");
        assert!(at("[MuJoCo](") < at("[OpenSim](https://github.com/opensim-org/opensim-core)"));
        assert!(at("[OpenSim](") < tmd, "{core}");
        assert!(
            core[tmd..].contains("licensed under the MIT license, whichever license"),
            "{core}"
        );
        assert!(
            core.ends_with(
                "not affiliated with or endorsed by José Antonio Fernández Fernández or the \
                 TriangleMeshDistance project.\n"
            ),
            "{core}"
        );
    }
}
