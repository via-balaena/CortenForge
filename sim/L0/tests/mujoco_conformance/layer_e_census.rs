//! Layer E — the parity census against MuJoCo 3.5.0.
//!
//! The MJCF documents in the repository's Rust string literals and Markdown
//! fences are snapshotted under `assets/census/docs/` (`scripts/extract_mjcf.py`;
//! `manifest.tsv` says where each was found). Each is loaded and run here — `forward` dumps at steps 0, 1
//! and 100 and the state at 19 checkpoints, from two initial velocities — and
//! compared with golden data from MuJoCo 3.5.0 built without fused
//! multiply-adds (`scripts/build_mujoco_oracle.sh`, `scripts/gen_census_golden.py`).
//!
//! Each doc gets one verdict: `agree`; the first differing model field; the
//! first differing step or quantity; or a load status (`ours-panic`,
//! `ours-refused`, `mj-refuses`, `both-refuse`, or `mj-stops`: MuJoCo loads
//! the doc and stops while running it). `assets/census/verdicts.tsv` pins each doc's
//! class (see `ratchet::class`) and is a ratchet:
//!
//! - **An improvement fails until blessed.** Run with `CENSUS_BLESS=1` to
//!   rewrite the file; the agree floor rises with it. The file therefore always
//!   records what is reached, so a later regression cannot pass unseen.
//! - **A regression fails and is never blessed.** A deliberate one is a hand
//!   edit of the row's verdict with a note: `divergence=<ID>` when it is a
//!   permanent deviation (the ID must be a row of `divergences.tsv`), or
//!   `fixed_by=<Pnn|Lnn> was=<class>` when a later commit fixes it (bless
//!   clears that note once the doc's class ranks as high as `was=`). Lower the
//!   `# agree_floor` line by at most the number of `agree` rows lowered. The
//!   gate cannot tell a hand-edited row from a blessed one; the hand edits CI
//!   refuses are listed in `scripts/check_census_verdicts.py`, which
//!   `scripts/check_census_append_only.sh` runs.
//! - **`ours-*`** needs a `divergence=`, `known=<label>` (a defect not fixed
//!   yet) or `fixed_by=` note. Bless clears a `known=` note when the doc's
//!   class rises; keep a label that still applies by writing it back.
//! - **A `divergence=` doc whose class changes fails**: the deliberate
//!   difference was lost, or became another.
//! - **Label shifts** (same class) never fail; bless records them, and a passing
//!   run prints them only under `--nocapture`.
//! - **`nondet=`** skips a doc whose verdict varies between processes. None
//!   carries one, and the CI check above refuses a commit that adds one.
//!
//! The snapshot and the golden are append-only (a CI step checks it): new
//! in-tree MJCF is added as new docs with their golden, never edited in place.
//! What the census cannot see is listed in A20 §2.8 of the Rigid spec book
//! (`docs/studies/a_double_dose_of_detail/`): runtime-generated MJCF, horizons
//! past 100 steps, derivatives, `step1`/`step2`, and more.

mod compare;
mod ours;
mod ratchet;

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use serde_json::Value;

fn census_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/census")
}

fn ids_in(dir: &Path, extension: &str) -> BTreeSet<String> {
    std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("read {}: {e}", dir.display()))
        .filter_map(|entry| {
            let name = entry.ok()?.file_name().into_string().ok()?;
            name.strip_suffix(extension)
                .filter(|id| *id != "meta")
                .map(str::to_string)
        })
        .collect()
}

fn read_json(path: &Path) -> Value {
    let text =
        std::fs::read_to_string(path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
    serde_json::from_str(&text).unwrap_or_else(|e| panic!("parse {}: {e}", path.display()))
}

fn list<T: std::fmt::Debug>(out: &mut String, what: &str, items: &[T]) {
    const SHOWN: usize = 10;
    if items.is_empty() {
        return;
    }
    let _ = writeln!(out, "  {what}: {}", items.len());
    for item in items.iter().take(SHOWN) {
        let _ = writeln!(out, "    {item:?}");
    }
    if items.len() > SHOWN {
        let _ = writeln!(out, "    … and {} more", items.len() - SHOWN);
    }
}

/// MuJoCo's `geom_rbound` and `geom_aabb` for the docs whose golden was
/// written before it held them (`assets/census/bounds.json`, written by
/// `scripts/gen_census_bounds.py` with the oracle `golden/meta.json` names,
/// checked on read).
struct Bounds(serde_json::Map<String, Value>);

impl Bounds {
    fn read(dir: &Path) -> Self {
        let file = read_json(&dir.join("bounds.json"));
        let meta = read_json(&dir.join("golden").join("meta.json"));
        assert_eq!(
            file["oracle"], meta["oracle"],
            "bounds.json and the golden name different oracles"
        );
        Self(file["docs"].as_object().expect("bounds.json docs").clone())
    }

    /// Puts the file's bounds for `doc` into its golden `mj`. A doc the file
    /// names must have a golden that loads and holds none; one it does not
    /// name is left as it is.
    fn fill(&self, doc: &str, mj: &mut Value) {
        let Some(entry) = self.0.get(doc) else {
            return;
        };
        let model = mj
            .get_mut("model")
            .and_then(Value::as_object_mut)
            .unwrap_or_else(|| panic!("bounds.json names {doc}, whose golden holds no model"));
        assert!(
            !model.contains_key("geom_rbound"),
            "bounds.json names {doc}, whose golden holds its bounds"
        );
        for f in ["geom_rbound", "geom_aabb"] {
            model.insert(f.to_string(), entry[f].clone());
        }
    }
}

/// MuJoCo's model fields the goldens written before Rigid-loading RL-12e
/// lack (`assets/census/fields.json`, written by
/// `scripts/gen_census_fields.py` with the oracle `golden/meta.json` names,
/// checked on read): the file names the fields once and gives each doc's
/// values in that order, and lists under `stops` the docs whose child died
/// while loading them in the run that wrote it.
struct Fields {
    names: Vec<String>,
    docs: serde_json::Map<String, Value>,
    stops: serde_json::Map<String, Value>,
}

impl Fields {
    fn read(dir: &Path) -> Self {
        let file = read_json(&dir.join("fields.json"));
        let meta = read_json(&dir.join("golden").join("meta.json"));
        assert_eq!(
            file["oracle"], meta["oracle"],
            "fields.json and the golden name different oracles"
        );
        let names = file["fields"]
            .as_array()
            .expect("fields.json fields")
            .iter()
            .map(|n| n.as_str().expect("a field's name").to_string())
            .collect();
        let object = |key: &str| {
            file[key]
                .as_object()
                .unwrap_or_else(|| panic!("fields.json {key}"))
                .clone()
        };
        Self {
            names,
            docs: object("docs"),
            stops: object("stops"),
        }
    }

    /// Puts the file's fields for `doc` into its golden `mj`. A doc the file
    /// gives fields for must have a golden that loads and holds none of them.
    /// A golden that loads and that the file gives none for must hold them
    /// all, unless the file lists it under `stops`.
    fn fill(&self, doc: &str, mj: &mut Value) {
        let loads = mj["status"] == "ok";
        let Some(model) = mj.get_mut("model").and_then(Value::as_object_mut) else {
            assert!(
                !loads && !self.docs.contains_key(doc),
                "fields.json: {doc}'s golden holds no model"
            );
            return;
        };
        let Some(values) = self.docs.get(doc) else {
            assert!(
                self.names.iter().all(|n| model.contains_key(n)) || self.stops.contains_key(doc),
                "{doc}: its golden lacks some of the fields, and fields.json gives none"
            );
            return;
        };
        assert!(loads, "fields.json names {doc}, whose golden does not load");
        let values = values.as_array().expect("fields.json: a doc's values");
        assert_eq!(
            values.len(),
            self.names.len(),
            "fields.json: {doc}'s values against its fields"
        );
        for (name, value) in self.names.iter().zip(values) {
            assert!(
                !model.contains_key(name),
                "fields.json names {doc}, whose golden holds {name}"
            );
            model.insert(name.clone(), value.clone());
        }
    }

    /// A doc listed under `stops` has none of the fields, so this crate must
    /// not load it: were it loaded, each field would be compared against none.
    fn check_stop(&self, doc: &str, record: &Value) {
        assert!(
            !self.stops.contains_key(doc) || record["status"] != "ok",
            "{doc}: fields.json lists it under stops, so it has none of the fields, and this crate loads it"
        );
    }
}

/// MuJoCo's flex hierarchy nodes (`flex_bvh_child`, `flex_bvh_depth`,
/// `flex_bvh_nodeid`) for the docs with `nflex > 0` whose golden was written
/// before Rigid-loading RL-12e2 (`assets/census/flex_bvh.json`, written by
/// `scripts/gen_census_flex_bvh.py` with the oracle `golden/meta.json` names,
/// checked on read). A pre-RL-12e2 golden with `nflex == 0` gets empty arrays.
struct FlexBvh {
    names: Vec<String>,
    docs: serde_json::Map<String, Value>,
    stops: serde_json::Map<String, Value>,
}

impl FlexBvh {
    const EXPECTED: [&str; 3] = ["flex_bvh_child", "flex_bvh_depth", "flex_bvh_nodeid"];

    fn read(dir: &Path) -> Self {
        let file = read_json(&dir.join("flex_bvh.json"));
        let meta = read_json(&dir.join("golden").join("meta.json"));
        assert_eq!(
            file["oracle"], meta["oracle"],
            "flex_bvh.json and the golden name different oracles"
        );
        let names: Vec<String> = file["fields"]
            .as_array()
            .expect("flex_bvh.json fields")
            .iter()
            .map(|n| n.as_str().expect("a field's name").to_string())
            .collect();
        assert_eq!(
            names,
            Self::EXPECTED,
            "flex_bvh.json fields against expected"
        );
        let object = |key: &str| {
            file[key]
                .as_object()
                .unwrap_or_else(|| panic!("flex_bvh.json {key}"))
                .clone()
        };
        Self {
            names,
            docs: object("docs"),
            stops: object("stops"),
        }
    }

    fn fill(&self, doc: &str, mj: &mut Value) {
        let loads = mj["status"] == "ok";
        let Some(model) = mj.get_mut("model").and_then(Value::as_object_mut) else {
            assert!(
                !loads && !self.docs.contains_key(doc) && !self.stops.contains_key(doc),
                "flex_bvh.json: {doc}'s golden holds no model"
            );
            return;
        };
        if model.get("nflex").and_then(Value::as_u64) == Some(0) {
            assert!(
                !self.docs.contains_key(doc) && !self.stops.contains_key(doc),
                "flex_bvh.json names {doc}, whose golden has nflex 0"
            );
            if !model.contains_key(&self.names[0]) {
                for name in &self.names {
                    assert!(
                        !model.contains_key(name),
                        "{doc}: its golden holds {name} without {}",
                        self.names[0]
                    );
                    model.insert(name.clone(), Value::Array(Vec::new()));
                }
            } else {
                assert!(
                    self.names.iter().all(|n| model.contains_key(n)),
                    "{doc}: its golden lacks some of the flex hierarchy fields"
                );
            }
            return;
        }
        let Some(values) = self.docs.get(doc) else {
            assert!(
                self.names.iter().all(|n| model.contains_key(n)) || self.stops.contains_key(doc),
                "{doc}: its golden lacks some of the flex hierarchy fields, and flex_bvh.json gives none"
            );
            return;
        };
        assert!(
            loads,
            "flex_bvh.json names {doc}, whose golden does not load"
        );
        assert!(
            !self.stops.contains_key(doc),
            "flex_bvh.json lists {doc} in both docs and stops"
        );
        let values = values.as_array().expect("flex_bvh.json: a doc's values");
        assert_eq!(
            values.len(),
            self.names.len(),
            "flex_bvh.json: {doc}'s values against its fields"
        );
        for (name, value) in self.names.iter().zip(values) {
            assert!(
                !model.contains_key(name),
                "flex_bvh.json names {doc}, whose golden holds {name}"
            );
            model.insert(name.clone(), value.clone());
        }
    }

    fn check_stop(&self, doc: &str, record: &Value) {
        assert!(
            !self.stops.contains_key(doc) || record["status"] != "ok",
            "{doc}: flex_bvh.json lists it under stops, so it has none of the fields, and this crate loads it"
        );
    }
}

#[test]
fn layer_e_parity_census() {
    let dir = census_dir();
    let docs = ids_in(&dir.join("docs"), ".xml");
    let golden = ids_in(&dir.join("golden"), ".json");
    let unpaired: Vec<&String> = docs.symmetric_difference(&golden).collect();
    assert!(
        unpaired.is_empty(),
        "census docs and golden must pair one to one; unpaired: {unpaired:?}"
    );

    let bounds = Bounds::read(&dir);
    let fields = Fields::read(&dir);
    let flex_bvh = FlexBvh::read(&dir);
    let mut got = BTreeMap::new();
    for doc in &golden {
        let xml_path = dir.join("docs").join(format!("{doc}.xml"));
        let xml = std::fs::read_to_string(&xml_path)
            .unwrap_or_else(|e| panic!("read {}: {e}", xml_path.display()));
        let mut mj = read_json(&dir.join("golden").join(format!("{doc}.json")));
        bounds.fill(doc, &mut mj);
        fields.fill(doc, &mut mj);
        flex_bvh.fill(doc, &mut mj);
        let record = ours::record(&xml);
        fields.check_stop(doc, &record);
        flex_bvh.check_stop(doc, &record);
        got.insert(doc.clone(), ratchet::verdict(&mj, &record));
    }

    let bless = std::env::var("CENSUS_BLESS").is_ok_and(|v| v == "1");
    let divergences = ratchet::read_divergence_ids(&dir.join("divergences.tsv"));
    let r = ratchet::ratchet(&got, &dir.join("verdicts.tsv"), &divergences, bless);

    let mut msg = format!("parity census: agree {} (floor {})\n", r.agree, r.floor);
    list(
        &mut msg,
        "improvements — record them with CENSUS_BLESS=1",
        &r.improvements,
    );
    list(
        &mut msg,
        "REGRESSIONS — never blessed; see the module doc",
        &r.regressions,
    );
    list(
        &mut msg,
        "class shifts of equal rank — bless if intended",
        &r.shifts,
    );
    list(&mut msg, "new docs — bless to add their rows", &r.new_docs);
    list(&mut msg, "rows with no golden doc", &r.missing);
    list(
        &mut msg,
        "divergence= docs whose class changed",
        &r.lost_divergences,
    );
    list(&mut msg, "notes the gate cannot accept", &r.bad_notes);
    list(&mut msg, "label shifts (not failures)", &r.label_shifts);
    if bless {
        assert!(
            !r.blocked(),
            "{msg}  (verdicts.tsv was rewritten without the failures above)"
        );
    } else {
        assert!(r.passes(), "{msg}");
        if !r.label_shifts.is_empty() {
            println!("{msg}");
        }
    }
}

/// Every census doc ours loads (the model loads and makes its data, as
/// [`ours::record`] takes it) sizes every per-joint, per-dof, per-body,
/// per-geom, per-site, per-tendon, per-actuator and per-sensor array to its
/// element count (sim-core's `short_arrays`; not the flex arrays): a flex's
/// vertex bodies and their joints once skipped some (ledger L63, measured on
/// 77 flex docs). A doc whose model loads and whose data is refused leaves
/// `dof_M0` alone short, and only when the joint layout or a range is
/// refused: the builder makes it only past those checks, as the derivations
/// that build a `Data` (ledger L319).
#[test]
fn every_loaded_census_doc_sizes_its_per_element_arrays() {
    let dir = census_dir().join("docs");
    let mut loaded = 0;
    let mut refused = 0;
    let mut short = Vec::new();
    for doc in ids_in(&dir, ".xml") {
        let path = dir.join(format!("{doc}.xml"));
        let xml = std::fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
        let Ok(Ok(model)) = std::panic::catch_unwind(|| sim_mjcf::load_model(&xml)) else {
            continue;
        };
        let (arrays, _) = sim_core::test_fixtures::checks::short_arrays(&model);
        let expected = if model.try_make_data().is_ok() {
            loaded += 1;
            Vec::new()
        } else {
            refused += 1;
            let skipped = model.check_joint_layout().is_err() || model.check_ranges().is_err();
            if skipped && model.nv > 0 {
                vec![format!("dof_M0 0/{}", model.nv)]
            } else {
                Vec::new()
            }
        };
        if arrays != expected {
            short.push((doc, arrays));
        }
    }
    assert!(loaded > 1000, "the census docs ours loads: {loaded}");
    assert!(
        refused > 0,
        "the census docs whose data ours refuses: {refused}"
    );
    let mut msg = format!(
        "{} of {} docs whose model loads leave arrays short\n",
        short.len(),
        loaded + refused
    );
    list(&mut msg, "short", &short);
    assert!(short.is_empty(), "{msg}");
}
