//! The census comparison: which quantities of our record differ from MuJoCo's.
//!
//! A float quantity differs when `max|ours − mj| / max(1, max|mj|)` exceeds
//! [`TOLERANCE`]; contacts and quaternions are compared on absolute
//! differences. A shape mismatch, a finite value where the other side is not,
//! or two different non-finite values always differ, and NaN equals NaN at
//! the same position. Some model fields are compared only where they act (a
//! joint's range only when it is limited, a geom's solver parameters only when
//! it collides, and so on). A geom's bounds are compared geom by geom, each on
//! its own scale, so a plane's 1e10 box does not hide another geom's
//! difference. Each block of per-element fields is compared where its sizing
//! count agrees (and cross-kind index or address fields where their target
//! kind's count agrees too); [`COUNT_FIELDS`] are compared after the element
//! blocks so an agreeing-field difference on a count-differing doc still sets
//! its verdict, and the hierarchy counts `nbvhstatic` and `nbvh` are compared
//! last (registry D-FUSESTATIC-BVH-COUNT).

use std::cmp::Ordering;
use std::collections::BTreeMap;

use serde_json::Value;

/// The census tolerance. Each doc's verdict rests on its largest difference,
/// and those leave the decade below and above this value nearly empty
/// (A20 §2.3 of the Rigid spec book).
pub const TOLERANCE: f64 = 1e-9;

/// Contacts closer to zero distance than this are compared only by count.
const ZERO_DISTANCE: f64 = 1e-12;

fn num(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().unwrap_or(f64::NAN),
        Value::String(s) => match s.as_str() {
            "inf" => f64::INFINITY,
            "-inf" => f64::NEG_INFINITY,
            _ => f64::NAN,
        },
        Value::Bool(b) => f64::from(u8::from(*b)),
        _ => f64::NAN,
    }
}

/// The shape and the flattened numbers of a nested array.
fn flatten(v: &Value) -> (Vec<usize>, Vec<f64>) {
    fn shape(v: &Value, out: &mut Vec<usize>) {
        if let Value::Array(a) = v {
            out.push(a.len());
            if let Some(first) = a.first() {
                shape(first, out);
            }
        }
    }
    fn walk(v: &Value, out: &mut Vec<f64>) {
        match v {
            Value::Array(a) => a.iter().for_each(|x| walk(x, out)),
            x => out.push(num(x)),
        }
    }
    let (mut s, mut d) = (Vec::new(), Vec::new());
    shape(v, &mut s);
    walk(v, &mut d);
    (s, d)
}

/// `|x − y|`, except that a finite value against a non-finite one, or two
/// different non-finite values, are infinitely far apart, and NaN equals NaN.
fn diff(x: f64, y: f64) -> f64 {
    if x.is_finite() && y.is_finite() {
        (x - y).abs()
    } else if (x.is_nan() && y.is_nan()) || x == y {
        0.0
    } else {
        f64::INFINITY
    }
}

/// The scaled difference of two quantities.
fn scaled(ours: &Value, mj: &Value) -> f64 {
    let (so, o) = flatten(ours);
    let (sm, m) = flatten(mj);
    if so != sm || o.len() != m.len() {
        return f64::INFINITY;
    }
    let (mut raw, mut scale) = (0.0_f64, 0.0_f64);
    for (x, y) in o.iter().zip(&m) {
        if x.is_finite() != y.is_finite() {
            return f64::INFINITY;
        }
        if x.is_finite() {
            raw = raw.max((x - y).abs());
            scale = scale.max(y.abs());
        } else if !(x.is_nan() && y.is_nan()) && x != y {
            return f64::INFINITY;
        }
    }
    raw / scale.max(1.0)
}

/// The largest difference between two lists of quaternions, each up to sign.
fn quat_scaled(ours: &Value, mj: &Value) -> f64 {
    let (_, o) = flatten(ours);
    let (_, m) = flatten(mj);
    if o.len() != m.len() || o.len() % 4 != 0 {
        return f64::INFINITY;
    }
    o.chunks(4).zip(m.chunks(4)).fold(0.0, |worst, (a, b)| {
        let minus = a
            .iter()
            .zip(b)
            .map(|(&x, &y)| diff(x, y))
            .fold(0.0, f64::max);
        let plus = a
            .iter()
            .zip(b)
            .map(|(&x, &y)| diff(x, -y))
            .fold(0.0, f64::max);
        worst.max(minus.min(plus))
    })
}

fn arr(v: &Value) -> &[Value] {
    v.as_array().map_or(&[], Vec::as_slice)
}

fn pick(v: &Value, idx: &[usize]) -> Value {
    let a = arr(v);
    Value::Array(
        idx.iter()
            .map(|&i| a.get(i).cloned().unwrap_or(Value::Null))
            .collect(),
    )
}

fn str_at(v: &Value, i: usize) -> &str {
    arr(v).get(i).and_then(Value::as_str).unwrap_or("")
}

fn int_at(v: &Value, i: usize) -> i64 {
    arr(v).get(i).and_then(Value::as_i64).unwrap_or(0)
}

/// The first `n` entries of row `i` of a list of rows.
fn row_head(v: &Value, i: usize, n: usize) -> Value {
    Value::Array(
        arr(arr(v).get(i).unwrap_or(&Value::Null))
            .iter()
            .take(n)
            .cloned()
            .collect(),
    )
}

/// Counts whose mismatch suppresses dynamics comparison (`ratchet::verdict`):
/// the state and trajectory arrays they size cannot be matched entry by entry,
/// while model blocks whose own sizing and target counts agree are still
/// compared ahead of them.
pub const COUNT_FIELDS: &[&str] = &[
    "nq",
    "nv",
    "nu",
    "na",
    "nbody",
    "ngeom",
    "njnt",
    "neq",
    "nsite",
    "ntendon",
    "nsensor",
    "nsensordata",
    "nflex",
    "nflexvert",
    "nflexedge",
    "nmocap",
];

/// Options compared exactly.
const OPTION_EXACT: &[&str] = &[
    "integrator",
    "solver",
    "iterations",
    "cone",
    "disableflags",
    "enableflags",
    "ls_iterations",
    "noslip_iterations",
    "ccd_iterations",
];

const OPTION_FLOATS: &[&str] = &[
    "timestep",
    "gravity",
    "tolerance",
    "impratio",
    "ls_tolerance",
    "noslip_tolerance",
    "density",
    "viscosity",
    "wind",
    "magnetic",
    "o_margin",
    "o_solref",
    "o_solimp",
    "o_friction",
    "ccd_tolerance",
    "sleep_tolerance",
    "meaninertia",
];

/// MuJoCo's sensor names and our `Debug` names, brought to one spelling.
fn sensor_name(t: &str) -> String {
    let t = t.replace('_', "").to_lowercase();
    match t.as_str() {
        "jointactuatorfrc" => "jointactfrc".to_string(),
        "tendonactuatorfrc" => "tendonactfrc".to_string(),
        _ => t,
    }
}

/// Collects the model fields that differ, in the census's order.
struct ModelDiff<'a> {
    ours: &'a Value,
    mj: &'a Value,
    fields: Vec<String>,
}

impl ModelDiff<'_> {
    fn exact(&mut self, f: &str) {
        if self.ours[f] != self.mj[f] {
            self.fields.push(f.to_string());
        }
    }

    fn close(&mut self, f: &str) {
        self.close_values(f, &self.ours[f], &self.mj[f]);
    }

    fn close_values(&mut self, f: &str, ours: &Value, mj: &Value) {
        if scaled(ours, mj) > TOLERANCE {
            self.fields.push(f.to_string());
        }
    }

    fn exact_at(&mut self, f: &str, idx: &[usize]) {
        if pick(&self.ours[f], idx) != pick(&self.mj[f], idx) {
            self.fields.push(f.to_string());
        }
    }

    fn close_at(&mut self, f: &str, idx: &[usize]) {
        self.close_values(f, &pick(&self.ours[f], idx), &pick(&self.mj[f], idx));
    }

    fn quat(&mut self, f: &str) {
        if quat_scaled(&self.ours[f], &self.mj[f]) > TOLERANCE {
            self.fields.push(f.to_string());
        }
    }

    /// Row by row, the first `len(i)` entries of each; the field is reported once.
    fn close_rows(&mut self, f: &str, n: usize, len: impl Fn(usize) -> usize) {
        let differs = (0..n).any(|i| {
            scaled(
                &row_head(&self.ours[f], i, len(i)),
                &row_head(&self.mj[f], i, len(i)),
            ) > TOLERANCE
        });
        if differs {
            self.fields.push(f.to_string());
        }
    }

    /// Entry by entry, each on its own scale; the field is reported once.
    fn close_each(&mut self, f: &str, n: usize) {
        let differs = (0..n)
            .any(|i| scaled(&pick(&self.ours[f], &[i]), &pick(&self.mj[f], &[i])) > TOLERANCE);
        if differs {
            self.fields.push(f.to_string());
        }
    }

    /// Indices `0..n` where `keep` holds of MuJoCo's model.
    fn where_mj(&self, n: usize, keep: impl Fn(&Value, usize) -> bool) -> Vec<usize> {
        (0..n).filter(|&i| keep(self.mj, i)).collect()
    }
}

/// The model fields that differ, first first.
pub fn model_diff(ours: &Value, mj: &Value) -> Vec<String> {
    let mut d = ModelDiff {
        ours,
        mj,
        fields: Vec::new(),
    };
    let same = |f: &str| ours[f] == mj[f];
    let same_len = |f: &str| arr(&ours[f]).len() == arr(&mj[f]).len();
    for f in OPTION_EXACT {
        d.exact(f);
    }
    for &f in OPTION_FLOATS {
        if f != "meaninertia" || same("nv") {
            d.close(f);
        }
    }
    let count = |f: &str| {
        mj[f]
            .as_u64()
            .and_then(|n| usize::try_from(n).ok())
            .unwrap_or(0)
    };
    let (nbody, njnt, ngeom, nu) = (count("nbody"), count("njnt"), count("ngeom"), count("nu"));
    let (ntendon, neq, nsensor) = (count("ntendon"), count("neq"), count("nsensor"));

    if same("nq") {
        d.close("qpos0");
        d.close("qpos_spring");
    }
    if same("nbody") {
        d.exact("body_parent");
        if same("nmocap") {
            d.exact("body_mocapid");
        }
        // A body's first joint, dof and geom, -1 for none: `gen_census_golden.py`
        // writes them since Rigid-loading RL-12e, as it writes every field below
        // marked "(RL-12e)", and the census fills them in from `fields.json` for
        // the goldens written before.
        if same("njnt") {
            d.exact("body_jntadr");
        }
        if same("nv") {
            d.exact("body_dofadr");
        }
        if same("ngeom") {
            d.exact("body_geomadr");
        }
        d.close("body_pos");
        d.quat("body_quat");
        d.close("body_mass");
        let mass = |v: &Value, b: usize| arr(&v["body_mass"]).get(b).map_or(0.0, num);
        let massive: Vec<usize> = (0..nbody)
            .filter(|&b| mass(mj, b) > 1e-15 || mass(ours, b) > 1e-15)
            .collect();
        d.close_at("body_ipos", &massive);
        d.close("body_I");
        d.close("body_gravcomp");
    }

    if same("njnt") {
        d.exact("jnt_type");
        if same("nbody") {
            d.exact("jnt_body");
        }
        if same("nq") {
            d.exact("jnt_qposadr");
        }
        if same("nv") {
            d.exact("jnt_dofadr");
        }
        let hinge_slide = d.where_mj(njnt, |m, j| {
            matches!(str_at(&m["jnt_type"], j), "Hinge" | "Slide")
        });
        let with_anchor = d.where_mj(njnt, |m, j| {
            matches!(str_at(&m["jnt_type"], j), "Hinge" | "Slide" | "Ball")
        });
        d.close_at("jnt_pos", &with_anchor);
        d.close_at("jnt_axis", &hinge_slide);
        d.exact("jnt_limited");
        let limited = d.where_mj(njnt, |m, j| int_at(&m["jnt_limited"], j) != 0);
        for f in ["jnt_range", "jnt_margin", "jnt_solref", "jnt_solimp"] {
            d.close_at(f, &limited);
        }
        d.close("jnt_stiffness");
        d.exact("jnt_actgravcomp");
    }

    if same("nv") {
        if same("nbody") {
            d.exact("dof_body");
        }
        for f in ["dof_damping", "dof_armature", "dof_frictionloss"] {
            d.close(f);
        }
        let ndof = arr(&mj["dof_frictionloss"]).len();
        let frictional = d.where_mj(ndof, |m, i| num(&arr(&m["dof_frictionloss"])[i]) > 0.0);
        d.close_at("dof_solref", &frictional);
        d.close_at("dof_solimp", &frictional);
    }

    if same("ngeom") {
        d.exact("geom_type");
        if same("nbody") {
            d.exact("geom_body");
        }
        // A geom's mesh or height field, -1 for none (RL-12e).
        let geom_data_targets = d.where_mj(ngeom, |m, g| match str_at(&m["geom_type"], g) {
            "Hfield" => same("nhfield"),
            "Mesh" | "Sdf" => same_len("mesh_bvhadr"),
            _ => true,
        });
        d.exact_at("geom_dataid", &geom_data_targets);
        d.close("geom_pos");
        d.quat("geom_quat");
        // A height field's three since Rigid-loading PR RL-11b: its asset's
        // half-extents and a quarter of its top plus half its base.
        d.close_rows("geom_size", ngeom, |g| match str_at(&mj["geom_type"], g) {
            "Capsule" | "Cylinder" => 2,
            _ => 3,
        });
        // A geom's bounds, each geom on its own scale, as a plane's box reaches
        // 1e10. `gen_census_golden.py` writes them since Rigid-loading PR RL-9b3,
        // and the census fills them in from `bounds.json` for the goldens written
        // before; a golden without them reads as a difference.
        d.close_each("geom_rbound", ngeom);
        d.close_rows("geom_aabb", ngeom, |_| 6);
        let colliding = d.where_mj(ngeom, |m, g| {
            int_at(&m["geom_contype"], g) != 0 || int_at(&m["geom_conaffinity"], g) != 0
        });
        d.exact("geom_contype");
        d.exact("geom_conaffinity");
        for f in ["geom_condim", "geom_priority"] {
            d.exact_at(f, &colliding);
        }
        for f in [
            "geom_friction",
            "geom_margin",
            "geom_gap",
            "geom_solmix",
            "geom_solref",
            "geom_solimp",
        ] {
            d.close_at(f, &colliding);
        }
    }

    // The contact pairs: each one's dimension, geoms and parameters (RL-12e).
    d.exact("npair");
    if same("npair") {
        d.exact("pair_dim");
        if same("ngeom") {
            d.exact("pair_geom1");
            d.exact("pair_geom2");
        }
        for f in [
            "pair_friction",
            "pair_solref",
            "pair_solreffriction",
            "pair_solimp",
            "pair_margin",
            "pair_gap",
        ] {
            d.close(f);
        }
    }
    // Each height field's sizes and heights, each field on its own scale
    // (RL-12e).
    d.exact("nhfield");
    if same("nhfield") {
        let nhfield = count("nhfield");
        d.exact("hfield_nrow");
        d.exact("hfield_ncol");
        d.close_rows("hfield_size", nhfield, |_| 4);
        d.close_each("hfield_heights", nhfield);
    }

    if same("nu") {
        for f in [
            "actuator_trntype",
            "actuator_dyntype",
            "actuator_gaintype",
            "actuator_biastype",
        ] {
            d.exact(f);
        }
        let trn_targets = d.where_mj(nu, |m, i| match str_at(&m["actuator_trntype"], i) {
            "Joint" | "JointInParent" => same("njnt"),
            "Tendon" => same("ntendon"),
            "Site" | "SliderCrank" => same("nsite"),
            "Body" => same("nbody"),
            _ => true,
        });
        d.exact_at("actuator_trnid", &trn_targets);
        for f in [
            "actuator_actlimited",
            "actuator_actearly",
            "actuator_actnum",
            "actuator_nsample",
        ] {
            d.exact(f);
        }
        for f in [
            "actuator_gear",
            "actuator_ctrlrange",
            "actuator_forcerange",
            "actuator_delay",
        ] {
            d.close(f);
        }
        // An actuator's first activation, -1 for none, and its control and force
        // ranges as stored, limited or not, with whether each is limited
        // (RL-12e): the golden's `actuator_ctrlrange` and `actuator_forcerange`
        // above are the bounds the forward pass clamps to.
        if same("na") {
            d.exact("actuator_actadr");
        }
        for f in ["actuator_ctrllimited", "actuator_forcelimited"] {
            d.exact(f);
        }
        d.close("actuator_ctrlrange_stored");
        d.close("actuator_forcerange_stored");
        let stateful = d.where_mj(nu, |m, i| str_at(&m["actuator_dyntype"], i) != "None");
        d.close_at("actuator_dynprm", &stateful);
        let params_used = |kind: &str| match kind {
            "Fixed" => 1,
            "Affine" => 3,
            "None" => 0,
            _ => 9,
        };
        d.close_rows("actuator_gainprm", nu, |i| {
            params_used(str_at(&mj["actuator_gaintype"], i))
        });
        d.close_rows("actuator_biasprm", nu, |i| {
            params_used(str_at(&mj["actuator_biastype"], i))
        });
        // Every activation range, limited or not: MuJoCo's as stored, as this
        // crate stores it since Rigid-loading RL-12c3 (before it, only where
        // limited).
        d.close("actuator_actrange");
        // Every actuator's length range: MuJoCo's compiler computes a muscle's
        // and keeps the rest as written or (0, 0), as this crate's loader does
        // since Rigid-loading PR RL-11a (before it, every actuator took its
        // joint's or tendon's range, so only the muscles' were compared).
        d.close("actuator_lengthrange");
        // Every actuator's, each on its own scale: MuJoCo's compiler computes it
        // for each, as sim-core does (before RL-12e, only the muscles' were
        // compared).
        d.close_each("actuator_acc0", nu);
    }

    if same("ntendon") {
        d.exact("tendon_limited");
        d.exact("tendon_num");
        let tendon_limited = d.where_mj(ntendon, |m, i| int_at(&m["tendon_limited"], i) != 0);
        for f in [
            "tendon_range",
            "tendon_margin",
            "tendon_solref_lim",
            "tendon_solimp_lim",
        ] {
            d.close_at(f, &tendon_limited);
        }
        for f in [
            "tendon_stiffness",
            "tendon_damping",
            "tendon_lengthspring",
            "tendon_frictionloss",
            "tendon_length0",
        ] {
            d.close(f);
        }
    }
    // Each tendon's wraps, each wrap's parameter on its own scale: a geom
    // wrap's is its side site (RL-12e).
    d.exact("nwrap");
    if same("nwrap") {
        let nwrap = count("nwrap");
        d.exact("wrap_type");
        let wrap_targets = d.where_mj(nwrap, |m, i| match str_at(&m["wrap_type"], i) {
            "Joint" => same("njnt"),
            "Geom" => same("ngeom"),
            "Site" => same("nsite"),
            _ => true,
        });
        d.exact_at("wrap_objid", &wrap_targets);
        let wrap_prms = d.where_mj(nwrap, |m, i| {
            str_at(&m["wrap_type"], i) != "Geom" || same("nsite")
        });
        let prm_differs = wrap_prms.iter().any(|&i| {
            scaled(&pick(&ours["wrap_prm"], &[i]), &pick(&mj["wrap_prm"], &[i])) > TOLERANCE
        });
        if prm_differs {
            d.fields.push("wrap_prm".to_string());
        }
    }

    if same("neq") {
        d.exact("eq_type");
        let eq_targets = d.where_mj(neq, |m, e| match str_at(&m["eq_type"], e) {
            "Connect" | "Weld" => same("nbody") && same("nsite"),
            "Joint" => same("njnt"),
            "Tendon" => same("ntendon"),
            "Distance" => same("ngeom"),
            "Flex" | "FlexVert" => same("nflex"),
            _ => true,
        });
        d.exact_at("eq_obj1id", &eq_targets);
        d.exact_at("eq_obj2id", &eq_targets);
        d.exact("eq_active");
        let eq_data_differs = (0..neq).any(|e| {
            let n = match str_at(&mj["eq_type"], e) {
                "Connect" => 6,
                "Joint" | "Tendon" => 5,
                "Distance" => 1,
                "Flex" | "FlexVert" => 0,
                _ => 11,
            };
            scaled(
                &row_head(&ours["eq_data"], e, n),
                &row_head(&mj["eq_data"], e, n),
            ) > TOLERANCE
        });
        if eq_data_differs {
            d.fields.push("eq_data".to_string());
        }
        d.close("eq_solref");
        d.close("eq_solimp");
    }

    if same("nsensor") {
        let sensor_names = |v: &Value| {
            arr(&v["sensor_type"])
                .iter()
                .map(|t| sensor_name(t.as_str().unwrap_or("")))
                .collect::<Vec<_>>()
        };
        if sensor_names(ours) != sensor_names(mj) {
            d.fields.push("sensor_type".to_string());
        }
        d.exact("sensor_dim");
        if same("nsensordata") {
            d.exact("sensor_adr");
        }
        // Every sensor's, the none of a clock and of a user sensor naming no
        // object too (ledger L521), where its target kind's count agrees.
        let sensor_targets = d.where_mj(nsensor, |m, i| {
            int_at(&ours["sensor_objid"], i) < 0
                || int_at(&m["sensor_objid"], i) < 0
                || match sensor_name(str_at(&m["sensor_type"], i)).as_str() {
                    "jointpos" | "jointvel" | "jointlimitpos" | "jointlimitvel"
                    | "jointlimitfrc" | "jointactfrc" | "ballquat" | "ballangvel" => same("njnt"),
                    "tendonpos" | "tendonvel" | "tendonlimitpos" | "tendonlimitvel"
                    | "tendonlimitfrc" | "tendonactfrc" => same("ntendon"),
                    "actuatorpos" | "actuatorvel" | "actuatorfrc" => same("nu"),
                    "touch" | "accelerometer" | "velocimeter" | "gyro" | "force" | "torque"
                    | "magnetometer" | "rangefinder" | "camprojection" => same("nsite"),
                    "subtreecom" | "subtreelinvel" | "subtreeangmom" => same("nbody"),
                    "geomdist" | "geomnormal" | "geomfromto" => same("nbody") && same("ngeom"),
                    "tactile" => same_len("mesh_bvhadr"),
                    "clock" | "epotential" | "ekinetic" => true,
                    "user" | "plugin" => {
                        same("nbody")
                            && same("njnt")
                            && same("ngeom")
                            && same("nsite")
                            && same("ntendon")
                            && same("nu")
                            && same("nflex")
                            && same("npair")
                            && same("neq")
                            && same("nhfield")
                            && same_len("mesh_bvhadr")
                    }
                    _ => same("nbody") && same("ngeom") && same("nsite"),
                }
        });
        d.exact_at("sensor_objid", &sensor_targets);
        d.exact("sensor_nsample");
        for f in ["sensor_cutoff", "sensor_delay", "sensor_noise"] {
            d.close(f);
        }
    }
    if same("nflex") {
        for f in ["flex_dim", "flex_vertnum", "flex_edgenum", "flex_elemnum"] {
            d.exact(f);
        }
    }
    if same("nflexvert") && same("nbody") {
        d.exact("flexvert_bodyid");
    }

    // The bounding-volume hierarchies (RL-12e): each body's nodes whole, each
    // on its own scale, but a node's geom only at a leaf: MuJoCo 3.5.0's
    // midphase takes a leaf by its children and uses a node's geom only there
    // (`engine_collision_driver.c:673-698`), and under fusestatic a fused
    // parent's inner nodes hold stale ids (registry D-FUSESTATIC-BVH-NODEID).
    if same("nbody") && same("ngeom") {
        for f in [
            "body_bvhadr",
            "body_bvhnum",
            "body_bvh_child",
            "body_bvh_depth",
        ] {
            d.exact(f);
        }
        let body_nodes = arr(&mj["body_bvh_child"]).len();
        let leaves = d.where_mj(body_nodes, |m, i| {
            arr(&arr(&m["body_bvh_child"])[i])
                .iter()
                .all(|c| c.as_i64() == Some(-1))
        });
        d.exact_at("body_bvh_nodeid", &leaves);
        d.close_rows("body_bvh_aabb", body_nodes, |_| 6);
    }
    if same("nbody") && same("ngeom") {
        d.exact("mesh_bvhadr");
    }
    d.exact("mesh_bvhnum");
    if same("nflex") {
        if same("nbody") && same("ngeom") && same_len("mesh_bvhadr") {
            d.exact("flex_bvhadr");
        }
        for f in [
            "flex_bvhnum",
            "flex_bvh_child",
            "flex_bvh_depth",
            "flex_bvh_nodeid",
            "nbvhdynamic",
        ] {
            d.exact(f);
        }
    }
    for f in COUNT_FIELDS {
        d.exact(f);
    }
    // Last (RL-12e), so that a doc whose counts differ is compared in every
    // field above: under fusestatic MuJoCo 3.5.0 counts more static nodes
    // than it makes (registry D-FUSESTATIC-BVH-COUNT).
    d.exact("nbvhstatic");
    d.exact("nbvh");
    d.fields
}

/// The `forward` quantities in MuJoCo's pipeline order; the first that
/// differs names a dump's verdict. `con_zero` (the count of zero-distance
/// contacts) is checked last.
const PIPELINE_ORDER: &[&str] = &[
    "time",
    "qpos",
    "qvel",
    "act",
    "xpos",
    "xquat",
    "qM",
    "ncon",
    "con_pairs",
    "con_dist",
    "con_pos",
    "con_normal",
    "con_frame",
    "nefc",
    "efc_counts",
    "qfrc_bias",
    "qfrc_passive",
    "qfrc_actuator",
    "qacc_smooth",
    "qfrc_constraint",
    "qacc",
    "sensordata",
    "con_zero",
];

/// A contact's side: a geom (`'g'`, its id), a flex vertex (`'v'`, its id
/// among every flex's), a flex element (`'e'`, its flex, its id in that
/// flex) or none (`'-'`).
type Side = (char, i64, i64);

/// A contact's two sides, sorted, so the pair matches whichever side lists
/// it first.
type PairKey = Vec<Side>;

/// Both lists hold each side's geom, then each side's flex vertex, the
/// distance, position and frame, then each side's flex and each side's
/// element (-1 where a side has none), MuJoCo's golden's layout; a golden
/// written before the flex and element entries ends at the frame, and holds
/// no flex contact. Returns the key and whether sorting swapped the sides.
fn pair_key(c: &[Value]) -> (PairKey, bool) {
    let at = |i: usize| c.get(i).and_then(Value::as_i64).unwrap_or(-1);
    let side = |k: usize| -> Side {
        let (geom, vertex, flex, elem) = (at(k), at(2 + k), at(9 + k), at(11 + k));
        if geom >= 0 {
            ('g', geom, -1)
        } else if vertex >= 0 {
            ('v', vertex, -1)
        } else if elem >= 0 {
            ('e', flex, elem)
        } else {
            ('-', -1, -1)
        }
    };
    let sides = vec![side(0), side(1)];
    let mut key = sides.clone();
    key.sort_unstable();
    let swapped = key != sides;
    (key, swapped)
}

fn vec3(v: &Value) -> [f64; 3] {
    let a = arr(v);
    let at = |i: usize| a.get(i).map_or(f64::NAN, num);
    [at(0), at(1), at(2)]
}

fn max_abs_diff(a: [f64; 3], b: [f64; 3], sign: f64) -> f64 {
    (0..3).map(|i| diff(a[i], sign * b[i])).fold(0.0, f64::max)
}

type Grouped<'a> = BTreeMap<PairKey, Vec<(&'a [Value], bool)>>;

fn group<'a>(contacts: &[&'a [Value]]) -> Grouped<'a> {
    let mut g: Grouped<'a> = BTreeMap::new();
    for c in contacts {
        let (key, swapped) = pair_key(c);
        g.entry(key).or_default().push((c, swapped));
    }
    g
}

/// Contacts as multisets keyed by object pair: within a pair each of
/// MuJoCo's contacts is matched to our nearest one by position. A normal is
/// compared after undoing a swap; a tangent up to sign.
fn contact_diffs(ours: &[&[Value]], mj: &[&[Value]], out: &mut Vec<(&'static str, f64)>) {
    let (go, gm) = (group(ours), group(mj));
    let counts = |g: &Grouped<'_>| {
        g.iter()
            .map(|(k, v)| (k.clone(), v.len()))
            .collect::<Vec<_>>()
    };
    if counts(&go) != counts(&gm) {
        out.push(("con_pairs", f64::INFINITY));
        return;
    }
    let (mut dist, mut pos, mut normal, mut frame) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    for (key, mine) in &gm {
        let mut candidates = go[key].clone();
        for &(cm, swapped_m) in mine {
            let pm = vec3(&cm[5]);
            let nearest = (0..candidates.len())
                .min_by(|&x, &y| {
                    let dx = max_abs_diff(vec3(&candidates[x].0[5]), pm, 1.0);
                    let dy = max_abs_diff(vec3(&candidates[y].0[5]), pm, 1.0);
                    dx.partial_cmp(&dy).unwrap_or(Ordering::Equal)
                })
                .unwrap_or(0);
            let (co, swapped_o) = candidates.remove(nearest);
            dist = dist.max(diff(num(&co[4]), num(&cm[4])));
            pos = pos.max(max_abs_diff(vec3(&co[5]), pm, 1.0));
            let flip = |swapped: bool| if swapped { -1.0 } else { 1.0 };
            let no = vec3(&co[6]).map(|x| x * flip(swapped_o));
            let nm = vec3(&cm[6]).map(|x| x * flip(swapped_m));
            normal = normal.max(max_abs_diff(no, nm, 1.0));
            for k in [7, 8] {
                let (to, tm) = (vec3(&co[k]), vec3(&cm[k]));
                frame = frame.max(max_abs_diff(to, tm, 1.0).min(max_abs_diff(to, tm, -1.0)));
            }
        }
    }
    out.extend([
        ("con_dist", dist),
        ("con_pos", pos),
        ("con_normal", normal),
        ("con_frame", frame),
    ]);
}

/// Constraint-row counts by kind. The golden already merges MuJoCo's two
/// friction-loss kinds.
fn row_counts(c: &Value) -> BTreeMap<String, i64> {
    let mut out = BTreeMap::new();
    if let Value::Object(o) = c {
        for (k, v) in o {
            *out.entry(k.clone()).or_insert(0) += v.as_i64().unwrap_or(0);
        }
    }
    out
}

fn nonzero_contacts(dump: &Value) -> Vec<&[Value]> {
    arr(&dump["con"])
        .iter()
        .filter_map(Value::as_array)
        .map(Vec::as_slice)
        .filter(|c| {
            // A NaN distance is not zero: it is compared with the other side's.
            let d = c.get(4).map_or(0.0, num).abs();
            d > ZERO_DISTANCE || d.is_nan()
        })
        .collect()
}

/// The quantities of a `forward` dump that differ, in pipeline order.
pub fn dump_diff(ours: &Value, mj: &Value) -> Vec<&'static str> {
    if ours.get("err").is_some() {
        return vec!["ours_err"];
    }
    let mut q: Vec<(&'static str, f64)> = Vec::new();
    for f in ["time", "qpos", "qvel", "act", "xpos"] {
        q.push((f, scaled(&ours[f], &mj[f])));
    }
    q.push(("xquat", quat_scaled(&ours["xquat"], &mj["xquat"])));
    let qm = if ours["qM_full"] == mj["qM_full"] {
        scaled(&ours["qM"], &mj["qM"])
    } else {
        f64::INFINITY
    };
    q.push(("qM", qm));
    let (co, cm) = (nonzero_contacts(ours), nonzero_contacts(mj));
    let zero_o = arr(&ours["con"]).len() - co.len();
    let zero_m = arr(&mj["con"]).len() - cm.len();
    q.push((
        "con_zero",
        if zero_o == zero_m { 0.0 } else { f64::INFINITY },
    ));
    if co.len() == cm.len() {
        q.push(("ncon", 0.0));
        contact_diffs(&co, &cm, &mut q);
    } else {
        q.push(("ncon", f64::INFINITY));
    }
    q.push((
        "nefc",
        if ours["nefc"] == mj["nefc"] {
            0.0
        } else {
            f64::INFINITY
        },
    ));
    let rows_agree = row_counts(&ours["efc_counts"]) == row_counts(&mj["efc_counts"]);
    q.push(("efc_counts", if rows_agree { 0.0 } else { f64::INFINITY }));
    for f in [
        "qfrc_bias",
        "qfrc_passive",
        "qfrc_actuator",
        "qacc_smooth",
        "qfrc_constraint",
        "qacc",
        "sensordata",
    ] {
        q.push((f, scaled(&ours[f], &mj[f])));
    }
    PIPELINE_ORDER
        .iter()
        .copied()
        .filter(|f| q.iter().any(|(k, v)| k == f && *v > TOLERANCE))
        .collect()
}

/// Whether qpos, qvel, act or time differ after our step `k_ours` and
/// MuJoCo's checkpoint `k_mj` (both 0-based indices into their trajectories).
pub fn state_differs(ours: &Value, mj: &Value, k_ours: usize, k_mj: usize) -> bool {
    ["q", "v", "a", "t"].iter().any(|x| {
        match (arr(&ours[*x]).get(k_ours), arr(&mj[*x]).get(k_mj)) {
            (Some(a), Some(b)) => scaled(a, b) > TOLERANCE,
            _ => true,
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// A model compares each geom's bounds on its own scale: a sphere's 1e6
    /// radius does not hide a 1e-6 difference in a box's, nor a plane's 1e10
    /// box one in the box's box, which one scale for the field would.
    #[test]
    fn a_geoms_bounds_are_compared_geom_by_geom() {
        let model = |rbound: f64, half: f64| {
            json!({
                "ngeom": 3,
                "geom_type": ["Plane", "Box", "Sphere"],
                "body_quat": [],
                "geom_quat": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
                "geom_rbound": [0.0, rbound, 1e6],
                "geom_aabb": [
                    [0.0, 0.0, -5e9, 1e10, 1e10, 5e9],
                    [0.0, 0.0, 0.0, half, 0.5, 0.5],
                    [0.0, 0.0, 0.0, 1e6, 1e6, 1e6],
                ],
            })
        };
        let mj = model(0.5, 0.5);
        assert_eq!(model_diff(&mj, &mj), Vec::<String>::new());
        assert_eq!(model_diff(&model(0.500_001, 0.5), &mj), ["geom_rbound"]);
        assert_eq!(model_diff(&model(0.5, 0.500_001), &mj), ["geom_aabb"]);
    }

    /// Two of each, one small and one large: a difference of 1e-6 in the
    /// small one is reported, though it is 1e-12 of the large one.
    #[test]
    fn each_height_field_wrap_body_node_and_acc0_is_compared_on_its_own_scale() {
        let mj = json!({
            "body_quat": [],
            "geom_quat": [],
            "nhfield": 2,
            "hfield_size": [[0.5, 0.5, 0.5, 0.5], [1e6, 1e6, 1e6, 1e6]],
            "hfield_heights": [[0.5, 0.5], [1e6, 1e6]],
            "nwrap": 2,
            "wrap_prm": [0.5, 1e6],
            "body_bvh_child": [[-1, -1], [-1, -1]],
            "body_bvh_aabb": [[0.5, 0.5, 0.5, 0.5, 0.5, 0.5], [1e6, 1e6, 1e6, 1e6, 1e6, 1e6]],
            "nu": 2,
            "actuator_acc0": [0.5, 1e6],
        });
        fn nudge(v: &mut Value) {
            match v {
                Value::Array(a) => nudge(&mut a[0]),
                _ => *v = json!(v.as_f64().expect("a number") + 1e-6),
            }
        }
        assert_eq!(model_diff(&mj, &mj), Vec::<String>::new());
        for f in [
            "hfield_size",
            "hfield_heights",
            "wrap_prm",
            "body_bvh_aabb",
            "actuator_acc0",
        ] {
            let mut ours = mj.clone();
            nudge(&mut ours[f]);
            assert_eq!(model_diff(&ours, &mj), [f]);
        }
    }

    /// Each flex's hierarchy nodes (`flex_bvh_child`, `flex_bvh_depth`,
    /// `flex_bvh_nodeid`) are compared exactly, inner nodes and leaves alike.
    #[test]
    fn each_flex_hierarchy_node_field_is_compared() {
        let mj = json!({
            "body_quat": [],
            "geom_quat": [],
            "nflex": 1,
            "flex_bvhadr": [0],
            "flex_bvhnum": [3],
            "flex_bvh_child": [[1, 2], [-1, -1], [-1, -1]],
            "flex_bvh_depth": [0, 1, 1],
            "flex_bvh_nodeid": [-1, 0, 1],
        });
        assert_eq!(model_diff(&mj, &mj), Vec::<String>::new());
        for (field, wrong) in [
            ("flex_bvh_child", json!([[2, 1], [-1, -1], [-1, -1]])),
            ("flex_bvh_depth", json!([0, 2, 1])),
            ("flex_bvh_nodeid", json!([0, 0, 1])),
            ("flex_bvh_nodeid", json!([-1, 1, 0])),
        ] {
            let mut ours = mj.clone();
            ours[field] = wrong;
            assert_eq!(model_diff(&ours, &mj), [field]);
        }
    }

    /// When a model count differs, arrays sized or indexed by that count are
    /// skipped without panicking in either length direction, while agreeing
    /// subsystems are still compared ahead of `COUNT_FIELDS` so a regression in
    /// one shifts the doc's first differing field (ledger L543).
    #[test]
    fn a_count_difference_still_compares_agreeing_model_fields() {
        let mj: Value = serde_json::from_str(
            r#"{
            "nq": 1, "nv": 1, "nu": 1, "na": 0, "nbody": 2, "ngeom": 2,
            "njnt": 1, "neq": 1, "nsite": 1, "ntendon": 1, "nsensor": 1,
            "nsensordata": 1, "nflex": 1, "nflexvert": 2, "nflexedge": 1, "nmocap": 0,
            "qpos0": [0.0], "qpos_spring": [0.0],
            "body_parent": [0, 0], "body_mocapid": [-1, -1],
            "body_jntadr": [-1, 0], "body_dofadr": [-1, 0], "body_geomadr": [0, 1],
            "body_pos": [[0.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            "body_quat": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
            "body_mass": [0.0, 1.0],
            "body_ipos": [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            "body_I": [[0,0,0,0,0,0,0,0,0], [0.1,0,0,0,0.1,0,0,0,0.1]],
            "body_gravcomp": [0.0, 0.0],
            "jnt_type": ["Hinge"], "jnt_body": [1], "jnt_qposadr": [0], "jnt_dofadr": [0],
            "jnt_pos": [[0.0, 0.0, 0.0]], "jnt_axis": [[0.0, 1.0, 0.0]],
            "jnt_limited": [1], "jnt_range": [[-1.0, 1.0]], "jnt_margin": [0.0],
            "jnt_solref": [[0.02, 1.0]], "jnt_solimp": [[0.9, 0.95, 0.001, 0.5, 2.0]],
            "jnt_stiffness": [2.0], "jnt_actgravcomp": [0],
            "dof_body": [1], "dof_damping": [0.1], "dof_armature": [0.0],
            "dof_frictionloss": [0.5], "dof_solref": [[0.02, 1.0]],
            "dof_solimp": [[0.9, 0.95, 0.001, 0.5, 2.0]],
            "geom_type": ["Sphere", "Box"], "geom_body": [0, 1], "geom_dataid": [-1, -1],
            "geom_pos": [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            "geom_quat": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
            "geom_size": [[0.1, 0.0, 0.0], [0.2, 0.2, 0.2]],
            "geom_rbound": [0.1, 0.35],
            "geom_aabb": [[0.0, 0.0, 0.0, 0.1, 0.1, 0.1], [0.0, 0.0, 0.0, 0.2, 0.2, 0.2]],
            "geom_contype": [1, 1], "geom_conaffinity": [1, 1],
            "geom_condim": [3, 3], "geom_priority": [0, 0],
            "geom_friction": [[1.0, 0.005, 0.0001], [1.0, 0.005, 0.0001]],
            "geom_margin": [0.0, 0.0], "geom_gap": [0.0, 0.0], "geom_solmix": [1.0, 1.0],
            "geom_solref": [[0.02, 1.0], [0.02, 1.0]],
            "geom_solimp": [[0.9, 0.95, 0.001, 0.5, 2.0], [0.9, 0.95, 0.001, 0.5, 2.0]],
            "npair": 1, "pair_dim": [3], "pair_geom1": [0], "pair_geom2": [1],
            "pair_friction": [[1.0, 1.0, 0.005, 0.0001, 0.0001]],
            "pair_solref": [[0.02, 1.0]], "pair_solreffriction": [[0.0, 0.0]],
            "pair_solimp": [[0.9, 0.95, 0.001, 0.5, 2.0]],
            "pair_margin": [0.0], "pair_gap": [0.0], "nhfield": 0,
            "actuator_trntype": ["Joint"], "actuator_dyntype": ["None"],
            "actuator_gaintype": ["Fixed"], "actuator_biastype": ["None"],
            "actuator_trnid": [0], "actuator_actlimited": [0], "actuator_actearly": [0],
            "actuator_actnum": [0], "actuator_nsample": [0],
            "actuator_gear": [[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            "actuator_ctrlrange": [[-1.0, 1.0]], "actuator_forcerange": [[-10.0, 10.0]],
            "actuator_delay": [0.0], "actuator_actadr": [-1],
            "actuator_ctrllimited": [1], "actuator_forcelimited": [1],
            "actuator_ctrlrange_stored": [[-1.0, 1.0]],
            "actuator_forcerange_stored": [[-10.0, 10.0]],
            "actuator_dynprm": [[1,0,0,0,0,0,0,0,0,0]],
            "actuator_gainprm": [[1,0,0,0,0,0,0,0,0]],
            "actuator_biasprm": [[0,0,0,0,0,0,0,0,0]],
            "actuator_actrange": [[0.0, 0.0]], "actuator_lengthrange": [[0.0, 0.0]],
            "actuator_acc0": [1.0],
            "tendon_limited": [0], "tendon_num": [1], "tendon_range": [[0.0, 0.0]],
            "tendon_margin": [0.0], "tendon_solref_lim": [[0.02, 1.0]],
            "tendon_solimp_lim": [[0.9, 0.95, 0.001, 0.5, 2.0]],
            "tendon_stiffness": [0.0], "tendon_damping": [0.0],
            "tendon_lengthspring": [[0.0, 0.0]], "tendon_frictionloss": [0.0],
            "tendon_length0": [0.5],
            "nwrap": 1, "wrap_type": ["Joint"], "wrap_objid": [0], "wrap_prm": [1.0],
            "eq_type": ["Connect"], "eq_obj1id": [0], "eq_obj2id": [1], "eq_active": [1],
            "eq_data": [[0,0,0,0,0,0,0,0,0,0,0]], "eq_solref": [[0.02, 1.0]],
            "eq_solimp": [[0.9, 0.95, 0.001, 0.5, 2.0]],
            "sensor_type": ["jointpos"], "sensor_dim": [1], "sensor_adr": [0],
            "sensor_objid": [0], "sensor_nsample": [0], "sensor_cutoff": [0.0],
            "sensor_delay": [0.0], "sensor_noise": [0.0],
            "flex_dim": [2], "flex_vertnum": [2], "flex_edgenum": [1], "flex_elemnum": [1],
            "flexvert_bodyid": [0, 1],
            "body_bvhadr": [0, 1], "body_bvhnum": [1, 1],
            "body_bvh_child": [[-1, -1], [-1, -1]], "body_bvh_depth": [0, 0],
            "body_bvh_nodeid": [0, 1],
            "body_bvh_aabb": [[0.0, 0.0, 0.0, 0.1, 0.1, 0.1], [0.0, 0.0, 0.0, 0.2, 0.2, 0.2]],
            "mesh_bvhadr": [2], "mesh_bvhnum": [1],
            "flex_bvhadr": [3], "flex_bvhnum": [1], "flex_bvh_child": [[-1, -1]],
            "flex_bvh_depth": [0], "flex_bvh_nodeid": [0],
            "nbvhdynamic": 1, "nbvhstatic": 3, "nbvh": 4
        }"#,
        )
        .unwrap();

        // Simulate D-FLEX-PINNED-BODY: ours has an extra body with a geom BVH
        // node (nbody 3 vs 2, shifting mesh_bvhadr, flex_bvhadr and body ids)
        // while every other subsystem agrees.
        let mut pinned = mj.clone();
        pinned["nbody"] = json!(3);
        pinned["body_parent"] = json!([0, 0, 0]);
        pinned["body_quat"] = json!([
            [1.0, 0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0]
        ]);
        pinned["jnt_body"] = json!([2]);
        pinned["dof_body"] = json!([2]);
        pinned["geom_body"] = json!([0, 2]);
        pinned["eq_obj2id"] = json!([2]);
        pinned["flexvert_bodyid"] = json!([1, 2]);
        pinned["mesh_bvhadr"] = json!([3]);
        pinned["flex_bvhadr"] = json!([4]);
        pinned["nbvhstatic"] = json!(4);
        pinned["nbvh"] = json!(5);
        assert_eq!(model_diff(&pinned, &mj), ["nbody", "nbvhstatic", "nbvh"]);
        assert_eq!(model_diff(&mj, &pinned), ["nbody", "nbvhstatic", "nbvh"]);

        // Vary ngeom, nsite and nq in both directions.
        let mut diff_geom = mj.clone();
        diff_geom["ngeom"] = json!(3);
        diff_geom["pair_geom2"] = json!([2]);
        diff_geom["mesh_bvhadr"] = json!([3]);
        diff_geom["flex_bvhadr"] = json!([4]);
        diff_geom["nbvhstatic"] = json!(4);
        diff_geom["nbvh"] = json!(5);
        assert_eq!(model_diff(&diff_geom, &mj), ["ngeom", "nbvhstatic", "nbvh"]);
        assert_eq!(model_diff(&mj, &diff_geom), ["ngeom", "nbvhstatic", "nbvh"]);

        let mut diff_site = mj.clone();
        diff_site["nsite"] = json!(2);
        diff_site["eq_obj2id"] = json!([1]);
        assert_eq!(model_diff(&diff_site, &mj), ["nsite"]);
        assert_eq!(model_diff(&mj, &diff_site), ["nsite"]);

        let mut diff_nq = mj.clone();
        diff_nq["nq"] = json!(2);
        diff_nq["qpos0"] = json!([0.0, 1.0]);
        diff_nq["jnt_qposadr"] = json!([1]);
        assert_eq!(model_diff(&diff_nq, &mj), ["nq"]);
        assert_eq!(model_diff(&mj, &diff_nq), ["nq"]);

        // FlexVert equality stores a flex id (`0..nflex`), and a user sensor
        // on a joint shifts `sensor_objid` when `njnt` differs.
        let mut flexvert_base = mj.clone();
        flexvert_base["eq_type"] = json!(["FlexVert"]);
        flexvert_base["eq_obj1id"] = json!([0]);
        flexvert_base["eq_obj2id"] = json!([-1]);
        let mut flexvert_diff = flexvert_base.clone();
        flexvert_diff["nflex"] = json!(2);
        flexvert_diff["flex_dim"] = json!([2, 2]);
        flexvert_diff["eq_obj1id"] = json!([1]);
        assert_eq!(model_diff(&flexvert_diff, &flexvert_base), ["nflex"]);
        assert_eq!(model_diff(&flexvert_base, &flexvert_diff), ["nflex"]);

        let mut geomdist_base = mj.clone();
        geomdist_base["sensor_type"] = json!(["geomdist"]);
        geomdist_base["sensor_objid"] = json!([0]);
        let mut geomdist_diff = geomdist_base.clone();
        geomdist_diff["nsite"] = json!(2);
        geomdist_diff["eq_obj2id"] = json!([1]);
        geomdist_diff["sensor_objid"] = json!([1]);
        assert_eq!(
            model_diff(&geomdist_diff, &geomdist_base),
            ["sensor_objid", "nsite"]
        );
        assert_eq!(
            model_diff(&geomdist_base, &geomdist_diff),
            ["sensor_objid", "nsite"]
        );

        let mut user_base = mj.clone();
        user_base["sensor_type"] = json!(["user"]);
        user_base["sensor_objid"] = json!([0]);
        let mut user_diff = user_base.clone();
        user_diff["njnt"] = json!(2);
        user_diff["jnt_type"] = json!(["Hinge", "Hinge"]);
        user_diff["actuator_trnid"] = json!([1]);
        user_diff["wrap_objid"] = json!([1]);
        user_diff["sensor_objid"] = json!([1]);
        assert_eq!(model_diff(&user_diff, &user_base), ["njnt"]);
        assert_eq!(model_diff(&user_base, &user_diff), ["njnt"]);

        let mut user_dropped = user_diff;
        user_dropped["sensor_objid"] = json!([-1]);
        assert_eq!(
            model_diff(&user_dropped, &user_base),
            ["sensor_objid", "njnt"]
        );
        assert_eq!(
            model_diff(&user_base, &user_dropped),
            ["sensor_objid", "njnt"]
        );

        // An agreeing-subsystem regression on the count-differing doc appears
        // ahead of `nbody`, so `ratchet::verdict` sees it first.
        let mut regressed = pinned.clone();
        regressed["jnt_stiffness"] = json!([9.0]);
        assert_eq!(
            model_diff(&regressed, &mj),
            ["jnt_stiffness", "nbody", "nbvhstatic", "nbvh"]
        );

        let mut regressed_act = pinned.clone();
        regressed_act["actuator_trnid"] = json!([7]);
        assert_eq!(
            model_diff(&regressed_act, &mj),
            ["actuator_trnid", "nbody", "nbvhstatic", "nbvh"]
        );

        let mut regressed_flex = pinned;
        regressed_flex["flex_bvh_depth"] = json!([4]);
        assert_eq!(
            model_diff(&regressed_flex, &mj),
            ["flex_bvh_depth", "nbody", "nbvhstatic", "nbvh"]
        );
    }

    /// A contact in the golden's layout: geoms, flex vertices, distance,
    /// position, normal, two tangents, then flexes and elements.
    fn contact(sides: [[i64; 4]; 2], normal: [f64; 3]) -> Value {
        let [[g0, v0, f0, e0], [g1, v1, f1, e1]] = sides;
        json!([
            g0,
            g1,
            v0,
            v1,
            -0.01,
            [0.0, 0.0, 0.0],
            normal,
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            f0,
            f1,
            e0,
            e1
        ])
    }

    fn diffs(ours: &Value, mj: &Value) -> Vec<(&'static str, f64)> {
        let (ours, mj) = (ours.as_array().unwrap(), mj.as_array().unwrap());
        let mut out = Vec::new();
        contact_diffs(&[ours.as_slice()], &[mj.as_slice()], &mut out);
        out
    }

    /// Two contacts of a geom against two elements of one flex are different
    /// pairs: an element side is its flex and its element, not a vertex
    /// of -1.
    #[test]
    fn an_element_contact_is_told_from_another_elements() {
        let geom = [0, -1, -1, -1];
        let ours = contact([geom, [-1, -1, 0, 1]], [1.0, 0.0, 0.0]);
        let mj = contact([geom, [-1, -1, 0, 2]], [1.0, 0.0, 0.0]);
        assert_eq!(diffs(&ours, &mj), [("con_pairs", f64::INFINITY)]);
        assert!(diffs(&ours, &ours).iter().all(|&(_, d)| d == 0.0));
    }

    /// A flex contact's normal is compared with its sign: a reversed normal
    /// against a flex vertex differs by 2.
    #[test]
    fn a_reversed_flex_normal_differs() {
        let sides = [[0, -1, -1, -1], [-1, 3, 0, -1]];
        let ours = contact(sides, [1.0, 0.0, 0.0]);
        let mj = contact(sides, [-1.0, 0.0, 0.0]);
        let normal = diffs(&ours, &mj)
            .into_iter()
            .find(|&(k, _)| k == "con_normal")
            .map(|(_, d)| d);
        assert_eq!(normal, Some(2.0));
    }

    /// A golden written before the flex and element entries (it ends at the
    /// frame) keys a geom pair as our longer entry does.
    #[test]
    fn a_golden_without_flex_entries_keys_a_geom_pair_as_before() {
        let ours = contact([[0, -1, -1, -1], [1, -1, -1, -1]], [1.0, 0.0, 0.0]);
        let mut old = ours.as_array().unwrap().clone();
        old.truncate(9);
        assert_eq!(pair_key(&old), pair_key(ours.as_array().unwrap()));
        assert!(
            diffs(&ours, &Value::Array(old))
                .iter()
                .all(|&(_, d)| d == 0.0)
        );
    }
}
