//! Pure-Rust MuJoCo 4.1+ model inspection and forward rollout MCP tools
//! powered by `cortenforge::sim`.

use cortenforge::sim::bridge::{self, views};
use cortenforge::sim::mujoco::{self, MjData, MjModel};
use serde::Deserialize;
use serde_json::{Value, json};

use crate::sandbox::SandboxError;
use crate::tools::{McpTool, ToolContext, ToolError, json_f64, json_f64_slice, parse_args};

/// Maximum simulation steps permitted in a single `sim_step_rollout` call.
pub const MAX_SIM_STEPS: usize = 100_000;
/// Maximum trajectory samples returned by `sim_step_rollout`.
pub const MAX_TRAJECTORY_SAMPLES: usize = 1_000;
/// Maximum total serialized `qpos + qvel` scalars across all trajectory samples.
const MAX_TRAJECTORY_SCALARS: usize = 1_000_000;
/// Maximum MuJoCo data arena size permitted in sandboxed MCP calls (64 `MiB`).
const MAX_SIM_ARENA_BYTES: u32 = 64 * 1024 * 1024;
/// Maximum bodies permitted in a compiled model.
const MAX_SIM_BODIES: i64 = 10_000;
/// Maximum velocity DOFs (`nv`) permitted in a compiled model.
const MAX_SIM_NV: i64 = 10_000;
/// Maximum cumulative `<replicate count="..."/>` multiplication factor.
const MAX_XML_REPLICATE_PRODUCT: u64 = 1_024;
/// Maximum single dimension (`nrow` or `ncol`) on `<hfield>`.
const MAX_XML_HFIELD_DIM: u64 = 10_000;
/// Maximum `<hfield nrow * ncol>` grid cells permitted in MJCF.
const MAX_XML_HFIELD_CELLS: u64 = 1_000_000;
/// Maximum single dimension (`width` or `height`) on `<texture>`.
const MAX_XML_TEXTURE_DIM: u64 = 4_096;
/// Maximum `<texture width * height>` texels permitted in MJCF.
const MAX_XML_TEXTURE_PIXELS: u64 = 4_000_000;
/// Maximum `<flexcomp count="..."/>` point count permitted in MJCF.
const MAX_XML_FLEXCOMP_POINTS: u64 = 100_000;
/// Maximum `<size nstack="..." nuserdata="..."/>` scalar count (8 `MiB` of `f64`).
const MAX_XML_SIZE_SCALARS: u64 = 1_000_000;
/// Maximum `<size njmax="..." nconmax="..."/>` count.
const MAX_XML_SIZE_CONSTRAINTS: u64 = 100_000;

fn load_model_from_args(
    ctx: &ToolContext<'_>,
    xml: Option<&str>,
    path: Option<&str>,
    format: Option<&str>,
) -> Result<MjModel, ToolError> {
    let fmt = format.unwrap_or("mjcf");
    if fmt != "mjcf" && fmt != "urdf" {
        return Err(ToolError::InvalidInput(format!(
            "`format` must be `mjcf` or `urdf`, got `{fmt}`"
        )));
    }
    let source_xml = match (xml, path) {
        (Some(inline), None) => {
            if (inline.len() as u64) > ctx.max_file_bytes() {
                return Err(SandboxError::FileTooLarge {
                    path: "<inline xml>".to_owned(),
                    max_bytes: ctx.max_file_bytes(),
                }
                .into());
            }
            inline.to_owned()
        }
        (None, Some(rel_path)) => ctx
            .root()
            .read_to_string_limited(rel_path, ctx.max_file_bytes())?,
        (Some(_), Some(_)) => {
            return Err(ToolError::InvalidInput(
                "specify either `xml` or `path`, not both".to_owned(),
            ));
        }
        (None, None) => {
            return Err(ToolError::InvalidInput(
                "must provide either inline `xml` or workspace `path`".to_owned(),
            ));
        }
    };

    reject_unsafe_xml(&source_xml)?;

    if fmt == "urdf" {
        bridge::load_urdf(&source_xml)
    } else {
        bridge::load_xml(&source_xml)
    }
    .map_err(|e| ToolError::Execution(format!("failed to compile {fmt} model: {e}")))
}

fn make_checked_data(model: &MjModel) -> Result<MjData, ToolError> {
    if model.nbody > MAX_SIM_BODIES {
        return Err(ToolError::Execution(format!(
            "compiled model has {} bodies, exceeding safety limit ({MAX_SIM_BODIES})",
            model.nbody
        )));
    }
    if model.nv > MAX_SIM_NV {
        return Err(ToolError::Execution(format!(
            "compiled model has {} velocity DOFs, exceeding safety limit ({MAX_SIM_NV})",
            model.nv
        )));
    }
    if model.narena > i64::from(MAX_SIM_ARENA_BYTES) {
        return Err(ToolError::Execution(format!(
            "compiled model arena ({} bytes) exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes)",
            model.narena
        )));
    }
    mujoco::try_make_data(model)
        .map_err(|e| ToolError::Execution(format!("failed to allocate simulation data: {e}")))
}

struct XmlSafetyState {
    replicate_product: u64,
}

impl Default for XmlSafetyState {
    fn default() -> Self {
        Self {
            replicate_product: 1,
        }
    }
}

/// Reject XML constructs that either read arbitrary host files (`<!DOCTYPE`,
/// `<!ENTITY`, `<include>`, `<model>`, `file*`, `*dir` attributes) or trigger
/// OOM resource amplification (`<size memory/nstack>`, `<hfield>`, `<texture>`,
/// `<replicate>`, `<flexcomp>`).
fn reject_unsafe_xml(raw_xml: &str) -> Result<(), ToolError> {
    let xml = raw_xml.strip_prefix('\u{feff}').unwrap_or(raw_xml);
    let bytes = xml.as_bytes();
    let mut i = 0usize;
    let mut state = XmlSafetyState::default();

    while i < bytes.len() {
        let Some(rel_lt) = bytes[i..].iter().position(|&b| b == b'<') else {
            break;
        };
        i += rel_lt;

        if bytes[i..].starts_with(b"<!--") {
            let Some(end) = find_subslice(&bytes[i + 4..], b"-->") else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed comment".to_owned(),
                ));
            };
            i = i + 4 + end + 3;
            continue;
        }
        if bytes[i..].starts_with(b"<![CDATA[") {
            let Some(end) = find_subslice(&bytes[i + 9..], b"]]>") else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed CDATA section".to_owned(),
                ));
            };
            i = i + 9 + end + 3;
            continue;
        }
        if bytes[i..].starts_with(b"<?") {
            let Some(end) = find_subslice(&bytes[i + 2..], b"?>") else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed processing instruction".to_owned(),
                ));
            };
            i = i + 2 + end + 2;
            continue;
        }
        if bytes[i..].starts_with(b"<!") {
            return Err(ToolError::InvalidInput(
                "XML DTD / entity declarations (`<!...>`) are disabled in sandboxed MCP mode"
                    .to_owned(),
            ));
        }
        if bytes[i..].starts_with(b"</") {
            let Some(end) = bytes[i + 2..].iter().position(|&b| b == b'>') else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed closing tag".to_owned(),
                ));
            };
            i = i + 2 + end + 1;
            continue;
        }

        // Opening or self-closing tag.
        scan_opening_tag(xml, bytes, &mut i, &mut state)?;
    }

    Ok(())
}

fn scan_opening_tag(
    xml: &str,
    bytes: &[u8],
    idx: &mut usize,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mut i = *idx + 1;
    let name_start = i;
    while i < bytes.len() && !is_xml_ws(bytes[i]) && bytes[i] != b'>' && bytes[i] != b'/' {
        i += 1;
    }
    let raw_tag = &xml[name_start..i];
    let tag_local = raw_tag
        .rsplit(':')
        .next()
        .unwrap_or(raw_tag)
        .to_ascii_lowercase();
    if tag_local == "include" || tag_local == "model" {
        return Err(ToolError::InvalidInput(format!(
            "external `<{tag_local}>` elements are disabled in sandboxed MCP mode"
        )));
    }

    let mut attrs: Vec<(String, &str)> = Vec::new();
    // Parse tag attributes, honoring single- and double-quoted values so `>`
    // inside attribute values cannot desync tag boundaries.
    loop {
        while i < bytes.len() && is_xml_ws(bytes[i]) {
            i += 1;
        }
        if i >= bytes.len() {
            return Err(ToolError::InvalidInput(
                "malformed XML: unclosed opening tag".to_owned(),
            ));
        }
        if bytes[i] == b'>' {
            *idx = i + 1;
            break;
        }
        if bytes[i] == b'/' {
            i += 1;
            if i < bytes.len() && bytes[i] == b'>' {
                *idx = i + 1;
                break;
            }
            return Err(ToolError::InvalidInput(
                "malformed XML: unexpected `/` inside tag".to_owned(),
            ));
        }

        let attr_start = i;
        while i < bytes.len()
            && !is_xml_ws(bytes[i])
            && bytes[i] != b'='
            && bytes[i] != b'>'
            && bytes[i] != b'/'
        {
            i += 1;
        }
        if i == attr_start {
            return Err(ToolError::InvalidInput(
                "malformed XML: empty attribute name".to_owned(),
            ));
        }
        let raw_attr = &xml[attr_start..i];
        let attr_local = raw_attr
            .rsplit(':')
            .next()
            .unwrap_or(raw_attr)
            .to_ascii_lowercase();
        if is_external_file_attr(&attr_local) {
            return Err(ToolError::InvalidInput(format!(
                "external file/directory attribute `{raw_attr}` on `<{raw_tag}>` is disabled in sandboxed MCP mode"
            )));
        }

        while i < bytes.len() && is_xml_ws(bytes[i]) {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'=' {
            return Err(ToolError::InvalidInput(format!(
                "malformed XML: expected `=` after attribute `{raw_attr}`"
            )));
        }
        i += 1;
        while i < bytes.len() && is_xml_ws(bytes[i]) {
            i += 1;
        }
        if i >= bytes.len() || (bytes[i] != b'"' && bytes[i] != b'\'') {
            return Err(ToolError::InvalidInput(format!(
                "malformed XML: attribute `{raw_attr}` value must be quoted"
            )));
        }
        let quote = bytes[i];
        i += 1;
        let val_start = i;
        let Some(rel_end) = bytes[i..].iter().position(|&b| b == quote) else {
            return Err(ToolError::InvalidInput(format!(
                "malformed XML: unclosed quote for attribute `{raw_attr}`"
            )));
        };
        let val = &xml[val_start..i + rel_end];
        attrs.push((attr_local, val));
        i += rel_end + 1;
    }

    check_tag_resource_limits(&tag_local, &attrs, state)
}

fn check_tag_resource_limits(
    tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    match tag {
        "size" => check_size_tag(attrs),
        "replicate" => {
            for (_, raw) in attrs.iter().filter(|(k, _)| k == "count") {
                let count = parse_u64_attr("replicate.count", raw)?;
                state.replicate_product = state.replicate_product.saturating_mul(count.max(1));
                if count > MAX_XML_REPLICATE_PRODUCT
                    || state.replicate_product > MAX_XML_REPLICATE_PRODUCT
                {
                    return Err(ToolError::InvalidInput(format!(
                        "`<replicate>` expansion exceeds safety limit ({MAX_XML_REPLICATE_PRODUCT})"
                    )));
                }
            }
            Ok(())
        }
        "hfield" => {
            let mut max_nrow: u64 = 0;
            let mut max_ncol: u64 = 0;
            for (k, v) in attrs {
                if k == "nrow" {
                    max_nrow = max_nrow.max(parse_u64_attr("hfield.nrow", v)?);
                } else if k == "ncol" {
                    max_ncol = max_ncol.max(parse_u64_attr("hfield.ncol", v)?);
                }
            }
            if max_nrow > MAX_XML_HFIELD_DIM
                || max_ncol > MAX_XML_HFIELD_DIM
                || max_nrow.saturating_mul(max_ncol) > MAX_XML_HFIELD_CELLS
            {
                return Err(ToolError::InvalidInput(format!(
                    "`<hfield>` size ({max_nrow}x{max_ncol}) exceeds safety limit ({MAX_XML_HFIELD_CELLS} cells)"
                )));
            }
            Ok(())
        }
        "texture" => {
            let mut max_w: u64 = 0;
            let mut max_h: u64 = 0;
            for (k, v) in attrs {
                if k == "width" || k == "nwidth" {
                    max_w = max_w.max(parse_u64_attr("texture.width", v)?);
                } else if k == "height" || k == "nheight" {
                    max_h = max_h.max(parse_u64_attr("texture.height", v)?);
                }
            }
            if max_w > MAX_XML_TEXTURE_DIM
                || max_h > MAX_XML_TEXTURE_DIM
                || max_w.saturating_mul(max_h) > MAX_XML_TEXTURE_PIXELS
            {
                return Err(ToolError::InvalidInput(format!(
                    "`<texture>` size ({max_w}x{max_h}) exceeds safety limit ({MAX_XML_TEXTURE_PIXELS} pixels)"
                )));
            }
            Ok(())
        }
        "flexcomp" => {
            for (_, raw) in attrs.iter().filter(|(k, _)| k == "count") {
                let mut prod: u64 = 1;
                for tok in raw.split_whitespace() {
                    let n = parse_u64_attr("flexcomp.count", tok)?;
                    prod = prod.saturating_mul(n.max(1));
                    if prod > MAX_XML_FLEXCOMP_POINTS {
                        return Err(ToolError::InvalidInput(format!(
                            "`<flexcomp>` count product exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
                        )));
                    }
                }
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

fn check_size_tag(attrs: &[(String, &str)]) -> Result<(), ToolError> {
    for (k, v) in attrs {
        match k.as_str() {
            "memory" => check_memory_spec(v)?,
            "nstack" | "nuserdata" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_SIZE_SCALARS {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size {k}=\"{t}\">` exceeds safety limit ({MAX_XML_SIZE_SCALARS})"
                        )));
                    }
                }
            }
            "njmax" | "nconmax" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_SIZE_CONSTRAINTS {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size {k}=\"{t}\">` exceeds safety limit ({MAX_XML_SIZE_CONSTRAINTS})"
                        )));
                    }
                }
            }
            _ => {}
        }
    }
    Ok(())
}

fn check_memory_spec(raw: &str) -> Result<(), ToolError> {
    let trimmed = raw.trim();
    if trimmed == "-1" || trimmed == "0" {
        return Ok(());
    }
    let split = trimmed
        .find(|c: char| c.is_ascii_alphabetic())
        .unwrap_or(trimmed.len());
    let num: f64 = trimmed[..split].trim().parse().map_err(|_| {
        ToolError::InvalidInput(format!("invalid `<size memory=\"{trimmed}\">` value"))
    })?;
    if !num.is_finite() || num < 0.0 {
        return Err(ToolError::InvalidInput(format!(
            "invalid `<size memory=\"{trimmed}\">` value"
        )));
    }
    let mult: f64 = match trimmed[split..].trim().to_ascii_lowercase().as_str() {
        "" | "b" => 1.0,
        "k" | "kb" | "kib" => 1_024.0,
        "m" | "mb" | "mib" => 1_024.0 * 1_024.0,
        "g" | "gb" | "gib" => 1_024.0 * 1_024.0 * 1_024.0,
        _ => {
            return Err(ToolError::InvalidInput(format!(
                "`<size memory=\"{trimmed}\">` exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes)"
            )));
        }
    };
    let bytes = num * mult;
    if !bytes.is_finite() || bytes > f64::from(MAX_SIM_ARENA_BYTES) {
        return Err(ToolError::InvalidInput(format!(
            "`<size memory=\"{trimmed}\">` exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes)"
        )));
    }
    Ok(())
}

fn parse_u64_attr(name: &str, raw: &str) -> Result<u64, ToolError> {
    raw.trim()
        .parse::<u64>()
        .map_err(|_| ToolError::InvalidInput(format!("invalid integer for `{name}`: `{raw}`")))
}

fn is_external_file_attr(attr_lower: &str) -> bool {
    attr_lower.starts_with("file") || (attr_lower.len() > 3 && attr_lower.ends_with("dir"))
}

const fn is_xml_ws(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\r' | b'\n')
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|w| w == needle)
}

// =============================================================================
// 1. sim_inspect_model
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct SimInspectArgs {
    #[serde(default)]
    xml: Option<String>,
    #[serde(default)]
    path: Option<String>,
    #[serde(default)]
    format: Option<String>,
}

pub(crate) struct SimInspectModelTool;

impl McpTool for SimInspectModelTool {
    fn name(&self) -> &'static str {
        "sim_inspect_model"
    }

    fn description(&self) -> &'static str {
        "Compile an MJCF or URDF model (inline XML or workspace file) via CortenForge's pure-Rust MuJoCo engine, run initial forward kinematics, and return model dimensions, timestep, gravity, mass, named entities, and initial state."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "additionalProperties": false,
            "properties": {
                "xml": { "type": "string", "description": "Inline MJCF or URDF XML string (mutually exclusive with `path`)." },
                "path": { "type": "string", "description": "Workspace-relative path to an MJCF or URDF XML file (mutually exclusive with `xml`)." },
                "format": { "type": "string", "enum": ["mjcf", "urdf"], "description": "Input model format (default: `mjcf`)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: SimInspectArgs = parse_args(args)?;
        let model = load_model_from_args(
            ctx,
            req.xml.as_deref(),
            req.path.as_deref(),
            req.format.as_deref(),
        )?;
        let mut data = make_checked_data(&model)?;
        bridge::forward_checked(&model, &mut data)
            .map_err(|e| ToolError::Execution(format!("forward pass failed: {e}")))?;

        let nbody = usize::try_from(model.nbody).unwrap_or(0);
        let njnt = usize::try_from(model.njnt).unwrap_or(0);
        let nu = usize::try_from(model.nu).unwrap_or(0);
        let nsensor = usize::try_from(model.nsensor).unwrap_or(0);

        let bodies: Vec<String> = (0..nbody)
            .map(|i| views::body_name(&model, i).map_or_else(|| format!("body_{i}"), str::to_owned))
            .collect();
        let joints: Vec<String> = (0..njnt)
            .map(|i| {
                views::joint_name(&model, i).map_or_else(|| format!("joint_{i}"), str::to_owned)
            })
            .collect();
        let actuators: Vec<String> = (0..nu)
            .map(|i| {
                views::actuator_name(&model, i)
                    .map_or_else(|| format!("actuator_{i}"), str::to_owned)
            })
            .collect();
        let sensors: Vec<String> = (0..nsensor)
            .map(|i| {
                views::sensor_name(&model, i).map_or_else(|| format!("sensor_{i}"), str::to_owned)
            })
            .collect();

        Ok(json!({
            "dimensions": {
                "nbody": model.nbody,
                "njnt": model.njnt,
                "nq": model.nq,
                "nv": model.nv,
                "nu": model.nu,
                "ngeom": model.ngeom,
                "nsite": model.nsite,
                "nsensor": model.nsensor,
                "ntendon": model.ntendon,
            },
            "options": {
                "timestep": json_f64(model.opt.timestep),
                "gravity": [
                    json_f64(model.opt.gravity[0]),
                    json_f64(model.opt.gravity[1]),
                    json_f64(model.opt.gravity[2]),
                ],
            },
            "total_mass": json_f64(views::total_mass(&model)),
            "bodies": bodies,
            "joints": joints,
            "actuators": actuators,
            "sensors": sensors,
            "initial_qpos": json_f64_slice(&data.qpos),
            "initial_energy": {
                "potential": json_f64(data.energy[0]),
                "kinetic": json_f64(data.energy[1]),
                "total": json_f64(views::total_energy(&data)),
            },
            "initial_contacts": data.ncon,
        }))
    }
}

// =============================================================================
// 2. sim_step_rollout
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct SimRolloutArgs {
    #[serde(default)]
    xml: Option<String>,
    #[serde(default)]
    path: Option<String>,
    #[serde(default)]
    format: Option<String>,
    n_steps: usize,
    #[serde(default)]
    qpos: Option<Vec<f64>>,
    #[serde(default)]
    qvel: Option<Vec<f64>>,
    #[serde(default)]
    ctrl: Option<Vec<f64>>,
    #[serde(default)]
    sample_every: Option<usize>,
}

pub(crate) struct SimStepRolloutTool;

impl McpTool for SimStepRolloutTool {
    fn name(&self) -> &'static str {
        "sim_step_rollout"
    }

    fn description(&self) -> &'static str {
        "Run a deterministic checked forward simulation rollout on an MJCF or URDF model via CortenForge's pure-Rust MuJoCo engine, returning final state, energies, sensor readings, contact count, and optional trajectory samples."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["n_steps"],
            "additionalProperties": false,
            "properties": {
                "xml": { "type": "string", "description": "Inline MJCF or URDF XML string (mutually exclusive with `path`)." },
                "path": { "type": "string", "description": "Workspace-relative path to an MJCF or URDF XML file." },
                "format": { "type": "string", "enum": ["mjcf", "urdf"], "description": "Input model format (default: `mjcf`)." },
                "n_steps": { "type": "integer", "minimum": 0, "maximum": MAX_SIM_STEPS, "description": "Number of checked simulation steps to execute." },
                "qpos": { "type": "array", "items": { "type": "number" }, "description": "Optional initial generalized positions (`len == nq`)." },
                "qvel": { "type": "array", "items": { "type": "number" }, "description": "Optional initial generalized velocities (`len == nv`)." },
                "ctrl": { "type": "array", "items": { "type": "number" }, "description": "Optional constant actuator controls applied at every step (`len == nu`)." },
                "sample_every": { "type": "integer", "minimum": 1, "description": "Optional stride for recording trajectory samples (capped at 1000 samples)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: SimRolloutArgs = parse_args(args)?;
        if req.n_steps > MAX_SIM_STEPS {
            return Err(ToolError::InvalidInput(format!(
                "`n_steps` ({}) exceeds maximum allowed ({MAX_SIM_STEPS})",
                req.n_steps
            )));
        }
        if req.sample_every == Some(0) {
            return Err(ToolError::InvalidInput(
                "`sample_every` must be >= 1 when provided".to_owned(),
            ));
        }

        let model = load_model_from_args(
            ctx,
            req.xml.as_deref(),
            req.path.as_deref(),
            req.format.as_deref(),
        )?;
        let mut data = make_checked_data(&model)?;

        apply_checked_slice("qpos", req.qpos.as_deref(), &mut data.qpos)?;
        apply_checked_slice("qvel", req.qvel.as_deref(), &mut data.qvel)?;
        apply_checked_slice("ctrl", req.ctrl.as_deref(), &mut data.ctrl)?;

        bridge::forward_checked(&model, &mut data)
            .map_err(|e| ToolError::Execution(format!("initial forward pass failed: {e}")))?;

        let mut samples = Vec::new();
        let mut sample_scalars: usize = 0;
        let mut samples_truncated = false;
        let per_sample_scalars = data.qpos.len().saturating_add(data.qvel.len());
        let mut diverged = bridge::data_diverged(&data);
        let mut diverged_step = if diverged { Some(0usize) } else { None };
        let mut steps_completed = 0usize;

        if !diverged {
            for step_idx in 1..=req.n_steps {
                bridge::step_checked(&model, &mut data).map_err(|e| {
                    ToolError::Execution(format!("simulation failed at step {step_idx}: {e}"))
                })?;
                steps_completed = step_idx;
                if bridge::data_diverged(&data) {
                    diverged = true;
                    diverged_step = Some(step_idx);
                    break;
                }
                if let Some(stride) = req.sample_every
                    && step_idx % stride == 0
                {
                    if samples.len() < MAX_TRAJECTORY_SAMPLES
                        && sample_scalars.saturating_add(per_sample_scalars)
                            <= MAX_TRAJECTORY_SCALARS
                    {
                        sample_scalars = sample_scalars.saturating_add(per_sample_scalars);
                        samples.push(json!({
                            "step": step_idx,
                            "time": json_f64(data.time),
                            "qpos": json_f64_slice(&data.qpos),
                            "qvel": json_f64_slice(&data.qvel),
                            "ncon": data.ncon,
                        }));
                    } else {
                        samples_truncated = true;
                    }
                }
            }
        }

        Ok(json!({
            "steps_completed": steps_completed,
            "diverged": diverged,
            "diverged_step": diverged_step,
            "samples_truncated": samples_truncated,
            "time": json_f64(data.time),
            "timestep": json_f64(model.opt.timestep),
            "qpos": json_f64_slice(&data.qpos),
            "qvel": json_f64_slice(&data.qvel),
            "sensordata": json_f64_slice(&data.sensordata),
            "ncon": data.ncon,
            "energy": {
                "potential": json_f64(data.energy[0]),
                "kinetic": json_f64(data.energy[1]),
                "total": json_f64(views::total_energy(&data)),
            },
            "samples": samples,
        }))
    }
}

fn apply_checked_slice(name: &str, src: Option<&[f64]>, dst: &mut [f64]) -> Result<(), ToolError> {
    let Some(values) = src else {
        return Ok(());
    };
    if values.len() != dst.len() {
        return Err(ToolError::InvalidInput(format!(
            "`{name}` length {} does not match model dimension {}",
            values.len(),
            dst.len()
        )));
    }
    if let Some(idx) = values.iter().position(|v| !v.is_finite()) {
        return Err(ToolError::InvalidInput(format!(
            "`{name}` contains non-finite value at index {idx}"
        )));
    }
    dst.copy_from_slice(values);
    Ok(())
}
