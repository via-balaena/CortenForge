//! Pure-Rust MuJoCo 4.1+ model inspection and forward rollout MCP tools
//! powered by `cortenforge::sim`.

use cortenforge::sim::bridge::{self, views};
use cortenforge::sim::mujoco::{self, MjModel};
use serde::Deserialize;
use serde_json::{Value, json};

use crate::tools::{McpTool, ToolContext, ToolError, json_f64, json_f64_slice, parse_args};

/// Maximum simulation steps permitted in a single `sim_step_rollout` call.
pub const MAX_SIM_STEPS: usize = 100_000;
/// Maximum trajectory samples returned by `sim_step_rollout`.
pub const MAX_TRAJECTORY_SAMPLES: usize = 1_000;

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
        (Some(inline), None) => inline.to_owned(),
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

    reject_external_xml_references(&source_xml)?;

    if fmt == "urdf" {
        bridge::load_urdf(&source_xml)
    } else {
        bridge::load_xml(&source_xml)
    }
    .map_err(|e| ToolError::Execution(format!("failed to compile {fmt} model: {e}")))
}

/// Reject XML constructs (`<!DOCTYPE` / `<!ENTITY`, `<include>`, and external
/// `file*` / `filename` / `*dir` attributes) that could cause the underlying
/// MJCF or URDF compiler to read arbitrary host paths outside `WorkspaceRoot`.
fn reject_external_xml_references(xml: &str) -> Result<(), ToolError> {
    let bytes = xml.as_bytes();
    let mut i = 0usize;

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
        scan_opening_tag(xml, bytes, &mut i)?;
    }

    Ok(())
}

fn scan_opening_tag(xml: &str, bytes: &[u8], idx: &mut usize) -> Result<(), ToolError> {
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
    if tag_local == "include" {
        return Err(ToolError::InvalidInput(
            "external `<include>` elements are disabled in sandboxed MCP mode".to_owned(),
        ));
    }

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
            return Ok(());
        }
        if bytes[i] == b'/' {
            i += 1;
            if i < bytes.len() && bytes[i] == b'>' {
                *idx = i + 1;
                return Ok(());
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
        let Some(rel_end) = bytes[i..].iter().position(|&b| b == quote) else {
            return Err(ToolError::InvalidInput(format!(
                "malformed XML: unclosed quote for attribute `{raw_attr}`"
            )));
        };
        i += rel_end + 1;
    }
}

fn is_external_file_attr(attr_lower: &str) -> bool {
    attr_lower.starts_with("file") || matches!(attr_lower, "meshdir" | "texturedir" | "assetdir")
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
        let mut data = mujoco::make_data(&model);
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
        let mut data = mujoco::make_data(&model);

        apply_checked_slice("qpos", req.qpos.as_deref(), &mut data.qpos)?;
        apply_checked_slice("qvel", req.qvel.as_deref(), &mut data.qvel)?;
        apply_checked_slice("ctrl", req.ctrl.as_deref(), &mut data.ctrl)?;

        bridge::forward_checked(&model, &mut data)
            .map_err(|e| ToolError::Execution(format!("initial forward pass failed: {e}")))?;

        let mut samples = Vec::new();
        for step_idx in 1..=req.n_steps {
            bridge::step_checked(&model, &mut data).map_err(|e| {
                ToolError::Execution(format!("simulation failed at step {step_idx}: {e}"))
            })?;
            if let Some(stride) = req.sample_every
                && step_idx % stride == 0
                && samples.len() < MAX_TRAJECTORY_SAMPLES
            {
                samples.push(json!({
                    "step": step_idx,
                    "time": json_f64(data.time),
                    "qpos": json_f64_slice(&data.qpos),
                    "qvel": json_f64_slice(&data.qvel),
                    "ncon": data.ncon,
                }));
            }
        }

        Ok(json!({
            "steps_completed": req.n_steps,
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
