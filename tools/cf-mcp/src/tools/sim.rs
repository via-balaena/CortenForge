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
/// Maximum geoms permitted in a compiled model.
const MAX_SIM_GEOMS: i64 = 20_000;
/// Maximum velocity DOFs (`nv`) permitted in a compiled model.
const MAX_SIM_NV: i64 = 2_000;
/// Maximum sites permitted in a compiled model.
const MAX_XML_SITES: u64 = 5_000;
/// Maximum cameras or lights permitted in a compiled model.
const MAX_XML_CAMERAS_OR_LIGHTS: u64 = 1_000;
/// Maximum tendons, actuators, sensors, or equalities permitted in a model.
const MAX_XML_GLOBAL_OBJECTS: u64 = 2_000;
/// Maximum explicit contact `<pair>` entries permitted in a model.
const MAX_XML_PAIRS: u64 = 5_000;
/// Maximum cumulative `<replicate count="..."/>` active nesting multiplier.
const MAX_XML_REPLICATE_PRODUCT: u64 = 1_024;
/// Maximum single dimension (`nrow` or `ncol`) on `<hfield>`.
const MAX_XML_HFIELD_DIM: u64 = 10_000;
/// Maximum cumulative `<hfield nrow * ncol>` grid cells permitted in MJCF.
const MAX_XML_HFIELD_CELLS: u64 = 1_000_000;
/// Maximum single dimension (`width` or `height`) on a 2D `<texture>`.
const MAX_XML_TEXTURE_DIM: u64 = 4_096;
/// Maximum width on a cube/skybox `<texture>` (`6 * w * w` texels).
const MAX_XML_CUBE_TEXTURE_DIM: u64 = 1_024;
/// Maximum cumulative `<texture>` texels permitted across an MJCF model.
const MAX_XML_TEXTURE_PIXELS: u64 = 4_000_000;
/// Maximum cumulative `<flexcomp>` point/lattice nodes permitted in MJCF.
const MAX_XML_FLEXCOMP_POINTS: u64 = 1_000;
/// Maximum `<size nstack="..." nuserdata="..."/>` scalar count (8 `MiB` of `f64`).
const MAX_XML_SIZE_SCALARS: u64 = 1_000_000;
/// Maximum `<size njmax="..."/>` constraint rows (bounds quadratic `njmax^2` arena).
const MAX_XML_NJMAX: u64 = 1_000;
/// Maximum `<size nconmax="..."/>` contact buffer entries.
const MAX_XML_NCONMAX: u64 = 2_000;
/// Maximum `<size nkey="..."/>` or `<keyframe>` key count.
const MAX_XML_NKEY: u64 = 1_000;
/// Maximum `<size nuser_*="..."/>` per-element user scalar count.
const MAX_XML_NUSER: u64 = 1_024;
/// Maximum cumulative `*_user` and keyframe buffer bytes (16 `MiB`).
const MAX_XML_AUX_BUFFER_BYTES: u64 = 16 * 1024 * 1024;
/// Maximum scalars on a single `<custom><numeric size="..."/>` element.
const MAX_XML_NUMERIC_SINGLE: u64 = 10_000;
/// Maximum cumulative `<custom><numeric>` scalars across a model.
const MAX_XML_NUMERIC_TOTAL: u64 = 100_000;
/// Maximum procedural `<mesh builtin="..."/>` elements in a model.
const MAX_XML_BUILTIN_MESHES: u64 = 32;
/// Maximum `<option *iterations / sdf_initpoints>` count to prevent CPU exhaustion.
const MAX_XML_OPTION_ITERATIONS: u64 = 1_000;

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
    if model.ngeom > MAX_SIM_GEOMS {
        return Err(ToolError::Execution(format!(
            "compiled model has {} geoms, exceeding safety limit ({MAX_SIM_GEOMS})",
            model.ngeom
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum XmlSection {
    Actuator,
    Sensor,
    Tendon,
    Equality,
    Contact,
    Keyframe,
    Default,
}

#[allow(clippy::struct_excessive_bools)]
struct XmlSafetyState {
    replicate_stack: Vec<u64>,
    section_stack: Vec<XmlSection>,
    max_replicate_mult: u64,
    total_bodies: u64,
    total_joints: u64,
    explicit_joint_dofs: u64,
    default_typed_joints: u64,
    flexcomp_dofs: u64,
    total_geoms: u64,
    total_sites: u64,
    total_cameras: u64,
    total_lights: u64,
    raw_tendons: u64,
    raw_actuators: u64,
    raw_sensors: u64,
    raw_equalities: u64,
    raw_pairs: u64,
    total_keys: u64,
    explicit_memory_bytes: Option<u64>,
    explicit_njmax: Option<u64>,
    explicit_nconmax: Option<u64>,
    explicit_nstack: u64,
    nuser_body: u64,
    nuser_jnt: u64,
    nuser_geom: u64,
    nuser_site: u64,
    nuser_cam: u64,
    nuser_tendon: u64,
    nuser_actuator: u64,
    nuser_sensor: u64,
    max_default_joint_dofs: u64,
    max_default_flex_order: u64,
    total_hfield_cells: u64,
    total_texture_pixels: u64,
    untyped_texture_count: u64,
    max_seen_tex_w: u64,
    max_seen_tex_h: u64,
    total_flexcomp_points: u64,
    untyped_flexcomp_cellcounts: Vec<(Vec<u64>, u64, u64)>,
    mesh_flexcomp_copies: u64,
    max_mesh_vertices: u64,
    total_numeric_scalars: u64,
    builtin_mesh_count: u64,
    max_seen_mesh_p0: f64,
    has_supersphere_or_supertorus_mesh: bool,
}

impl Default for XmlSafetyState {
    fn default() -> Self {
        Self {
            replicate_stack: Vec::new(),
            section_stack: Vec::new(),
            max_replicate_mult: 1,
            // World body is always present.
            total_bodies: 1,
            total_joints: 0,
            explicit_joint_dofs: 0,
            default_typed_joints: 0,
            flexcomp_dofs: 0,
            total_geoms: 0,
            total_sites: 0,
            total_cameras: 0,
            total_lights: 0,
            raw_tendons: 0,
            raw_actuators: 0,
            raw_sensors: 0,
            raw_equalities: 0,
            raw_pairs: 0,
            total_keys: 0,
            explicit_memory_bytes: None,
            explicit_njmax: None,
            explicit_nconmax: None,
            explicit_nstack: 0,
            nuser_body: 0,
            nuser_jnt: 0,
            nuser_geom: 0,
            nuser_site: 0,
            nuser_cam: 0,
            nuser_tendon: 0,
            nuser_actuator: 0,
            nuser_sensor: 0,
            max_default_joint_dofs: 1,
            max_default_flex_order: 1,
            total_hfield_cells: 0,
            total_texture_pixels: 0,
            untyped_texture_count: 0,
            max_seen_tex_w: 0,
            max_seen_tex_h: 0,
            total_flexcomp_points: 0,
            untyped_flexcomp_cellcounts: Vec::new(),
            mesh_flexcomp_copies: 0,
            max_mesh_vertices: 0,
            total_numeric_scalars: 0,
            builtin_mesh_count: 0,
            max_seen_mesh_p0: 0.0,
            has_supersphere_or_supertorus_mesh: false,
        }
    }
}

impl XmlSafetyState {
    fn active_replicate_mult(&self) -> u64 {
        self.replicate_stack
            .iter()
            .copied()
            .fold(1_u64, u64::saturating_mul)
    }

    fn current_section(&self) -> Option<XmlSection> {
        self.section_stack.last().copied()
    }

    fn in_default(&self) -> bool {
        self.section_stack.contains(&XmlSection::Default)
    }

    const fn current_dofs(&self) -> u64 {
        self.explicit_joint_dofs
            .saturating_add(
                self.default_typed_joints
                    .saturating_mul(self.max_default_joint_dofs),
            )
            .saturating_add(self.flexcomp_dofs)
    }
}

fn section_for_tag(tag: &str) -> Option<XmlSection> {
    match tag {
        "actuator" => Some(XmlSection::Actuator),
        "sensor" => Some(XmlSection::Sensor),
        "tendon" => Some(XmlSection::Tendon),
        "equality" => Some(XmlSection::Equality),
        "contact" => Some(XmlSection::Contact),
        "keyframe" => Some(XmlSection::Keyframe),
        "default" => Some(XmlSection::Default),
        _ => None,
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
            let close_raw = xml[i + 2..i + 2 + end].trim();
            let close_local = close_raw
                .rsplit(':')
                .next()
                .unwrap_or(close_raw)
                .to_ascii_lowercase();
            if close_local == "replicate" {
                let _ = state.replicate_stack.pop();
            }
            if let Some(sec) = section_for_tag(&close_local)
                && state.section_stack.last() == Some(&sec)
            {
                let _ = state.section_stack.pop();
            }
            i = i + 2 + end + 1;
            continue;
        }

        // Opening or self-closing tag.
        scan_opening_tag(xml, bytes, &mut i, &mut state)?;
    }

    finalize_xml_safety(&state)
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
    let self_closing: bool;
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
            self_closing = false;
            break;
        }
        if bytes[i] == b'/' {
            i += 1;
            if i < bytes.len() && bytes[i] == b'>' {
                *idx = i + 1;
                self_closing = true;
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

    check_tag_resource_limits(&tag_local, &attrs, self_closing, state)
}

fn check_tag_resource_limits(
    tag: &str,
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if let Some(sec) = section_for_tag(tag) {
        if !self_closing {
            state.section_stack.push(sec);
        }
        return Ok(());
    }

    match state.current_section() {
        Some(XmlSection::Actuator) => {
            state.raw_actuators = state.raw_actuators.saturating_add(1);
            return Ok(());
        }
        Some(XmlSection::Sensor) => {
            state.raw_sensors = state.raw_sensors.saturating_add(1);
            return Ok(());
        }
        Some(XmlSection::Equality) => {
            state.raw_equalities = state.raw_equalities.saturating_add(1);
            return Ok(());
        }
        Some(XmlSection::Tendon) => {
            if matches!(tag, "spatial" | "fixed") {
                state.raw_tendons = state.raw_tendons.saturating_add(1);
            }
            return Ok(());
        }
        Some(XmlSection::Contact) => {
            if tag == "pair" {
                state.raw_pairs = state.raw_pairs.saturating_add(1);
            }
            return Ok(());
        }
        Some(XmlSection::Keyframe) => {
            if tag == "key" {
                state.total_keys = state.total_keys.saturating_add(1);
                if state.total_keys > MAX_XML_NKEY {
                    return Err(ToolError::InvalidInput(format!(
                        "`<keyframe>` key count exceeds safety limit ({MAX_XML_NKEY})"
                    )));
                }
            }
            return Ok(());
        }
        Some(XmlSection::Default) | None => {}
    }

    check_world_or_asset_tag(tag, attrs, self_closing, state)
}

fn check_world_or_asset_tag(
    tag: &str,
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mult = if state.in_default() {
        0
    } else {
        state.active_replicate_mult()
    };
    match tag {
        "size" => check_size_tag(attrs, state),
        "option" => check_option_tag(attrs),
        "body" | "link" => {
            state.total_bodies = state.total_bodies.saturating_add(mult);
            if state.total_bodies > u64::try_from(MAX_SIM_BODIES).unwrap_or(10_000) {
                return Err(ToolError::InvalidInput(format!(
                    "model body count exceeds safety limit ({MAX_SIM_BODIES})"
                )));
            }
            Ok(())
        }
        "geom" => {
            state.total_geoms = state.total_geoms.saturating_add(mult);
            if state.total_geoms > u64::try_from(MAX_SIM_GEOMS).unwrap_or(20_000) {
                return Err(ToolError::InvalidInput(format!(
                    "model geom count exceeds safety limit ({MAX_SIM_GEOMS})"
                )));
            }
            Ok(())
        }
        "joint" | "freejoint" => check_joint_tag(tag, attrs, mult, state),
        "site" => {
            state.total_sites = state.total_sites.saturating_add(mult);
            if state.total_sites > MAX_XML_SITES {
                return Err(ToolError::InvalidInput(format!(
                    "model site count exceeds safety limit ({MAX_XML_SITES})"
                )));
            }
            Ok(())
        }
        "camera" => {
            state.total_cameras = state.total_cameras.saturating_add(mult);
            if state.total_cameras > MAX_XML_CAMERAS_OR_LIGHTS {
                return Err(ToolError::InvalidInput(format!(
                    "model camera count exceeds safety limit ({MAX_XML_CAMERAS_OR_LIGHTS})"
                )));
            }
            Ok(())
        }
        "light" => {
            state.total_lights = state.total_lights.saturating_add(mult);
            if state.total_lights > MAX_XML_CAMERAS_OR_LIGHTS {
                return Err(ToolError::InvalidInput(format!(
                    "model light count exceeds safety limit ({MAX_XML_CAMERAS_OR_LIGHTS})"
                )));
            }
            Ok(())
        }
        "replicate" => check_replicate_tag(attrs, self_closing, state),
        "hfield" => check_hfield_tag(attrs, state),
        "texture" => check_texture_tag(attrs, state),
        "flex" => check_flex_tag(attrs, state),
        "flexcomp" => check_flexcomp_tag(attrs, state),
        "mesh" => check_mesh_builtin_tag(attrs, state),
        "numeric" => check_numeric_tag(attrs, state),
        _ => Ok(()),
    }
}

fn check_joint_tag(
    tag: &str,
    attrs: &[(String, &str)],
    mult: u64,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let has_explicit_type = tag == "freejoint" || attrs.iter().any(|(k, _)| k == "type");
    let mut dofs: u64 = if tag == "freejoint" { 6 } else { 0 };
    for (_, raw_ty) in attrs.iter().filter(|(k, _)| k == "type") {
        reject_xml_entity("joint.type", raw_ty)?;
        let d = match raw_ty.trim().to_ascii_lowercase().as_str() {
            "fixed" => 0,
            "hinge" | "slide" | "revolute" | "continuous" | "prismatic" => 1,
            "ball" | "planar" => 3,
            _ => 6,
        };
        dofs = dofs.max(d);
    }
    if state.in_default() {
        if has_explicit_type {
            state.max_default_joint_dofs = state.max_default_joint_dofs.max(dofs);
        }
        return Ok(());
    }
    state.total_joints = state.total_joints.saturating_add(mult);
    if has_explicit_type {
        state.explicit_joint_dofs = state
            .explicit_joint_dofs
            .saturating_add(dofs.saturating_mul(mult));
    } else {
        state.default_typed_joints = state.default_typed_joints.saturating_add(mult);
    }
    let current_dofs = state.current_dofs();
    if current_dofs > u64::try_from(MAX_SIM_NV).unwrap_or(2_000) {
        return Err(ToolError::InvalidInput(format!(
            "model velocity DOFs ({current_dofs}) exceed safety limit ({MAX_SIM_NV})"
        )));
    }
    Ok(())
}

fn check_option_tag(attrs: &[(String, &str)]) -> Result<(), ToolError> {
    for (k, v) in attrs {
        if matches!(
            k.as_str(),
            "iterations"
                | "ls_iterations"
                | "noslip_iterations"
                | "ccd_iterations"
                | "sdf_iterations"
                | "sdf_initpoints"
        ) {
            let n = parse_u64_attr(k, v)?;
            if n > MAX_XML_OPTION_ITERATIONS {
                return Err(ToolError::InvalidInput(format!(
                    "`<option {k}=\"{n}\">` exceeds safety limit ({MAX_XML_OPTION_ITERATIONS})"
                )));
            }
        }
    }
    Ok(())
}

fn check_replicate_tag(
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mut max_count: u64 = 1;
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "count") {
        let count = parse_u64_attr("replicate.count", raw)?;
        if count > MAX_XML_REPLICATE_PRODUCT {
            return Err(ToolError::InvalidInput(format!(
                "`<replicate>` expansion exceeds safety limit ({MAX_XML_REPLICATE_PRODUCT})"
            )));
        }
        max_count = max_count.max(count.max(1));
    }
    let next_mult = state.active_replicate_mult().saturating_mul(max_count);
    if next_mult > MAX_XML_REPLICATE_PRODUCT {
        return Err(ToolError::InvalidInput(format!(
            "`<replicate>` expansion exceeds safety limit ({MAX_XML_REPLICATE_PRODUCT})"
        )));
    }
    state.max_replicate_mult = state.max_replicate_mult.max(next_mult);
    if !self_closing {
        state.replicate_stack.push(max_count);
    }
    Ok(())
}

fn check_hfield_tag(attrs: &[(String, &str)], state: &mut XmlSafetyState) -> Result<(), ToolError> {
    let mut max_nrow: u64 = 0;
    let mut max_ncol: u64 = 0;
    for (k, v) in attrs {
        if k == "nrow" {
            max_nrow = max_nrow.max(parse_u64_attr("hfield.nrow", v)?);
        } else if k == "ncol" {
            max_ncol = max_ncol.max(parse_u64_attr("hfield.ncol", v)?);
        }
    }
    let cells = max_nrow.saturating_mul(max_ncol);
    state.total_hfield_cells = state.total_hfield_cells.saturating_add(cells);
    if max_nrow > MAX_XML_HFIELD_DIM
        || max_ncol > MAX_XML_HFIELD_DIM
        || cells > MAX_XML_HFIELD_CELLS
        || state.total_hfield_cells > MAX_XML_HFIELD_CELLS
    {
        return Err(ToolError::InvalidInput(format!(
            "`<hfield>` size ({max_nrow}x{max_ncol}) exceeds safety limit ({MAX_XML_HFIELD_CELLS} cells)"
        )));
    }
    Ok(())
}

fn check_texture_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mut max_w: u64 = 0;
    let mut max_h: u64 = 0;
    let mut is_2d = false;
    let mut saw_cube = false;
    for (k, v) in attrs {
        match k.as_str() {
            "width" | "nwidth" => max_w = max_w.max(parse_u64_attr("texture.width", v)?),
            "height" | "nheight" => max_h = max_h.max(parse_u64_attr("texture.height", v)?),
            "nchannel" => {
                let nch = parse_u64_attr("texture.nchannel", v)?;
                if nch > 4 {
                    return Err(ToolError::InvalidInput(format!(
                        "`<texture nchannel=\"{nch}\">` exceeds safety limit (4)"
                    )));
                }
            }
            "type" => {
                reject_xml_entity("texture.type", v)?;
                match v.trim().to_ascii_lowercase().as_str() {
                    "2d" | "plane" => is_2d = true,
                    _ => saw_cube = true,
                }
            }
            _ => {}
        }
    }
    state.max_seen_tex_w = state.max_seen_tex_w.max(max_w);
    state.max_seen_tex_h = state.max_seen_tex_h.max(max_h);
    if max_w == 0 && max_h == 0 && !state.in_default() {
        state.untyped_texture_count = state.untyped_texture_count.saturating_add(1);
    }
    let eff_w = if max_w > 0 {
        max_w
    } else {
        state.max_seen_tex_w
    };
    let eff_h = if max_h > 0 {
        max_h
    } else {
        state.max_seen_tex_h
    };
    // MuJoCo defaults omitted `type` to cube/skybox, where height is `6 * width`.
    let treat_as_cube = saw_cube || !is_2d;
    let pixels = if treat_as_cube && eff_w > 0 {
        if eff_w > MAX_XML_CUBE_TEXTURE_DIM {
            return Err(ToolError::InvalidInput(format!(
                "cube/skybox `<texture>` width ({eff_w}) exceeds safety limit ({MAX_XML_CUBE_TEXTURE_DIM})"
            )));
        }
        eff_w
            .saturating_mul(eff_w)
            .saturating_mul(6)
            .max(eff_w.saturating_mul(eff_h))
    } else if eff_w > 0 && eff_h == 0 {
        eff_w.saturating_mul(eff_w)
    } else if eff_h > 0 && eff_w == 0 {
        eff_h.saturating_mul(eff_h)
    } else {
        eff_w.saturating_mul(eff_h)
    };
    state.total_texture_pixels = state.total_texture_pixels.saturating_add(pixels);
    if eff_w > MAX_XML_TEXTURE_DIM
        || eff_h > MAX_XML_TEXTURE_DIM
        || pixels > MAX_XML_TEXTURE_PIXELS
        || state.total_texture_pixels > MAX_XML_TEXTURE_PIXELS
    {
        return Err(ToolError::InvalidInput(format!(
            "`<texture>` size ({eff_w}x{eff_h}) exceeds safety limit ({MAX_XML_TEXTURE_PIXELS} pixels)"
        )));
    }
    Ok(())
}

fn parse_flex_dof_order(
    attrs: &[(String, &str)],
    default_order: u64,
) -> Result<(u64, bool), ToolError> {
    let mut has_explicit = false;
    let mut order = default_order;
    for (_, raw_dof) in attrs.iter().filter(|(k, _)| k == "dof") {
        reject_xml_entity("flex.dof", raw_dof)?;
        has_explicit = true;
        let o = match raw_dof.trim().to_ascii_lowercase().as_str() {
            "full" | "radial" | "trilinear" | "2d" => 1,
            "quadratic" => 2,
            _ => 3,
        };
        order = order.max(o);
    }
    Ok((order, has_explicit))
}

fn cellcount_nodes(axes: &[u64], order: u64) -> Result<u64, ToolError> {
    let mut prod: u64 = 1;
    for &n in axes {
        let axis_nodes = n.saturating_mul(order).saturating_add(1);
        prod = prod.saturating_mul(axis_nodes);
        if prod > MAX_XML_FLEXCOMP_POINTS {
            return Err(ToolError::InvalidInput(format!(
                "flex `cellcount` exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
            )));
        }
    }
    Ok(prod)
}

fn check_flex_tag(attrs: &[(String, &str)], state: &mut XmlSafetyState) -> Result<(), ToolError> {
    let (order, _) = parse_flex_dof_order(attrs, 1)?;
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "cellcount") {
        let mut axes = Vec::new();
        for tok in raw.split_whitespace() {
            if tok != "-1" {
                axes.push(parse_u64_attr("flex.cellcount", tok)?);
            }
        }
        let nodes = cellcount_nodes(&axes, order)?;
        state.total_flexcomp_points = state.total_flexcomp_points.saturating_add(nodes);
        if state.total_flexcomp_points > MAX_XML_FLEXCOMP_POINTS {
            return Err(ToolError::InvalidInput(format!(
                "cumulative flex lattice nodes exceed safety limit ({MAX_XML_FLEXCOMP_POINTS})"
            )));
        }
    }
    Ok(())
}

fn flexcomp_count_points(
    attrs: &[(String, &str)],
    kind: &str,
    explicit_dim: Option<u64>,
    is_mesh_or_direct: bool,
) -> Result<u64, ToolError> {
    let mut max_points: u64 = if is_mesh_or_direct {
        0
    } else {
        // MuJoCo's `FlexcompSpec::default()` uses `count = [10, 10, 10]` and `dim = 2`.
        let default_axes = match kind {
            "circle" => 1,
            "square" | "disc" => 2,
            "box" | "cylinder" | "ellipsoid" => 3,
            _ => explicit_dim.unwrap_or(2).clamp(1, 3),
        };
        10_u64.pow(u32::try_from(default_axes).unwrap_or(3))
    };

    for (_, raw) in attrs.iter().filter(|(k, _)| k == "count") {
        let mut axes = [10_u64; 3];
        let mut tok_count = 0usize;
        for tok in raw.split_whitespace() {
            let n = parse_u64_attr("flexcomp.count", tok)?;
            if tok_count < 3 {
                axes[tok_count] = n.max(1);
            }
            tok_count += 1;
        }
        let dims = match kind {
            "circle" => 1,
            "square" | "disc" => 2,
            "box" | "cylinder" | "ellipsoid" => 3,
            _ => explicit_dim
                .unwrap_or(if tok_count >= 3 { 3 } else { 2 })
                .clamp(1, 3),
        };
        let mut prod: u64 = 1;
        for &n in &axes[..usize::try_from(dims).unwrap_or(3)] {
            prod = prod.saturating_mul(n);
            if prod > MAX_XML_FLEXCOMP_POINTS {
                return Err(ToolError::InvalidInput(format!(
                    "`<flexcomp>` count product exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
                )));
            }
        }
        // An explicit `count` overrides the omitted-count default.
        max_points = prod;
    }

    for (_, raw) in attrs.iter().filter(|(k, _)| k == "point") {
        let verts = (raw.split_whitespace().count() as u64).div_ceil(3);
        if verts > MAX_XML_FLEXCOMP_POINTS {
            return Err(ToolError::InvalidInput(format!(
                "`<flexcomp>` point count ({verts}) exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
            )));
        }
        max_points = max_points.max(verts);
    }
    Ok(max_points)
}

fn check_flexcomp_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let (order, has_explicit_dof) = parse_flex_dof_order(attrs, state.max_default_flex_order)?;
    if state.in_default() {
        if has_explicit_dof {
            state.max_default_flex_order = state.max_default_flex_order.max(order);
        }
        return Ok(());
    }

    let mult = state.active_replicate_mult();
    let mut kind = String::new();
    let mut has_mesh_attr = false;
    let mut explicit_dim: Option<u64> = None;
    for (k, v) in attrs {
        match k.as_str() {
            "type" => {
                reject_xml_entity("flexcomp.type", v)?;
                kind = v.trim().to_ascii_lowercase();
            }
            "mesh" => has_mesh_attr = true,
            "dim" => explicit_dim = Some(parse_u64_attr("flexcomp.dim", v)?),
            _ => {}
        }
    }
    let is_mesh_based = has_mesh_attr || matches!(kind.as_str(), "mesh" | "gmsh");
    if is_mesh_based {
        state.mesh_flexcomp_copies = state.mesh_flexcomp_copies.saturating_add(mult);
    }

    let mut max_points = flexcomp_count_points(
        attrs,
        &kind,
        explicit_dim,
        is_mesh_based || kind == "direct",
    )?;

    for (_, raw) in attrs.iter().filter(|(k, _)| k == "cellcount") {
        let mut axes = Vec::new();
        for tok in raw.split_whitespace() {
            if tok != "-1" {
                axes.push(parse_u64_attr("flexcomp.cellcount", tok)?);
            }
        }
        let prod = cellcount_nodes(&axes, order)?;
        if !has_explicit_dof && !axes.is_empty() {
            state.untyped_flexcomp_cellcounts.push((axes, mult, prod));
        }
        max_points = max_points.max(prod);
    }

    let expanded = max_points.saturating_mul(mult);
    state.total_flexcomp_points = state.total_flexcomp_points.saturating_add(expanded);
    state.total_bodies = state.total_bodies.saturating_add(expanded);
    state.flexcomp_dofs = state
        .flexcomp_dofs
        .saturating_add(expanded.saturating_mul(3));
    if state.total_flexcomp_points > MAX_XML_FLEXCOMP_POINTS {
        return Err(ToolError::InvalidInput(format!(
            "cumulative `<flexcomp>` points exceed safety limit ({MAX_XML_FLEXCOMP_POINTS})"
        )));
    }
    let current_dofs = state.current_dofs();
    if current_dofs > u64::try_from(MAX_SIM_NV).unwrap_or(2_000) {
        return Err(ToolError::InvalidInput(format!(
            "model velocity DOFs ({current_dofs}) exceed safety limit ({MAX_SIM_NV})"
        )));
    }
    Ok(())
}

fn check_mesh_builtin_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mut builtins = Vec::new();
    for (_, v) in attrs.iter().filter(|(k, _)| k == "builtin") {
        reject_xml_entity("mesh.builtin", v)?;
        builtins.push(v.trim().to_ascii_lowercase());
    }
    if !builtins.is_empty() {
        state.builtin_mesh_count = state.builtin_mesh_count.saturating_add(1);
        if state.builtin_mesh_count > MAX_XML_BUILTIN_MESHES {
            return Err(ToolError::InvalidInput(format!(
                "procedural `<mesh builtin>` count exceeds safety limit ({MAX_XML_BUILTIN_MESHES})"
            )));
        }
    }

    let mut local_max_p0: f64 = 0.0;
    let mut local_max_p1: f64 = 0.0;
    for (_, raw_vert) in attrs.iter().filter(|(k, _)| k == "vertex") {
        let verts = (raw_vert.split_whitespace().count() as u64).div_ceil(3);
        state.max_mesh_vertices = state.max_mesh_vertices.max(verts);
    }
    for (_, raw_params) in attrs.iter().filter(|(k, _)| k == "params") {
        let vals: Result<Vec<f64>, ToolError> = raw_params
            .split_whitespace()
            .map(|t| {
                let v: f64 = t.parse().map_err(|_| {
                    ToolError::InvalidInput(format!("invalid `<mesh params>` value `{t}`"))
                })?;
                if !v.is_finite() {
                    return Err(ToolError::InvalidInput(format!(
                        "non-finite `<mesh params>` value `{t}`"
                    )));
                }
                Ok(v.abs())
            })
            .collect();
        let vals = vals?;
        let p0 = vals.first().copied().unwrap_or(0.0);
        let p1 = vals.get(1).copied().unwrap_or(0.0);
        local_max_p0 = local_max_p0.max(p0);
        local_max_p1 = local_max_p1.max(p1);
        state.max_seen_mesh_p0 = state.max_seen_mesh_p0.max(p0);
        if p0 > 256.0 || p1 > 256.0 || p0 * p1 > 16_384.0 {
            return Err(ToolError::InvalidInput(
                "`<mesh>` resolution `params` exceed safety limit".to_owned(),
            ));
        }
        for kind in &builtins {
            if matches!(kind.as_str(), "wedge" | "plate") && (p0 > 128.0 || p1 > 128.0) {
                return Err(ToolError::InvalidInput(format!(
                    "`<mesh builtin=\"{kind}\">` resolution params exceed safety limit"
                )));
            }
        }
    }

    let eff_p0 = if local_max_p0 > 0.0 {
        local_max_p0
    } else {
        state.max_seen_mesh_p0
    };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    for kind in &builtins {
        let est_verts: u64 = match kind.as_str() {
            "supersphere" | "supertorus" => {
                state.has_supersphere_or_supertorus_mesh = true;
                if eff_p0 > 64.0 {
                    return Err(ToolError::InvalidInput(format!(
                        "`<mesh builtin=\"{kind}\">` resolution params exceed safety limit"
                    )));
                }
                let r = (eff_p0.ceil() as u64).saturating_add(1);
                r.saturating_mul(r)
            }
            "wedge" | "plate" => {
                let rx = (eff_p0.ceil() as u64).saturating_add(1);
                let ry = (local_max_p1.ceil() as u64).saturating_add(1);
                rx.saturating_mul(ry)
            }
            "sphere" => 2_600,
            "hemisphere" => 300,
            "cone" => (eff_p0.ceil() as u64).saturating_mul(2).saturating_add(2),
            _ => 0,
        };
        state.max_mesh_vertices = state.max_mesh_vertices.max(est_verts);
    }
    Ok(())
}

fn check_numeric_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "size") {
        let n = parse_u64_attr("numeric.size", raw)?;
        state.total_numeric_scalars = state.total_numeric_scalars.saturating_add(n);
        if n > MAX_XML_NUMERIC_SINGLE || state.total_numeric_scalars > MAX_XML_NUMERIC_TOTAL {
            return Err(ToolError::InvalidInput(format!(
                "`<numeric size=\"{n}\">` exceeds safety limit ({MAX_XML_NUMERIC_SINGLE} per item, {MAX_XML_NUMERIC_TOTAL} total)"
            )));
        }
    }
    Ok(())
}

fn check_size_tag(attrs: &[(String, &str)], state: &mut XmlSafetyState) -> Result<(), ToolError> {
    for (k, v) in attrs {
        match k.as_str() {
            "memory" => {
                state.explicit_memory_bytes = check_memory_spec(v)?;
            }
            "nstack" | "nuserdata" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_SIZE_SCALARS {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size {k}=\"{t}\">` exceeds safety limit ({MAX_XML_SIZE_SCALARS})"
                        )));
                    }
                    if k == "nstack" {
                        state.explicit_nstack = state.explicit_nstack.max(n);
                    }
                }
            }
            "njmax" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_NJMAX {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size njmax=\"{t}\">` exceeds safety limit ({MAX_XML_NJMAX})"
                        )));
                    }
                    state.explicit_njmax = Some(state.explicit_njmax.unwrap_or(0).max(n));
                }
            }
            "nconmax" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_NCONMAX {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size nconmax=\"{t}\">` exceeds safety limit ({MAX_XML_NCONMAX})"
                        )));
                    }
                    state.explicit_nconmax = Some(state.explicit_nconmax.unwrap_or(0).max(n));
                }
            }
            "nkey" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_NKEY {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size nkey=\"{t}\">` exceeds safety limit ({MAX_XML_NKEY})"
                        )));
                    }
                    state.total_keys = state.total_keys.max(n);
                }
            }
            attr if attr.starts_with("nuser_") => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(attr, t)?;
                    if n > MAX_XML_NUSER {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size {attr}=\"{t}\">` exceeds safety limit ({MAX_XML_NUSER})"
                        )));
                    }
                    record_nuser_attr(attr, n, state);
                }
            }
            _ => {}
        }
    }
    Ok(())
}

fn record_nuser_attr(attr: &str, n: u64, state: &mut XmlSafetyState) {
    match attr {
        "nuser_body" => state.nuser_body = state.nuser_body.max(n),
        "nuser_jnt" => state.nuser_jnt = state.nuser_jnt.max(n),
        "nuser_geom" => state.nuser_geom = state.nuser_geom.max(n),
        "nuser_site" => state.nuser_site = state.nuser_site.max(n),
        "nuser_cam" => state.nuser_cam = state.nuser_cam.max(n),
        "nuser_tendon" => state.nuser_tendon = state.nuser_tendon.max(n),
        "nuser_actuator" => state.nuser_actuator = state.nuser_actuator.max(n),
        "nuser_sensor" => state.nuser_sensor = state.nuser_sensor.max(n),
        _ => {}
    }
}

/// Enforce cumulative entity, deferred `<default>`, `nuser_*`, keyframe, and
/// quadratic arena allocation budgets *before* handing XML to `cortenforge-mj-compile`.
fn finalize_xml_safety(state: &XmlSafetyState) -> Result<(), ToolError> {
    if state.has_supersphere_or_supertorus_mesh && state.max_seen_mesh_p0 > 64.0 {
        return Err(ToolError::InvalidInput(
            "procedural `<mesh builtin>` resolution params exceed safety limit".to_owned(),
        ));
    }

    if state.untyped_texture_count > 0 && (state.max_seen_tex_w > 0 || state.max_seen_tex_h > 0) {
        let per_tex = state
            .max_seen_tex_w
            .saturating_mul(state.max_seen_tex_w)
            .saturating_mul(6)
            .max(state.max_seen_tex_w.saturating_mul(state.max_seen_tex_h));
        let extra = per_tex.saturating_mul(state.untyped_texture_count);
        if state.total_texture_pixels.saturating_add(extra) > MAX_XML_TEXTURE_PIXELS {
            return Err(ToolError::InvalidInput(format!(
                "deferred `<texture>` size exceeds safety limit ({MAX_XML_TEXTURE_PIXELS} pixels)"
            )));
        }
    }

    let mut deferred_flex_points: u64 = state
        .mesh_flexcomp_copies
        .saturating_mul(state.max_mesh_vertices);
    for (axes, mult, counted) in &state.untyped_flexcomp_cellcounts {
        let nodes = cellcount_nodes(axes, state.max_default_flex_order)?;
        deferred_flex_points = deferred_flex_points
            .saturating_add(nodes.saturating_sub(*counted).saturating_mul(*mult));
    }
    let total_flex_points = state
        .total_flexcomp_points
        .saturating_add(deferred_flex_points);
    if total_flex_points > MAX_XML_FLEXCOMP_POINTS {
        return Err(ToolError::InvalidInput(format!(
            "cumulative `<flexcomp>` points ({total_flex_points}) exceed safety limit ({MAX_XML_FLEXCOMP_POINTS})"
        )));
    }
    let total_bodies = state.total_bodies.saturating_add(deferred_flex_points);
    if total_bodies > u64::try_from(MAX_SIM_BODIES).unwrap_or(10_000) {
        return Err(ToolError::InvalidInput(format!(
            "model body count ({total_bodies}) exceeds safety limit ({MAX_SIM_BODIES})"
        )));
    }
    let total_dofs = state
        .current_dofs()
        .saturating_add(deferred_flex_points.saturating_mul(3));
    if total_dofs > u64::try_from(MAX_SIM_NV).unwrap_or(2_000) {
        return Err(ToolError::InvalidInput(format!(
            "model velocity DOFs ({total_dofs}) exceed safety limit ({MAX_SIM_NV})"
        )));
    }

    let eff_tendons = state.raw_tendons.saturating_mul(state.max_replicate_mult);
    let eff_actuators = state.raw_actuators.saturating_mul(state.max_replicate_mult);
    let eff_sensors = state.raw_sensors.saturating_mul(state.max_replicate_mult);
    let eff_equalities = state
        .raw_equalities
        .saturating_mul(state.max_replicate_mult);
    let eff_pairs = state.raw_pairs.saturating_mul(state.max_replicate_mult);

    if eff_tendons > MAX_XML_GLOBAL_OBJECTS
        || eff_actuators > MAX_XML_GLOBAL_OBJECTS
        || eff_sensors > MAX_XML_GLOBAL_OBJECTS
        || eff_equalities > MAX_XML_GLOBAL_OBJECTS
    {
        return Err(ToolError::InvalidInput(format!(
            "expanded tendon/actuator/sensor/equality count exceeds safety limit ({MAX_XML_GLOBAL_OBJECTS})"
        )));
    }
    if eff_pairs > MAX_XML_PAIRS {
        return Err(ToolError::InvalidInput(format!(
            "expanded contact pair count ({eff_pairs}) exceeds safety limit ({MAX_XML_PAIRS})"
        )));
    }

    let user_scalars = total_bodies
        .saturating_mul(state.nuser_body)
        .saturating_add(state.total_joints.saturating_mul(state.nuser_jnt))
        .saturating_add(state.total_geoms.saturating_mul(state.nuser_geom))
        .saturating_add(state.total_sites.saturating_mul(state.nuser_site))
        .saturating_add(state.total_cameras.saturating_mul(state.nuser_cam))
        .saturating_add(eff_tendons.saturating_mul(state.nuser_tendon))
        .saturating_add(eff_actuators.saturating_mul(state.nuser_actuator))
        .saturating_add(eff_sensors.saturating_mul(state.nuser_sensor));
    let user_bytes = user_scalars.saturating_mul(8);
    if user_bytes > MAX_XML_AUX_BUFFER_BYTES {
        return Err(ToolError::InvalidInput(format!(
            "estimated `nuser_*` buffer size ({user_bytes} bytes) exceeds safety limit ({MAX_XML_AUX_BUFFER_BYTES} bytes)"
        )));
    }

    let key_bytes = state
        .total_keys
        .saturating_mul(
            total_dofs
                .saturating_mul(2)
                .saturating_add(eff_actuators)
                .saturating_add(16),
        )
        .saturating_mul(8);
    if key_bytes > MAX_XML_AUX_BUFFER_BYTES {
        return Err(ToolError::InvalidInput(format!(
            "estimated keyframe buffer size ({key_bytes} bytes) exceeds safety limit ({MAX_XML_AUX_BUFFER_BYTES} bytes)"
        )));
    }

    check_arena_budget(state, total_dofs, eff_equalities)
}

fn check_arena_budget(
    state: &XmlSafetyState,
    total_dofs: u64,
    eff_equalities: u64,
) -> Result<(), ToolError> {
    // Mirror `cortenforge-mj-compile`'s quadratic `compute_narena` formula so
    // oversized auto-arenas are rejected before `load_xml` allocates them.
    if state.explicit_memory_bytes.is_none() {
        let eff_njmax = state
            .explicit_njmax
            .unwrap_or_else(|| 500_u64.max(total_dofs.saturating_mul(4)));
        let eff_nconmax = state.explicit_nconmax.unwrap_or(500);
        let ndense = eff_njmax
            .saturating_add(eff_equalities)
            .saturating_add(total_dofs);
        let est_arena = 40_u64
            .saturating_mul(ndense.saturating_mul(ndense))
            .saturating_add(12_u64.saturating_mul(eff_njmax.saturating_mul(eff_njmax)))
            .saturating_add(24_u64.saturating_mul(eff_njmax.saturating_mul(total_dofs)))
            .saturating_add(eff_nconmax.saturating_mul(512))
            .saturating_add(state.explicit_nstack.saturating_mul(8));
        if est_arena > u64::from(MAX_SIM_ARENA_BYTES) {
            return Err(ToolError::InvalidInput(format!(
                "estimated MuJoCo arena ({est_arena} bytes) exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes); reduce `njmax`, DOFs, or set `<size memory=\"...\"/>`"
            )));
        }
    }
    Ok(())
}

fn check_memory_spec(raw: &str) -> Result<Option<u64>, ToolError> {
    let trimmed = raw.trim();
    if trimmed == "-1" || trimmed == "0" {
        return Ok(None);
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
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    Ok(Some(bytes.ceil() as u64))
}

fn reject_xml_entity(attr_name: &str, raw: &str) -> Result<(), ToolError> {
    if raw.contains('&') {
        return Err(ToolError::InvalidInput(format!(
            "XML character entities are not permitted in `{attr_name}`"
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
