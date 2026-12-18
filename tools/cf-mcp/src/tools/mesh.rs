//! Mesh inspection, repair, conversion, printability, and shell-generation MCP
//! tools powered by `cortenforge::mesh`.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::Path;

use cortenforge::mesh::io;
use cortenforge::mesh::measure;
use cortenforge::mesh::printability::{
    IssueSeverity, PrinterConfig, find_optimal_orientation, validate_for_printing,
};
use cortenforge::mesh::repair::{
    self, MeshReport, RepairParams, fill_holes, fix_winding_order, keep_largest_component,
};
use cortenforge::mesh::shell::{ShellBuilder, validate_shell};
use cortenforge::mesh::types::IndexedMesh;
use serde::Deserialize;
use serde_json::{Value, json};

use crate::sandbox::SandboxError;
use crate::tools::{
    McpTool, ToolContext, ToolError, json_f64, parse_args, require_finite, require_non_neg_finite,
    require_pos_finite, require_vec3_pos_finite,
};

/// Maximum estimated voxels for `mesh_shell` high-quality / offset SDF paths
/// (accounts for dual `ScalarGrid` + flood-fill allocations in `mesh-offset`).
const MAX_SHELL_VOXELS: u32 = 2_000_000;
/// Maximum orientation samples accepted by `mesh_printability`.
const MAX_ORIENTATION_SAMPLES: usize = 256;
/// Maximum vertices accepted from a loaded mesh file.
const MAX_MESH_VERTICES: usize = 2_000_000;
/// Maximum faces accepted from a loaded mesh file.
const MAX_MESH_FACES: usize = 4_000_000;
/// Safe upper bound on `|coord| / (2 * weld_epsilon)` so spatial-hash cell
/// indices never approach `i64::MAX`.
const MAX_WELD_GRID_COORD: f64 = 4.0e18;
/// Coordinate magnitude cap for PCA OBB computation (`d^2` stays finite).
const MAX_OBB_COORD: f64 = 1.0e150;

fn mesh_report_json(report: &MeshReport) -> Value {
    let winding = report.winding.map(|w| {
        json!({
            "interior_edges": w.interior_edges,
            "inconsistent_edges": w.inconsistent_edges,
            "boundary_edges": w.boundary_edges,
            "non_manifold_edges": w.non_manifold_edges,
            "degenerate_faces": w.degenerate_faces,
            "has_inconsistent_winding": w.has_inconsistent_winding(),
        })
    });
    json!({
        "vertex_count": report.vertex_count,
        "face_count": report.face_count,
        "edge_count": report.edge_count,
        "boundary_edge_count": report.boundary_edge_count,
        "non_manifold_edge_count": report.non_manifold_edge_count,
        "degenerate_face_count": report.degenerate_face_count,
        "duplicate_face_count": report.duplicate_face_count,
        "is_watertight": report.is_watertight,
        "is_manifold": report.is_manifold,
        "is_inside_out": report.is_inside_out,
        "winding": winding,
    })
}

/// Deduplicate bitwise-identical vertices (normalizing `-0.0` to `+0.0`).
///
/// STL files encode three raw coordinates per triangle with no vertex table,
/// so every loaded STL is disconnected triangle soup until identical vertices
/// are merged. Exact coordinate deduplication reconstructs shared topology
/// without shifting any vertex position.
fn deduplicate_exact_vertices(mesh: &mut IndexedMesh) -> usize {
    if mesh.vertices.is_empty() {
        return 0;
    }
    let original_vertices = mesh.vertices.len();
    let mut table: BTreeMap<(u64, u64, u64), u32> = BTreeMap::new();
    let mut new_vertices = Vec::with_capacity(original_vertices);
    let mut remap = Vec::with_capacity(original_vertices);

    for v in &mesh.vertices {
        let key = (canon_bits(v.x), canon_bits(v.y), canon_bits(v.z));
        let idx = *table.entry(key).or_insert_with(|| {
            // `IndexedMesh` uses `u32` vertex indices.
            #[allow(clippy::cast_possible_truncation)]
            let next = new_vertices.len() as u32;
            new_vertices.push(*v);
            next
        });
        remap.push(idx);
    }

    let merged = original_vertices.saturating_sub(new_vertices.len());
    if merged == 0 {
        return 0;
    }
    for face in &mut mesh.faces {
        for idx in face.iter_mut() {
            if let Some(&mapped) = remap.get(*idx as usize) {
                *idx = mapped;
            }
        }
    }
    mesh.vertices = new_vertices;
    merged
}

fn canon_bits(v: f64) -> u64 {
    if v == 0.0 {
        0.0_f64.to_bits()
    } else if v.is_nan() {
        f64::NAN.to_bits()
    } else {
        v.to_bits()
    }
}

/// Read up to `buf.len()` bytes, retrying `EINTR` and handling short reads.
fn read_up_to<R: Read>(reader: &mut R, buf: &mut [u8]) -> std::io::Result<usize> {
    let mut total = 0usize;
    while total < buf.len() {
        match reader.read(&mut buf[total..]) {
            Ok(0) => break,
            Ok(n) => total += n,
            Err(err) if err.kind() == std::io::ErrorKind::Interrupted => {}
            Err(err) => return Err(err),
        }
    }
    Ok(total)
}

fn check_mesh_file_limits(
    resolved: &Path,
    raw_path: &str,
    max_file_bytes: u64,
) -> Result<(), ToolError> {
    let meta = fs::metadata(resolved).map_err(|source| SandboxError::Io {
        path: raw_path.to_owned(),
        source,
    })?;
    let file_len = meta.len();
    if file_len > max_file_bytes {
        return Err(SandboxError::FileTooLarge {
            path: raw_path.to_owned(),
            max_bytes: max_file_bytes,
        }
        .into());
    }

    if SupportedMeshFormat::from_path(resolved) == Some(SupportedMeshFormat::Stl) {
        let mut file = File::open(resolved).map_err(|source| SandboxError::Io {
            path: raw_path.to_owned(),
            source,
        })?;
        let mut header = [0_u8; 84];
        let n = read_up_to(&mut file, &mut header).map_err(|source| SandboxError::Io {
            path: raw_path.to_owned(),
            source,
        })?;
        if n == 84 {
            let text = String::from_utf8_lossy(&header[..80]);
            let starts_solid = text.trim_start().starts_with("solid");
            let face_count = u32::from_le_bytes([header[80], header[81], header[82], header[83]]);
            let expected_bin_len =
                84_u64.saturating_add(50_u64.saturating_mul(u64::from(face_count)));
            let is_binary =
                !starts_solid || header[..80].contains(&0) || file_len == expected_bin_len;
            if is_binary {
                if u64::from(face_count) > MAX_MESH_FACES as u64 {
                    return Err(ToolError::Execution(format!(
                        "binary STL `{raw_path}` declares {face_count} faces, exceeding safety limit ({MAX_MESH_FACES})"
                    )));
                }
                if expected_bin_len > file_len {
                    return Err(ToolError::Execution(format!(
                        "binary STL `{raw_path}` is truncated: header declares {face_count} faces ({expected_bin_len} bytes) but file is {file_len} bytes"
                    )));
                }
            }
        }
    }
    Ok(())
}

fn validate_loaded_mesh(mesh: &IndexedMesh, raw_path: &str) -> Result<(), ToolError> {
    if mesh.vertices.len() > MAX_MESH_VERTICES {
        return Err(ToolError::Execution(format!(
            "mesh `{raw_path}` has {} vertices, exceeding safety limit ({MAX_MESH_VERTICES})",
            mesh.vertices.len()
        )));
    }
    if mesh.faces.len() > MAX_MESH_FACES {
        return Err(ToolError::Execution(format!(
            "mesh `{raw_path}` has {} faces, exceeding safety limit ({MAX_MESH_FACES})",
            mesh.faces.len()
        )));
    }
    if let Some((idx, v)) = mesh
        .vertices
        .iter()
        .enumerate()
        .find(|(_, v)| !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite())
    {
        return Err(ToolError::Execution(format!(
            "mesh `{raw_path}` vertex {idx} has non-finite coordinates ({}, {}, {})",
            v.x, v.y, v.z
        )));
    }
    let n_verts = mesh.vertices.len();
    for (face_idx, face) in mesh.faces.iter().enumerate() {
        for &vi in face {
            if (vi as usize) >= n_verts {
                return Err(ToolError::Execution(format!(
                    "mesh `{raw_path}` face {face_idx} references out-of-bounds vertex index {vi} (vertex_count = {n_verts})"
                )));
            }
        }
    }
    Ok(())
}

fn max_abs_coord(mesh: &IndexedMesh) -> f64 {
    mesh.vertices.iter().fold(0.0_f64, |acc, v| {
        acc.max(v.x.abs()).max(v.y.abs()).max(v.z.abs())
    })
}

fn check_weld_epsilon_range(mesh: &IndexedMesh, weld_epsilon: f64) -> Result<(), ToolError> {
    let cell_size = 2.0 * weld_epsilon;
    if !cell_size.is_finite() || cell_size <= 0.0 {
        return Err(ToolError::InvalidInput(format!(
            "`weld_epsilon` ({weld_epsilon}) is out of representable range for vertex welding"
        )));
    }
    let max_coord = max_abs_coord(mesh);
    if !(max_coord / cell_size).is_finite() || max_coord / cell_size >= MAX_WELD_GRID_COORD {
        return Err(ToolError::InvalidInput(format!(
            "`weld_epsilon` ({weld_epsilon}) is too small for mesh coordinate magnitude ({max_coord:e})"
        )));
    }
    Ok(())
}

fn load_indexed_mesh(
    ctx: &ToolContext<'_>,
    raw_path: &str,
    dedup_stl: bool,
) -> Result<(IndexedMesh, Vec<String>, usize), ToolError> {
    let resolved = ctx.root().resolve_read(raw_path)?;
    let fmt = detect_supported_format(&resolved, raw_path)?;
    check_mesh_file_limits(&resolved, raw_path, ctx.max_file_bytes())?;
    match fmt {
        SupportedMeshFormat::Obj => {
            let attr = io::load_obj_attributed(&resolved).map_err(|e| {
                ToolError::Execution(format!("failed to load OBJ `{raw_path}`: {e}"))
            })?;
            validate_loaded_mesh(&attr.geometry, raw_path)?;
            let groups: Vec<String> = attr.face_groups.keys().cloned().collect();
            Ok((attr.geometry, groups, 0))
        }
        SupportedMeshFormat::Stl => {
            let mut mesh = io::load_mesh(&resolved).map_err(|e| {
                ToolError::Execution(format!("failed to load STL `{raw_path}`: {e}"))
            })?;
            validate_loaded_mesh(&mesh, raw_path)?;
            let merged = if dedup_stl {
                deduplicate_exact_vertices(&mut mesh)
            } else {
                0
            };
            Ok((mesh, Vec::new(), merged))
        }
        SupportedMeshFormat::Ply | SupportedMeshFormat::ThreeMf => {
            let mesh = io::load_mesh(&resolved).map_err(|e| {
                ToolError::Execution(format!("failed to load mesh `{raw_path}`: {e}"))
            })?;
            validate_loaded_mesh(&mesh, raw_path)?;
            Ok((mesh, Vec::new(), 0))
        }
    }
}

// =============================================================================
// 1. mesh_inspect
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct MeshInspectArgs {
    path: String,
    #[serde(default = "default_true")]
    include_obb: bool,
    #[serde(default = "default_true")]
    weld_stl: bool,
}

const fn default_true() -> bool {
    true
}

pub(crate) struct MeshInspectTool;

impl McpTool for MeshInspectTool {
    fn name(&self) -> &'static str {
        "mesh_inspect"
    }

    fn description(&self) -> &'static str {
        "Load a triangle mesh (STL, OBJ with face groups, PLY, or 3MF) inside the workspace root and return topology validation, winding census, AABB dimensions, volume, surface area, and optional oriented bounding box (OBB)."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["path"],
            "additionalProperties": false,
            "properties": {
                "path": { "type": "string", "description": "Workspace-relative path to input mesh (.stl, .obj, .ply, .3mf)." },
                "include_obb": { "type": "boolean", "description": "Whether to compute PCA oriented bounding box (default: true)." },
                "weld_stl": { "type": "boolean", "description": "Exact-coordinate vertex deduplication when loading unindexed STL files (default: true)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: MeshInspectArgs = parse_args(args)?;
        let (mesh, face_groups, stl_dedup) = load_indexed_mesh(ctx, &req.path, req.weld_stl)?;
        let report = repair::validate_mesh(&mesh);
        let dims = measure::dimensions(&mesh);
        let components = repair::find_connected_components(&mesh);

        let obb_json = if req.include_obb
            && !mesh.vertices.is_empty()
            && max_abs_coord(&mesh) <= MAX_OBB_COORD
        {
            let obb = measure::oriented_bounding_box(&mesh);
            let ext = obb.extents();
            Some(json!({
                "center": [json_f64(obb.center.x), json_f64(obb.center.y), json_f64(obb.center.z)],
                "extents": [json_f64(ext.x), json_f64(ext.y), json_f64(ext.z)],
                "volume": json_f64(obb.volume),
            }))
        } else {
            None
        };

        Ok(json!({
            "path": req.path,
            "is_empty": mesh.faces.is_empty(),
            "report": mesh_report_json(&report),
            "component_count": components.component_count,
            "face_groups": face_groups,
            "stl_vertices_deduplicated": stl_dedup,
            "signed_volume": json_f64(mesh.signed_volume()),
            "surface_area": json_f64(mesh.surface_area()),
            "dimensions": {
                "min": [json_f64(dims.min.x), json_f64(dims.min.y), json_f64(dims.min.z)],
                "max": [json_f64(dims.max.x), json_f64(dims.max.y), json_f64(dims.max.z)],
                "width": json_f64(dims.width),
                "depth": json_f64(dims.depth),
                "height": json_f64(dims.height),
                "diagonal": json_f64(dims.diagonal),
            },
            "obb": obb_json,
        }))
    }
}

// =============================================================================
// 2. mesh_repair
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct MeshRepairArgs {
    input_path: String,
    output_path: String,
    #[serde(default)]
    preset: Option<String>,
    #[serde(default)]
    weld_epsilon: Option<f64>,
    #[serde(default)]
    fill_holes: bool,
    #[serde(default)]
    max_hole_edges: Option<usize>,
    #[serde(default)]
    fix_winding: bool,
    #[serde(default)]
    keep_largest_component: bool,
}

pub(crate) struct MeshRepairTool;

impl McpTool for MeshRepairTool {
    fn name(&self) -> &'static str {
        "mesh_repair"
    }

    fn description(&self) -> &'static str {
        "Repair a mesh (vertex welding, degenerate/duplicate face cleanup, optional hole filling, winding fix, and largest-component filtering), save the repaired mesh inside the workspace root, and report before/after topology."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["input_path", "output_path"],
            "additionalProperties": false,
            "properties": {
                "input_path": { "type": "string", "description": "Workspace-relative path to input mesh." },
                "output_path": { "type": "string", "description": "Workspace-relative path for repaired mesh." },
                "preset": { "type": "string", "enum": ["default", "scans", "cad", "printing"], "description": "Repair parameter preset (default: `default`)." },
                "weld_epsilon": { "type": "number", "exclusiveMinimum": 0.0, "description": "Optional override for vertex welding distance threshold (> 0)." },
                "fill_holes": { "type": "boolean", "description": "Fill boundary loops after core repair (default: false)." },
                "max_hole_edges": { "type": "integer", "minimum": 3, "maximum": 10000, "description": "Max edges per hole to fill when fill_holes is true (default: 64)." },
                "fix_winding": { "type": "boolean", "description": "Harmonize per-component face winding order (default: false)." },
                "keep_largest_component": { "type": "boolean", "description": "Discard smaller disconnected shells (default: false)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: MeshRepairArgs = parse_args(args)?;
        let _ = detect_supported_format(Path::new(&req.output_path), &req.output_path)?;

        let mut params = match req.preset.as_deref().unwrap_or("default") {
            "default" => RepairParams::default(),
            "scans" => RepairParams::for_scans(),
            "cad" => RepairParams::for_cad(),
            "printing" => RepairParams::for_printing(),
            other => {
                return Err(ToolError::InvalidInput(format!(
                    "`preset` must be default|scans|cad|printing, got `{other}`"
                )));
            }
        };
        if let Some(eps) = req.weld_epsilon {
            params.weld_epsilon = require_pos_finite("weld_epsilon", eps)?;
        }
        if let Some(max_edges) = req.max_hole_edges
            && !(3..=10_000).contains(&max_edges)
        {
            return Err(ToolError::InvalidInput(format!(
                "`max_hole_edges` must be in 3..=10000, got {max_edges}"
            )));
        }

        let (mut mesh, _, _) = load_indexed_mesh(ctx, &req.input_path, false)?;
        check_weld_epsilon_range(&mesh, params.weld_epsilon)?;

        let before = repair::validate_mesh(&mesh);
        let summary = repair::repair_mesh(&mut mesh, &params);
        if req.keep_largest_component {
            keep_largest_component(&mut mesh);
        }
        let holes_filled = if req.fill_holes {
            let max_edges = req.max_hole_edges.unwrap_or(64);
            fill_holes(&mut mesh, max_edges)
                .map_err(|e| ToolError::Execution(format!("hole filling failed: {e}")))?
        } else {
            0
        };
        if req.fix_winding {
            fix_winding_order(&mut mesh)
                .map_err(|e| ToolError::Execution(format!("winding fix failed: {e}")))?;
        }
        let after = repair::validate_mesh(&mesh);

        let out_path = ctx.root().resolve_write(&req.output_path)?;
        io::save_mesh(&mesh, &out_path)
            .map_err(|e| ToolError::Execution(format!("failed to save repaired mesh: {e}")))?;

        Ok(json!({
            "output_path": ctx.root().relative_display(&out_path),
            "summary": {
                "initial_vertices": summary.initial_vertices,
                "initial_faces": summary.initial_faces,
                "final_vertices": mesh.vertex_count(),
                "final_faces": mesh.face_count(),
                "vertices_welded": summary.vertices_welded,
                "degenerates_removed": summary.degenerates_removed,
                "duplicates_removed": summary.duplicates_removed,
                "unreferenced_removed": summary.unreferenced_removed,
                "holes_filled": holes_filled,
                "winding_fixed": req.fix_winding,
            },
            "before": mesh_report_json(&before),
            "after": mesh_report_json(&after),
        }))
    }
}

// =============================================================================
// 3. mesh_convert
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct MeshConvertArgs {
    input_path: String,
    output_path: String,
    #[serde(default = "default_true")]
    binary: bool,
}

pub(crate) struct MeshConvertTool;

impl McpTool for MeshConvertTool {
    fn name(&self) -> &'static str {
        "mesh_convert"
    }

    fn description(&self) -> &'static str {
        "Convert a triangle mesh between STL (binary/ASCII), OBJ (preserving face groups on OBJ→OBJ), PLY (binary/ASCII), and 3MF inside the workspace root."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["input_path", "output_path"],
            "additionalProperties": false,
            "properties": {
                "input_path": { "type": "string", "description": "Workspace-relative source mesh path (.stl, .obj, .ply, .3mf)." },
                "output_path": { "type": "string", "description": "Workspace-relative target mesh path (.stl, .obj, .ply, .3mf)." },
                "binary": { "type": "boolean", "description": "Use binary encoding when writing STL or PLY (default: true)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: MeshConvertArgs = parse_args(args)?;
        let out_fmt = detect_supported_format(Path::new(&req.output_path), &req.output_path)?;
        let in_path = ctx.root().resolve_read(&req.input_path)?;
        let in_fmt = detect_supported_format(&in_path, &req.input_path)?;
        check_mesh_file_limits(&in_path, &req.input_path, ctx.max_file_bytes())?;

        if in_fmt == SupportedMeshFormat::Obj && out_fmt == SupportedMeshFormat::Obj {
            let attr = io::load_obj_attributed(&in_path)
                .map_err(|e| ToolError::Execution(format!("failed to load OBJ: {e}")))?;
            validate_loaded_mesh(&attr.geometry, &req.input_path)?;
            let out_path = ctx.root().resolve_write(&req.output_path)?;
            io::save_obj_attributed(&attr, &out_path)
                .map_err(|e| ToolError::Execution(format!("failed to save OBJ: {e}")))?;
            return Ok(json!({
                "input_format": in_fmt.extension(),
                "output_format": out_fmt.extension(),
                "output_path": ctx.root().relative_display(&out_path),
                "vertex_count": attr.geometry.vertices.len(),
                "face_count": attr.geometry.faces.len(),
                "face_groups_preserved": attr.face_groups.len(),
            }));
        }

        let mut mesh = io::load_mesh(&in_path)
            .map_err(|e| ToolError::Execution(format!("failed to load mesh: {e}")))?;
        validate_loaded_mesh(&mesh, &req.input_path)?;
        if in_fmt == SupportedMeshFormat::Stl && out_fmt != SupportedMeshFormat::Stl {
            deduplicate_exact_vertices(&mut mesh);
        }
        let out_path = ctx.root().resolve_write(&req.output_path)?;
        match out_fmt {
            SupportedMeshFormat::Stl => io::save_stl(&mesh, &out_path, req.binary),
            SupportedMeshFormat::Obj => io::save_obj(&mesh, &out_path),
            SupportedMeshFormat::Ply => io::save_ply(&mesh, &out_path, req.binary),
            SupportedMeshFormat::ThreeMf => io::save_3mf(&mesh, &out_path),
        }
        .map_err(|e| ToolError::Execution(format!("failed to save mesh: {e}")))?;

        Ok(json!({
            "input_format": in_fmt.extension(),
            "output_format": out_fmt.extension(),
            "binary": req.binary,
            "output_path": ctx.root().relative_display(&out_path),
            "vertex_count": mesh.vertex_count(),
            "face_count": mesh.face_count(),
        }))
    }
}

/// Mesh formats supported by `cf-mcp` (independent of optional `mesh-io`
/// feature unification such as `step`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SupportedMeshFormat {
    Stl,
    Obj,
    Ply,
    ThreeMf,
}

impl SupportedMeshFormat {
    pub(crate) fn from_path(path: &Path) -> Option<Self> {
        let ext = path.extension()?.to_str()?.to_ascii_lowercase();
        match ext.as_str() {
            "stl" => Some(Self::Stl),
            "obj" => Some(Self::Obj),
            "ply" => Some(Self::Ply),
            "3mf" => Some(Self::ThreeMf),
            _ => None,
        }
    }

    const fn extension(self) -> &'static str {
        match self {
            Self::Stl => "stl",
            Self::Obj => "obj",
            Self::Ply => "ply",
            Self::ThreeMf => "3mf",
        }
    }
}

pub(crate) fn detect_supported_format(
    path: &Path,
    raw: &str,
) -> Result<SupportedMeshFormat, ToolError> {
    SupportedMeshFormat::from_path(path).ok_or_else(|| {
        ToolError::InvalidInput(format!(
            "unsupported mesh extension for `{raw}` (supported: .stl, .obj, .ply, .3mf)"
        ))
    })
}

// =============================================================================
// 4. mesh_printability
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct MeshPrintabilityArgs {
    path: String,
    #[serde(default)]
    technology: Option<String>,
    #[serde(default)]
    min_wall_thickness: Option<f64>,
    #[serde(default)]
    max_overhang_angle: Option<f64>,
    #[serde(default)]
    build_volume: Option<[f64; 3]>,
    #[serde(default)]
    suggest_orientation: bool,
    #[serde(default)]
    orientation_samples: Option<usize>,
}

pub(crate) struct MeshPrintabilityTool;

impl McpTool for MeshPrintabilityTool {
    fn name(&self) -> &'static str {
        "mesh_printability"
    }

    fn description(&self) -> &'static str {
        "Validate a mesh for 3D printing (FDM, SLA, SLS, MJF) via mesh-printability — checks thin walls, overhangs, bridges, trapped volumes, build volume, and topology, with optional print-orientation optimization."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["path"],
            "additionalProperties": false,
            "properties": {
                "path": { "type": "string", "description": "Workspace-relative path to input mesh." },
                "technology": { "type": "string", "enum": ["fdm", "sla", "sls", "mjf"], "description": "3D printing technology preset (default: `fdm`)." },
                "min_wall_thickness": { "type": "number", "exclusiveMinimum": 0.0, "description": "Optional minimum wall thickness override (mm)." },
                "max_overhang_angle": { "type": "number", "minimum": 0.0, "maximum": 90.0, "description": "Optional max overhang angle from vertical in degrees (0..=90)." },
                "build_volume": { "type": "array", "items": { "type": "number", "exclusiveMinimum": 0.0 }, "minItems": 3, "maxItems": 3, "description": "Optional build volume [x, y, z] in mm (> 0)." },
                "suggest_orientation": { "type": "boolean", "description": "Run optimal print-orientation search (default: false)." },
                "orientation_samples": { "type": "integer", "minimum": 1, "maximum": 256, "description": "Candidate orientation samples when suggest_orientation is true (default: 24)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: MeshPrintabilityArgs = parse_args(args)?;
        if let Some(samples) = req.orientation_samples
            && (samples == 0 || samples > MAX_ORIENTATION_SAMPLES)
        {
            return Err(ToolError::InvalidInput(format!(
                "`orientation_samples` must be in 1..={MAX_ORIENTATION_SAMPLES}, got {samples}"
            )));
        }

        let mut cfg = match req.technology.as_deref().unwrap_or("fdm") {
            "fdm" => PrinterConfig::fdm_default(),
            "sla" => PrinterConfig::sla_default(),
            "sls" => PrinterConfig::sls_default(),
            "mjf" => PrinterConfig::mjf_default(),
            other => {
                return Err(ToolError::InvalidInput(format!(
                    "`technology` must be fdm|sla|sls|mjf, got `{other}`"
                )));
            }
        };
        if let Some(t) = req.min_wall_thickness {
            cfg = cfg.with_min_wall_thickness(require_pos_finite("min_wall_thickness", t)?);
        }
        if let Some(angle) = req.max_overhang_angle {
            let a = require_non_neg_finite("max_overhang_angle", angle)?;
            if a > 90.0 {
                return Err(ToolError::InvalidInput(format!(
                    "`max_overhang_angle` must be in [0, 90], got {a}"
                )));
            }
            cfg = cfg.with_max_overhang_angle(a);
        }
        if let Some(bv) = req.build_volume {
            let b = require_vec3_pos_finite("build_volume", bv)?;
            cfg = cfg.with_build_volume(b[0], b[1], b[2]);
        }

        let (mesh, _, _) = load_indexed_mesh(ctx, &req.path, true)?;

        let val = validate_for_printing(&mesh, &cfg)
            .map_err(|e| ToolError::Execution(format!("printability validation failed: {e}")))?;

        let mut critical = 0usize;
        let mut warnings = 0usize;
        let mut infos = 0usize;
        let issues: Vec<Value> = val
            .issues
            .iter()
            .map(|issue| {
                let sev = match issue.severity {
                    IssueSeverity::Critical => {
                        critical += 1;
                        "critical"
                    }
                    IssueSeverity::Warning => {
                        warnings += 1;
                        "warning"
                    }
                    IssueSeverity::Info => {
                        infos += 1;
                        "info"
                    }
                };
                json!({
                    "type": format!("{:?}", issue.issue_type),
                    "severity": sev,
                    "description": issue.description,
                    "affected_count": issue.affected_elements.len(),
                })
            })
            .collect();

        let orientation = if req.suggest_orientation {
            let samples = req.orientation_samples.unwrap_or(24);
            let opt = find_optimal_orientation(&mesh, &cfg, samples);
            let q = opt.rotation.quaternion();
            Some(json!({
                "quaternion_wxyz": [json_f64(q.w), json_f64(q.i), json_f64(q.j), json_f64(q.k)],
                "support_volume": json_f64(opt.support_volume),
                "overhang_area": json_f64(opt.overhang_area),
                "score": json_f64(opt.score),
            }))
        } else {
            None
        };

        Ok(json!({
            "technology": cfg.technology.as_str(),
            "is_printable": val.is_printable(),
            "summary": val.summary(),
            "counts": {
                "critical": critical,
                "warning": warnings,
                "info": infos,
                "thin_walls": val.thin_walls.len(),
                "overhangs": val.overhangs.len(),
                "long_bridges": val.long_bridges.len(),
                "trapped_volumes": val.trapped_volumes.len(),
                "self_intersecting": val.self_intersecting.len(),
                "small_features": val.small_features.len(),
            },
            "issues": issues,
            "recommended_orientation": orientation,
        }))
    }
}

// =============================================================================
// 5. mesh_shell
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct MeshShellArgs {
    input_path: String,
    output_path: String,
    wall_thickness: f64,
    #[serde(default)]
    offset: Option<f64>,
    #[serde(default)]
    voxel_size: Option<f64>,
    #[serde(default)]
    method: Option<String>,
}

pub(crate) struct MeshShellTool;

impl McpTool for MeshShellTool {
    fn name(&self) -> &'static str {
        "mesh_shell"
    }

    fn description(&self) -> &'static str {
        "Generate a watertight printable shell around an input surface mesh via mesh-shell, validate the resulting shell, and write it inside the workspace root."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["input_path", "output_path", "wall_thickness"],
            "additionalProperties": false,
            "properties": {
                "input_path": { "type": "string", "description": "Workspace-relative path to input mesh." },
                "output_path": { "type": "string", "description": "Workspace-relative path for generated shell mesh." },
                "wall_thickness": { "type": "number", "exclusiveMinimum": 0.0, "description": "Shell wall thickness (mm, > 0)." },
                "offset": { "type": "number", "description": "Optional pre-offset before shelling (mm)." },
                "voxel_size": { "type": "number", "exclusiveMinimum": 0.0, "description": "Optional voxel size (mm) for `high_quality` SDF shelling and `offset` SDF pre-offset." },
                "method": { "type": "string", "enum": ["fast", "high_quality"], "description": "Wall generation method (default: `fast`)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: MeshShellArgs = parse_args(args)?;
        let wall = require_pos_finite("wall_thickness", req.wall_thickness)?;
        let offset = match req.offset {
            Some(o) => Some(require_finite("offset", o)?),
            None => None,
        };
        let voxel_size = match req.voxel_size {
            Some(v) => Some(require_pos_finite("voxel_size", v)?),
            None => None,
        };
        let method = req.method.as_deref().unwrap_or("fast");
        if method != "fast" && method != "high_quality" {
            return Err(ToolError::InvalidInput(format!(
                "`method` must be `fast` or `high_quality`, got `{method}`"
            )));
        }

        let _ = detect_supported_format(Path::new(&req.output_path), &req.output_path)?;
        let (mesh, _, _) = load_indexed_mesh(ctx, &req.input_path, true)?;

        if offset.is_some() {
            let off_vox = voxel_size.unwrap_or(0.75);
            check_shell_voxel_budget(&mesh, 0.0, offset.unwrap_or(0.0), off_vox)?;
        }
        if method == "high_quality" {
            // `ShellBuilder::high_quality()` defaults `sdf_voxel_size_mm` to 0.3 mm.
            let sdf_vox = voxel_size.unwrap_or(0.3);
            check_shell_voxel_budget(&mesh, wall, offset.unwrap_or(0.0), sdf_vox)?;
            check_weld_epsilon_range(&mesh, sdf_vox * 1e-3)?;
        }

        // Apply preset (`high_quality` / `fast`) BEFORE `.voxel_size()` because
        // `high_quality()` sets `sdf_voxel_size_mm = 0.3`.
        let mut builder = ShellBuilder::new(&mesh).wall_thickness(wall);
        builder = if method == "high_quality" {
            builder.high_quality()
        } else {
            builder.fast()
        };
        if let Some(o) = offset {
            builder = builder.offset(o);
        }
        if let Some(v) = voxel_size {
            builder = builder.voxel_size(v).offset_voxel_size(v);
        }

        let built = builder
            .build()
            .map_err(|e| ToolError::Execution(format!("shell generation failed: {e}")))?;
        let validation = validate_shell(&built.mesh);

        let out_path = ctx.root().resolve_write(&req.output_path)?;
        io::save_mesh(&built.mesh, &out_path)
            .map_err(|e| ToolError::Execution(format!("failed to save shell mesh: {e}")))?;

        let issue_texts: Vec<String> = validation.issues.iter().map(|i| format!("{i:?}")).collect();

        Ok(json!({
            "output_path": ctx.root().relative_display(&out_path),
            "method": method,
            "effective_wall_method": format!("{:?}", built.shell_stats.wall_method),
            "vertex_count": built.mesh.vertex_count(),
            "face_count": built.mesh.face_count(),
            "is_printable": validation.is_printable(),
            "is_valid": validation.is_valid(),
            "issues": issue_texts,
        }))
    }
}

fn check_shell_voxel_budget(
    mesh: &IndexedMesh,
    wall: f64,
    offset: f64,
    voxel_size: f64,
) -> Result<(), ToolError> {
    let dims = measure::dimensions(mesh);
    // `OffsetConfig::default()` pads by 5 cells on each side (`10 * voxel_size`
    // across each axis) in addition to `wall + |offset|` per side.
    let extension = (wall + offset.abs()) + 5.0 * voxel_size;
    if !extension.is_finite() {
        return Err(ToolError::InvalidInput(
            "shell offset/wall/voxel_size extension overflowed to non-finite".to_owned(),
        ));
    }
    let mins = [
        dims.min.x - extension,
        dims.min.y - extension,
        dims.min.z - extension,
    ];
    let maxs = [
        dims.max.x + extension,
        dims.max.y + extension,
        dims.max.z + extension,
    ];
    let max_cells = u64::from(MAX_SHELL_VOXELS);
    let max_cells_f64 = f64::from(MAX_SHELL_VOXELS);
    let mut voxels: u64 = 1;
    for i in 0..3 {
        let e = maxs[i] - mins[i];
        if !mins[i].is_finite()
            || !maxs[i].is_finite()
            || !e.is_finite()
            || e < 0.0
            || e / voxel_size > max_cells_f64
        {
            return Err(ToolError::InvalidInput(format!(
                "shell SDF voxel_size {voxel_size} exceeds safety budget ({MAX_SHELL_VOXELS} cells)"
            )));
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = ((e / voxel_size).ceil().max(1.0) as u64).saturating_add(1);
        voxels = voxels.saturating_mul(n);
        if voxels > max_cells {
            return Err(ToolError::InvalidInput(format!(
                "estimated shell SDF grid ({voxels} cells) exceeds safety limit ({MAX_SHELL_VOXELS}); increase `voxel_size`"
            )));
        }
    }
    Ok(())
}
