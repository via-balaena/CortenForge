//! Volumetric soft-FEM exchange inspection (`soft_tet_mesh_inspect`) and SDK
//! capability discovery (`sdk_info`) MCP tools.

use std::collections::BTreeMap;
use std::path::Path;

use cortenforge::mesh::io;
use cortenforge::mesh::types::{Bounded, FieldLocation, FieldResult, Point3, TetMesh, Vector3};
use cortenforge::sim::soft::{
    ImportedTetMesh, Mesh as SoftMesh, NeoHookean, boundary_surface_from_field_result,
};
use serde::Deserialize;
use serde_json::{Value, json};

use crate::tools::mesh::detect_supported_format;

use crate::tools::{McpTool, ToolContext, ToolError, json_f64, parse_args};

/// Maximum vertices accepted by `soft_tet_mesh_inspect`.
const MAX_SOFT_VERTICES: usize = 250_000;
/// Maximum tetrahedra accepted by `soft_tet_mesh_inspect`.
const MAX_SOFT_TETS: usize = 1_000_000;
/// Maximum named field channels accepted by `soft_tet_mesh_inspect`.
const MAX_SOFT_FIELDS: usize = 64;

// =============================================================================
// 1. soft_tet_mesh_inspect
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct TetMeshJson {
    vertices: Vec<[f64; 3]>,
    tets: Vec<[u32; 4]>,
    #[serde(default)]
    cell_groups: BTreeMap<String, Vec<u32>>,
    #[serde(default)]
    boundary_groups: BTreeMap<String, Vec<[u32; 3]>>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct FieldSeriesJson {
    location: String,
    #[serde(default)]
    unit: Option<String>,
    #[serde(default)]
    scalars: Option<Vec<f64>>,
    #[serde(default)]
    vectors: Option<Vec<[f64; 3]>>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct SoftTetMeshInspectArgs {
    #[serde(default)]
    tet_mesh: Option<TetMeshJson>,
    #[serde(default)]
    path: Option<String>,
    #[serde(default)]
    fields: Option<BTreeMap<String, FieldSeriesJson>>,
    #[serde(default)]
    boundary_output_path: Option<String>,
}

pub(crate) struct SoftTetMeshInspectTool;

impl McpTool for SoftTetMeshInspectTool {
    fn name(&self) -> &'static str {
        "soft_tet_mesh_inspect"
    }

    fn description(&self) -> &'static str {
        "Validate and inspect a neutral volumetric TetMesh (inline JSON or workspace JSON file) through sim-soft's ImportedTetMesh exchange seam, computing tet quality metrics and optionally projecting named scalar/vector FieldResult channels onto the boundary surface."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "additionalProperties": false,
            "properties": {
                "tet_mesh": {
                    "type": "object",
                    "required": ["vertices", "tets"],
                    "additionalProperties": false,
                    "properties": {
                        "vertices": {
                            "type": "array",
                            "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                            "description": "3D vertex positions [[x, y, z], ...]."
                        },
                        "tets": {
                            "type": "array",
                            "items": { "type": "array", "items": { "type": "integer", "minimum": 0 }, "minItems": 4, "maxItems": 4 },
                            "description": "Right-handed Tet4 vertex index quadruples [[a, b, c, d], ...]."
                        },
                        "cell_groups": {
                            "type": "object",
                            "additionalProperties": { "type": "array", "items": { "type": "integer", "minimum": 0 } }
                        },
                        "boundary_groups": {
                            "type": "object",
                            "additionalProperties": {
                                "type": "array",
                                "items": { "type": "array", "items": { "type": "integer", "minimum": 0 }, "minItems": 3, "maxItems": 3 }
                            }
                        }
                    },
                    "description": "Inline Tet4 volumetric mesh (mutually exclusive with `path`)."
                },
                "path": {
                    "type": "string",
                    "description": "Workspace-relative path to a JSON file containing a `tet_mesh` object (mutually exclusive with inline `tet_mesh`)."
                },
                "fields": {
                    "type": "object",
                    "additionalProperties": {
                        "type": "object",
                        "required": ["location"],
                        "additionalProperties": false,
                        "properties": {
                            "location": { "type": "string", "enum": ["vertex", "cell"] },
                            "unit": { "type": "string" },
                            "scalars": { "type": "array", "items": { "type": "number" } },
                            "vectors": {
                                "type": "array",
                                "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }
                            }
                        }
                    },
                    "description": "Optional map of field name -> scalar or vector channel to validate and project onto the boundary surface."
                },
                "boundary_output_path": {
                    "type": "string",
                    "description": "Optional workspace-relative path (.stl, .obj, .ply, .3mf) to export the extracted boundary surface mesh."
                }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: SoftTetMeshInspectArgs = parse_args(args)?;
        if let Some(ref out_rel) = req.boundary_output_path {
            let _ = detect_supported_format(Path::new(out_rel), out_rel)?;
        }
        if let Some(ref fields) = req.fields
            && fields.len() > MAX_SOFT_FIELDS
        {
            return Err(ToolError::InvalidInput(format!(
                "`fields` has {} entries, exceeding safety limit ({MAX_SOFT_FIELDS})",
                fields.len()
            )));
        }
        let tet_mesh = load_and_validate_tet_mesh(ctx, req.tet_mesh, req.path.as_deref())?;

        let mat = NeoHookean::from_young_poisson(1.0e5, 0.3);
        let mats = vec![mat; tet_mesh.tet_count()];
        let imported = ImportedTetMesh::from_tet_mesh_with_materials(&tet_mesh, mats)
            .map_err(|e| ToolError::Execution(format!("sim-soft tet import failed: {e}")))?;

        let q = imported.quality();
        let total_vol: f64 = q.signed_volume.iter().sum();
        let min_vol = q
            .signed_volume
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min);
        let min_aspect = q.aspect_ratio.iter().copied().fold(f64::INFINITY, f64::min);
        let max_aspect = q
            .aspect_ratio
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);

        let bb = tet_mesh.aabb();
        let bounds_json = json!({
            "min": [json_f64(bb.min.x), json_f64(bb.min.y), json_f64(bb.min.z)],
            "max": [json_f64(bb.max.x), json_f64(bb.max.y), json_f64(bb.max.z)],
        });

        let field_result = build_field_result(req.fields)?;
        let projected_surface = boundary_surface_from_field_result(&imported, &field_result)
            .map_err(|e| ToolError::Execution(format!("field surface projection failed: {e}")))?;

        let exported_boundary = if let Some(ref out_rel) = req.boundary_output_path {
            let out_path = ctx.root().resolve_write(out_rel)?;
            io::save_mesh(&projected_surface.geometry, &out_path)
                .map_err(|e| ToolError::Execution(format!("failed to save boundary mesh: {e}")))?;
            Some(ctx.root().relative_display(&out_path))
        } else {
            None
        };

        let projected_channels: Vec<String> = projected_surface.extras.keys().cloned().collect();

        Ok(json!({
            "vertex_count": imported.n_vertices(),
            "tet_count": imported.n_tets(),
            "boundary_face_count": imported.boundary_faces().len(),
            "cell_groups": imported.cell_groups().keys().cloned().collect::<Vec<_>>(),
            "boundary_groups": imported.boundary_groups().keys().cloned().collect::<Vec<_>>(),
            "bounds": bounds_json,
            "quality": {
                "total_volume": json_f64(total_vol),
                "min_tet_volume": json_f64(min_vol),
                "min_aspect_ratio": json_f64(min_aspect),
                "max_aspect_ratio": json_f64(max_aspect),
            },
            "projected_surface": {
                "vertex_count": projected_surface.geometry.vertices.len(),
                "face_count": projected_surface.geometry.faces.len(),
                "channels": projected_channels,
                "output_path": exported_boundary,
            }
        }))
    }
}

fn load_and_validate_tet_mesh(
    ctx: &ToolContext<'_>,
    inline: Option<TetMeshJson>,
    path: Option<&str>,
) -> Result<TetMesh, ToolError> {
    let raw_mesh = match (inline, path) {
        (Some(mesh), None) => mesh,
        (None, Some(rel)) => {
            let text = ctx
                .root()
                .read_to_string_limited(rel, ctx.max_file_bytes())?;
            serde_json::from_str(&text)
                .map_err(|e| ToolError::InvalidInput(format!("invalid tet_mesh JSON: {e}")))?
        }
        (Some(_), Some(_)) => {
            return Err(ToolError::InvalidInput(
                "specify either inline `tet_mesh` or `path`, not both".to_owned(),
            ));
        }
        (None, None) => {
            return Err(ToolError::InvalidInput(
                "must provide either inline `tet_mesh` or `path`".to_owned(),
            ));
        }
    };

    if raw_mesh.vertices.len() > MAX_SOFT_VERTICES {
        return Err(ToolError::InvalidInput(format!(
            "TetMesh has {} vertices, exceeding safety limit ({MAX_SOFT_VERTICES})",
            raw_mesh.vertices.len()
        )));
    }
    if raw_mesh.tets.len() > MAX_SOFT_TETS {
        return Err(ToolError::InvalidInput(format!(
            "TetMesh has {} tets, exceeding safety limit ({MAX_SOFT_TETS})",
            raw_mesh.tets.len()
        )));
    }

    let mut tet_mesh = TetMesh::new(
        raw_mesh
            .vertices
            .into_iter()
            .map(|[x, y, z]| Point3::new(x, y, z))
            .collect(),
        raw_mesh.tets,
    )
    .map_err(|e| ToolError::InvalidInput(format!("invalid TetMesh: {e}")))?;
    tet_mesh.cell_groups = raw_mesh.cell_groups;
    tet_mesh.boundary_groups = raw_mesh.boundary_groups;
    tet_mesh
        .validate()
        .map_err(|e| ToolError::InvalidInput(format!("invalid TetMesh: {e}")))?;
    Ok(tet_mesh)
}

fn build_field_result(
    fields: Option<BTreeMap<String, FieldSeriesJson>>,
) -> Result<FieldResult, ToolError> {
    let mut result = FieldResult::new();
    let Some(map) = fields else {
        return Ok(result);
    };
    for (name, spec) in map {
        let location = match spec.location.as_str() {
            "vertex" => FieldLocation::Vertex,
            "cell" => FieldLocation::Cell,
            other => {
                return Err(ToolError::InvalidInput(format!(
                    "field `{name}` location must be `vertex` or `cell`, got `{other}`"
                )));
            }
        };
        match (spec.scalars, spec.vectors) {
            (Some(s), None) => {
                result
                    .insert_scalar(name, location, s, spec.unit)
                    .map_err(|e| ToolError::InvalidInput(format!("invalid scalar field: {e}")))?;
            }
            (None, Some(v)) => {
                let vecs = v
                    .into_iter()
                    .map(|[x, y, z]| Vector3::new(x, y, z))
                    .collect();
                result
                    .insert_vector3(name, location, vecs, spec.unit)
                    .map_err(|e| ToolError::InvalidInput(format!("invalid vector field: {e}")))?;
            }
            (Some(_), Some(_)) => {
                return Err(ToolError::InvalidInput(format!(
                    "field `{name}` must specify either `scalars` or `vectors`, not both"
                )));
            }
            (None, None) => {
                return Err(ToolError::InvalidInput(format!(
                    "field `{name}` must specify either `scalars` or `vectors`"
                )));
            }
        }
    }
    Ok(result)
}

// =============================================================================
// 2. sdk_info
// =============================================================================

pub(crate) struct SdkInfoTool;

impl McpTool for SdkInfoTool {
    fn name(&self) -> &'static str {
        "sdk_info"
    }

    fn description(&self) -> &'static str {
        "Report headless CortenForge SDK version, active domains, supported mesh/physics/optimizer capabilities, workspace root, and registered MCP tools."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "additionalProperties": false,
            "properties": {}
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let Value::Object(map) = args else {
            return Err(ToolError::InvalidInput(
                "`sdk_info` expects an empty JSON object".to_owned(),
            ));
        };
        if !map.is_empty() {
            return Err(ToolError::InvalidInput(
                "`sdk_info` accepts no arguments".to_owned(),
            ));
        }
        Ok(json!({
            "server": "cf-mcp",
            "version": env!("CARGO_PKG_VERSION"),
            "headless": true,
            "bevy_free": true,
            "domains": ["cf_design", "mesh", "sim"],
            "mesh_formats": ["stl", "obj", "ply", "3mf"],
            "physics_engines": ["mujoco-4.1", "sim-soft", "sim-coupling"],
            "builtin_optimizers": ["adam", "fd-gd"],
            "workspace_root": ctx.root().path().display().to_string(),
            "registered_tools": ctx.registered_tools(),
        }))
    }
}
