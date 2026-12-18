//! Declarative CSG / implicit-SDF solid construction and meshing tool
//! (`design_solid_to_mesh`) powered by `cortenforge::cf_design`.

use std::path::Path;

use cortenforge::cf_design::{InfillKind, Solid};
use cortenforge::mesh::{io, measure, repair};
use cortenforge::sim::bridge::nalgebra::{UnitQuaternion, Vector3};
use serde::Deserialize;
use serde_json::{Value, json};

use crate::tools::mesh::detect_supported_format;

use crate::tools::{
    McpTool, ToolContext, ToolError, json_f64, parse_args, require_finite, require_non_neg_finite,
    require_pos_finite, require_vec3_finite, require_vec3_pos_finite,
};

/// Maximum CSG AST nesting depth accepted from an MCP caller.
pub const MAX_CSG_DEPTH: usize = 64;
/// Maximum total CSG AST node count accepted from an MCP caller.
pub const MAX_CSG_NODES: usize = 512;
/// Maximum estimated voxel grid cells before refusing to mesh (prevents OOM).
pub const MAX_MESH_VOXELS: u32 = 4_000_000;
/// Tighter voxel grid budget when `infill` ops are present (periodic lattices
/// defeat interval pruning and allocate denser edge/corner caches).
pub const MAX_INFILL_MESH_VOXELS: u32 = 500_000;
/// Maximum `infill` operations allowed in one CSG tree (prevents exponential
/// cloning of child subtrees).
pub const MAX_CSG_INFILL_OPS: usize = 4;
/// Minimum well-conditioned uniform scale factor (`1.0 / factor` stays finite).
const MIN_SCALE_FACTOR: f64 = 1e-9;
/// Maximum well-conditioned uniform scale factor.
const MAX_SCALE_FACTOR: f64 = 1e9;

/// Declarative CSG / SDF solid specification accepted by `design_solid_to_mesh`.
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
enum SolidSpec {
    Sphere {
        radius: f64,
    },
    Cuboid {
        half_extents: [f64; 3],
    },
    Cylinder {
        radius: f64,
        half_height: f64,
    },
    Capsule {
        radius: f64,
        half_height: f64,
    },
    Ellipsoid {
        radii: [f64; 3],
    },
    Torus {
        major: f64,
        minor: f64,
    },
    Cone {
        radius: f64,
        height: f64,
    },
    Union {
        a: Box<Self>,
        b: Box<Self>,
    },
    Subtract {
        a: Box<Self>,
        b: Box<Self>,
    },
    Intersect {
        a: Box<Self>,
        b: Box<Self>,
    },
    SmoothUnion {
        a: Box<Self>,
        b: Box<Self>,
        k: f64,
    },
    SmoothSubtract {
        a: Box<Self>,
        b: Box<Self>,
        k: f64,
    },
    SmoothIntersect {
        a: Box<Self>,
        b: Box<Self>,
        k: f64,
    },
    Translate {
        child: Box<Self>,
        offset: [f64; 3],
    },
    RotateXyz {
        child: Box<Self>,
        angles_deg: [f64; 3],
    },
    Scale {
        child: Box<Self>,
        factor: f64,
    },
    Shell {
        child: Box<Self>,
        thickness: f64,
    },
    Round {
        child: Box<Self>,
        radius: f64,
    },
    Offset {
        child: Box<Self>,
        distance: f64,
    },
    Infill {
        child: Box<Self>,
        kind: String,
        scale: f64,
        lattice_thickness: f64,
        wall_thickness: f64,
    },
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct DesignSolidArgs {
    solid: SolidSpec,
    tolerance: f64,
    #[serde(default)]
    mesher: Option<String>,
    #[serde(default)]
    output_path: Option<String>,
}

/// MCP tool evaluating a declarative JSON SDF/CSG tree into a triangle mesh.
pub(crate) struct DesignSolidToMeshTool;

impl McpTool for DesignSolidToMeshTool {
    fn name(&self) -> &'static str {
        "design_solid_to_mesh"
    }

    fn description(&self) -> &'static str {
        "Evaluate a declarative CSG / implicit-SDF Solid tree via cf-design, mesh it with marching cubes or dual contouring, optionally export to STL/OBJ/PLY/3MF inside the workspace root, and return mesh topology and measurement diagnostics."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["solid", "tolerance"],
            "additionalProperties": false,
            "properties": {
                "solid": {
                    "type": "object",
                    "description": "CSG/SDF node tagged by `op`: sphere(radius), cuboid(half_extents), cylinder(radius, half_height), capsule(radius, half_height), ellipsoid(radii), torus(major, minor), cone(radius, height), union(a, b), subtract(a, b), intersect(a, b), smooth_union(a, b, k), smooth_subtract(a, b, k), smooth_intersect(a, b, k), translate(child, offset), rotate_xyz(child, angles_deg), scale(child, factor), shell(child, thickness), round(child, radius), offset(child, distance), infill(child, kind: gyroid|schwarz_p, scale, lattice_thickness, wall_thickness).",
                    "required": ["op"],
                    "properties": {
                        "op": { "type": "string" }
                    }
                },
                "tolerance": {
                    "type": "number",
                    "exclusiveMinimum": 0.0,
                    "description": "Meshing cell size / tolerance (must be finite and > 0; subject to a 4M-voxel safety cap)."
                },
                "mesher": {
                    "type": "string",
                    "enum": ["marching_cubes", "dual_contouring"],
                    "description": "Surface extraction algorithm (default: `marching_cubes`)."
                },
                "output_path": {
                    "type": "string",
                    "description": "Optional workspace-relative output mesh path (.stl, .obj, .ply, .3mf)."
                }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: DesignSolidArgs = parse_args(args)?;
        let tol = require_pos_finite("tolerance", req.tolerance)?;
        let mesher_name = req.mesher.as_deref().unwrap_or("marching_cubes");
        if mesher_name != "marching_cubes" && mesher_name != "dual_contouring" {
            return Err(ToolError::InvalidInput(format!(
                "`mesher` must be `marching_cubes` or `dual_contouring`, got `{mesher_name}`"
            )));
        }

        if let Some(ref raw_out) = req.output_path {
            let _ = detect_supported_format(Path::new(raw_out), raw_out)?;
        }

        let mut budget = BuildBudget::default();
        let solid = build_solid(&req.solid, 0, &mut budget)?;
        let voxel_cap = if budget.infill_ops > 0 {
            MAX_INFILL_MESH_VOXELS
        } else {
            MAX_MESH_VOXELS
        };
        check_voxel_budget(&solid, tol, voxel_cap)?;

        let attributed = if mesher_name == "dual_contouring" {
            solid.mesh_dc(tol)
        } else {
            solid.mesh(tol)
        };
        let indexed = attributed.geometry;

        let written_path = if let Some(ref raw_out) = req.output_path {
            let resolved = ctx.root().resolve_write(raw_out)?;
            io::save_mesh(&indexed, &resolved)
                .map_err(|e| ToolError::Execution(format!("failed to save mesh: {e}")))?;
            Some(ctx.root().relative_display(&resolved))
        } else {
            None
        };

        let report = repair::validate_mesh(&indexed);
        let dims = measure::dimensions(&indexed);
        let volume = indexed.signed_volume();
        let surface_area = indexed.surface_area();

        Ok(json!({
            "mesher": mesher_name,
            "tolerance": tol,
            "csg_nodes": budget.nodes,
            "vertex_count": report.vertex_count,
            "face_count": report.face_count,
            "is_watertight": report.is_watertight,
            "is_manifold": report.is_manifold,
            "boundary_edge_count": report.boundary_edge_count,
            "non_manifold_edge_count": report.non_manifold_edge_count,
            "signed_volume": json_f64(volume),
            "surface_area": json_f64(surface_area),
            "bounds": {
                "min": [json_f64(dims.min.x), json_f64(dims.min.y), json_f64(dims.min.z)],
                "max": [json_f64(dims.max.x), json_f64(dims.max.y), json_f64(dims.max.z)],
                "extents": [json_f64(dims.width), json_f64(dims.depth), json_f64(dims.height)],
            },
            "output_path": written_path,
        }))
    }
}

#[derive(Default)]
struct BuildBudget {
    nodes: usize,
    infill_ops: usize,
    inside_infill: bool,
}

fn build_solid(
    spec: &SolidSpec,
    depth: usize,
    budget: &mut BuildBudget,
) -> Result<Solid, ToolError> {
    if depth > MAX_CSG_DEPTH {
        return Err(ToolError::InvalidInput(format!(
            "CSG tree exceeds maximum nesting depth ({MAX_CSG_DEPTH})"
        )));
    }
    budget.nodes += 1;
    if budget.nodes > MAX_CSG_NODES {
        return Err(ToolError::InvalidInput(format!(
            "CSG tree exceeds maximum node count ({MAX_CSG_NODES})"
        )));
    }

    match spec {
        SolidSpec::Sphere { .. }
        | SolidSpec::Cuboid { .. }
        | SolidSpec::Cylinder { .. }
        | SolidSpec::Capsule { .. }
        | SolidSpec::Ellipsoid { .. }
        | SolidSpec::Torus { .. }
        | SolidSpec::Cone { .. } => build_primitive(spec),
        SolidSpec::Union { .. }
        | SolidSpec::Subtract { .. }
        | SolidSpec::Intersect { .. }
        | SolidSpec::SmoothUnion { .. }
        | SolidSpec::SmoothSubtract { .. }
        | SolidSpec::SmoothIntersect { .. } => build_boolean(spec, depth, budget),
        SolidSpec::Translate { .. }
        | SolidSpec::RotateXyz { .. }
        | SolidSpec::Scale { .. }
        | SolidSpec::Shell { .. }
        | SolidSpec::Round { .. }
        | SolidSpec::Offset { .. }
        | SolidSpec::Infill { .. } => build_modifier(spec, depth, budget),
    }
}

fn build_primitive(spec: &SolidSpec) -> Result<Solid, ToolError> {
    match spec {
        SolidSpec::Sphere { radius } => Ok(Solid::sphere(require_pos_finite("radius", *radius)?)),
        SolidSpec::Cuboid { half_extents } => {
            let h = require_vec3_pos_finite("half_extents", *half_extents)?;
            Ok(Solid::cuboid(Vector3::new(h[0], h[1], h[2])))
        }
        SolidSpec::Cylinder {
            radius,
            half_height,
        } => Ok(Solid::cylinder(
            require_pos_finite("radius", *radius)?,
            require_pos_finite("half_height", *half_height)?,
        )),
        SolidSpec::Capsule {
            radius,
            half_height,
        } => Ok(Solid::capsule(
            require_pos_finite("radius", *radius)?,
            require_non_neg_finite("half_height", *half_height)?,
        )),
        SolidSpec::Ellipsoid { radii } => {
            let r = require_vec3_pos_finite("radii", *radii)?;
            Ok(Solid::ellipsoid(Vector3::new(r[0], r[1], r[2])))
        }
        SolidSpec::Torus { major, minor } => Ok(Solid::torus(
            require_pos_finite("major", *major)?,
            require_pos_finite("minor", *minor)?,
        )),
        SolidSpec::Cone { radius, height } => Ok(Solid::cone(
            require_pos_finite("radius", *radius)?,
            require_pos_finite("height", *height)?,
        )),
        _ => Err(ToolError::InvalidInput(
            "unexpected non-primitive node".to_owned(),
        )),
    }
}

fn build_boolean(
    spec: &SolidSpec,
    depth: usize,
    budget: &mut BuildBudget,
) -> Result<Solid, ToolError> {
    match spec {
        SolidSpec::Union { a, b } => {
            Ok(build_solid(a, depth + 1, budget)?.union(build_solid(b, depth + 1, budget)?))
        }
        SolidSpec::Subtract { a, b } => {
            Ok(build_solid(a, depth + 1, budget)?.subtract(build_solid(b, depth + 1, budget)?))
        }
        SolidSpec::Intersect { a, b } => {
            Ok(build_solid(a, depth + 1, budget)?.intersect(build_solid(b, depth + 1, budget)?))
        }
        SolidSpec::SmoothUnion { a, b, k } => {
            let k = require_pos_finite("k", *k)?;
            Ok(build_solid(a, depth + 1, budget)?
                .smooth_union(build_solid(b, depth + 1, budget)?, k))
        }
        SolidSpec::SmoothSubtract { a, b, k } => {
            let k = require_pos_finite("k", *k)?;
            Ok(build_solid(a, depth + 1, budget)?
                .smooth_subtract(build_solid(b, depth + 1, budget)?, k))
        }
        SolidSpec::SmoothIntersect { a, b, k } => {
            let k = require_pos_finite("k", *k)?;
            Ok(build_solid(a, depth + 1, budget)?
                .smooth_intersect(build_solid(b, depth + 1, budget)?, k))
        }
        _ => Err(ToolError::InvalidInput(
            "unexpected non-boolean node".to_owned(),
        )),
    }
}

fn build_modifier(
    spec: &SolidSpec,
    depth: usize,
    budget: &mut BuildBudget,
) -> Result<Solid, ToolError> {
    match spec {
        SolidSpec::Translate { child, offset } => {
            let o = require_vec3_finite("offset", *offset)?;
            Ok(build_solid(child, depth + 1, budget)?.translate(Vector3::new(o[0], o[1], o[2])))
        }
        SolidSpec::RotateXyz { child, angles_deg } => {
            let a = require_vec3_finite("angles_deg", *angles_deg)?;
            let q = UnitQuaternion::from_euler_angles(
                a[0].to_radians(),
                a[1].to_radians(),
                a[2].to_radians(),
            );
            Ok(build_solid(child, depth + 1, budget)?.rotate(q))
        }
        SolidSpec::Scale { child, factor } => {
            let f = require_pos_finite("factor", *factor)?;
            if !(MIN_SCALE_FACTOR..=MAX_SCALE_FACTOR).contains(&f) {
                return Err(ToolError::InvalidInput(format!(
                    "`scale.factor` must be in [{MIN_SCALE_FACTOR:e}, {MAX_SCALE_FACTOR:e}], got {f}"
                )));
            }
            Ok(build_solid(child, depth + 1, budget)?.scale_uniform(f))
        }
        SolidSpec::Shell { child, thickness } => {
            let t = require_pos_finite("thickness", *thickness)?;
            Ok(build_solid(child, depth + 1, budget)?.shell(t))
        }
        SolidSpec::Round { child, radius } => {
            let r = require_pos_finite("radius", *radius)?;
            Ok(build_solid(child, depth + 1, budget)?.round(r))
        }
        SolidSpec::Offset { child, distance } => {
            let d = require_finite("distance", *distance)?;
            Ok(build_solid(child, depth + 1, budget)?.offset(d))
        }
        SolidSpec::Infill {
            child,
            kind,
            scale,
            lattice_thickness,
            wall_thickness,
        } => {
            if budget.inside_infill {
                return Err(ToolError::InvalidInput(
                    "nested `infill` operations are not permitted".to_owned(),
                ));
            }
            budget.infill_ops += 1;
            if budget.infill_ops > MAX_CSG_INFILL_OPS {
                return Err(ToolError::InvalidInput(format!(
                    "CSG tree exceeds maximum `infill` count ({MAX_CSG_INFILL_OPS})"
                )));
            }
            let infill_kind = match kind.as_str() {
                "gyroid" => InfillKind::Gyroid,
                "schwarz_p" => InfillKind::SchwarzP,
                other => {
                    return Err(ToolError::InvalidInput(format!(
                        "`infill.kind` must be `gyroid` or `schwarz_p`, got `{other}`"
                    )));
                }
            };
            let s = require_pos_finite("scale", *scale)?;
            let lt = require_pos_finite("lattice_thickness", *lattice_thickness)?;
            let wt = require_pos_finite("wall_thickness", *wall_thickness)?;
            budget.inside_infill = true;
            let built_child = build_solid(child, depth + 1, budget);
            budget.inside_infill = false;
            Ok(built_child?.infill(infill_kind, s, lt, wt))
        }
        _ => Err(ToolError::InvalidInput(
            "unexpected non-modifier node".to_owned(),
        )),
    }
}

fn check_voxel_budget(solid: &Solid, tolerance: f64, max_voxels: u32) -> Result<(), ToolError> {
    let Some(bounds) = solid.bounds() else {
        return Err(ToolError::InvalidInput(
            "solid has unbounded geometry and cannot be meshed".to_owned(),
        ));
    };
    if !bounds.min.iter().all(|v| v.is_finite()) || !bounds.max.iter().all(|v| v.is_finite()) {
        return Err(ToolError::InvalidInput(
            "solid bounding box is non-finite".to_owned(),
        ));
    }
    if bounds.min.x > bounds.max.x || bounds.min.y > bounds.max.y || bounds.min.z > bounds.max.z {
        return Err(ToolError::InvalidInput(
            "solid has empty bounding box (e.g. disjoint intersection)".to_owned(),
        ));
    }
    let lip = solid.lipschitz_factor();
    if !lip.is_finite() || lip <= 0.0 {
        return Err(ToolError::InvalidInput(
            "solid Lipschitz factor is non-finite or non-positive".to_owned(),
        ));
    }
    let cell_size = tolerance / lip;
    if !cell_size.is_finite() || cell_size <= 0.0 {
        return Err(ToolError::InvalidInput(
            "effective meshing cell size underflowed to zero".to_owned(),
        ));
    }
    let expanded = bounds.expanded(cell_size);
    let size = expanded.size();
    if !size.iter().all(|v| v.is_finite() && *v >= 0.0) {
        return Err(ToolError::InvalidInput(
            "solid bounding box is non-finite".to_owned(),
        ));
    }
    let dims = [size.x / cell_size, size.y / cell_size, size.z / cell_size];
    let max_cells = u64::from(max_voxels);
    let max_cells_f64 = f64::from(max_voxels);
    let mut voxels: u64 = 1;
    for d in dims {
        if !d.is_finite() || d > max_cells_f64 {
            return Err(ToolError::InvalidInput(format!(
                "tolerance {tolerance} exceeds maximum meshing grid budget ({max_voxels} cells); increase `tolerance`"
            )));
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = (d.ceil().max(1.0) as u64).saturating_add(1);
        voxels = voxels.saturating_mul(n);
        if voxels > max_cells {
            return Err(ToolError::InvalidInput(format!(
                "estimated voxel grid ({voxels} cells) exceeds safety limit ({max_voxels}); increase `tolerance`"
            )));
        }
    }
    Ok(())
}
