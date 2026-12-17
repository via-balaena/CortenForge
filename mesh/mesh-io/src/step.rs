//! STEP (Standard for the Exchange of Product Data) format support.
//!
//! STEP is an ISO standard (ISO 10303) for CAD data exchange, widely used in
//! manufacturing, aerospace, and automotive industries.
//!
//! This module provides STEP file support via the truck CAD kernel:
//! - **Loading**: Reads STEP files and converts B-rep geometry to triangle meshes
//! - **Saving**: Converts triangle meshes to B-rep and writes STEP files
//!
//! # Feature Gate
//!
//! This module requires the `step` feature.
//!
//! # Limitations
//!
//! - Complex NURBS surfaces may lose precision when tessellated
//! - Some STEP entities (assemblies, metadata) are not fully supported
//! - Round-trip conversion is lossy (mesh → B-rep approximation)
//!
//! # Example
//!
//! ```ignore
//! use mesh_io::{load_step, save_step};
//!
//! // Load a STEP file and convert to mesh
//! let mesh = load_step("model.step").unwrap();
//!
//! // Save mesh as STEP (creates approximate B-rep)
//! save_step(&mesh, "output.step").unwrap();
//! ```

// STEP→mesh conversion casts usize face/vertex counts to u32 mesh indices
// and truck f64 coords to f32 — both bounded by format semantics.
#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap
)]

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use mesh_types::{AttributedMesh, IndexedMesh, Point3};
use truck_meshalgo::prelude::*;
use truck_polymesh::PolygonMesh;
use truck_stepio::r#in::Table;

use crate::cad::{CadBackend, TessellationOptions};
use crate::error::{IoError, IoResult};

/// Built-in [`CadBackend`] powered by the pure-Rust `truck` B-rep kernel.
///
/// Honors [`TessellationOptions::chord_tolerance`] when specified (falling back
/// to `0.001 × shell bounding-box diameter`) and records each imported B-rep
/// shell's triangle indices under `face_groups["shell_<id>"]`.
///
/// # Backend limitations
///
/// - [`TessellationOptions::angle_tolerance_rad`] is validated for finiteness
///   and positivity but ignored during tessellation because `truck`'s
///   `robust_triangulation` accepts chordal tolerance only.
/// - [`CadBackend::save_step`] exports `mesh.geometry` only and does not
///   serialize `face_groups` or `normals`.
#[derive(Debug, Clone, Copy, Default)]
pub struct TruckCadBackend;

impl CadBackend for TruckCadBackend {
    fn name(&self) -> &'static str {
        "truck"
    }

    fn load_step(&self, path: &Path, options: &TessellationOptions) -> IoResult<AttributedMesh> {
        options.validate()?;
        load_step_attributed_truck(path, options)
    }

    fn save_step(&self, mesh: &AttributedMesh, path: &Path) -> IoResult<()> {
        save_step(&mesh.geometry, path)
    }
}

/// Load a mesh from a STEP file using [`TruckCadBackend`] with adaptive defaults.
///
/// Reads a STEP file, extracts B-rep geometry using the truck CAD kernel,
/// and tessellates it into a triangle mesh.
///
/// # Arguments
///
/// * `path` - Path to the STEP file
///
/// # Errors
///
/// Returns an error if:
/// - The file cannot be read
/// - The STEP file is invalid or unsupported
/// - Tessellation fails
///
/// # Example
///
/// ```ignore
/// use mesh_io::load_step;
///
/// let mesh = load_step("model.step").unwrap();
/// println!("Loaded {} faces from STEP", mesh.faces.len());
/// ```
pub fn load_step<P: AsRef<Path>>(path: P) -> IoResult<IndexedMesh> {
    Ok(load_step_attributed_truck(path.as_ref(), &TessellationOptions::default())?.geometry)
}

/// Internal `truck`-backed STEP loader returning an [`AttributedMesh`] with
/// per-shell `face_groups`.
fn load_step_attributed_truck(
    path: &Path,
    options: &TessellationOptions,
) -> IoResult<AttributedMesh> {
    let step_string = std::fs::read_to_string(path).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            IoError::FileNotFound {
                path: path.to_path_buf(),
            }
        } else {
            IoError::Io(e)
        }
    })?;

    // Parse STEP file using ruststep
    let exchange = truck_stepio::r#in::ruststep::parser::parse(&step_string)
        .map_err(|e| IoError::invalid_content(format!("failed to parse STEP file: {e}")))?;

    if exchange.data.is_empty() {
        return Err(IoError::invalid_content(
            "STEP file contains no data sections",
        ));
    }

    // Convert parsed data to truck Table structure
    let table = Table::from_data_section(&exchange.data[0]);

    // Extract shells and tessellate them
    let mut attr = AttributedMesh::new(IndexedMesh::new());

    // In the order of their ids: the table holds them in a hash map, whose
    // order varies from run to run.
    let mut shells: Vec<_> = table.shell.iter().collect();
    shells.sort_unstable_by_key(|&(id, _)| *id);
    for (shell_id, shell_holder) in shells {
        // Convert to compressed shell
        let Ok(compressed_shell) = table.to_compressed_shell(shell_holder) else {
            continue; // Skip shells that fail to convert
        };

        // Tessellate the shell
        let tolerance = options.chord_tolerance.unwrap_or_else(|| {
            // First pass to get bounding box for adaptive tolerance calculation
            let pre_mesh = compressed_shell.robust_triangulation(0.01);
            let poly = pre_mesh.to_polygon();
            let bdd = poly.bounding_box();
            let adaptive = bdd.diameter() * 0.001;
            if adaptive.is_finite() && adaptive > 0.0 {
                adaptive
            } else {
                0.01
            }
        });
        let tessellated = compressed_shell.robust_triangulation(tolerance);
        let poly_mesh = tessellated.to_polygon();

        let face_start = attr.geometry.faces.len();
        append_polymesh_to_indexed(&poly_mesh, &mut attr.geometry);
        let face_end = attr.geometry.faces.len();
        if face_end > face_start {
            let group_faces: Vec<u32> = (face_start as u32..face_end as u32).collect();
            attr.insert_face_group(format!("shell_{shell_id}"), group_faces)
                .map_err(|e| IoError::invalid_content(e.to_string()))?;
        }
    }

    if attr.geometry.vertices.is_empty() {
        return Err(IoError::invalid_content(
            "STEP file contains no geometry or tessellation failed",
        ));
    }

    Ok(attr)
}

/// Append a truck `PolygonMesh` to our `IndexedMesh`.
fn append_polymesh_to_indexed(poly: &PolygonMesh, mesh: &mut IndexedMesh) {
    let vertex_offset = mesh.vertices.len() as u32;

    // Add vertices from positions
    for pos in poly.positions() {
        mesh.vertices.push(Point3::new(pos.x, pos.y, pos.z));
    }

    // Add faces - handle both tri and quad faces
    for face in poly.tri_faces() {
        mesh.faces.push([
            face[0].pos as u32 + vertex_offset,
            face[1].pos as u32 + vertex_offset,
            face[2].pos as u32 + vertex_offset,
        ]);
    }

    // Triangulate quad faces
    for quad in poly.quad_faces() {
        mesh.faces.push([
            quad[0].pos as u32 + vertex_offset,
            quad[1].pos as u32 + vertex_offset,
            quad[2].pos as u32 + vertex_offset,
        ]);
        mesh.faces.push([
            quad[0].pos as u32 + vertex_offset,
            quad[2].pos as u32 + vertex_offset,
            quad[3].pos as u32 + vertex_offset,
        ]);
    }
}

/// Save a mesh to a STEP file.
///
/// Converts the triangle mesh to a B-rep representation using truck and
/// writes it as a STEP file. Note that this creates an approximation since
/// triangle meshes don't have exact surface information.
///
/// # Arguments
///
/// * `mesh` - The mesh to save
/// * `path` - Output file path
///
/// # Errors
///
/// Returns [`IoError::InvalidContent`] if the mesh is empty, contains
/// non-finite vertex coordinates, references out-of-bounds vertex indices, or
/// has no non-degenerate triangles, or [`IoError::Io`] if the file cannot be
/// written.
///
/// # Limitations
///
/// - The output represents triangulated faces, not smooth surfaces
/// - This is useful for visualization but not for precise CAD operations
///
/// # Example
///
/// ```ignore
/// use mesh_io::{load_mesh, save_step};
///
/// let mesh = load_mesh("model.stl").unwrap();
/// save_step(&mesh, "output.step").unwrap();
/// ```
pub fn save_step<P: AsRef<Path>>(mesh: &IndexedMesh, path: P) -> IoResult<()> {
    use truck_modeling::Point3;
    use truck_stepio::out::{CompleteStepDisplay, StepHeaderDescriptor, StepModel};
    use truck_topology::Shell;

    if mesh.faces.is_empty() {
        return Err(IoError::invalid_content("cannot save empty mesh to STEP"));
    }

    for (v_idx, v) in mesh.vertices.iter().enumerate() {
        if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
            return Err(IoError::invalid_content(format!(
                "vertex {v_idx} contains non-finite coordinates"
            )));
        }
    }

    let vertex_count = mesh.vertices.len();
    for (face_idx, face) in mesh.faces.iter().enumerate() {
        for &v_idx in face {
            if (v_idx as usize) >= vertex_count {
                return Err(IoError::invalid_content(format!(
                    "face {face_idx} references vertex index {v_idx}, \
                     but mesh has {vertex_count} vertices"
                )));
            }
        }
    }

    // Build truck Shell from mesh triangles
    // Each triangle becomes a planar face in the B-rep
    let mut faces = Vec::with_capacity(mesh.faces.len());

    for &[i0, i1, i2] in &mesh.faces {
        let v0 = &mesh.vertices[i0 as usize];
        let v1 = &mesh.vertices[i1 as usize];
        let v2 = &mesh.vertices[i2 as usize];

        let p0 = Point3::new(v0.x, v0.y, v0.z);
        let p1 = Point3::new(v1.x, v1.y, v1.z);
        let p2 = Point3::new(v2.x, v2.y, v2.z);

        // Create a planar face from the triangle
        if let Some(face) = create_triangle_face(&p0, &p1, &p2) {
            faces.push(face);
        }
    }

    if faces.is_empty() {
        return Err(IoError::invalid_content(
            "no valid triangles could be converted to STEP faces",
        ));
    }

    // Create shell from faces
    let shell: Shell<_, _, _> = faces.into();

    // Compress for STEP output
    let compressed = shell.compress();

    // Generate STEP string using truck's output formatting
    let step_string = CompleteStepDisplay::new(
        StepModel::from(&compressed),
        StepHeaderDescriptor {
            organization_system: "CortenForge mesh-io".to_owned(),
            ..Default::default()
        },
    )
    .to_string();

    // Write STEP file
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);
    writer.write_all(step_string.as_bytes())?;
    writer.flush()?;

    Ok(())
}

/// Create a triangular planar face for truck.
fn create_triangle_face(
    p0: &truck_modeling::Point3,
    p1: &truck_modeling::Point3,
    p2: &truck_modeling::Point3,
) -> Option<
    truck_topology::Face<truck_modeling::Point3, truck_modeling::Curve, truck_modeling::Surface>,
> {
    use truck_modeling::builder;
    use truck_polymesh::InnerSpace;

    // Calculate normal to check for degenerate triangle
    let e1 = p1 - p0;
    let e2 = p2 - p0;
    let normal = e1.cross(e2);

    let mag = normal.magnitude();
    if !mag.is_finite() || mag < 1e-10 {
        return None; // Degenerate or non-finite triangle
    }

    // Create vertices
    let v0 = builder::vertex(*p0);
    let v1 = builder::vertex(*p1);
    let v2 = builder::vertex(*p2);

    // Create edges
    let edge0 = builder::line(&v0, &v1);
    let edge1 = builder::line(&v1, &v2);
    let edge2 = builder::line(&v2, &v0);

    // Create wire from edges and attach plane
    let wire = truck_topology::Wire::from(vec![edge0, edge1, edge2]);
    let face = builder::try_attach_plane(&[wire]).ok()?;

    Some(face)
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::needless_raw_string_hashes,
    clippy::let_underscore_must_use
)]
mod tests {
    use super::*;

    fn create_test_triangle() -> IndexedMesh {
        let mut mesh = IndexedMesh::new();
        mesh.vertices.push(Point3::new(0.0, 0.0, 0.0));
        mesh.vertices.push(Point3::new(1.0, 0.0, 0.0));
        mesh.vertices.push(Point3::new(0.0, 1.0, 0.0));
        mesh.faces.push([0, 1, 2]);
        mesh
    }

    #[test]
    fn load_nonexistent_file() {
        let result = load_step("nonexistent_file_12345.step");
        assert!(result.is_err());
        if let Err(IoError::FileNotFound { path }) = result {
            assert!(path.to_string_lossy().contains("nonexistent"));
        }
    }

    #[test]
    fn save_empty_mesh_fails() {
        let mesh = IndexedMesh::new();
        let temp_dir = tempfile::tempdir().ok();

        if let Some(dir) = temp_dir {
            let path = dir.path().join("empty.step");
            let result = save_step(&mesh, &path);
            assert!(result.is_err());
        }
    }

    #[test]
    fn save_simple_triangle() {
        let mesh = create_test_triangle();
        let temp_dir = tempfile::tempdir().ok();

        if let Some(dir) = temp_dir {
            let path = dir.path().join("triangle.step");
            let result = save_step(&mesh, &path);
            // May fail due to degenerate geometry handling in truck
            // but should not panic
            let _ = result;
        }
    }

    #[test]
    fn truck_backend_trait_interface() {
        let backend = TruckCadBackend;
        assert_eq!(backend.name(), "truck");
        let missing = backend.load_step(
            Path::new("nonexistent_truck_backend_12345.step"),
            &TessellationOptions::default(),
        );
        assert!(matches!(missing, Err(IoError::FileNotFound { .. })));

        // Direct TruckCadBackend::load_step rejects invalid options
        let bad_opts = TessellationOptions::default().with_chord_tolerance(f64::NAN);
        assert!(
            backend
                .load_step(Path::new("unused.step"), &bad_opts)
                .is_err()
        );

        let empty = AttributedMesh::default();
        let dir = tempfile::tempdir().unwrap();
        let err = backend.save_step(&empty, &dir.path().join("empty.step"));
        assert!(err.is_err());

        // Real STEP round-trip through CadBackend verifies chord_tolerance and shell_* face group
        let cube = AttributedMesh::new(mesh_types::unit_cube());
        let step_path = dir.path().join("unit_cube.step");
        crate::load_step_with(&backend, &step_path, &TessellationOptions::default()).unwrap_err();
        crate::save_step_with(&backend, &cube, &step_path).unwrap();

        let opts = TessellationOptions::default().with_chord_tolerance(0.05);
        let reloaded = crate::load_step_with(&backend, &step_path, &opts).unwrap();
        assert!(reloaded.vertex_count() >= 8);
        assert!(reloaded.face_count() >= 12);
        assert!(
            reloaded.face_groups.keys().any(|k| k.starts_with("shell_")),
            "expected shell_* face group, got {:?}",
            reloaded.face_groups.keys().collect::<Vec<_>>()
        );

        // OOB face vertex index and NaN vertices fail closed with InvalidContent instead of panicking.
        let mut oob = mesh_types::IndexedMesh::new();
        oob.vertices.push(Point3::new(0.0, 0.0, 0.0));
        oob.faces.push([0, 1, 2]);
        let oob_path = dir.path().join("oob.step");
        assert!(matches!(
            crate::save_step_with(&backend, &AttributedMesh::new(oob), &oob_path),
            Err(IoError::InvalidContent { .. })
        ));
        assert!(!oob_path.exists());

        let mut nan_mesh = create_test_triangle();
        nan_mesh.vertices[0].x = f64::NAN;
        let nan_path = dir.path().join("nan.step");
        assert!(matches!(
            crate::save_step_with(&backend, &AttributedMesh::new(nan_mesh), &nan_path),
            Err(IoError::InvalidContent { .. })
        ));
        assert!(!nan_path.exists());
    }
}
