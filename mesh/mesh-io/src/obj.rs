//! OBJ (Wavefront) file format support.
//!
//! Supports loading and saving of simple OBJ files with vertices and faces.
//!
//! # Supported Features
//!
//! - Vertices (`v x y z`)
//! - Faces (`f v1 v2 v3` or `f v1/vt1/vn1 v2/vt2/vn2 v3/vt3/vn3`)
//! - Named face groups (`g <name...>` / `o <name>`) via [`load_obj_attributed`]
//!   and [`save_obj_attributed`]
//! - Comments (`#`)
//!
//! # Not Supported
//!
//! - Texture coordinates (read but ignored)
//! - Vertex normals (read but ignored)
//! - Materials (`.mtl` files)
//! - Curves and surfaces
//!
//! # Format
//!
//! ```text
//! # Comment
//! v 0.0 0.0 0.0
//! v 1.0 0.0 0.0
//! v 0.0 1.0 0.0
//! f 1 2 3
//! ```
//!
//! Note: OBJ indices are 1-based (first vertex is 1, not 0).

// OBJ parser indexes into a Vec<Point3> with usize then casts to u32 for mesh
// face indices; mesh size is bounded well below 2^32.
#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap
)]

use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::Path;

use mesh_types::{AttributedMesh, IndexedMesh, Point3};

use crate::error::{IoError, IoResult};

/// Maximum distinct active face groups permitted on a single OBJ `g` directive.
const MAX_OBJ_ACTIVE_GROUPS: usize = 256;
/// Maximum byte length of a single OBJ group (`g`/`o`) identifier.
const MAX_OBJ_GROUP_NAME_BYTES: usize = 256;
/// Maximum distinct named face groups permitted across an OBJ file.
const MAX_OBJ_DISTINCT_GROUPS: usize = 65_536;
/// Maximum total triangulated faces permitted in a single OBJ file.
const MAX_OBJ_FACES: usize = 4_000_000;
/// Maximum cumulative face-to-group assignments permitted across an OBJ file
/// (prevents quadratic `groups × faces` memory amplification).
const MAX_OBJ_GROUP_ASSIGNMENTS: usize = 10_000_000;

/// Load a mesh from an OBJ file.
///
/// # Arguments
///
/// * `path` - Path to the OBJ file
///
/// # Errors
///
/// Returns an error if:
/// - The file cannot be read
/// - The file content is not valid OBJ
///
/// # Example
///
/// ```no_run
/// use mesh_io::load_obj;
///
/// let mesh = load_obj("model.obj").unwrap();
/// println!("Loaded {} faces", mesh.faces.len());
/// ```
pub fn load_obj<P: AsRef<Path>>(path: P) -> IoResult<IndexedMesh> {
    Ok(load_obj_attributed(path)?.geometry)
}

/// Load a mesh with named face groups (`g` / `o` directives) from an OBJ file.
///
/// Each `g <name1> [name2 ...]` directive sets the active group list for
/// subsequent faces; a bare `g` clears the active group list. An `o <name>`
/// directive sets the active object group until overridden by a subsequent
/// `g` or `o` line. Polygon faces are fan-triangulated and every resulting
/// triangle is recorded in each active group in `mesh.face_groups`.
///
/// # Errors
///
/// Returns an error if the file cannot be read or contains invalid OBJ syntax
/// or non-finite vertex coordinates.
pub fn load_obj_attributed<P: AsRef<Path>>(path: P) -> IoResult<AttributedMesh> {
    let path = path.as_ref();
    let file = File::open(path).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            IoError::FileNotFound {
                path: path.to_path_buf(),
            }
        } else {
            IoError::Io(e)
        }
    })?;

    let reader = BufReader::new(file);
    load_obj_attributed_from_reader(reader)
}

/// Load OBJ geometry only from a reader.
#[cfg(test)]
fn load_obj_from_reader<R: BufRead>(reader: R) -> IoResult<IndexedMesh> {
    Ok(load_obj_attributed_from_reader(reader)?.geometry)
}

/// Load OBJ geometry and named face groups from a reader.
fn load_obj_attributed_from_reader<R: BufRead>(reader: R) -> IoResult<AttributedMesh> {
    let mut mesh = IndexedMesh::new();
    let mut face_groups: BTreeMap<String, Vec<u32>> = BTreeMap::new();
    let mut active_groups: Vec<String> = Vec::new();
    let mut total_group_assignments: usize = 0;

    for line in reader.lines() {
        let line = line?;
        // Strip inline `#...` comments before tokenizing.
        let trimmed = line.split('#').next().unwrap_or("").trim();
        if trimmed.is_empty() {
            continue;
        }

        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }

        match parts[0] {
            "v" if parts.len() >= 4 => {
                let x: f64 = parts[1].parse()?;
                let y: f64 = parts[2].parse()?;
                let z: f64 = parts[3].parse()?;
                if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                    return Err(IoError::invalid_content(format!(
                        "non-finite OBJ vertex coordinate: {x} {y} {z}"
                    )));
                }
                mesh.vertices.push(Point3::new(x, y, z));
            }
            "g" => parse_obj_groups(&parts[1..], &mut active_groups)?,
            "o" => parse_obj_object(parts.get(1).copied(), &mut active_groups)?,
            "f" if parts.len() >= 4 => parse_obj_face(
                &parts[1..],
                &mut mesh,
                &active_groups,
                &mut face_groups,
                &mut total_group_assignments,
            )?,
            // Ignore other elements (vt, vn, mtllib, usemtl, s, etc.)
            _ => {}
        }
    }

    // Validate every face vertex index against the loaded vertex table.
    let vertex_count = mesh.vertices.len();
    for (face_idx, face) in mesh.faces.iter().enumerate() {
        for &v_idx in face {
            if (v_idx as usize) >= vertex_count {
                return Err(IoError::invalid_content(format!(
                    "OBJ face {face_idx} references vertex index {v_idx}, \
                     but mesh has {vertex_count} vertices"
                )));
            }
        }
    }

    let mut attr = AttributedMesh::new(mesh);
    attr.face_groups = face_groups;
    Ok(attr)
}

fn parse_obj_groups(names: &[&str], active_groups: &mut Vec<String>) -> IoResult<()> {
    active_groups.clear();
    let mut seen: BTreeSet<&str> = BTreeSet::new();
    for &name in names {
        if name.len() > MAX_OBJ_GROUP_NAME_BYTES {
            return Err(IoError::invalid_content(format!(
                "OBJ group name exceeds maximum length ({MAX_OBJ_GROUP_NAME_BYTES} bytes)"
            )));
        }
        if seen.insert(name) {
            if active_groups.len() >= MAX_OBJ_ACTIVE_GROUPS {
                return Err(IoError::invalid_content(format!(
                    "OBJ `g` directive exceeds maximum active groups ({MAX_OBJ_ACTIVE_GROUPS})"
                )));
            }
            active_groups.push(name.to_owned());
        }
    }
    Ok(())
}

fn parse_obj_object(name: Option<&str>, active_groups: &mut Vec<String>) -> IoResult<()> {
    active_groups.clear();
    if let Some(name) = name {
        if name.len() > MAX_OBJ_GROUP_NAME_BYTES {
            return Err(IoError::invalid_content(format!(
                "OBJ object name exceeds maximum length ({MAX_OBJ_GROUP_NAME_BYTES} bytes)"
            )));
        }
        active_groups.push(name.to_owned());
    }
    Ok(())
}

fn parse_obj_face(
    tokens: &[&str],
    mesh: &mut IndexedMesh,
    active_groups: &[String],
    face_groups: &mut BTreeMap<String, Vec<u32>>,
    total_group_assignments: &mut usize,
) -> IoResult<()> {
    // Face: f v1 v2 v3 ... or f v1/vt1/vn1 v2/vt2/vn2 v3/vt3/vn3 ...
    let indices: Vec<u32> = tokens
        .iter()
        .map(|s| parse_face_vertex(s))
        .collect::<IoResult<_>>()?;

    // Triangulate polygon (fan triangulation)
    if indices.len() >= 3 {
        let fan_tris = indices.len() - 2;
        if mesh.faces.len().saturating_add(fan_tris) > MAX_OBJ_FACES {
            return Err(IoError::invalid_content(format!(
                "OBJ face count exceeds safety limit ({MAX_OBJ_FACES})"
            )));
        }
        let first = indices[0];
        for i in 1..(indices.len() - 1) {
            let face_idx = mesh.faces.len() as u32;
            mesh.faces.push([first, indices[i], indices[i + 1]]);
            *total_group_assignments = total_group_assignments.saturating_add(active_groups.len());
            if *total_group_assignments > MAX_OBJ_GROUP_ASSIGNMENTS {
                return Err(IoError::invalid_content(format!(
                    "OBJ face-group assignments exceed safety limit ({MAX_OBJ_GROUP_ASSIGNMENTS})"
                )));
            }
            for group in active_groups {
                if let Some(list) = face_groups.get_mut(group) {
                    list.push(face_idx);
                } else {
                    if face_groups.len() >= MAX_OBJ_DISTINCT_GROUPS {
                        return Err(IoError::invalid_content(format!(
                            "OBJ distinct face group count exceeds safety limit ({MAX_OBJ_DISTINCT_GROUPS})"
                        )));
                    }
                    face_groups.insert(group.clone(), vec![face_idx]);
                }
            }
        }
    }
    Ok(())
}

/// Parse a face vertex reference (e.g., "1", "1/2", "1/2/3", "1//3").
///
/// Returns the vertex index (converted to 0-based).
fn parse_face_vertex(s: &str) -> IoResult<u32> {
    // Split by '/' and take the first part (vertex index)
    let vertex_part = s
        .split('/')
        .next()
        .ok_or_else(|| IoError::invalid_content(format!("invalid face vertex: {s}")))?;

    let index: i64 = vertex_part.parse()?;

    // OBJ indices are 1-based, convert to 0-based
    // Negative indices reference from the end (not supported here for simplicity)
    if index <= 0 {
        return Err(IoError::invalid_content(format!(
            "negative or zero vertex index not supported: {index}"
        )));
    }
    u32::try_from(index - 1)
        .map_err(|_| IoError::invalid_content(format!("vertex index exceeds u32::MAX: {index}")))
}

/// Save a mesh to an OBJ file.
///
/// # Arguments
///
/// * `mesh` - The mesh to save
/// * `path` - Output file path
///
/// # Errors
///
/// Returns an error if the file cannot be written.
///
/// # Example
///
/// ```no_run
/// use mesh_io::{load_obj, save_obj};
///
/// let mesh = load_obj("input.obj").unwrap();
/// save_obj(&mesh, "output.obj").unwrap();
/// ```
pub fn save_obj<P: AsRef<Path>>(mesh: &IndexedMesh, path: P) -> IoResult<()> {
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);

    writeln!(writer, "# OBJ file generated by CortenForge mesh-io")?;
    writeln!(writer)?;

    // Write vertices
    for vertex in &mesh.vertices {
        writeln!(writer, "v {:.6} {:.6} {:.6}", vertex.x, vertex.y, vertex.z)?;
    }

    writeln!(writer)?;

    // Write faces (1-based indices)
    for &[i0, i1, i2] in &mesh.faces {
        writeln!(
            writer,
            "f {} {} {}",
            u64::from(i0) + 1,
            u64::from(i1) + 1,
            u64::from(i2) + 1
        )?;
    }

    writer.flush()?;
    Ok(())
}

/// Validate an OBJ group name before writing.
fn validate_obj_group_name(name: &str) -> IoResult<()> {
    if name.is_empty() {
        return Err(IoError::InvalidAttributeName {
            name: name.to_owned(),
            reason: "group name must not be empty",
        });
    }
    if name.chars().any(char::is_whitespace) {
        return Err(IoError::InvalidAttributeName {
            name: name.to_owned(),
            reason: "OBJ group name must not contain whitespace",
        });
    }
    if name.contains('#') || name.contains('\\') {
        return Err(IoError::InvalidAttributeName {
            name: name.to_owned(),
            reason: "OBJ group name must not contain `#` or `\\`",
        });
    }
    if !name.bytes().all(|b| (0x21..=0x7E).contains(&b)) {
        return Err(IoError::InvalidAttributeName {
            name: name.to_owned(),
            reason: "OBJ group name must contain only printable ASCII characters",
        });
    }
    Ok(())
}

/// Save an [`AttributedMesh`] to a Wavefront OBJ file, emitting `g` directives
/// for [`AttributedMesh::face_groups`].
///
/// Faces are emitted in original `0..face_count()` order so face indices and
/// overlapping multi-group memberships round-trip cleanly through
/// [`load_obj_attributed`]. Note the format limits:
/// - Empty face groups (`vec![]`) emit no faces and are omitted on reload.
/// - Duplicate or unsorted face indices inside a group are canonicalized to
///   sorted unique indices on reload.
/// - Vertex coordinates are formatted to six decimal places (`{:.6}`),
///   matching [`save_obj`].
/// - Only `geometry` and `face_groups` are written; per-vertex attributes
///   (`normals`, `colors`, `uvs`, `zone_ids`, `clearances`, `offsets`, `extras`)
///   are not serialized by OBJ export (use [`crate::save_ply_attributed`] for
///   per-vertex attributes).
///
/// Validation runs before creating the output file.
///
/// # Errors
///
/// Returns [`IoError::InvalidAttributeName`] if any face-group name is empty,
/// contains whitespace, `#`, `\`, or non-printable ASCII bytes;
/// [`IoError::InvalidContent`] if any vertex coordinate is non-finite or any
/// face / face-group entry references an out-of-bounds index; or [`IoError::Io`]
/// on write failure.
pub fn save_obj_attributed<P: AsRef<Path>>(mesh: &AttributedMesh, path: P) -> IoResult<()> {
    for (v_idx, vertex) in mesh.geometry.vertices.iter().enumerate() {
        if !vertex.x.is_finite() || !vertex.y.is_finite() || !vertex.z.is_finite() {
            return Err(IoError::invalid_content(format!(
                "vertex {v_idx} contains non-finite coordinates"
            )));
        }
    }

    let vertex_count = mesh.vertex_count();
    for (face_idx, face) in mesh.geometry.faces.iter().enumerate() {
        for &v_idx in face {
            if (v_idx as usize) >= vertex_count {
                return Err(IoError::invalid_content(format!(
                    "face {face_idx} references vertex index {v_idx}, \
                     but mesh has {vertex_count} vertices"
                )));
            }
        }
    }

    let face_count = mesh.face_count();
    let mut per_face_groups: Vec<Vec<&str>> = vec![Vec::new(); face_count];

    for (name, faces) in &mesh.face_groups {
        validate_obj_group_name(name)?;
        for &face_idx in faces {
            let slot = per_face_groups.get_mut(face_idx as usize).ok_or_else(|| {
                IoError::invalid_content(format!(
                    "face group `{name}` references face index {face_idx}, \
                     but mesh has {face_count} faces"
                ))
            })?;
            if !slot.contains(&name.as_str()) {
                slot.push(name.as_str());
            }
        }
    }

    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);

    writeln!(writer, "# OBJ file generated by CortenForge mesh-io")?;
    writeln!(writer)?;

    for vertex in &mesh.geometry.vertices {
        writeln!(writer, "v {:.6} {:.6} {:.6}", vertex.x, vertex.y, vertex.z)?;
    }

    writeln!(writer)?;

    let mut current_groups: &[&str] = &[];
    for (face_idx, &[i0, i1, i2]) in mesh.geometry.faces.iter().enumerate() {
        let target_groups = per_face_groups[face_idx].as_slice();
        if target_groups != current_groups {
            if target_groups.is_empty() {
                writeln!(writer, "g")?;
            } else {
                write!(writer, "g")?;
                for &g in target_groups {
                    write!(writer, " {g}")?;
                }
                writeln!(writer)?;
            }
            current_groups = target_groups;
        }
        writeln!(
            writer,
            "f {} {} {}",
            u64::from(i0) + 1,
            u64::from(i1) + 1,
            u64::from(i2) + 1
        )?;
    }

    writer.flush()?;
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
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
    fn roundtrip() {
        let original = create_test_triangle();

        let temp_dir = tempfile::tempdir().ok();
        let temp_dir = temp_dir.as_ref();

        if let Some(dir) = temp_dir {
            let path = dir.path().join("test.obj");
            save_obj(&original, &path).ok();

            if let Ok(loaded) = load_obj(&path) {
                assert_eq!(loaded.face_count(), original.face_count());
                assert_eq!(loaded.vertex_count(), original.vertex_count());

                // Check vertex positions
                if loaded.vertex_count() >= 3 {
                    let v1 = &loaded.vertices[1];
                    assert!((v1.x - 1.0).abs() < 1e-5);
                }
            }
        }
    }

    #[test]
    fn load_nonexistent_file() {
        let result = load_obj("nonexistent_file_12345.obj");
        assert!(result.is_err());
        if let Err(IoError::FileNotFound { path }) = result {
            assert!(path.to_string_lossy().contains("nonexistent"));
        }
    }

    #[test]
    fn parse_simple_obj() {
        let obj_content = b"# Simple triangle
v 0 0 0
v 1 0 0
v 0 1 0
f 1 2 3
";

        let reader = BufReader::new(&obj_content[..]);
        let mesh = load_obj_from_reader(reader);

        assert!(mesh.is_ok());
        if let Ok(m) = mesh {
            assert_eq!(m.vertex_count(), 3);
            assert_eq!(m.face_count(), 1);
        }
    }

    #[test]
    fn parse_obj_with_texture_coords() {
        let obj_content = b"v 0 0 0
v 1 0 0
v 0 1 0
vt 0 0
vt 1 0
vt 0 1
f 1/1 2/2 3/3
";

        let reader = BufReader::new(&obj_content[..]);
        let mesh = load_obj_from_reader(reader);

        assert!(mesh.is_ok());
        if let Ok(m) = mesh {
            assert_eq!(m.vertex_count(), 3);
            assert_eq!(m.face_count(), 1);
        }
    }

    #[test]
    fn parse_obj_with_normals() {
        let obj_content = b"v 0 0 0
v 1 0 0
v 0 1 0
vn 0 0 1
f 1//1 2//1 3//1
";

        let reader = BufReader::new(&obj_content[..]);
        let mesh = load_obj_from_reader(reader);

        assert!(mesh.is_ok());
        if let Ok(m) = mesh {
            assert_eq!(m.vertex_count(), 3);
            assert_eq!(m.face_count(), 1);
        }
    }

    #[test]
    fn parse_obj_quad() {
        let obj_content = b"v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
f 1 2 3 4
";

        let reader = BufReader::new(&obj_content[..]);
        let mesh = load_obj_from_reader(reader);

        assert!(mesh.is_ok());
        if let Ok(m) = mesh {
            assert_eq!(m.vertex_count(), 4);
            // Quad should be triangulated into 2 triangles
            assert_eq!(m.face_count(), 2);
        }
    }

    #[test]
    fn face_vertex_parsing() {
        assert_eq!(parse_face_vertex("1").ok(), Some(0));
        assert_eq!(parse_face_vertex("10").ok(), Some(9));
        assert_eq!(parse_face_vertex("1/2").ok(), Some(0));
        assert_eq!(parse_face_vertex("1/2/3").ok(), Some(0));
        assert_eq!(parse_face_vertex("1//3").ok(), Some(0));

        // Negative indices not supported
        assert!(parse_face_vertex("-1").is_err());
        assert!(parse_face_vertex("0").is_err());
    }

    #[test]
    fn attributed_obj_roundtrips_single_multi_and_ungrouped_faces() {
        let mut geom = IndexedMesh::new();
        geom.vertices.push(Point3::new(0.0, 0.0, 0.0));
        geom.vertices.push(Point3::new(1.0, 0.0, 0.0));
        geom.vertices.push(Point3::new(0.0, 1.0, 0.0));
        geom.vertices.push(Point3::new(0.0, 0.0, 1.0));
        geom.faces.push([0, 1, 2]); // face 0: in "base"
        geom.faces.push([0, 1, 3]); // face 1: ungrouped
        geom.faces.push([1, 2, 3]); // face 2: in both "side" and "loaded"

        let mut mesh = AttributedMesh::new(geom);
        mesh.insert_face_group("base", vec![0]).unwrap();
        mesh.insert_face_group("side", vec![2]).unwrap();
        mesh.insert_face_group("loaded", vec![2]).unwrap();

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("grouped.obj");
        save_obj_attributed(&mesh, &path).unwrap();

        let loaded = load_obj_attributed(&path).unwrap();
        assert_eq!(loaded.vertex_count(), 4);
        assert_eq!(loaded.face_count(), 3);
        assert_eq!(loaded.face_group("base"), Some(&[0][..]));
        assert_eq!(loaded.face_group("side"), Some(&[2][..]));
        assert_eq!(loaded.face_group("loaded"), Some(&[2][..]));
        assert_eq!(loaded.face_groups.len(), 3);
    }

    #[test]
    fn attributed_obj_reads_o_directive_and_rejects_bad_group_names() {
        let obj =
            b"v 0 0 0 # origin\nv 1 0 0\nv 1 1 0\nv 0 1 0\no plate # comment\nf 1 2 3 4 # quad\n";
        let loaded = load_obj_attributed_from_reader(BufReader::new(&obj[..])).unwrap();
        assert_eq!(loaded.face_count(), 2);
        assert_eq!(loaded.face_group("plate"), Some(&[0, 1][..]));
        assert_eq!(loaded.face_groups.len(), 1);

        let dir = tempfile::tempdir().unwrap();
        for bad_name in ["bad name", "#hash", "back\\slash"] {
            let mut bad = AttributedMesh::new(create_test_triangle());
            bad.face_groups.insert(bad_name.to_owned(), vec![0]);
            let out_path = dir.path().join("bad.obj");
            let err = save_obj_attributed(&bad, &out_path).unwrap_err();
            assert!(matches!(err, IoError::InvalidAttributeName { .. }));
            assert!(!out_path.exists());
        }

        // Non-finite vertex fails before file creation
        let mut nan_geom = create_test_triangle();
        nan_geom.vertices[0].x = f64::NAN;
        let nan_mesh = AttributedMesh::new(nan_geom);
        let nan_path = dir.path().join("nan.obj");
        assert!(save_obj_attributed(&nan_mesh, &nan_path).is_err());
        assert!(!nan_path.exists());
    }

    #[test]
    fn load_obj_rejects_oob_and_overflow_face_indices() {
        let oob = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 99\n";
        assert!(load_obj_attributed_from_reader(BufReader::new(&oob[..])).is_err());

        // i64 > u32::MAX + 1 must error instead of wrapping to 0
        assert!(parse_face_vertex("4294967297").is_err());
    }

    #[test]
    fn load_obj_rejects_oversized_group_names_and_too_many_distinct_groups() {
        let long_name = "g".repeat(MAX_OBJ_GROUP_NAME_BYTES + 1);
        let obj = format!("v 0 0 0\nv 1 0 0\nv 0 1 0\no {long_name}\nf 1 2 3\n");
        assert!(load_obj_attributed_from_reader(BufReader::new(obj.as_bytes())).is_err());

        let mut many = String::from("v 0 0 0\nv 1 0 0\nv 0 1 0\n");
        for i in 0..=MAX_OBJ_DISTINCT_GROUPS {
            use std::fmt::Write;
            writeln!(many, "o g{i}\nf 1 2 3").unwrap();
        }
        assert!(load_obj_attributed_from_reader(BufReader::new(many.as_bytes())).is_err());
    }
}
