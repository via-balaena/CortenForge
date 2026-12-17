//! Two cast outputs, compared file by file: the check for a change that should
//! not move the molds (a kernel swap, a refactor of the pipeline).
//!
//! For each `.stl` in `$CF_CAST_PARITY_A`, the same-named file in
//! `$CF_CAST_PARITY_B` is one of:
//!
//! - **identical** — the same bytes;
//! - **same solid** — after a 1 µm weld, the same vertex set, the same
//!   triangle count, the same bounds and the same enclosed volume, triangulated
//!   differently: what a convex hull gives when it splits a flat face along
//!   another diagonal;
//! - **same surface** — the same bounds and volume, with a few vertices one
//!   mesh has and the other lacks, every one within 10 µm of the other
//!   mesh's surface: a boolean that placed or dropped a point on a seam;
//! - **changed** — anything else, reported with the volume and bounds moved.
//!
//! The gate fails on a changed file, or on a file one folder has and the
//! other does not. Either folder may be a cast's output folder or its
//! `stls/` subfolder.
//!
//! ★ Written for the move of cf-cast's mesh-CSG kernel from Manifold's C++
//! (`manifold3d`) to its pure-Rust port (`manifold-rust`), 2026-12-14: cast
//! once on each, then compare. On the wheel example, mold pieces cut only by
//! cylinders came out byte-identical and the dowel (a union of convex hulls)
//! the same solid, its flat faces split differently. On a synthetic stand-in
//! for the iter-1 scan (a 36 mm silo, iter-1's cast settings, the flat cavity
//! floor on), 3 files were identical, 6 the same solid, and 6 mold pieces the
//! same surface: 3 to 5 unmatched vertices each, all 2 µm off.
//!
//! # Why ignored by default
//!
//! Both folders are casts made outside the repo. The comparison itself is
//! exercised on every `cargo test -p cf-cast` by the synthetic tests at the
//! bottom of this file.
//!
//! # Manual run
//!
//! ```text
//! CF_CAST_PARITY_A=<before> CF_CAST_PARITY_B=<after> \
//!   cargo test --release -p cf-cast --test output_parity -- --ignored --nocapture
//! ```

// Integration test idiom: surface failures with explicit panic messages.
#![allow(clippy::expect_used, clippy::panic, clippy::unwrap_used)]

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use cf_cast::{WELD_TOLERANCE_M, weld_in_place};
use mesh_types::IndexedMesh;

/// Enclosed volume may differ by rounding only. STL vertices are f32, so a
/// face that was flat is flat only to f32, and splitting it along another
/// diagonal moves the volume by about 1e-9 relative (the dowel, measured).
const VOLUME_REL_TOL: f64 = 1e-7;

/// How far a vertex one mesh has and the other lacks may sit from the other
/// mesh's surface (mm) and still count as on it: 10 µm, a tenth of a fine
/// FDM layer. ⚠ Set after measuring, not before: the kernel move left 3 to 5
/// such vertices on six of the silo cast's mold pieces, every one 2 µm off.
const ON_SURFACE_MM: f64 = 0.01;

/// How one STL of B compares with the same-named STL of A.
#[derive(Debug, PartialEq)]
enum Verdict {
    Identical,
    SameSolid,
    /// The same bounds and volume, with vertices one mesh has and the other
    /// lacks, every one within [`ON_SURFACE_MM`] of the other surface.
    SameSurface {
        unmatched: usize,
        max_offset_mm: f64,
    },
    Changed(String),
}

/// The folder holding the STLs: `dir/stls` when `dir` holds none itself.
fn stl_dir(dir: &Path) -> PathBuf {
    let holds_stl = |d: &Path| {
        std::fs::read_dir(d).is_ok_and(|mut entries| {
            entries.any(|e| e.is_ok_and(|e| e.path().extension().is_some_and(|x| x == "stl")))
        })
    };
    let nested = dir.join("stls");
    if !holds_stl(dir) && nested.is_dir() {
        return nested;
    }
    dir.to_path_buf()
}

fn stl_names(dir: &Path) -> BTreeSet<String> {
    std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("read {}: {e}", dir.display()))
        .filter_map(|entry| {
            let path = entry.ok()?.path();
            if path.extension()? != "stl" {
                return None;
            }
            Some(path.file_name()?.to_string_lossy().into_owned())
        })
        .collect()
}

/// Vertex positions keyed at the weld tolerance (the mesh is in mm).
fn vertex_keys(mesh: &IndexedMesh) -> Vec<(i64, i64, i64)> {
    let inv = 1.0 / (WELD_TOLERANCE_M * 1000.0);
    #[allow(clippy::cast_possible_truncation)]
    let mut keys: Vec<_> = mesh
        .vertices
        .iter()
        .map(|v| {
            (
                (v.x * inv).round() as i64,
                (v.y * inv).round() as i64,
                (v.z * inv).round() as i64,
            )
        })
        .collect();
    keys.sort_unstable();
    keys
}

/// As [`vertex_keys`], in the mesh's own vertex order.
fn vertex_keys_unsorted(mesh: &IndexedMesh) -> Vec<(i64, i64, i64)> {
    let inv = 1.0 / (WELD_TOLERANCE_M * 1000.0);
    #[allow(clippy::cast_possible_truncation)]
    mesh.vertices
        .iter()
        .map(|v| {
            (
                (v.x * inv).round() as i64,
                (v.y * inv).round() as i64,
                (v.z * inv).round() as i64,
            )
        })
        .collect()
}

/// Distance from `p` to the nearest point of any triangle of `mesh`.
const fn max_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

const fn min_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.min(b)
    }
}

fn distance_to_surface(p: nalgebra::Vector3<f64>, mesh: &IndexedMesh) -> f64 {
    mesh.faces
        .iter()
        .map(|f| {
            let [a, b, c] = f.map(|i| mesh.vertices[i as usize].coords);
            (p - closest_on_triangle(p, a, b, c)).norm()
        })
        .fold(f64::INFINITY, min_or_nan)
}

/// The closest point to `p` on triangle `abc` (Ericson, Real-Time Collision
/// Detection, 5.1.5).
fn closest_on_triangle(
    p: nalgebra::Vector3<f64>,
    a: nalgebra::Vector3<f64>,
    b: nalgebra::Vector3<f64>,
    c: nalgebra::Vector3<f64>,
) -> nalgebra::Vector3<f64> {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(&ap), ac.dot(&ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(&bp), ac.dot(&bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(&cp), ac.dot(&cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let denom = 1.0 / (va + vb + vc);
    a + ab * (vb * denom) + ac * (vc * denom)
}

fn volume(mesh: &IndexedMesh) -> f64 {
    mesh.faces
        .iter()
        .map(|f| {
            let [a, b, c] = f.map(|i| mesh.vertices[i as usize].coords);
            a.dot(&b.cross(&c)) / 6.0
        })
        .sum()
}

fn bounds(mesh: &IndexedMesh) -> ([f64; 3], [f64; 3]) {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in &mesh.vertices {
        for (k, x) in [v.x, v.y, v.z].into_iter().enumerate() {
            lo[k] = min_or_nan(lo[k], x);
            hi[k] = max_or_nan(hi[k], x);
        }
    }
    (lo, hi)
}

fn compare_meshes(a: &IndexedMesh, b: &IndexedMesh) -> Verdict {
    let (va, vb) = (volume(a), volume(b));
    let (ba, bb) = (bounds(a), bounds(b));
    let same_vertices = vertex_keys(a) == vertex_keys(b);
    let same_count = a.faces.len() == b.faces.len();
    let same_volume = (va - vb).abs() <= VOLUME_REL_TOL * va.abs().max(vb.abs());
    let bounds_moved = (0..3)
        .map(|k| max_or_nan((ba.0[k] - bb.0[k]).abs(), (ba.1[k] - bb.1[k]).abs()))
        .fold(0.0_f64, max_or_nan);
    let same_bounds = bounds_moved <= WELD_TOLERANCE_M * 1000.0;
    if same_vertices && same_count && same_volume && same_bounds {
        return Verdict::SameSolid;
    }
    // Only a differing vertex set can be the same surface. With the same
    // vertices, a differing triangle count is faces added or lost (a sliver of
    // coincident faces adds none to the volume), and that is a change.
    if same_volume && same_bounds && !same_vertices {
        let (ka, kb) = (vertex_keys(a), vertex_keys(b));
        let only = |mine: &IndexedMesh, theirs: &[(i64, i64, i64)]| -> Vec<_> {
            let theirs: BTreeSet<_> = theirs.iter().collect();
            mine.vertices
                .iter()
                .zip(vertex_keys_unsorted(mine))
                .filter(|(_, k)| !theirs.contains(k))
                .map(|(v, _)| v.coords)
                .collect()
        };
        let offsets = only(a, &kb)
            .into_iter()
            .map(|p| distance_to_surface(p, b))
            .chain(only(b, &ka).into_iter().map(|p| distance_to_surface(p, a)));
        let (unmatched, max_offset_mm) =
            offsets.fold((0, 0.0_f64), |(n, m), d| (n + 1, max_or_nan(m, d)));
        if unmatched > 0 && max_offset_mm <= ON_SURFACE_MM {
            return Verdict::SameSurface {
                unmatched,
                max_offset_mm,
            };
        }
        if unmatched > 0 {
            return Verdict::Changed(format!(
                "same bounds, volume {:+.3e} relative, but {unmatched} unmatched vertices, \
             the farthest {max_offset_mm:.4} mm off the other surface",
                (vb - va) / va.abs().max(f64::MIN_POSITIVE)
            ));
        }
    }
    Verdict::Changed(format!(
        "volume {va:.6} -> {vb:.6} mm3 ({:+.3e} relative); bounds moved up to {bounds_moved:.6} mm; \
         {} -> {} vertices ({}), {} -> {} triangles",
        (vb - va) / va.abs().max(f64::MIN_POSITIVE),
        a.vertices.len(),
        b.vertices.len(),
        if same_vertices {
            "same set"
        } else {
            "different set"
        },
        a.faces.len(),
        b.faces.len(),
    ))
}

fn compare_files(a: &Path, b: &Path) -> Verdict {
    let (bytes_a, bytes_b) = (std::fs::read(a).unwrap(), std::fs::read(b).unwrap());
    if bytes_a == bytes_b {
        return Verdict::Identical;
    }
    let load = |p: &Path| {
        let mut mesh = mesh_io::load_stl(p).unwrap_or_else(|e| panic!("load {}: {e}", p.display()));
        weld_in_place(&mut mesh, WELD_TOLERANCE_M);
        mesh
    };
    compare_meshes(&load(a), &load(b))
}

/// Compare every STL of the two folders; panics listing what does not agree.
fn check_parity(a: &Path, b: &Path) {
    let (dir_a, dir_b) = (stl_dir(a), stl_dir(b));
    let (names_a, names_b) = (stl_names(&dir_a), stl_names(&dir_b));
    assert!(!names_a.is_empty(), "no .stl in {}", dir_a.display());
    let mut failures = Vec::new();
    for name in names_a.symmetric_difference(&names_b) {
        let side = if names_a.contains(name) {
            "only in A"
        } else {
            "only in B"
        };
        failures.push(format!("{name}: {side}"));
    }
    for name in names_a.intersection(&names_b) {
        let verdict = compare_files(&dir_a.join(name), &dir_b.join(name));
        eprintln!("[output-parity] {name}: {verdict:?}");
        if let Verdict::Changed(why) = verdict {
            failures.push(format!("{name}: changed — {why}"));
        }
    }
    assert!(
        failures.is_empty(),
        "the two cast outputs disagree ({} of {} files):\n{}",
        failures.len(),
        names_a.union(&names_b).count(),
        failures.join("\n")
    );
}

#[test]
#[ignore = "needs CF_CAST_PARITY_A and CF_CAST_PARITY_B, two cast output folders; run with --ignored"]
fn two_cast_outputs_agree_file_by_file() {
    let a = std::env::var("CF_CAST_PARITY_A").expect("CF_CAST_PARITY_A not set");
    let b = std::env::var("CF_CAST_PARITY_B").expect("CF_CAST_PARITY_B not set");
    check_parity(Path::new(&a), Path::new(&b));
}

// ── The comparison itself, on synthetic meshes ──────────────────────────────

/// A unit square's two triangles split along one diagonal or the other, on top
/// of a pyramid: the same solid, triangulated two ways.
fn pyramid(other_diagonal: bool) -> IndexedMesh {
    let p = |x: f64, y: f64, z: f64| mesh_types::Point3::new(x, y, z);
    let vertices = vec![
        p(0.0, 0.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.0, 10.0, 0.0),
        p(0.0, 10.0, 0.0),
        p(5.0, 5.0, 8.0),
    ];
    let base = if other_diagonal {
        [[0, 3, 1], [1, 3, 2]]
    } else {
        [[0, 2, 1], [0, 3, 2]]
    };
    let mut faces = base.to_vec();
    faces.extend([[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]]);
    IndexedMesh::from_parts(vertices, faces)
}

#[test]
fn a_retriangulated_flat_face_is_the_same_solid() {
    assert_eq!(
        compare_meshes(&pyramid(false), &pyramid(true)),
        Verdict::SameSolid
    );
}

#[test]
fn a_moved_vertex_is_a_change() {
    let mut moved = pyramid(false);
    moved.vertices[4].z = 9.0;
    assert!(matches!(
        compare_meshes(&pyramid(false), &moved),
        Verdict::Changed(_)
    ));
}

#[test]
fn faces_added_on_the_same_vertices_are_a_change() {
    // A sliver: one base triangle again, both windings. The volume, bounds and
    // vertices stay as they were; only the triangle count tells.
    let mut sliver = pyramid(false);
    sliver.faces.extend([[0, 1, 2], [0, 2, 1]]);
    let verdict = compare_meshes(&pyramid(false), &sliver);
    assert!(matches!(verdict, Verdict::Changed(_)), "got {verdict:?}");
}

#[test]
fn a_point_added_on_the_surface_is_the_same_surface() {
    // Split edge 0-1 at its midpoint, and both faces sharing it.
    let mut split = pyramid(false);
    split.vertices.push(mesh_types::Point3::new(5.0, 0.0, 0.0));
    split.faces = vec![
        [0, 2, 5],
        [5, 2, 1],
        [0, 3, 2],
        [0, 5, 4],
        [5, 1, 4],
        [1, 2, 4],
        [2, 3, 4],
        [3, 0, 4],
    ];
    let verdict = compare_meshes(&pyramid(false), &split);
    assert!(
        matches!(verdict, Verdict::SameSurface { unmatched: 1, max_offset_mm } if max_offset_mm < 1e-12),
        "got {verdict:?}"
    );
}

#[test]
fn a_folder_compared_with_itself_agrees_and_a_missing_file_does_not() {
    let root = std::env::temp_dir().join(format!("cf-cast-output-parity-{}", std::process::id()));
    let (a, b) = (root.join("a"), root.join("b/stls"));
    std::fs::create_dir_all(&a).unwrap();
    std::fs::create_dir_all(&b).unwrap();
    for dir in [&a, &b] {
        mesh_io::save_stl(&pyramid(false), dir.join("piece.stl"), true).unwrap();
    }
    // B given as its cast folder: the `stls/` subfolder is found.
    check_parity(&a, &root.join("b"));
    mesh_io::save_stl(&pyramid(true), a.join("extra.stl"), true).unwrap();
    let missing = std::panic::catch_unwind(|| check_parity(&a, &b));
    std::fs::remove_dir_all(&root).unwrap();
    assert!(missing.is_err(), "a file only in A must fail the gate");
}
