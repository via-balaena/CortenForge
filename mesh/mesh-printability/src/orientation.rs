//! Automatic print orientation optimization.
//!
//! Provides functionality to find the best orientation for printing
//! a mesh, minimizing supports and improving print quality.

use mesh_types::{IndexedMesh, Vector3};
use nalgebra::{Unit, UnitQuaternion};

use crate::config::PrinterConfig;

/// General geometric tie-breaking tolerance in millimetres (per spec §4.2).
/// Used by the build-plate filter in `evaluate_orientation` to identify
/// faces resting on the build plate after the candidate rotation is applied.
const EPS_GEOMETRIC: f64 = 1e-9;

/// Result of orientation analysis.
#[derive(Debug, Clone)]
pub struct OrientationResult {
    /// The recommended rotation to apply to the mesh.
    pub rotation: UnitQuaternion<f64>,

    /// Estimated support volume after rotation (mm³).
    pub support_volume: f64,

    /// Estimated overhang area after rotation (mm²).
    pub overhang_area: f64,

    /// Score for this orientation (lower is better).
    pub score: f64,
}

impl OrientationResult {
    /// Create a new orientation result.
    #[must_use]
    pub fn new(rotation: UnitQuaternion<f64>, support_volume: f64, overhang_area: f64) -> Self {
        // Score combines support volume and overhang area.
        // FP-bit preserved: rewriting `a + b * c` to `b.mul_add(c, a)` would
        // shift the final FP bit of the orientation-search score on cross-
        // platform runs, changing which orientation is selected as optimal at
        // tie-break boundaries. Bit-exactness deferred — see CHANGELOG.md
        // `[Unreleased] / deferred candidates`.
        #[allow(clippy::suboptimal_flops)]
        let score = support_volume + overhang_area * 0.1;
        Self {
            rotation,
            support_volume,
            overhang_area,
            score,
        }
    }

    /// Identity orientation (no rotation).
    #[must_use]
    pub fn identity() -> Self {
        Self {
            rotation: UnitQuaternion::identity(),
            support_volume: 0.0,
            overhang_area: 0.0,
            score: 0.0,
        }
    }
}

/// Find the optimal print orientation for a mesh.
///
/// Analyzes multiple orientations and returns the one that minimizes
/// support material requirements.
///
/// # Arguments
///
/// * `mesh` - The mesh to analyze
/// * `config` - Printer configuration
/// * `samples` - Number of orientation samples to test (more = slower but better)
///
/// # Example
///
/// ```
/// use mesh_types::IndexedMesh;
/// use mesh_printability::{find_optimal_orientation, PrinterConfig};
///
/// let mesh = IndexedMesh::new();
/// // let result = find_optimal_orientation(&mesh, &PrinterConfig::fdm_default(), 12);
/// ```
#[must_use]
pub fn find_optimal_orientation(
    mesh: &IndexedMesh,
    config: &PrinterConfig,
    samples: usize,
) -> OrientationResult {
    if mesh.vertices.is_empty() || mesh.faces.is_empty() {
        return OrientationResult::identity();
    }

    let samples = samples.max(6); // Minimum 6 samples (cube faces)
    let mut best = OrientationResult::identity();
    best.score = f64::INFINITY;

    // Generate sample orientations
    let orientations = generate_sample_orientations(samples);

    for rotation in orientations {
        let result = evaluate_orientation(mesh, config, rotation);
        if result.score < best.score {
            best = result;
        }
    }

    best
}

/// Generate sample orientations for testing.
fn generate_sample_orientations(samples: usize) -> Vec<UnitQuaternion<f64>> {
    let mut orientations = Vec::with_capacity(samples);

    // Always include identity and major axis alignments
    orientations.push(UnitQuaternion::identity());

    // 90° rotations around X axis
    orientations.push(UnitQuaternion::from_axis_angle(
        &Unit::new_normalize(Vector3::new(1.0, 0.0, 0.0)),
        std::f64::consts::FRAC_PI_2,
    ));
    orientations.push(UnitQuaternion::from_axis_angle(
        &Unit::new_normalize(Vector3::new(1.0, 0.0, 0.0)),
        std::f64::consts::PI,
    ));
    orientations.push(UnitQuaternion::from_axis_angle(
        &Unit::new_normalize(Vector3::new(1.0, 0.0, 0.0)),
        -std::f64::consts::FRAC_PI_2,
    ));

    // 90° rotations around Y axis
    orientations.push(UnitQuaternion::from_axis_angle(
        &Unit::new_normalize(Vector3::new(0.0, 1.0, 0.0)),
        std::f64::consts::FRAC_PI_2,
    ));
    orientations.push(UnitQuaternion::from_axis_angle(
        &Unit::new_normalize(Vector3::new(0.0, 1.0, 0.0)),
        -std::f64::consts::FRAC_PI_2,
    ));

    // Add more samples if requested
    if samples > 6 {
        // 45° rotations
        let angles = [
            std::f64::consts::FRAC_PI_4,
            -std::f64::consts::FRAC_PI_4,
            std::f64::consts::FRAC_PI_4 * 3.0,
            -std::f64::consts::FRAC_PI_4 * 3.0,
        ];

        for angle in &angles {
            if orientations.len() >= samples {
                break;
            }
            orientations.push(UnitQuaternion::from_axis_angle(
                &Unit::new_normalize(Vector3::new(1.0, 0.0, 0.0)),
                *angle,
            ));
        }

        for angle in &angles {
            if orientations.len() >= samples {
                break;
            }
            orientations.push(UnitQuaternion::from_axis_angle(
                &Unit::new_normalize(Vector3::new(0.0, 1.0, 0.0)),
                *angle,
            ));
        }
    }

    // Fibonacci sphere sampling for more orientations
    if samples > orientations.len() {
        let remaining = samples - orientations.len();
        // FP-bit preserved: `f64::midpoint(a, b)` differs from `(a + b) / 2.0`
        // in the final bit and would shift Fibonacci-sphere sample positions,
        // changing the orientation-search optimum cross-platform. Bit-exactness
        // deferred — see CHANGELOG.md `[Unreleased] / deferred candidates`.
        #[allow(clippy::manual_midpoint)]
        let golden_ratio = (1.0 + 5.0_f64.sqrt()) / 2.0;

        for i in 0..remaining {
            // Fibonacci-sphere sample index: `samples` is caller-bounded (small int);
            // f64's 52-bit mantissa exactly represents any usize up to 2^52, so
            // `i as f64` and `remaining as f64` are exact for any realistic count.
            #[allow(clippy::cast_precision_loss)]
            let theta = 2.0 * std::f64::consts::PI * (i as f64) / golden_ratio;
            #[allow(clippy::cast_precision_loss)]
            let phi = (1.0 - 2.0 * (i as f64 + 0.5) / remaining as f64).acos();

            let axis = Vector3::new(phi.sin() * theta.cos(), phi.sin() * theta.sin(), phi.cos());

            if let Some(unit_axis) = Unit::try_new(axis, 1e-10) {
                orientations.push(UnitQuaternion::from_axis_angle(
                    &unit_axis,
                    std::f64::consts::FRAC_PI_2,
                ));
            }
        }
    }

    orientations
}

/// Evaluate a single orientation.
fn evaluate_orientation(
    mesh: &IndexedMesh,
    config: &PrinterConfig,
    rotation: UnitQuaternion<f64>,
) -> OrientationResult {
    let up = config.build_up_direction;
    let max_angle_rad = config.max_overhang_angle.to_radians();

    let mut total_overhang_area = 0.0;
    let rotation_matrix = rotation.to_rotation_matrix();

    // Build-plate filter (M.2) symmetric with `validation::check_overhangs`:
    // after rotation, the face's projection along world `up` is
    // `(rotation_matrix * v.coords).dot(&up) == v.coords.dot(&up_in_mesh)`,
    // where `up_in_mesh = rotation_matrix.transpose() * up`. The transpose
    // form keeps each per-vertex projection a 3-dim inner product instead
    // of a 3×3 mat-vec, matching `validation`'s O(n_vertices) hoist.
    let up_in_mesh = rotation_matrix.transpose() * up;
    let mesh_min_along_up = mesh
        .vertices
        .iter()
        .map(|v| v.coords.dot(&up_in_mesh))
        .fold(f64::INFINITY, f64::min);

    let num_triangles = mesh.face_count();
    for i in 0..num_triangles {
        let face = mesh.faces[i];
        let idx0 = face[0] as usize;
        let idx1 = face[1] as usize;
        let idx2 = face[2] as usize;

        if idx0 >= mesh.vertices.len() || idx1 >= mesh.vertices.len() || idx2 >= mesh.vertices.len()
        {
            continue;
        }

        let v0 = mesh.vertices[idx0];
        let v1 = mesh.vertices[idx1];
        let v2 = mesh.vertices[idx2];

        // Compute face normal
        let edge1 = Vector3::new(v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
        let edge2 = Vector3::new(v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
        let normal = edge1.cross(&edge2);

        // FP-bit preserved: rewriting `(x*x + y*y + z*z)` into nested
        // `mul_add` calls would shift the normalized face-normal cross-
        // platform and thereby shift which faces flag at the overhang
        // threshold. Bit-exactness deferred — see CHANGELOG.md
        // `[Unreleased] / deferred candidates`.
        #[allow(clippy::suboptimal_flops)]
        let len = (normal.x * normal.x + normal.y * normal.y + normal.z * normal.z).sqrt();
        if len < 1e-10 {
            continue;
        }

        let normal = Vector3::new(normal.x / len, normal.y / len, normal.z / len);

        // Rotate normal
        let rotated_normal = rotation_matrix * normal;

        // §5.9 FDM-convention overhang predicate: `overhang_angle` is the
        // signed deviation of the rotated face normal from the build-plane
        // plane. Mirrors `validation::check_overhangs`.
        let dot = rotated_normal.dot(&up);
        let angle_from_up = dot.acos();
        let overhang_angle = angle_from_up - std::f64::consts::FRAC_PI_2;

        if overhang_angle > max_angle_rad {
            // Build-plate filter (M.2): face touching the build plate
            // (after rotation) is supported by the plate itself.
            let face_min_along_up = [v0, v1, v2]
                .iter()
                .map(|v| v.coords.dot(&up_in_mesh))
                .fold(f64::INFINITY, f64::min);
            if (face_min_along_up - mesh_min_along_up) < EPS_GEOMETRIC {
                continue;
            }

            let area = len / 2.0;
            total_overhang_area += area;
        }
    }

    // Estimate support volume (rough approximation)
    let support_volume = total_overhang_area * 5.0;

    OrientationResult::new(rotation, support_volume, total_overhang_area)
}

/// Apply an orientation result to transform a mesh.
///
/// Returns a new mesh with the rotation applied.
#[must_use]
pub fn apply_orientation(mesh: &IndexedMesh, orientation: &OrientationResult) -> IndexedMesh {
    let rotation = orientation.rotation.to_rotation_matrix();
    let mut result = mesh.clone();

    for vertex in &mut result.vertices {
        let v = Vector3::new(vertex.x, vertex.y, vertex.z);
        let rotated = rotation * v;
        vertex.x = rotated.x;
        vertex.y = rotated.y;
        vertex.z = rotated.z;
    }

    result
}

/// Place mesh on the build plate (move so minimum Z is 0).
#[must_use]
pub fn place_on_build_plate(mesh: &IndexedMesh) -> IndexedMesh {
    if mesh.vertices.is_empty() {
        return mesh.clone();
    }

    let min_z = mesh
        .vertices
        .iter()
        .map(|v| v.z)
        .fold(f64::INFINITY, f64::min);

    let mut result = mesh.clone();
    for vertex in &mut result.vertices {
        vertex.z -= min_z;
    }

    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use mesh_types::Point3;

    fn create_simple_mesh() -> IndexedMesh {
        let vertices = vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(5.0, 10.0, 0.0),
            Point3::new(5.0, 5.0, 10.0),
        ];

        // Tetrahedron
        let faces = vec![[0, 1, 2], [0, 3, 1], [1, 3, 2], [2, 3, 0]];

        IndexedMesh::from_parts(vertices, faces)
    }

    #[test]
    fn test_identity_orientation() {
        let result = OrientationResult::identity();
        assert!((result.score - 0.0).abs() < f64::EPSILON);
        assert!((result.support_volume - 0.0).abs() < f64::EPSILON);
    }

    #[test]
    fn test_generate_sample_orientations() {
        let samples = generate_sample_orientations(6);
        assert_eq!(samples.len(), 6);

        let samples = generate_sample_orientations(12);
        assert!(samples.len() >= 12);
    }

    #[test]
    fn test_find_optimal_orientation_empty() {
        let mesh = IndexedMesh::new();
        let config = PrinterConfig::fdm_default();
        let result = find_optimal_orientation(&mesh, &config, 6);
        assert!((result.score - 0.0).abs() < f64::EPSILON);
    }

    #[test]
    fn test_find_optimal_orientation() {
        let mesh = create_simple_mesh();
        let config = PrinterConfig::fdm_default();
        let result = find_optimal_orientation(&mesh, &config, 12);

        // Should find some orientation
        assert!(result.score >= 0.0);
    }

    #[test]
    fn test_apply_orientation() {
        let mesh = create_simple_mesh();
        let rotation = UnitQuaternion::from_axis_angle(
            &Unit::new_normalize(Vector3::new(0.0, 0.0, 1.0)),
            std::f64::consts::FRAC_PI_2,
        );
        let orientation = OrientationResult::new(rotation, 0.0, 0.0);

        let rotated = apply_orientation(&mesh, &orientation);
        assert_eq!(rotated.vertices.len(), mesh.vertices.len());
    }

    #[test]
    fn test_place_on_build_plate() {
        let vertices = vec![
            Point3::new(0.0, 0.0, 5.0),
            Point3::new(10.0, 0.0, 10.0),
            Point3::new(5.0, 10.0, 15.0),
        ];
        let faces = vec![[0, 1, 2]];
        let mesh = IndexedMesh::from_parts(vertices, faces);

        let placed = place_on_build_plate(&mesh);

        let min_z = placed
            .vertices
            .iter()
            .map(|v| v.z)
            .fold(f64::INFINITY, |a, b| {
                if a.is_nan() || b.is_nan() {
                    f64::NAN
                } else {
                    a.min(b)
                }
            });

        assert!(min_z.abs() < 1e-10);
    }

    #[test]
    fn test_place_on_build_plate_empty() {
        let mesh = IndexedMesh::new();
        let placed = place_on_build_plate(&mesh);
        assert!(placed.vertices.is_empty());
    }

    #[test]
    fn test_orientation_score() {
        let rotation = UnitQuaternion::identity();
        let result = OrientationResult::new(rotation, 100.0, 50.0);

        // Score = support_volume + overhang_area * 0.1.
        // FP-bit preserved to mirror the impl at `OrientationResult::new`;
        // rewriting one without the other would silently mask cross-platform
        // drift in the score formula. Bit-exactness deferred — see
        // CHANGELOG.md `[Unreleased] / deferred candidates`.
        #[allow(clippy::suboptimal_flops)]
        let expected = 100.0 + 50.0 * 0.1;
        assert!((result.score - expected).abs() < f64::EPSILON);
    }

    // -- Gap L (§5.6): build_up_direction parametrization --------------------

    #[test]
    fn test_find_optimal_orientation_respects_build_up_direction() {
        // Equivalence: rotating the mesh -90° around +X (mesh +Z → world +Y)
        // and switching the config from default +Z up to +Y up must yield
        // the same support_volume and overhang_area at the optimum, since
        // the cost function depends only on the relative alignment between
        // each face normal and the build-up direction. The two searches
        // sample equivalent orientation sets through opposite rotations of
        // the mesh frame.
        let mesh_z = create_simple_mesh();
        let vertices_y: Vec<Point3<f64>> = mesh_z
            .vertices
            .iter()
            .map(|v| Point3::new(v.x, v.z, -v.y))
            .collect();
        let mesh_y = IndexedMesh::from_parts(vertices_y, mesh_z.faces.clone());

        let config_z = PrinterConfig::fdm_default();
        let config_y =
            PrinterConfig::fdm_default().with_build_up_direction(Vector3::new(0.0, 1.0, 0.0));

        let result_z = find_optimal_orientation(&mesh_z, &config_z, 12);
        let result_y = find_optimal_orientation(&mesh_y, &config_y, 12);

        approx::assert_relative_eq!(
            result_z.support_volume,
            result_y.support_volume,
            epsilon = 1e-6
        );
        approx::assert_relative_eq!(
            result_z.overhang_area,
            result_y.overhang_area,
            epsilon = 1e-6
        );
    }
}
