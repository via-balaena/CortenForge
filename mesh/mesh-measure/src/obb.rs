//! Oriented bounding box computation.
//!
//! Computes the oriented bounding box using PCA.

// Mesh processing uses u32 indices; truncation would only occur for meshes with >4B vertices
// which exceeds practical limits.
#![allow(clippy::cast_precision_loss)]

use mesh_types::{IndexedMesh, Point3, Vector3};
use nalgebra::{Matrix3, Rotation3};

/// Result of oriented bounding box computation.
///
/// The OBB is the bounding box aligned to the mesh's
/// principal axes (computed via PCA).
///
/// # Example
///
/// ```
/// use mesh_types::unit_cube;
/// use mesh_measure::oriented_bounding_box;
///
/// let cube = unit_cube();
/// let obb = oriented_bounding_box(&cube);
///
/// // Unit cube OBB has volume 1.0
/// assert!((obb.volume - 1.0).abs() < 0.01);
/// ```
#[derive(Debug, Clone)]
pub struct OrientedBoundingBox {
    /// Center of the OBB.
    pub center: Point3<f64>,
    /// Half-extents along each local axis.
    pub half_extents: Vector3<f64>,
    /// Rotation of the OBB (local axes).
    pub rotation: Rotation3<f64>,
    /// Volume of the OBB.
    pub volume: f64,
    /// Vertices of the OBB (8 corners).
    pub vertices: [Point3<f64>; 8],
}

impl Default for OrientedBoundingBox {
    fn default() -> Self {
        Self {
            center: Point3::origin(),
            half_extents: Vector3::zeros(),
            rotation: Rotation3::identity(),
            volume: 0.0,
            vertices: [Point3::origin(); 8],
        }
    }
}

impl OrientedBoundingBox {
    /// Get the full extents (2 * `half_extents`) along each axis.
    #[must_use]
    pub fn extents(&self) -> Vector3<f64> {
        self.half_extents * 2.0
    }

    /// Get the local X axis in world coordinates.
    #[must_use]
    pub fn axis_x(&self) -> Vector3<f64> {
        self.rotation * Vector3::x()
    }

    /// Get the local Y axis in world coordinates.
    #[must_use]
    pub fn axis_y(&self) -> Vector3<f64> {
        self.rotation * Vector3::y()
    }

    /// Get the local Z axis in world coordinates.
    #[must_use]
    pub fn axis_z(&self) -> Vector3<f64> {
        self.rotation * Vector3::z()
    }

    /// Check if a point is inside the OBB, within an absolute tolerance
    /// `eps` on each local half-extent.
    ///
    /// A vertex that *defines* the OBB (an extreme along a principal
    /// axis) projects back to the boundary of the local frame, where
    /// PCA's iterative eigen-decomposition leaves ~1e-15 of FP roundoff;
    /// the strict `<=` in [`Self::contains`] can then reject it by ~1
    /// ULP. Pass a small `eps` (e.g. `1e-9`) to admit such boundary
    /// points. `eps = 0.0` reproduces [`Self::contains`] exactly.
    #[must_use]
    pub fn contains_with_tol(&self, point: Point3<f64>, eps: f64) -> bool {
        let local = self.rotation.inverse() * (point - self.center);
        local.x.abs() <= self.half_extents.x + eps
            && local.y.abs() <= self.half_extents.y + eps
            && local.z.abs() <= self.half_extents.z + eps
    }

    /// Check if a point is inside the OBB (strict; no tolerance).
    ///
    /// Equivalent to [`Self::contains_with_tol`] with `eps = 0.0`. Note
    /// that a vertex on the OBB boundary can be rejected by ~1 ULP of
    /// PCA roundoff — use [`Self::contains_with_tol`] when that matters.
    #[must_use]
    pub fn contains(&self, point: Point3<f64>) -> bool {
        self.contains_with_tol(point, 0.0)
    }

    /// Get the surface area of the OBB.
    #[must_use]
    pub fn surface_area(&self) -> f64 {
        let e = self.extents();
        2.0 * e.z.mul_add(e.x, e.x.mul_add(e.y, e.y * e.z))
    }
}

/// Compute an oriented bounding box for a mesh.
///
/// Uses PCA to find the principal axes and then computes the
/// axis-aligned bounding box in that coordinate system.
///
/// # Arguments
///
/// * `mesh` - The mesh to compute the OBB for
///
/// # Returns
///
/// An [`OrientedBoundingBox`].
///
/// # Example
///
/// ```
/// use mesh_types::unit_cube;
/// use mesh_measure::oriented_bounding_box;
///
/// let cube = unit_cube();
/// let obb = oriented_bounding_box(&cube);
/// assert!((obb.volume - 1.0).abs() < 0.01);
/// ```
#[must_use]
pub fn oriented_bounding_box(mesh: &IndexedMesh) -> OrientedBoundingBox {
    if mesh.vertices.is_empty() {
        return OrientedBoundingBox::default();
    }

    // Compute covariance matrix for PCA
    let centroid = compute_centroid(mesh);
    let cov = compute_covariance_matrix(mesh, &centroid);

    // Eigen decomposition for principal axes
    let eigenvectors = symmetric_eigen_decomposition(&cov);

    // Create rotation from eigenvectors (principal axes)
    let rotation = Rotation3::from_matrix_unchecked(eigenvectors);

    // Transform points to local coordinates and find AABB
    let mut local_min = Vector3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut local_max = Vector3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);

    for v in &mesh.vertices {
        let local = rotation.inverse() * (*v - centroid);
        local_min.x = local_min.x.min(local.x);
        local_min.y = local_min.y.min(local.y);
        local_min.z = local_min.z.min(local.z);
        local_max.x = local_max.x.max(local.x);
        local_max.y = local_max.y.max(local.y);
        local_max.z = local_max.z.max(local.z);
    }

    let half_extents = (local_max - local_min) / 2.0;
    let local_center = (local_min + local_max) / 2.0;
    let center = Point3::from(centroid.coords + rotation * local_center);

    let volume = 8.0 * half_extents.x * half_extents.y * half_extents.z;

    // Compute 8 corners
    let corners = [
        Vector3::new(-half_extents.x, -half_extents.y, -half_extents.z),
        Vector3::new(half_extents.x, -half_extents.y, -half_extents.z),
        Vector3::new(half_extents.x, half_extents.y, -half_extents.z),
        Vector3::new(-half_extents.x, half_extents.y, -half_extents.z),
        Vector3::new(-half_extents.x, -half_extents.y, half_extents.z),
        Vector3::new(half_extents.x, -half_extents.y, half_extents.z),
        Vector3::new(half_extents.x, half_extents.y, half_extents.z),
        Vector3::new(-half_extents.x, half_extents.y, half_extents.z),
    ];

    let vertices = corners.map(|c| Point3::from(center.coords + rotation * c));

    OrientedBoundingBox {
        center,
        half_extents,
        rotation,
        volume,
        vertices,
    }
}

fn compute_centroid(mesh: &IndexedMesh) -> Point3<f64> {
    if mesh.vertices.is_empty() {
        return Point3::origin();
    }

    let sum: Vector3<f64> = mesh.vertices.iter().map(|v| v.coords).sum();
    Point3::from(sum / mesh.vertices.len() as f64)
}

fn compute_covariance_matrix(mesh: &IndexedMesh, centroid: &Point3<f64>) -> Matrix3<f64> {
    let mut cov = Matrix3::zeros();

    for v in &mesh.vertices {
        let d = *v - centroid;
        cov[(0, 0)] += d.x * d.x;
        cov[(0, 1)] += d.x * d.y;
        cov[(0, 2)] += d.x * d.z;
        cov[(1, 0)] += d.y * d.x;
        cov[(1, 1)] += d.y * d.y;
        cov[(1, 2)] += d.y * d.z;
        cov[(2, 0)] += d.z * d.x;
        cov[(2, 1)] += d.z * d.y;
        cov[(2, 2)] += d.z * d.z;
    }

    cov / mesh.vertices.len() as f64
}

fn symmetric_eigen_decomposition(m: &Matrix3<f64>) -> Matrix3<f64> {
    let eigen = m.symmetric_eigen();
    eigen.eigenvectors
}

#[cfg(test)]
mod tests {
    use super::*;
    use mesh_types::{Point3, unit_cube};

    fn create_test_cube(size: f64) -> IndexedMesh {
        let mut cube = unit_cube();
        cube.scale(size);
        cube
    }

    #[test]
    fn test_unit_cube_obb() {
        let cube = unit_cube();
        let obb = oriented_bounding_box(&cube);

        // Volume should be close to 1.0
        assert!((obb.volume - 1.0).abs() < 0.01);
    }

    #[test]
    fn test_scaled_cube_obb() {
        let cube = create_test_cube(10.0);
        let obb = oriented_bounding_box(&cube);

        // Volume should be close to 1000.0
        assert!((obb.volume - 1000.0).abs() < 10.0);
    }

    #[test]
    fn test_empty_mesh_obb() {
        let mesh = IndexedMesh::new();
        let obb = oriented_bounding_box(&mesh);

        assert!((obb.volume).abs() < f64::EPSILON);
    }

    #[test]
    fn test_obb_vertices_count() {
        let cube = unit_cube();
        let obb = oriented_bounding_box(&cube);

        assert_eq!(obb.vertices.len(), 8);
    }

    #[test]
    fn test_obb_contains_mesh_vertices() {
        let cube = unit_cube();
        let obb = oriented_bounding_box(&cube);

        for v in &cube.vertices {
            assert!(obb.contains(*v));
        }
    }

    #[test]
    fn test_obb_surface_area() {
        let cube = unit_cube();
        let obb = oriented_bounding_box(&cube);

        // Surface area of unit cube = 6.0
        assert!((obb.surface_area() - 6.0).abs() < 0.1);
    }

    #[test]
    fn test_obb_axes_orthogonal() {
        let cube = unit_cube();
        let obb = oriented_bounding_box(&cube);

        let x = obb.axis_x();
        let y = obb.axis_y();
        let z = obb.axis_z();

        // Axes should be orthogonal
        assert!(x.dot(&y).abs() < 1e-10);
        assert!(y.dot(&z).abs() < 1e-10);
        assert!(z.dot(&x).abs() < 1e-10);
    }

    #[test]
    fn test_obb_extents() {
        let mut mesh = IndexedMesh::new();
        mesh.vertices.push(Point3::new(0.0, 0.0, 0.0));
        mesh.vertices.push(Point3::new(4.0, 0.0, 0.0));
        mesh.vertices.push(Point3::new(4.0, 2.0, 0.0));
        mesh.vertices.push(Point3::new(0.0, 2.0, 0.0));
        mesh.faces.push([0, 1, 2]);
        mesh.faces.push([0, 2, 3]);

        let obb = oriented_bounding_box(&mesh);
        let extents = obb.extents();
        assert!(
            extents.iter().all(|e| e.is_finite()),
            "non-finite OBB extents: {extents:?}"
        );

        // Should have extents approximately 4x2x0
        let max_extent = extents.x.max(extents.y).max(extents.z);
        let mid_extent = extents
            .x
            .min(extents.y.max(extents.z))
            .max(extents.y.min(extents.z));
        assert!((max_extent - 4.0).abs() < 0.1);
        assert!((mid_extent - 2.0).abs() < 0.1);
    }

    /// A 20×12×8 box (all three dims distinct → no PCA eigenvalue
    /// degeneracy), rotated 45° about Z and centered at (25, 0, 5).
    /// Built from `unit_cube` so winding stays consistent under the
    /// orientation-preserving transform. Distinct dims make the
    /// principal axes unique, so the OBB recovers the box exactly — a
    /// square-cross-section brick would leave the two short axes'
    /// in-plane basis solver-dependent.
    fn rotated_brick_20x12x8() -> IndexedMesh {
        let mut mesh = unit_cube();
        let rot = Rotation3::from_axis_angle(&Vector3::z_axis(), std::f64::consts::FRAC_PI_4);
        let (sx, sy, sz) = (20.0, 12.0, 8.0);
        let center = Vector3::new(25.0, 0.0, 5.0);
        for v in &mut mesh.vertices {
            let centered = Vector3::new((v.x - 0.5) * sx, (v.y - 0.5) * sy, (v.z - 0.5) * sz);
            *v = Point3::from(center + rot * centered);
        }
        mesh
    }

    #[test]
    fn test_obb_recovers_rotated_brick_extents() {
        // The defining OBB behavior: on a rotated non-axis-aligned box,
        // recover the TRUE extents, not the inflated axis-aligned shadow
        // an AABB would report. (The lib's other OBB tests only use
        // axis-aligned cubes = identity rotation.)
        let obb = oriented_bounding_box(&rotated_brick_20x12x8());
        let e = obb.extents();
        let mut sorted = [e.x, e.y, e.z];
        sorted.sort_by(|a, b| b.total_cmp(a));
        assert!(
            (sorted[0] - 20.0).abs() < 1e-9,
            "long extent: {}",
            sorted[0]
        );
        assert!((sorted[1] - 12.0).abs() < 1e-9, "mid extent: {}", sorted[1]);
        assert!(
            (sorted[2] - 8.0).abs() < 1e-9,
            "short extent: {}",
            sorted[2]
        );
        assert!(
            (obb.volume - 1920.0).abs() < 1e-6,
            "volume 20·12·8: {}",
            obb.volume
        );
        assert!((obb.center.x - 25.0).abs() < 1e-9);
        assert!((obb.center.y - 0.0).abs() < 1e-9);
        assert!((obb.center.z - 5.0).abs() < 1e-9);
    }

    #[test]
    fn test_obb_contains_with_tol_admits_boundary_within_eps() {
        let obb = oriented_bounding_box(&rotated_brick_20x12x8());
        // A point just past the +x local face by 5e-10, along the actual
        // (rotated) principal axis.
        let just_past = obb.center + obb.axis_x() * (obb.half_extents.x + 5e-10);
        assert!(
            obb.contains_with_tol(just_past, 1e-9),
            "1e-9 tol admits a 5e-10 overshoot"
        );
        assert!(
            !obb.contains_with_tol(just_past, 0.0),
            "zero tol rejects any overshoot"
        );
        assert!(
            !obb.contains(just_past),
            "strict contains == contains_with_tol(_, 0.0)"
        );
        // Well outside → rejected even with tolerance.
        let far = obb.center + obb.axis_x() * (obb.half_extents.x + 1.0);
        assert!(
            !obb.contains_with_tol(far, 1e-9),
            "1e-9 tol rejects a 1.0 overshoot"
        );
        assert!(obb.contains(obb.center), "center is strictly inside");
        // Every defining vertex is contained within a 1e-9 tolerance —
        // the boundary-ULP case strict `contains` cannot promise.
        for v in &rotated_brick_20x12x8().vertices {
            assert!(
                obb.contains_with_tol(*v, 1e-9),
                "boundary vertex {v:?} within tol"
            );
        }
    }
}
