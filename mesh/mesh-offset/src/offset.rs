//! Mesh offset operations using signed distance fields.
//!
//! This module provides functionality to offset (expand or contract) a mesh
//! by a given distance using SDF-based techniques.

use mesh_sdf::{
    PseudoNormalSign, Sign, Signed, TriMeshDistance, UnsignedDistance,
    WALL_THRESHOLD_FACTOR_DEFAULT, flood_filled_sdf,
};
use mesh_types::{Aabb, IndexedMesh};
use nalgebra::Point3;

use crate::error::{OffsetError, OffsetResult};
use crate::grid::ScalarGrid;
use crate::marching_cubes::{MarchingCubesConfig, marching_cubes};

/// Which sign oracle to use when building the SDF inside [`offset_mesh`].
///
/// The default is [`SignOracle::FloodFill`] — safe for any input,
/// including non-watertight or auto-capped scans where parry's
/// pseudo-normal sign returns wrong signs at far-field probes (see
/// `docs/MESH_SDF_ORACLE_DECOMPOSITION_SPEC.md` for the discovery and
/// the fix). [`SignOracle::PseudoNormal`] is an opt-in fast path for
/// callers with a known-watertight, well-conditioned mesh that want
/// to skip the flood-fill grid build cost.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SignOracle {
    /// Robust flood-fill from the grid corners (default). Allocates a
    /// secondary grid sized by `OffsetConfig::resolution` over the
    /// padded mesh bounds and runs one BFS. Safe on cleaned scans,
    /// auto-capped meshes, and any input where the pseudo-normal sign
    /// can flip far from the surface.
    #[default]
    FloodFill,
    /// parry pseudo-normal inside-test. One BVH query per sampled
    /// cell, no extra grid. Fast and correct on well-formed CCW
    /// watertight meshes; unreliable on cleaned scans, auto-capped
    /// boundaries, and high-valence apex vertices.
    PseudoNormal,
}

/// Configuration for mesh offset operations.
#[derive(Debug, Clone)]
pub struct OffsetConfig {
    /// Resolution of the SDF grid (cell size).
    /// Smaller values give more accurate results but take longer.
    pub resolution: f64,
    /// Number of padding cells around the mesh bounds.
    pub padding: usize,
    /// Marching cubes configuration.
    pub marching_cubes: MarchingCubesConfig,
    /// Sign oracle used to build the SDF. Defaults to
    /// [`SignOracle::FloodFill`] — robust on any input. Opt in to
    /// [`SignOracle::PseudoNormal`] only when the mesh is known to be
    /// watertight and well-conditioned for the parry pseudo-normal
    /// inside-test.
    pub sign_oracle: SignOracle,
}

impl Default for OffsetConfig {
    fn default() -> Self {
        Self {
            resolution: 0.1,
            padding: 5,
            marching_cubes: MarchingCubesConfig::default(),
            sign_oracle: SignOracle::default(),
        }
    }
}

impl OffsetConfig {
    /// Create a new configuration with the given resolution.
    #[must_use]
    pub const fn with_resolution(mut self, resolution: f64) -> Self {
        self.resolution = resolution;
        self
    }

    /// Select the sign oracle. See [`SignOracle`] for tradeoffs.
    #[must_use]
    pub const fn with_sign_oracle(mut self, sign_oracle: SignOracle) -> Self {
        self.sign_oracle = sign_oracle;
        self
    }

    /// Create a configuration optimized for high quality output.
    ///
    /// Uses finer resolution for smoother surfaces.
    #[must_use]
    pub fn high_quality() -> Self {
        Self {
            resolution: 0.05,
            padding: 8,
            ..Self::default()
        }
    }

    /// Create a configuration optimized for fast preview.
    ///
    /// Uses coarser resolution for speed.
    #[must_use]
    pub fn preview() -> Self {
        Self {
            resolution: 0.5,
            padding: 3,
            ..Self::default()
        }
    }
}

/// Offset a mesh by a given distance.
///
/// Positive distance expands the mesh outward (dilation).
/// Negative distance shrinks the mesh inward (erosion).
///
/// # Arguments
///
/// * `mesh` - The input mesh to offset
/// * `distance` - The offset distance (positive = expand, negative = shrink)
/// * `config` - Configuration for the offset operation
///
/// # Returns
///
/// A new mesh representing the offset surface.
///
/// # Errors
///
/// Returns an error if:
/// - The mesh is empty
/// - The distance is not finite
/// - The resolution is too low
/// - SDF computation fails
///
/// # Example
///
/// ```
/// use mesh_types::{IndexedMesh, Point3};
/// use mesh_offset::{offset_mesh, OffsetConfig};
///
/// // Create a simple tetrahedron
/// let mut mesh = IndexedMesh::new();
/// mesh.vertices.push(Point3::new(0.0, 0.0, 0.0));
/// mesh.vertices.push(Point3::new(1.0, 0.0, 0.0));
/// mesh.vertices.push(Point3::new(0.5, 0.866, 0.0));
/// mesh.vertices.push(Point3::new(0.5, 0.289, 0.816));
/// mesh.faces.push([0, 2, 1]);
/// mesh.faces.push([0, 1, 3]);
/// mesh.faces.push([1, 2, 3]);
/// mesh.faces.push([2, 0, 3]);
///
/// let config = OffsetConfig::preview();
/// let result = offset_mesh(&mesh, 0.1, &config);
/// // Note: May fail on very simple meshes due to SDF computation
/// ```
pub fn offset_mesh(
    mesh: &IndexedMesh,
    distance: f64,
    config: &OffsetConfig,
) -> OffsetResult<IndexedMesh> {
    // Validate inputs
    if mesh.faces.is_empty() {
        return Err(OffsetError::EmptyMesh);
    }

    if !distance.is_finite() {
        return Err(OffsetError::InvalidDistance(format!("{distance}")));
    }

    if config.resolution <= 0.0 || !config.resolution.is_finite() {
        return Err(OffsetError::ResolutionTooLow {
            minimum: 1,
            actual: 0,
        });
    }

    // Compute mesh bounds
    let (min, max) = compute_bounds(mesh);

    // Extend bounds by the offset distance plus padding
    #[allow(clippy::cast_precision_loss)]
    let extension = distance.abs() + config.padding as f64 * config.resolution;
    let extended_min = Point3::new(min.x - extension, min.y - extension, min.z - extension);
    let extended_max = Point3::new(max.x + extension, max.y + extension, max.z + extension);

    // Create grid and sample SDF values
    let mut grid = ScalarGrid::from_bounds(
        extended_min,
        extended_max,
        config.resolution,
        0, // No additional padding, we already extended bounds
    );

    // Build the SDF with the caller-selected sign oracle and fill the
    // grid. The branch is at construction time only; both paths run
    // through the same generic `sample_sdf_to_grid` helper afterward.
    match config.sign_oracle {
        SignOracle::FloodFill => {
            let bounds = Aabb::new(extended_min, extended_max);
            let (sdf, _report) = flood_filled_sdf(
                mesh.clone(),
                bounds,
                config.resolution,
                WALL_THRESHOLD_FACTOR_DEFAULT,
            )?;
            sample_sdf_to_grid(&sdf, &mut grid, distance);
        }
        SignOracle::PseudoNormal => {
            let distance_oracle = TriMeshDistance::new(mesh.clone())?;
            let sign = PseudoNormalSign::from_distance(&distance_oracle);
            let sdf = Signed {
                distance: distance_oracle,
                sign,
            };
            sample_sdf_to_grid(&sdf, &mut grid, distance);
        }
    }

    // Extract isosurface at 0 level
    let result = marching_cubes(&grid, &config.marching_cubes);

    if result.faces.is_empty() {
        return Err(OffsetError::MarchingCubesFailed {
            reason: "no triangles generated".to_string(),
        });
    }

    Ok(result)
}

/// Offset a mesh with default configuration.
///
/// Convenience function that uses `OffsetConfig::default()`.
///
/// # Arguments
///
/// * `mesh` - The input mesh to offset
/// * `distance` - The offset distance (positive = expand, negative = shrink)
///
/// # Errors
///
/// Same as `offset_mesh`.
pub fn offset_mesh_default(mesh: &IndexedMesh, distance: f64) -> OffsetResult<IndexedMesh> {
    offset_mesh(mesh, distance, &OffsetConfig::default())
}

/// Compute the axis-aligned bounding box of a mesh.
fn compute_bounds(mesh: &IndexedMesh) -> (Point3<f64>, Point3<f64>) {
    let mut min = Point3::new(f64::MAX, f64::MAX, f64::MAX);
    let mut max = Point3::new(f64::MIN, f64::MIN, f64::MIN);

    for v in &mesh.vertices {
        min.x = min.x.min(v.x);
        min.y = min.y.min(v.y);
        min.z = min.z.min(v.z);
        max.x = max.x.max(v.x);
        max.y = max.y.max(v.y);
        max.z = max.z.max(v.z);
    }

    (min, max)
}

/// Sample SDF values into a grid, adjusted by offset distance.
///
/// For a positive offset (dilation), we want points that were at distance `d`
/// from the surface to now be at distance `d - offset`. So we subtract the
/// offset from each SDF value. Generic over `Signed<D, S>` so both
/// [`SignOracle`] paths route through the same loop.
fn sample_sdf_to_grid<D: UnsignedDistance, S: Sign>(
    sdf: &Signed<D, S>,
    grid: &mut ScalarGrid,
    offset: f64,
) {
    let (nx, ny, nz) = grid.dimensions();

    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let position = grid.position(ix, iy, iz);
                let distance = sdf.distance(position);
                // Subtract offset: positive offset shrinks the SDF
                // (moves the zero-crossing outward)
                grid.set(ix, iy, iz, distance - offset);
            }
        }
    }
}

#[cfg(test)]
#[allow(clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use mesh_types::Point3;

    fn unit_cube() -> IndexedMesh {
        let mut mesh = IndexedMesh::new();

        // 8 vertices of a unit cube centered at origin
        mesh.vertices.push(Point3::new(-0.5, -0.5, -0.5));
        mesh.vertices.push(Point3::new(0.5, -0.5, -0.5));
        mesh.vertices.push(Point3::new(0.5, 0.5, -0.5));
        mesh.vertices.push(Point3::new(-0.5, 0.5, -0.5));
        mesh.vertices.push(Point3::new(-0.5, -0.5, 0.5));
        mesh.vertices.push(Point3::new(0.5, -0.5, 0.5));
        mesh.vertices.push(Point3::new(0.5, 0.5, 0.5));
        mesh.vertices.push(Point3::new(-0.5, 0.5, 0.5));

        // 12 triangles (2 per face, CCW winding from outside)
        // Bottom face (z = -0.5)
        mesh.faces.push([0, 1, 2]);
        mesh.faces.push([0, 2, 3]);
        // Top face (z = 0.5)
        mesh.faces.push([4, 6, 5]);
        mesh.faces.push([4, 7, 6]);
        // Front face (y = -0.5)
        mesh.faces.push([0, 5, 1]);
        mesh.faces.push([0, 4, 5]);
        // Back face (y = 0.5)
        mesh.faces.push([2, 7, 3]);
        mesh.faces.push([2, 6, 7]);
        // Left face (x = -0.5)
        mesh.faces.push([0, 3, 7]);
        mesh.faces.push([0, 7, 4]);
        // Right face (x = 0.5)
        mesh.faces.push([1, 5, 6]);
        mesh.faces.push([1, 6, 2]);

        mesh
    }

    fn simple_tetrahedron() -> IndexedMesh {
        let mut mesh = IndexedMesh::new();
        mesh.vertices.push(Point3::new(0.0, 0.0, 0.0));
        mesh.vertices.push(Point3::new(1.0, 0.0, 0.0));
        mesh.vertices.push(Point3::new(0.5, 0.866, 0.0));
        mesh.vertices.push(Point3::new(0.5, 0.289, 0.816));

        mesh.faces.push([0, 2, 1]);
        mesh.faces.push([0, 1, 3]);
        mesh.faces.push([1, 2, 3]);
        mesh.faces.push([2, 0, 3]);
        mesh
    }

    #[test]
    fn offset_config_default() {
        let config = OffsetConfig::default();
        assert!(config.resolution > 0.0);
        assert!(config.padding > 0);
    }

    #[test]
    fn offset_config_high_quality() {
        let config = OffsetConfig::high_quality();
        let default = OffsetConfig::default();
        assert!(config.resolution < default.resolution);
    }

    #[test]
    fn offset_config_preview() {
        let config = OffsetConfig::preview();
        let default = OffsetConfig::default();
        assert!(config.resolution > default.resolution);
    }

    #[test]
    fn offset_config_with_resolution() {
        let config = OffsetConfig::default().with_resolution(0.25);
        assert!((config.resolution - 0.25).abs() < f64::EPSILON);
    }

    #[test]
    fn offset_empty_mesh_fails() {
        let mesh = IndexedMesh::new();
        let config = OffsetConfig::preview();
        let result = offset_mesh(&mesh, 0.1, &config);
        assert!(result.is_err());
    }

    #[test]
    fn offset_invalid_distance_nan() {
        let mesh = simple_tetrahedron();
        let config = OffsetConfig::preview();
        let result = offset_mesh(&mesh, f64::NAN, &config);
        assert!(result.is_err());
    }

    #[test]
    fn offset_invalid_distance_inf() {
        let mesh = simple_tetrahedron();
        let config = OffsetConfig::preview();
        let result = offset_mesh(&mesh, f64::INFINITY, &config);
        assert!(result.is_err());
    }

    #[test]
    fn offset_invalid_resolution() {
        let mesh = simple_tetrahedron();
        let mut config = OffsetConfig::preview();
        config.resolution = 0.0;
        let result = offset_mesh(&mesh, 0.1, &config);
        assert!(result.is_err());
    }

    #[test]
    fn offset_negative_resolution() {
        let mesh = simple_tetrahedron();
        let mut config = OffsetConfig::preview();
        config.resolution = -1.0;
        let result = offset_mesh(&mesh, 0.1, &config);
        assert!(result.is_err());
    }

    #[test]
    fn offset_cube_positive() {
        let mesh = unit_cube();
        let config = OffsetConfig::preview();
        let result = offset_mesh(&mesh, 0.1, &config);
        assert!(result.is_ok());

        let offset_mesh = result.expect("should succeed");
        // Offset mesh should have faces
        assert!(!offset_mesh.faces.is_empty());
    }

    #[test]
    fn offset_cube_negative() {
        let mesh = unit_cube();
        let config = OffsetConfig::preview();
        let result = offset_mesh(&mesh, -0.1, &config);
        assert!(result.is_ok());

        let offset_mesh = result.expect("should succeed");
        // Offset mesh should have faces (unless shrunk too much)
        // With small negative offset, should still have geometry
        assert!(!offset_mesh.faces.is_empty());
    }

    #[test]
    fn offset_mesh_default_fn() {
        let mesh = unit_cube();
        // Use a very coarse resolution config since default might be too fine
        let result = offset_mesh(&mesh, 0.1, &OffsetConfig::preview());
        assert!(result.is_ok());
    }

    #[test]
    fn compute_bounds_cube() {
        let mesh = unit_cube();
        let (min, max) = compute_bounds(&mesh);

        assert!((min.x - (-0.5)).abs() < f64::EPSILON);
        assert!((min.y - (-0.5)).abs() < f64::EPSILON);
        assert!((min.z - (-0.5)).abs() < f64::EPSILON);
        assert!((max.x - 0.5).abs() < f64::EPSILON);
        assert!((max.y - 0.5).abs() < f64::EPSILON);
        assert!((max.z - 0.5).abs() < f64::EPSILON);
    }

    #[test]
    fn offset_zero_distance() {
        let mesh = unit_cube();
        let config = OffsetConfig::preview();
        let result = offset_mesh(&mesh, 0.0, &config);
        assert!(result.is_ok());
    }

    #[test]
    fn sample_sdf_to_grid_runs() {
        let mesh = unit_cube();
        let distance = TriMeshDistance::new(mesh).expect("should create distance oracle");
        let sign = PseudoNormalSign::from_distance(&distance);
        let sdf = Signed { distance, sign };

        let mut grid = ScalarGrid::new((5, 5, 5), Point3::new(-1.0, -1.0, -1.0), 0.5);

        sample_sdf_to_grid(&sdf, &mut grid, 0.1);

        // Grid should have been filled with values
        // Center point should have negative value (inside) minus offset
        let center_val = grid.get(2, 2, 2);
        // Just verify it was set to something other than the initial 0.0
        // The actual value depends on the SDF computation
        assert!(center_val.is_finite());
    }

    #[test]
    fn offset_cube_pseudo_normal_opt_in() {
        // The opt-in fast path should produce a comparable result on a
        // well-formed CCW cube (where both sign oracles agree).
        let mesh = unit_cube();
        let config = OffsetConfig::preview().with_sign_oracle(SignOracle::PseudoNormal);
        let result = offset_mesh(&mesh, 0.1, &config).expect("should succeed");
        assert!(!result.faces.is_empty());
    }

    #[test]
    fn offset_config_default_sign_oracle_is_flood_fill() {
        // Pin the safe default. Callers who opt into PseudoNormal do so
        // explicitly; everyone else gets the robust path.
        let config = OffsetConfig::default();
        assert_eq!(config.sign_oracle, SignOracle::FloodFill);
        assert_eq!(OffsetConfig::preview().sign_oracle, SignOracle::FloodFill);
        assert_eq!(
            OffsetConfig::high_quality().sign_oracle,
            SignOracle::FloodFill
        );
    }

    #[test]
    fn offset_preserves_topology() {
        let mesh = unit_cube();
        let config = OffsetConfig::preview();

        let result = offset_mesh(&mesh, 0.05, &config);
        assert!(result.is_ok());

        let offset = result.expect("should succeed");
        // Should still be a closed mesh (even number of edges per vertex)
        // At minimum, should have some geometry
        assert!(!offset.vertices.is_empty());
        assert!(!offset.faces.is_empty());
    }

    /// Count `(boundary_edges, non_manifold_edges, unique_edges,
    /// inconsistent_edges)` for a triangle mesh from its face connectivity
    /// alone: a boundary edge is incident to one face, a non-manifold edge to
    /// three or more, and an **inconsistent** edge is one whose two faces
    /// traverse it in the *same* direction (a local winding flip). The caller
    /// checks the genus-0 Euler identity `V + F == E + 2` (`χ = 2`) in
    /// `usize`, which stays cast-free and never underflows for a closed mesh
    /// (`E ≥ V` and `E ≥ F`).
    ///
    /// This is a small hand-rolled scan rather than a call to
    /// `mesh_repair::validate_mesh` / `winding_census` (which compute the same
    /// counts) on purpose: keeping this L0 crate's own topology oracle
    /// independent of a sibling L0 crate means a bug in `mesh-repair`'s edge
    /// logic can't mask a real `mesh-offset` regression here, and it avoids a
    /// dev-dependency on `mesh-repair`. The example layer
    /// (`examples/mesh/offset/stress-test`), which already depends on
    /// `mesh-repair` for its diagnostics, uses `validate_mesh` directly.
    ///
    /// ⚠ That independence is why the winding count is added **here** rather
    /// than by importing the census: an oracle that shares an implementation
    /// with the thing it corroborates is not an independent check.
    fn edge_topology(mesh: &IndexedMesh) -> (usize, usize, usize, usize) {
        use std::collections::HashMap;
        let mut edges: HashMap<(u32, u32), u32> = HashMap::new();
        let mut directed: HashMap<(u32, u32), u32> = HashMap::new();
        for tri in &mesh.faces {
            for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let key = if a < b { (a, b) } else { (b, a) };
                *edges.entry(key).or_insert(0) += 1;
                *directed.entry((a, b)).or_insert(0) += 1;
            }
        }
        let boundary = edges.values().filter(|&&c| c == 1).count();
        let non_manifold = edges.values().filter(|&&c| c > 2).count();
        // An interior edge whose two faces both walk it the same way: on a
        // consistently oriented surface every directed half-edge occurs exactly
        // once. Iterate `edges`, whose keys are already normalised, so each
        // undirected edge is judged once — scanning `directed` and filtering on
        // `a < b` would silently skip any pair stored only as `(b, a)`.
        let mut inconsistent = 0_usize;
        for (&(a, b), &count) in &edges {
            if count == 2
                && (directed.get(&(a, b)) == Some(&2) || directed.get(&(b, a)) == Some(&2))
            {
                inconsistent += 1;
            }
        }
        (boundary, non_manifold, edges.len(), inconsistent)
    }

    /// ★ Negative control for [`edge_topology`]'s winding count: a counter that
    /// silently returned 0 would make the assert above decorative, and the three
    /// topology counts beside it would not notice.
    ///
    /// It also demonstrates why that assert is not redundant: reversing two
    /// adjacent faces of a closed cube leaves `boundary`, `non_manifold` and the
    /// Euler characteristic **all unchanged**, so every other check in the test
    /// still passes on a mesh whose winding is locally broken.
    #[test]
    fn edge_topology_sees_a_local_flip_that_leaves_boundary_manifold_and_euler_intact() {
        let clean = unit_cube();
        let (b0, n0, e0, i0) = edge_topology(&clean);
        assert_eq!((b0, n0, i0), (0, 0, 0), "the cube fixture is not clean");

        let mut flipped = clean.clone();
        flipped.faces[0].swap(1, 2);
        flipped.faces[1].swap(1, 2);
        let (b1, n1, e1, i1) = edge_topology(&flipped);

        assert!(i1 > 0, "a reversed face pair must register as inconsistent");
        assert_eq!(
            (b1, n1, e1),
            (b0, n0, e0),
            "boundary / non-manifold / edge count must be blind to a pure winding \
             flip — that blindness is the reason the winding count exists",
        );
        assert_eq!(
            clean.vertices.len() + clean.faces.len(),
            e0 + 2,
            "the clean fixture must satisfy the genus-0 identity the test relies on",
        );
    }

    /// The topological contract behind the `offset` example's re-narration
    /// (see `examples/mesh/offset/stress-test`): at an off-grid resolution
    /// `offset_mesh` returns a clean, watertight, outward-wound, genus-0
    /// 2-manifold in BOTH directions — no vertex-soup, no inside-out
    /// winding (cf. `marching_cubes_produces_outward_winding_on_cube_sdf`
    /// for the winding half). `0.03` does not divide the offset magnitude
    /// `0.1`, so the eroded/dilated faces fall between sample planes and
    /// marching cubes avoids the on-plane degeneracy that otherwise
    /// stitches spurious handles (that grid-alignment pitfall is
    /// demonstrated, un-gated, in the example itself).
    #[test]
    fn offset_mesh_is_watertight_outward_wound_genus0_off_grid() {
        let mesh = unit_cube();
        let config = OffsetConfig::default().with_resolution(0.03);
        for distance in [0.1_f64, -0.1] {
            let offset = offset_mesh(&mesh, distance, &config)
                .unwrap_or_else(|e| panic!("offset by {distance} should succeed: {e:?}"));
            let (boundary, non_manifold, edges, inconsistent) = edge_topology(&offset);
            let (v, f) = (offset.vertices.len(), offset.faces.len());
            assert_eq!(
                boundary, 0,
                "offset by {distance} must be watertight (0 boundary edges); got {boundary}",
            );
            assert_eq!(
                non_manifold, 0,
                "offset by {distance} must be manifold (0 edges with 3+ faces); got {non_manifold}",
            );
            assert_eq!(
                v + f,
                edges + 2,
                "offset by {distance} must be a genus-0 manifold (V + F = E + 2, i.e. χ = 2); \
                 got V={v}, E={edges}, F={f}",
            );
            // ★ This must precede the signed-volume assert, and none of the
            // three above imply it. A closed, 2-manifold, genus-0 surface can
            // still be locally flipped — reverse two adjacent faces of a cube
            // and boundary, non-manifold and χ are all unchanged. `signed_volume`
            // only means "outward" once the winding is locally consistent: its
            // origin-apex sum is translation-invariant only while every face
            // agrees with its neighbours, so on a flipped surface the sign
            // reports where the world origin sits, not how the mesh is wound.
            assert_eq!(
                inconsistent, 0,
                "offset by {distance} must be consistently wound ({inconsistent} interior \
                 edges are traversed the same way by both their faces); until this holds, \
                 the signed-volume check below is not a winding test",
            );
            assert!(
                offset.signed_volume() > 0.0,
                "offset by {distance} must be outward-wound (signed_volume > 0); got {}",
                offset.signed_volume(),
            );
        }
    }
}
