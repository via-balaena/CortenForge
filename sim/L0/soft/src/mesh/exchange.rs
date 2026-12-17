//! Bidirectional exchange between neutral [`mesh_types::TetMesh`] and
//! `sim-soft`'s [`Mesh`] trait.
//!
//! External volumetric meshers (Gmsh, `TetGen`, Netgen, or other CAE meshers) produce
//! a solver-agnostic [`mesh_types::TetMesh`]. [`ImportedTetMesh`] validates
//! topology and right-handed positive volume, attaches per-tet constitutive
//! materials (either sampled from a [`MaterialField`] or supplied directly from
//! `cell_groups`), and implements [`Mesh<M>`] so any `sim-soft` solver can run
//! on the imported mesh without custom glue.
//!
//! [`export_tet_mesh`] runs in the reverse direction, converting any
//! [`Mesh<M>`] (including [`Tet10Mesh`](super::Tet10Mesh) with quadratic
//! midside nodes) into a neutral [`mesh_types::TetMesh`] for archival or
//! downstream CAE exchange.

use std::collections::BTreeMap;

use mesh_types::{Point3, TetMesh, TetMeshError};

use super::{
    Mesh, MeshAdjacency, QualityMetrics, TetId, VertexId, boundary_faces_from_topology,
    interface_flags_from_field, materials_from_field, quality,
};
use crate::Vec3;
use crate::material::{
    BuildableFromField, Material, MaterialField, MaterialFieldKind, NeoHookean, Yeoh,
};

/// Error returned when importing a neutral [`TetMesh`] into [`ImportedTetMesh`].
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum TetMeshImportError {
    /// Underlying [`TetMesh`] structural validation failed (non-finite coords,
    /// out-of-bounds indices, duplicate vertices, or invalid groups).
    InvalidMesh(TetMeshError),
    /// The input mesh contains zero tetrahedra.
    EmptyMesh,
    /// A tetrahedron has non-positive signed volume (inverted or degenerate).
    NonPositiveVolume {
        /// Zero-based tetrahedron index.
        tet: usize,
        /// Measured right-handed signed volume.
        volume: f64,
    },
    /// Supplied per-tet material slice length does not match `tet_mesh.tet_count()`.
    MaterialCountMismatch {
        /// Expected material count (`tet_mesh.tet_count()`).
        expected: usize,
        /// Actual material count supplied.
        actual: usize,
    },
    /// Supplied [`MaterialField`] variant does not match the mesh's material type `M`.
    MaterialFieldKindMismatch {
        /// Expected material kind (`"NeoHookean"` or `"Yeoh"`).
        expected: &'static str,
    },
    /// The input [`TetMesh`] carries quadratic (`Tet10`) midside nodes, which
    /// [`ImportedTetMesh`] (a linear `Tet4` mesh) cannot represent.
    ///
    /// To solve with quadratic elements, import a linear [`TetMesh`] into
    /// [`ImportedTetMesh`] and enrich it via [`super::Tet10Mesh::from_tet4`].
    QuadraticNotSupported,
    /// Vertex or tetrahedron count exceeds `u32::MAX` (`sim-soft`'s `VertexId`/`TetId` width).
    IndexOverflow {
        /// Entity kind (`"vertices"` or `"tets"`).
        kind: &'static str,
        /// Observed entity count.
        count: usize,
    },
}

impl From<TetMeshError> for TetMeshImportError {
    fn from(err: TetMeshError) -> Self {
        Self::InvalidMesh(err)
    }
}

impl core::fmt::Display for TetMeshImportError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidMesh(e) => write!(f, "invalid TetMesh: {e}"),
            Self::EmptyMesh => f.write_str("cannot import an empty TetMesh (zero tetrahedra)"),
            Self::NonPositiveVolume { tet, volume } => write!(
                f,
                "tetrahedron {tet} has non-positive signed volume ({volume:e}); \
                 sim-soft requires right-handed orientation (signed_volume > 0)"
            ),
            Self::MaterialCountMismatch { expected, actual } => write!(
                f,
                "supplied {actual} per-tet materials, expected {expected} (= tet_count)"
            ),
            Self::MaterialFieldKindMismatch { expected } => write!(
                f,
                "MaterialField variant does not match expected material type `{expected}`"
            ),
            Self::QuadraticNotSupported => f.write_str(
                "quadratic (Tet10) TetMesh import is not supported by ImportedTetMesh; \
                 import a linear TetMesh and enrich via Tet10Mesh::from_tet4",
            ),
            Self::IndexOverflow { kind, count } => write!(
                f,
                "TetMesh {kind} count ({count}) exceeds u32::MAX (sim-soft index width)"
            ),
        }
    }
}

impl std::error::Error for TetMeshImportError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidMesh(e) => Some(e),
            _ => None,
        }
    }
}

/// A [`Mesh`] backed by an imported [`mesh_types::TetMesh`].
///
/// Preserves the source mesh's named `cell_groups` and `boundary_groups` so
/// callers can map CAD/mesher patches directly onto solver boundary conditions
/// (e.g. via [`Self::boundary_group_vertices`]).
#[derive(Clone, Debug)]
pub struct ImportedTetMesh<M: Material = NeoHookean> {
    vertices: Vec<Vec3>,
    tets: Vec<[VertexId; 4]>,
    adj: MeshAdjacency,
    q: QualityMetrics,
    material_cache: Vec<M>,
    interface_flags: Vec<bool>,
    boundary_faces: Vec<[VertexId; 3]>,
    cell_groups: BTreeMap<String, Vec<u32>>,
    boundary_groups: BTreeMap<String, Vec<[u32; 3]>>,
}

/// Validate a [`TetMesh`] and convert its geometry + quality metrics for solver import.
fn validate_and_prepare(
    tet_mesh: &TetMesh,
) -> Result<(Vec<Vec3>, Vec<[VertexId; 4]>, QualityMetrics), TetMeshImportError> {
    tet_mesh.validate()?;
    if tet_mesh.is_quadratic() {
        return Err(TetMeshImportError::QuadraticNotSupported);
    }
    if tet_mesh.tet_count() == 0 {
        return Err(TetMeshImportError::EmptyMesh);
    }
    if u32::try_from(tet_mesh.vertex_count()).is_err() {
        return Err(TetMeshImportError::IndexOverflow {
            kind: "vertices",
            count: tet_mesh.vertex_count(),
        });
    }
    if u32::try_from(tet_mesh.tet_count()).is_err() {
        return Err(TetMeshImportError::IndexOverflow {
            kind: "tets",
            count: tet_mesh.tet_count(),
        });
    }
    let vertices: Vec<Vec3> = tet_mesh
        .vertices
        .iter()
        .map(|p| Vec3::new(p.x, p.y, p.z))
        .collect();
    let tets = tet_mesh.tets.clone();
    let q = quality::compute_metrics(&vertices, &tets);
    for (tet, &volume) in q.signed_volume.iter().enumerate() {
        if !volume.is_finite() || volume <= 0.0 {
            return Err(TetMeshImportError::NonPositiveVolume { tet, volume });
        }
    }
    Ok((vertices, tets, q))
}

fn build_from_field<M: BuildableFromField>(
    tet_mesh: &TetMesh,
    field: &MaterialField,
    expected_kind: MaterialFieldKind,
    expected_name: &'static str,
) -> Result<ImportedTetMesh<M>, TetMeshImportError> {
    if field.kind() != expected_kind {
        return Err(TetMeshImportError::MaterialFieldKindMismatch {
            expected: expected_name,
        });
    }
    let (vertices, tets, q) = validate_and_prepare(tet_mesh)?;
    let material_cache = materials_from_field(&vertices, &tets, field);
    let interface_flags = interface_flags_from_field(&vertices, &tets, field);
    let boundary_faces = boundary_faces_from_topology(&tets);
    Ok(ImportedTetMesh {
        vertices,
        tets,
        adj: MeshAdjacency,
        q,
        material_cache,
        interface_flags,
        boundary_faces,
        cell_groups: tet_mesh.cell_groups.clone(),
        boundary_groups: tet_mesh.boundary_groups.clone(),
    })
}

impl ImportedTetMesh<NeoHookean> {
    /// Import a [`TetMesh`] with per-tet [`NeoHookean`] materials sampled from `field`.
    ///
    /// # Errors
    ///
    /// Returns [`TetMeshImportError`] if `field` is not a Neo-Hookean field,
    /// `tet_mesh` fails validation, carries quadratic midside nodes, is empty,
    /// exceeds `u32::MAX` entities, or has any tet with non-positive signed
    /// volume.
    pub fn from_tet_mesh(
        tet_mesh: &TetMesh,
        field: &MaterialField,
    ) -> Result<Self, TetMeshImportError> {
        build_from_field(tet_mesh, field, MaterialFieldKind::NeoHookean, "NeoHookean")
    }
}

impl ImportedTetMesh<Yeoh> {
    /// Import a [`TetMesh`] with per-tet [`Yeoh`] materials sampled from `field`.
    ///
    /// # Errors
    ///
    /// Returns [`TetMeshImportError`] if `field` is not a Yeoh field,
    /// `tet_mesh` fails validation, carries quadratic midside nodes, is empty,
    /// exceeds `u32::MAX` entities, or has any tet with non-positive signed
    /// volume.
    pub fn from_tet_mesh_yeoh(
        tet_mesh: &TetMesh,
        field: &MaterialField,
    ) -> Result<Self, TetMeshImportError> {
        build_from_field(tet_mesh, field, MaterialFieldKind::Yeoh, "Yeoh")
    }
}

impl<M: Material> ImportedTetMesh<M> {
    /// Import a [`TetMesh`] with caller-supplied per-tet materials.
    ///
    /// Useful when an external mesher or CAD kernel assigns materials per
    /// `cell_groups` rather than sampling a spatial [`MaterialField`].
    ///
    /// # Errors
    ///
    /// Returns [`TetMeshImportError`] if `tet_mesh` fails validation, carries
    /// quadratic midside nodes, is empty, exceeds `u32::MAX` entities,
    /// `materials.len() != tet_mesh.tet_count()`, or any tet has non-positive
    /// signed volume.
    pub fn from_tet_mesh_with_materials(
        tet_mesh: &TetMesh,
        materials: Vec<M>,
    ) -> Result<Self, TetMeshImportError> {
        let (vertices, tets, q) = validate_and_prepare(tet_mesh)?;
        if materials.len() != tets.len() {
            return Err(TetMeshImportError::MaterialCountMismatch {
                expected: tets.len(),
                actual: materials.len(),
            });
        }
        let interface_flags = vec![false; tets.len()];
        let boundary_faces = boundary_faces_from_topology(&tets);
        Ok(Self {
            vertices,
            tets,
            adj: MeshAdjacency,
            q,
            material_cache: materials,
            interface_flags,
            boundary_faces,
            cell_groups: tet_mesh.cell_groups.clone(),
            boundary_groups: tet_mesh.boundary_groups.clone(),
        })
    }

    /// Named volumetric cell groups preserved from the source [`TetMesh`].
    #[must_use]
    pub const fn cell_groups(&self) -> &BTreeMap<String, Vec<u32>> {
        &self.cell_groups
    }

    /// Named boundary surface patches preserved from the source [`TetMesh`].
    #[must_use]
    pub const fn boundary_groups(&self) -> &BTreeMap<String, Vec<[u32; 3]>> {
        &self.boundary_groups
    }

    /// Sorted, deduplicated vertex IDs on a named boundary patch, ready for
    /// [`crate::BoundaryConditions`] Dirichlet pin lists.
    #[must_use]
    pub fn boundary_group_vertices(&self, name: &str) -> Option<Vec<VertexId>> {
        let faces = self.boundary_groups.get(name)?;
        let mut verts = Vec::with_capacity(faces.len().saturating_mul(3));
        for face in faces {
            verts.extend_from_slice(face);
        }
        verts.sort_unstable();
        verts.dedup();
        Some(verts)
    }

    /// Convert this imported mesh back into a neutral [`TetMesh`], preserving
    /// vertex positions, tet connectivity, `cell_groups`, and `boundary_groups`.
    #[must_use]
    pub fn to_tet_mesh(&self) -> TetMesh {
        let mut out = TetMesh::default();
        out.vertices = self
            .vertices
            .iter()
            .map(|v| Point3::new(v.x, v.y, v.z))
            .collect();
        out.tets.clone_from(&self.tets);
        out.cell_groups.clone_from(&self.cell_groups);
        out.boundary_groups.clone_from(&self.boundary_groups);
        out
    }
}

impl<M: Material> Mesh<M> for ImportedTetMesh<M> {
    fn n_tets(&self) -> usize {
        self.tets.len()
    }

    fn n_vertices(&self) -> usize {
        self.vertices.len()
    }

    fn tet_vertices(&self, tet: TetId) -> [VertexId; 4] {
        assert!(
            (tet as usize) < self.tets.len(),
            "tet index {tet} out of bounds for ImportedTetMesh with {} tets",
            self.tets.len()
        );
        self.tets[tet as usize]
    }

    fn positions(&self) -> &[Vec3] {
        &self.vertices
    }

    fn adjacency(&self) -> &MeshAdjacency {
        &self.adj
    }

    fn quality(&self) -> &QualityMetrics {
        &self.q
    }

    fn materials(&self) -> &[M] {
        &self.material_cache
    }

    fn interface_flags(&self) -> &[bool] {
        &self.interface_flags
    }

    fn boundary_faces(&self) -> &[[VertexId; 3]] {
        &self.boundary_faces
    }

    fn equals_structurally(&self, other: &dyn Mesh<M>) -> bool {
        if self.n_tets() != other.n_tets() || self.n_vertices() != other.n_vertices() {
            return false;
        }
        // Cast bounded by TetId = u32 mesh-index invariant across sim-soft.
        #[allow(clippy::cast_possible_truncation)]
        (0..self.tets.len()).all(|t| {
            let tid = t as TetId;
            self.tets[t] == other.tet_vertices(tid) && other.tet_midside_nodes(tid).is_none()
        })
    }
}

/// Export any `sim-soft` [`Mesh`] into a neutral [`mesh_types::TetMesh`].
///
/// Preserves vertex positions, tet corner connectivity, and (for quadratic
/// [`Tet10Mesh`](super::Tet10Mesh) meshes) edge-midside nodes. Because the
/// [`Mesh`] trait does not carry named cell or boundary groups, the returned
/// [`TetMesh`] has empty `cell_groups` and `boundary_groups`; callers holding
/// an [`ImportedTetMesh`] who wish to retain groups should call
/// [`ImportedTetMesh::to_tet_mesh`].
#[must_use]
// Casts from usize tet count to TetId = u32 match sim-soft's mesh indexing invariant.
#[allow(clippy::cast_possible_truncation)]
pub fn export_tet_mesh<M: Material>(mesh: &dyn Mesh<M>) -> TetMesh {
    let vertices: Vec<Point3<f64>> = mesh
        .positions()
        .iter()
        .map(|v| Point3::new(v.x, v.y, v.z))
        .collect();
    let n_tets = mesh.n_tets();
    let mut tets = Vec::with_capacity(n_tets);
    let mut midsides: Option<Vec<[u32; 6]>> = if n_tets > 0 && mesh.tet_midside_nodes(0).is_some() {
        Some(Vec::with_capacity(n_tets))
    } else {
        None
    };

    for t in 0..n_tets {
        let tid = t as TetId;
        tets.push(mesh.tet_vertices(tid));
        if let Some(ref mut mid_vec) = midsides {
            if let Some(m) = mesh.tet_midside_nodes(tid) {
                mid_vec.push(m);
            } else {
                // Inconsistent partial midside reporting — fall back to linear.
                midsides = None;
            }
        }
    }

    let mut out = TetMesh::default();
    out.vertices = vertices;
    out.tets = tets;
    out.midside_nodes = midsides;
    out
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::CpuTet4NHSolver;
    use crate::contact::NullContact;
    use crate::element::Tet4;
    use crate::field::ConstantField;
    use crate::material::silicone_table::ECOFLEX_00_30;
    use crate::mesh::{HandBuiltTetMesh, SingleTetMesh, Tet10Mesh};
    use crate::readout::{BoundaryConditions, LoadAxis};
    use crate::solver::{Solver, SolverConfig};
    use sim_autograd::Tensor;

    fn unit_exchange_tet() -> TetMesh {
        let mut mesh = TetMesh::new(
            vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(0.1, 0.0, 0.0),
                Point3::new(0.0, 0.1, 0.0),
                Point3::new(0.0, 0.0, 0.1),
            ],
            vec![[0, 1, 2, 3]],
        )
        .unwrap();
        mesh.insert_cell_group("body", vec![0]).unwrap();
        mesh.insert_boundary_group("base", vec![[0, 2, 1]]).unwrap();
        mesh
    }

    #[test]
    fn import_and_export_round_trip_nh_and_yeoh() {
        let src = unit_exchange_tet();
        let nh_field = MaterialField::uniform(1.0e5, 4.0e5);
        let imported = ImportedTetMesh::from_tet_mesh(&src, &nh_field).unwrap();

        assert_eq!(imported.n_vertices(), 4);
        assert_eq!(imported.n_tets(), 1);
        assert_eq!(
            imported.boundary_group_vertices("base"),
            Some(vec![0, 1, 2])
        );
        assert_eq!(imported.cell_groups().get("body"), Some(&vec![0]));
        assert_eq!(imported.boundary_groups().len(), 1);

        let single = SingleTetMesh::new(&nh_field);
        assert!(imported.equals_structurally(&single));

        let exported = export_tet_mesh(&imported);
        assert_eq!(exported.vertices, src.vertices);
        assert_eq!(exported.tets, src.tets);
        assert!(!exported.is_quadratic());
        exported.validate().unwrap();

        // Yeoh import path + field-kind mismatch guard
        let yeoh_mat = ECOFLEX_00_30.to_yeoh();
        let yeoh_field = MaterialField::from_yeoh_fields(
            Box::new(ConstantField::new(yeoh_mat.mu())),
            Box::new(ConstantField::new(yeoh_mat.c2())),
            Box::new(ConstantField::new(yeoh_mat.lambda())),
        );
        assert_eq!(
            ImportedTetMesh::from_tet_mesh(&src, &yeoh_field).unwrap_err(),
            TetMeshImportError::MaterialFieldKindMismatch {
                expected: "NeoHookean",
            }
        );
        assert_eq!(
            ImportedTetMesh::from_tet_mesh_yeoh(&src, &nh_field).unwrap_err(),
            TetMeshImportError::MaterialFieldKindMismatch { expected: "Yeoh" }
        );
        let imported_yeoh = ImportedTetMesh::from_tet_mesh_yeoh(&src, &yeoh_field).unwrap();
        assert_eq!(imported_yeoh.n_tets(), 1);
    }

    #[test]
    fn import_rejects_empty_inverted_and_material_mismatch() {
        let nh_field = MaterialField::uniform(1.0e5, 4.0e5);
        assert_eq!(
            ImportedTetMesh::from_tet_mesh(&TetMesh::default(), &nh_field).unwrap_err(),
            TetMeshImportError::EmptyMesh
        );

        // Inverted tet: swap vertices 1 and 2 -> negative signed volume
        let inverted = TetMesh::new(
            vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(0.1, 0.0, 0.0),
                Point3::new(0.0, 0.1, 0.0),
                Point3::new(0.0, 0.0, 0.1),
            ],
            vec![[0, 2, 1, 3]],
        )
        .unwrap();
        assert!(matches!(
            ImportedTetMesh::from_tet_mesh(&inverted, &nh_field).unwrap_err(),
            TetMeshImportError::NonPositiveVolume { tet: 0, .. }
        ));

        let src = unit_exchange_tet();
        assert_eq!(
            ImportedTetMesh::<NeoHookean>::from_tet_mesh_with_materials(&src, vec![]).unwrap_err(),
            TetMeshImportError::MaterialCountMismatch {
                expected: 1,
                actual: 0,
            }
        );
    }

    #[test]
    fn imported_tet_mesh_solves_under_cpu_newton_solver() {
        let src = unit_exchange_tet();
        let mat = NeoHookean::from_lame(1.0e5, 4.0e5);
        let imported = ImportedTetMesh::from_tet_mesh_with_materials(&src, vec![mat]).unwrap();

        let fixed = imported.boundary_group_vertices("base").unwrap();
        let bc = BoundaryConditions::new(fixed, vec![(3, LoadAxis::AxisZ)]);
        let flat_pos: Vec<f64> = imported
            .positions()
            .iter()
            .flat_map(|v| [v.x, v.y, v.z])
            .collect();
        let n_dof = flat_pos.len();
        let x_prev = Tensor::from_slice(&flat_pos, &[n_dof]);
        let v_prev = Tensor::zeros(&[n_dof]);
        let solver = CpuTet4NHSolver::new(Tet4, imported, NullContact, SolverConfig::default(), bc);
        // Apply a small +z traction on apex vertex 3
        let theta = Tensor::from_slice(&[5.0], &[1]);
        let step = solver.replay_step(&x_prev, &v_prev, &theta, 0.01);
        assert!(step.final_residual_norm.is_finite());
        // Apex vertex 3 z-coordinate is at index 3*3 + 2 = 11
        let apex_z = step.x_final[11];
        assert!(apex_z > 0.1, "expected apex z > 0.1, got {apex_z}");
    }

    #[test]
    fn export_tet_mesh_preserves_tet10_midside_nodes() {
        let field = MaterialField::uniform(1.0e5, 4.0e5);
        let linear = HandBuiltTetMesh::two_tet_shared_face(&field);
        let quad = Tet10Mesh::from_tet4(&linear);
        let exported = export_tet_mesh(&quad);
        assert!(exported.is_quadratic());
        assert_eq!(exported.tet_count(), 2);
        assert_eq!(exported.vertex_count(), quad.n_vertices());
        assert_eq!(exported.midside_nodes.as_ref().unwrap().len(), 2);
        exported.validate().unwrap();

        // Linear ImportedTetMesh must reject quadratic TetMesh rather than
        // silently dropping midside nodes and leaving orphan vertices.
        assert_eq!(
            ImportedTetMesh::from_tet_mesh(&exported, &field).unwrap_err(),
            TetMeshImportError::QuadraticNotSupported
        );
    }

    #[test]
    fn to_tet_mesh_preserves_groups_and_error_source() {
        use std::error::Error;

        let src = unit_exchange_tet();
        let field = MaterialField::uniform(1.0e5, 4.0e5);
        let imported = ImportedTetMesh::from_tet_mesh(&src, &field).unwrap();
        let round_trip = imported.to_tet_mesh();
        assert_eq!(round_trip, src);
        round_trip.validate().unwrap();

        // Linear ImportedTetMesh and quadratic Tet10Mesh must symmetrically
        // disagree even when they have identical n_vertices and tet corners
        // (e.g. a linear ImportedTetMesh carrying unreferenced extra vertices).
        let quad = Tet10Mesh::from_tet4(&imported);
        let mut same_vcount_linear = export_tet_mesh(&quad);
        same_vcount_linear.midside_nodes = None;
        let linear_with_orphans =
            ImportedTetMesh::from_tet_mesh(&same_vcount_linear, &field).unwrap();
        assert_eq!(linear_with_orphans.n_vertices(), quad.n_vertices());
        assert_eq!(linear_with_orphans.n_tets(), quad.n_tets());
        assert!(!linear_with_orphans.equals_structurally(&quad));
        assert!(!quad.equals_structurally(&linear_with_orphans));

        // Verify Error::source() forwards underlying TetMeshError.
        let mut bad = TetMesh::default();
        bad.tets.push([0, 1, 2, 3]);
        let err = ImportedTetMesh::from_tet_mesh(&bad, &field).unwrap_err();
        assert!(matches!(err, TetMeshImportError::InvalidMesh(_)));
        assert!(err.source().is_some());
        assert!(TetMeshImportError::EmptyMesh.source().is_none());
    }
}
