//! Neutral volumetric tetrahedral mesh exchange type.
//!
//! [`TetMesh`] decouples volumetric mesh topology and named region tags from
//! any specific physics solver or mesher. External meshers (Gmsh, `TetGen`,
//! Netgen, or custom CAE pipelines) produce a [`TetMesh`] once; `sim-soft`
//! imports it directly into its FEM solver or exports any solver mesh back to
//! [`TetMesh`] for downstream analysis and archival.

use std::collections::BTreeMap;

use cf_geometry::{Aabb, Bounded, IndexedMesh};
use nalgebra::Point3;

#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

/// Validation error returned when constructing or validating a [`TetMesh`].
///
/// Marked `#[non_exhaustive]` so additional topology checks can be added
/// without breaking downstream matches.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum TetMeshError {
    /// A vertex contains a `NaN` or infinite coordinate.
    NonFiniteVertex {
        /// Zero-based vertex index.
        vertex: usize,
    },
    /// A vertex index exceeds `vertices.len() - 1`.
    VertexIndexOutOfBounds {
        /// Which structure held the invalid index (e.g. `"tet"`, `"midside"`, `"boundary_group"`).
        context: &'static str,
        /// Zero-based element or face index within that structure.
        element: usize,
        /// The out-of-bounds vertex index.
        index: u32,
        /// Number of vertices in the mesh.
        vertex_count: usize,
    },
    /// A tetrahedron repeats a vertex index and is therefore topologically degenerate.
    DuplicateTetVertex {
        /// Zero-based tetrahedron index.
        tet: usize,
        /// The four corner vertex indices of the offending tetrahedron.
        vertices: [u32; 4],
    },
    /// A quadratic (Tet10) tetrahedron repeats a node index across its 4 corners
    /// and 6 edge-midside nodes.
    DuplicateQuadraticNode {
        /// Zero-based tetrahedron index.
        tet: usize,
        /// The repeated vertex index.
        node: u32,
    },
    /// `midside_nodes` length does not equal `tets.len()`.
    MidsideLengthMismatch {
        /// Expected number of midside entries (`tets.len()`).
        expected: usize,
        /// Actual number of entries supplied.
        actual: usize,
    },
    /// A cell or boundary group name was empty.
    EmptyGroupName,
    /// A cell group references a tetrahedron index `>= tets.len()`.
    CellIndexOutOfBounds {
        /// Name of the cell group.
        group: String,
        /// The out-of-bounds tetrahedron index.
        index: u32,
        /// Number of tetrahedra in the mesh.
        tet_count: usize,
    },
    /// A boundary patch triangle repeats a vertex index and is degenerate.
    DegenerateBoundaryFace {
        /// Name of the boundary group.
        group: String,
        /// Zero-based face index within that boundary group.
        face: usize,
        /// The three vertex indices of the offending triangle.
        vertices: [u32; 3],
    },
}

impl core::fmt::Display for TetMeshError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NonFiniteVertex { vertex } => {
                write!(f, "vertex {vertex} contains non-finite coordinates")
            }
            Self::VertexIndexOutOfBounds {
                context,
                element,
                index,
                vertex_count,
            } => write!(
                f,
                "{context} {element} references vertex index {index}, \
                 but mesh has {vertex_count} vertices"
            ),
            Self::DuplicateTetVertex { tet, vertices } => {
                write!(f, "tetrahedron {tet} repeats a vertex index: {vertices:?}")
            }
            Self::DuplicateQuadraticNode { tet, node } => write!(
                f,
                "quadratic tetrahedron {tet} repeats node index {node} across corners/midsides"
            ),
            Self::MidsideLengthMismatch { expected, actual } => write!(
                f,
                "midside_nodes has {actual} entries, expected {expected} (one per tet)"
            ),
            Self::EmptyGroupName => f.write_str("group name must not be empty"),
            Self::CellIndexOutOfBounds {
                group,
                index,
                tet_count,
            } => write!(
                f,
                "cell group `{group}` references tet index {index}, but mesh has {tet_count} tets"
            ),
            Self::DegenerateBoundaryFace {
                group,
                face,
                vertices,
            } => write!(
                f,
                "boundary group `{group}` face {face} repeats a vertex index: {vertices:?}"
            ),
        }
    }
}

impl std::error::Error for TetMeshError {}

/// Neutral volumetric tetrahedral mesh (linear Tet4 or quadratic Tet10).
///
/// Coordinates are `f64` in a right-handed frame. Right-handed tetrahedra
/// `[v0, v1, v2, v3]` have positive signed volume
/// `((v1 - v0) × (v2 - v0)) · (v3 - v0) / 6`.
///
/// When [`Self::midside_nodes`] is `Some`, slot `i` of each `[u32; 6]` entry
/// holds the edge-midpoint vertex index for the canonical Tet10 edge order
/// `[(0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3)]`, matching
/// `sim-soft`'s `TET10_EDGE_NODES` convention.
///
/// Marked `#[non_exhaustive]` so additional volumetric metadata slots can be
/// added additively.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
#[non_exhaustive]
pub struct TetMesh {
    /// Vertex positions in 3D space (corners, plus edge-midside nodes when quadratic).
    pub vertices: Vec<Point3<f64>>,

    /// Linear tetrahedron corner connectivity (`[v0, v1, v2, v3]`).
    pub tets: Vec<[u32; 4]>,

    /// Optional quadratic (Tet10) edge-midpoint node indices per tetrahedron.
    ///
    /// When present, `midside_nodes.len() == tets.len()`.
    #[cfg_attr(feature = "serde", serde(default))]
    pub midside_nodes: Option<Vec<[u32; 6]>>,

    /// Named volumetric cell groups mapping region name → tetrahedron indices.
    ///
    /// Used to assign materials or physical zones (e.g. `"inner_shell"`, `"core"`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub cell_groups: BTreeMap<String, Vec<u32>>,

    /// Named boundary surface patches mapping patch name → triangle vertex triples.
    ///
    /// Used to carry CAD face tags into volumetric boundary conditions
    /// (e.g. `"fixed_base"`, `"load_face"`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub boundary_groups: BTreeMap<String, Vec<[u32; 3]>>,
}

impl TetMesh {
    /// Construct and validate a linear (Tet4) tetrahedral mesh.
    ///
    /// # Errors
    ///
    /// Returns [`TetMeshError`] if any vertex coordinate is non-finite, any
    /// corner index is out of bounds, or any tetrahedron repeats a vertex index.
    pub fn new(vertices: Vec<Point3<f64>>, tets: Vec<[u32; 4]>) -> Result<Self, TetMeshError> {
        let mesh = Self {
            vertices,
            tets,
            midside_nodes: None,
            cell_groups: BTreeMap::new(),
            boundary_groups: BTreeMap::new(),
        };
        mesh.validate()?;
        Ok(mesh)
    }

    /// Attach quadratic (Tet10) edge-midpoint node indices and validate them.
    ///
    /// # Errors
    ///
    /// Returns [`TetMeshError::MidsideLengthMismatch`] if
    /// `midside_nodes.len() != self.tet_count()`,
    /// [`TetMeshError::VertexIndexOutOfBounds`] if any index exceeds
    /// `self.vertex_count() - 1`, or [`TetMeshError::DuplicateQuadraticNode`]
    /// if any of a tetrahedron's 10 nodes (4 corners + 6 midsides) repeat.
    pub fn with_midside_nodes(
        mut self,
        midside_nodes: Vec<[u32; 6]>,
    ) -> Result<Self, TetMeshError> {
        validate_midsides(&self.tets, &midside_nodes, self.vertices.len())?;
        self.midside_nodes = Some(midside_nodes);
        Ok(self)
    }

    /// Validate all coordinates, connectivity indices, midside nodes, and groups.
    ///
    /// # Errors
    ///
    /// Returns the first [`TetMeshError`] encountered.
    pub fn validate(&self) -> Result<(), TetMeshError> {
        let vertex_count = self.vertices.len();
        for (vertex, p) in self.vertices.iter().enumerate() {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Err(TetMeshError::NonFiniteVertex { vertex });
            }
        }

        for (element, &tet) in self.tets.iter().enumerate() {
            for &index in &tet {
                if (index as usize) >= vertex_count {
                    return Err(TetMeshError::VertexIndexOutOfBounds {
                        context: "tet",
                        element,
                        index,
                        vertex_count,
                    });
                }
            }
            if has_duplicate_4(tet) {
                return Err(TetMeshError::DuplicateTetVertex {
                    tet: element,
                    vertices: tet,
                });
            }
        }

        if let Some(mids) = &self.midside_nodes {
            validate_midsides(&self.tets, mids, vertex_count)?;
        }

        let tet_count = self.tets.len();
        for (group, cells) in &self.cell_groups {
            if group.is_empty() {
                return Err(TetMeshError::EmptyGroupName);
            }
            for &index in cells {
                if (index as usize) >= tet_count {
                    return Err(TetMeshError::CellIndexOutOfBounds {
                        group: group.clone(),
                        index,
                        tet_count,
                    });
                }
            }
        }

        for (group, faces) in &self.boundary_groups {
            if group.is_empty() {
                return Err(TetMeshError::EmptyGroupName);
            }
            validate_boundary_faces(group, faces, vertex_count)?;
        }

        Ok(())
    }

    /// Number of vertices in the mesh.
    #[inline]
    #[must_use]
    pub const fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// Number of tetrahedra in the mesh.
    #[inline]
    #[must_use]
    pub const fn tet_count(&self) -> usize {
        self.tets.len()
    }

    /// Returns `true` when the mesh has no vertices or no tetrahedra.
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.vertices.is_empty() || self.tets.is_empty()
    }

    /// Returns `true` when quadratic (Tet10) edge-midpoint nodes are present.
    #[inline]
    #[must_use]
    pub const fn is_quadratic(&self) -> bool {
        self.midside_nodes.is_some()
    }

    /// Signed volume of tetrahedron `tet`, positive for right-handed winding.
    ///
    /// Returns `None` if `tet >= self.tet_count()` or any corner vertex index
    /// is out of bounds.
    #[must_use]
    pub fn signed_volume(&self, tet: usize) -> Option<f64> {
        let &[i0, i1, i2, i3] = self.tets.get(tet)?;
        let v0 = self.vertices.get(i0 as usize)?;
        let v1 = self.vertices.get(i1 as usize)?;
        let v2 = self.vertices.get(i2 as usize)?;
        let v3 = self.vertices.get(i3 as usize)?;
        Some((v1 - v0).cross(&(v2 - v0)).dot(&(v3 - v0)) / 6.0)
    }

    /// Sum of signed volumes across all tetrahedra.
    #[must_use]
    pub fn total_volume(&self) -> f64 {
        (0..self.tets.len())
            .filter_map(|t| self.signed_volume(t))
            .sum()
    }

    /// Insert a named volumetric cell group, validating the name and tet indices.
    ///
    /// # Errors
    ///
    /// Returns [`TetMeshError::EmptyGroupName`] if `name` is empty, or
    /// [`TetMeshError::CellIndexOutOfBounds`] if any index is `>= self.tet_count()`.
    pub fn insert_cell_group(
        &mut self,
        name: impl Into<String>,
        cells: Vec<u32>,
    ) -> Result<(), TetMeshError> {
        let name = name.into();
        if name.is_empty() {
            return Err(TetMeshError::EmptyGroupName);
        }
        let tet_count = self.tets.len();
        for &index in &cells {
            if (index as usize) >= tet_count {
                return Err(TetMeshError::CellIndexOutOfBounds {
                    group: name,
                    index,
                    tet_count,
                });
            }
        }
        self.cell_groups.insert(name, cells);
        Ok(())
    }

    /// Insert a named boundary surface patch, validating the name, vertex
    /// indices, and triangle non-degeneracy.
    ///
    /// # Errors
    ///
    /// Returns [`TetMeshError::EmptyGroupName`] if `name` is empty,
    /// [`TetMeshError::VertexIndexOutOfBounds`] if any vertex index is
    /// `>= self.vertex_count()`, or [`TetMeshError::DegenerateBoundaryFace`]
    /// if any triangle repeats a vertex index.
    pub fn insert_boundary_group(
        &mut self,
        name: impl Into<String>,
        faces: Vec<[u32; 3]>,
    ) -> Result<(), TetMeshError> {
        let name = name.into();
        if name.is_empty() {
            return Err(TetMeshError::EmptyGroupName);
        }
        validate_boundary_faces(&name, &faces, self.vertices.len())?;
        self.boundary_groups.insert(name, faces);
        Ok(())
    }

    /// Return the sorted, deduplicated vertex indices belonging to a named
    /// boundary patch, or `None` if no patch with `name` exists.
    #[must_use]
    pub fn boundary_group_vertices(&self, name: &str) -> Option<Vec<u32>> {
        let faces = self.boundary_groups.get(name)?;
        let mut verts = Vec::with_capacity(faces.len().saturating_mul(3));
        for face in faces {
            verts.extend_from_slice(face);
        }
        verts.sort_unstable();
        verts.dedup();
        Some(verts)
    }

    /// Extract the unique outward-oriented boundary triangles of the tet mesh.
    ///
    /// Assumes a manifold tetrahedral mesh whose tetrahedra are right-handed
    /// (`signed_volume > 0`). Faces shared by 2 or more tetrahedra are culled;
    /// faces appearing in exactly 1 tetrahedron preserve that tetrahedron's
    /// right-handed outward winding:
    /// - opposite `v0` → `[v1, v2, v3]`
    /// - opposite `v1` → `[v0, v3, v2]`
    /// - opposite `v2` → `[v0, v1, v3]`
    /// - opposite `v3` → `[v0, v2, v1]`
    ///
    /// Inverted (negative-volume) tetrahedra emit inward-wound faces. Vertex
    /// indices match `self.vertices` directly (interior vertices remain in
    /// `vertices` so vertex indices stay aligned with solver DOF indices).
    #[must_use]
    pub fn extract_boundary_surface(&self) -> IndexedMesh {
        let mut oriented = Vec::with_capacity(self.tets.len().saturating_mul(4));
        let mut counts: BTreeMap<[u32; 3], u32> = BTreeMap::new();
        for &t in &self.tets {
            let tet_faces = [
                [t[1], t[2], t[3]],
                [t[0], t[3], t[2]],
                [t[0], t[1], t[3]],
                [t[0], t[2], t[1]],
            ];
            for face in tet_faces {
                oriented.push(face);
                let mut key = face;
                key.sort_unstable();
                *counts.entry(key).or_insert(0) += 1;
            }
        }

        let faces = oriented
            .into_iter()
            .filter(|face| {
                let mut key = *face;
                key.sort_unstable();
                counts.get(&key).copied() == Some(1)
            })
            .collect();

        IndexedMesh::from_parts(self.vertices.clone(), faces)
    }
}

impl Bounded for TetMesh {
    fn aabb(&self) -> Aabb {
        Aabb::from_points(self.vertices.iter())
    }
}

/// Returns `true` if any two entries in a 4-tuple are equal.
#[inline]
const fn has_duplicate_4(v: [u32; 4]) -> bool {
    v[0] == v[1] || v[0] == v[2] || v[0] == v[3] || v[1] == v[2] || v[1] == v[3] || v[2] == v[3]
}

/// Returns `true` if any two entries in a 3-tuple are equal.
#[inline]
const fn has_duplicate_3(v: [u32; 3]) -> bool {
    v[0] == v[1] || v[0] == v[2] || v[1] == v[2]
}

/// Validate Tet10 midside node length, index bounds, and 10-node distinctness.
fn validate_midsides(
    tets: &[[u32; 4]],
    midsides: &[[u32; 6]],
    vertex_count: usize,
) -> Result<(), TetMeshError> {
    if midsides.len() != tets.len() {
        return Err(TetMeshError::MidsideLengthMismatch {
            expected: tets.len(),
            actual: midsides.len(),
        });
    }
    for (element, (corners, mids)) in tets.iter().zip(midsides.iter()).enumerate() {
        for &index in mids {
            if (index as usize) >= vertex_count {
                return Err(TetMeshError::VertexIndexOutOfBounds {
                    context: "midside",
                    element,
                    index,
                    vertex_count,
                });
            }
        }
        let mut nodes = [
            corners[0], corners[1], corners[2], corners[3], mids[0], mids[1], mids[2], mids[3],
            mids[4], mids[5],
        ];
        nodes.sort_unstable();
        for pair in nodes.windows(2) {
            if pair[0] == pair[1] {
                return Err(TetMeshError::DuplicateQuadraticNode {
                    tet: element,
                    node: pair[0],
                });
            }
        }
    }
    Ok(())
}

/// Validate boundary patch face vertex bounds and non-degeneracy.
fn validate_boundary_faces(
    group: &str,
    faces: &[[u32; 3]],
    vertex_count: usize,
) -> Result<(), TetMeshError> {
    for (element, &face) in faces.iter().enumerate() {
        for &index in &face {
            if (index as usize) >= vertex_count {
                return Err(TetMeshError::VertexIndexOutOfBounds {
                    context: "boundary_group",
                    element,
                    index,
                    vertex_count,
                });
            }
        }
        if has_duplicate_3(face) {
            return Err(TetMeshError::DegenerateBoundaryFace {
                group: group.to_owned(),
                face: element,
                vertices: face,
            });
        }
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    fn unit_tet() -> TetMesh {
        TetMesh::new(
            vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(0.0, 0.0, 1.0),
            ],
            vec![[0, 1, 2, 3]],
        )
        .unwrap()
    }

    fn two_shared_face_tets() -> TetMesh {
        // Tet 0: [0, 1, 2, 3] (+vol = 1/6)
        // Tet 1: shares base [0, 1, 2] with apex at (0, 0, -1), right-handed [0, 2, 1, 4] (+vol = 1/6)
        TetMesh::new(
            vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(0.0, 0.0, 1.0),
                Point3::new(0.0, 0.0, -1.0),
            ],
            vec![[0, 1, 2, 3], [0, 2, 1, 4]],
        )
        .unwrap()
    }

    #[test]
    fn unit_tet_volume_and_bounds() {
        let mesh = unit_tet();
        assert_eq!(mesh.vertex_count(), 4);
        assert_eq!(mesh.tet_count(), 1);
        assert!(!mesh.is_empty());
        assert!(!mesh.is_quadratic());
        let vol = mesh.signed_volume(0).unwrap();
        assert!((vol - 1.0 / 6.0).abs() < 1e-12);
        assert!((mesh.total_volume() - 1.0 / 6.0).abs() < 1e-12);
        assert_eq!(mesh.signed_volume(1), None);

        let aabb = mesh.aabb();
        assert!((aabb.min.x - 0.0).abs() < 1e-12);
        assert!((aabb.max.z - 1.0).abs() < 1e-12);
    }

    #[test]
    fn extract_boundary_surface_culls_shared_interior_face() {
        let single = unit_tet();
        assert_eq!(single.extract_boundary_surface().face_count(), 4);

        let shared = two_shared_face_tets();
        let surf = shared.extract_boundary_surface();
        // 2 tets × 4 faces - 2 interior faces = 6 boundary triangles.
        assert_eq!(surf.face_count(), 6);
        assert_eq!(surf.vertex_count(), 5);
        assert!((shared.total_volume() - 1.0 / 3.0).abs() < 1e-12);
    }

    #[test]
    fn validation_rejects_nan_oob_and_duplicates() {
        let nan_err = TetMesh::new(vec![Point3::new(f64::NAN, 0.0, 0.0)], vec![]).unwrap_err();
        assert_eq!(nan_err, TetMeshError::NonFiniteVertex { vertex: 0 });
        assert!(nan_err.to_string().contains("non-finite"));

        let oob_err = TetMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
            ],
            vec![[0, 1, 2, 3]],
        )
        .unwrap_err();
        assert_eq!(
            oob_err,
            TetMeshError::VertexIndexOutOfBounds {
                context: "tet",
                element: 0,
                index: 3,
                vertex_count: 3,
            }
        );

        let dup_err = TetMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(0.0, 0.0, 1.0),
            ],
            vec![[0, 1, 1, 3]],
        )
        .unwrap_err();
        assert_eq!(
            dup_err,
            TetMeshError::DuplicateTetVertex {
                tet: 0,
                vertices: [0, 1, 1, 3],
            }
        );
    }

    #[test]
    fn midside_nodes_and_groups_validate() {
        let mut verts = unit_tet().vertices;
        // 6 edge midpoints for Tet10
        verts.extend([
            Point3::new(0.5, 0.0, 0.0),
            Point3::new(0.5, 0.5, 0.0),
            Point3::new(0.0, 0.5, 0.0),
            Point3::new(0.0, 0.0, 0.5),
            Point3::new(0.5, 0.0, 0.5),
            Point3::new(0.0, 0.5, 0.5),
        ]);
        let base = TetMesh::new(verts, vec![[0, 1, 2, 3]]).unwrap();

        // Wrong midside length fails
        let len_err = base.clone().with_midside_nodes(vec![]).unwrap_err();
        assert_eq!(
            len_err,
            TetMeshError::MidsideLengthMismatch {
                expected: 1,
                actual: 0,
            }
        );

        // OOB midside index fails
        let oob_err = base
            .clone()
            .with_midside_nodes(vec![[4, 5, 6, 7, 8, 99]])
            .unwrap_err();
        assert!(matches!(
            oob_err,
            TetMeshError::VertexIndexOutOfBounds {
                context: "midside",
                ..
            }
        ));

        // Duplicate midside or corner-aliasing midside fails
        assert_eq!(
            base.clone()
                .with_midside_nodes(vec![[4, 4, 6, 7, 8, 9]])
                .unwrap_err(),
            TetMeshError::DuplicateQuadraticNode { tet: 0, node: 4 }
        );
        assert_eq!(
            base.clone()
                .with_midside_nodes(vec![[0, 5, 6, 7, 8, 9]])
                .unwrap_err(),
            TetMeshError::DuplicateQuadraticNode { tet: 0, node: 0 }
        );

        let mut quad = base.with_midside_nodes(vec![[4, 5, 6, 7, 8, 9]]).unwrap();
        assert!(quad.is_quadratic());
        quad.insert_cell_group("core", vec![0]).unwrap();
        quad.insert_boundary_group("base", vec![[0, 2, 1]]).unwrap();
        assert_eq!(quad.boundary_group_vertices("base"), Some(vec![0, 1, 2]));
        assert_eq!(quad.boundary_group_vertices("missing"), None);
        quad.validate().unwrap();

        // Degenerate boundary face fails
        assert_eq!(
            quad.insert_boundary_group("degen", vec![[0, 0, 1]])
                .unwrap_err(),
            TetMeshError::DegenerateBoundaryFace {
                group: "degen".to_owned(),
                face: 0,
                vertices: [0, 0, 1],
            }
        );

        assert_eq!(
            quad.insert_cell_group("", vec![0]).unwrap_err(),
            TetMeshError::EmptyGroupName
        );
        assert!(matches!(
            quad.insert_cell_group("bad", vec![5]).unwrap_err(),
            TetMeshError::CellIndexOutOfBounds { .. }
        ));
        assert_eq!(
            quad.insert_boundary_group("", vec![[0, 1, 2]]).unwrap_err(),
            TetMeshError::EmptyGroupName
        );
        assert!(matches!(
            quad.insert_boundary_group("bad", vec![[0, 1, 99]])
                .unwrap_err(),
            TetMeshError::VertexIndexOutOfBounds {
                context: "boundary_group",
                ..
            }
        ));
    }

    #[test]
    fn default_is_empty() {
        let empty = TetMesh::default();
        assert!(empty.is_empty());
        assert!(empty.total_volume().abs() < f64::EPSILON);
        assert!(empty.aabb().is_empty());
    }

    #[cfg(feature = "serde")]
    #[test]
    fn serde_round_trip() {
        let mut mesh = unit_tet();
        mesh.insert_cell_group("shell", vec![0]).unwrap();
        mesh.insert_boundary_group("bottom", vec![[0, 2, 1]])
            .unwrap();
        let json = serde_json::to_string(&mesh).unwrap();
        let restored: TetMesh = serde_json::from_str(&json).unwrap();
        assert_eq!(restored, mesh);
    }
}
