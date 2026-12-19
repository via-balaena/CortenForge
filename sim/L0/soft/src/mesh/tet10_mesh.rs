//! [`Tet10Mesh`] — the enriched quadratic (Tet10) tet mesh (ladder rung 3a).
//!
//! Wraps a linear (Tet4) mesh's four-corner connectivity with the six
//! edge-midpoint nodes a [`Tet10`](crate::element::Tet10) element needs,
//! produced by [`enrich_tet4_to_tet10`]. Built with
//! [`Tet10Mesh::from_tet4`] from any linear [`Mesh`].
//!
//! # Rung 3a: additive, and provably bit-identical Tet4
//!
//! The enrichment is *plumbing only* — it changes what the mesh stores,
//! not what any element computes:
//!
//! - **Positions grow, corners are preserved verbatim.** [`Mesh::positions`]
//!   returns the four corner positions unchanged, with the deduplicated
//!   midside positions appended after them (`positions[..n_corners]` is
//!   bit-identical to the source), and [`Mesh::n_vertices`] counts both.
//! - **[`Mesh::tet_vertices`] still returns four corners.** The midside
//!   nodes are surfaced *only* through the additive
//!   [`Mesh::tet_midside_nodes`] channel, never through `tet_vertices`.
//!   So a Tet4 solver never references them: the construction-time orphan
//!   auto-pin (`solver::backward_euler::construct`) Dirichlet-clamps every
//!   unreferenced midside, they contribute no free DOF, and the solve is
//!   bit-identical to the un-enriched Tet4 solve. Rung 3b is the first
//!   consumer that reads the midside channel to free those DOFs.
//! - **The four corner-derived caches are copied verbatim.** Materials,
//!   interface flags, quality metrics, and boundary faces all read only
//!   the four corners and the corner positions, which enrichment leaves
//!   untouched — so [`Tet10Mesh::from_tet4`] copies them straight from the
//!   source rather than re-deriving them, which keeps them bit-identical
//!   by construction. (The three-node `boundary_faces` stay corner-only; the
//!   six-node quadratic boundary faces are surfaced separately via
//!   [`Mesh::boundary_faces6`], built from the ten-node connectivity — ladder
//!   rung 8b, for the surface-integrated face-contact barrier.)

use super::{
    Mesh, MeshAdjacency, QualityMetrics, TetId, VertexId, boundary_faces6_from_tet10,
    enrich::enrich_tet4_to_tet10,
};
use crate::Vec3;
use crate::element::{ValidityBar, certify_rest};
use crate::material::{Material, NeoHookean};
use crate::sdf_bridge::{Sdf, project_point_onto_sdf};
use nalgebra::{Point3, SMatrix};
use std::collections::{HashMap, HashSet};

/// Enriched quadratic (Tet10) tet mesh — four corners plus six
/// edge-midpoint nodes per tet.
///
/// Constructed from a linear mesh via [`Tet10Mesh::from_tet4`], which carries
/// the source's per-tet materials across verbatim.
///
/// Generic over the material type `M`, defaulting to [`NeoHookean`] so that
/// every pre-existing `Tet10Mesh` spelling keeps its meaning.
///
/// The parameter exists because the two capabilities a scan-fit insertion
/// scene needs sit on opposite sides of it: the rung-8b surface-integrated
/// contact barrier is emitted only on a mesh exposing six-node boundary faces
/// (i.e. Tet10), while the sleeve example rows wall at `max_disp ≈ 7 mm` under
/// Neo-Hookean's validity domain, so the 8 mm interference target needs
/// [`Yeoh`](crate::material::Yeoh).
///
/// ⚠ This makes `Tet10Mesh<Yeoh>` **constructible**; it does not establish
/// that a Tet10 × Yeoh scene *solves*. That combination has never been run —
/// convergence, Newton cost and contact-pressure behaviour at Tet10 order with
/// a Yeoh material are all unmeasured.
///
/// Fields are private — external code constructs only via
/// [`Tet10Mesh::from_tet4`], which preserves the corner id-space and appends
/// midside nodes after it.
#[derive(Clone, Debug)]
pub struct Tet10Mesh<M: Material = NeoHookean> {
    /// Corner positions (indices `0..n_corners`, verbatim from the source
    /// mesh) followed by the deduplicated edge-midpoint positions.
    positions: Vec<Vec3>,
    /// Ten-node connectivity per tet: slots `0..4` are the corners (as
    /// [`Mesh::tet_vertices`] returns them), slots `4..10` the midside nodes
    /// (as [`Mesh::tet_midside_nodes`] returns them), in canonical
    /// [`TET10_EDGE_NODES`](crate::element::TET10_EDGE_NODES) order.
    tets: Vec<[VertexId; 10]>,
    /// Number of corner vertices (= the source mesh's vertex count). Every
    /// midside `VertexId` is `>= n_corners`.
    n_corners: usize,
    adj: MeshAdjacency,
    q: QualityMetrics,
    material_cache: Vec<M>,
    interface_flags: Vec<bool>,
    boundary_faces: Vec<[VertexId; 3]>,
    /// Six-node (P2) boundary faces, built from the ten-node connectivity
    /// (rung 8b). Corner triples match `boundary_faces` one-for-one; the
    /// three trailing midsides complete each `[c0,c1,c2,m01,m12,m02]` face.
    boundary_faces6: Vec<[VertexId; 6]>,
}

// Bound note: the sibling meshes ([`SdfMeshedTetMesh`], [`SingleTetMesh`])
// require `M: BuildableFromField` because they *construct* materials by
// sampling a `MaterialField`. `Tet10Mesh` never does — [`Tet10Mesh::from_tet4`]
// copies an already-built cache off the source mesh — so it asks only for what
// that copy needs: `Material` for the `Mesh<M>` contract, `Clone` for the
// `to_vec()`. The looser bound is deliberate; it lets a Tet10 mesh carry any
// material its Tet4 source could, including ones no field can build.
impl<M: Material + Clone> Tet10Mesh<M> {
    /// Enrich a linear (Tet4) [`Mesh`] into a [`Tet10Mesh`].
    ///
    /// Reads the source's four-corner connectivity and corner positions,
    /// runs [`enrich_tet4_to_tet10`] to add the shared edge-midpoint nodes,
    /// and copies the four corner-derived caches (materials, interface flags,
    /// quality metrics, boundary faces) verbatim — they are enrichment-
    /// invariant, so copying keeps them bit-identical to the source (see the
    /// module docs). Works for any linear mesh, including one carrying
    /// unreferenced orphan lattice points: enrichment preserves orphans as
    /// corners and appends midsides only for referenced edges.
    ///
    /// The source must be a *linear* mesh (every tet a plain four-corner
    /// tetrahedron); passing an already-enriched [`Tet10Mesh`] would treat
    /// its midside positions as extra corners.
    //
    // `as TetId` is the Mesh-trait API tax (sister to `referenced_vertices`
    // and the other impls' `equals_structurally`): `n_tets()` returns `usize`
    // while `tet_vertices()` takes `TetId = u32`; vertex/tet counts stay far
    // below `u32::MAX`.
    #[allow(clippy::cast_possible_truncation)]
    #[must_use]
    pub fn from_tet4(mesh: &dyn Mesh<M>) -> Self {
        // The source must be linear: an already-enriched mesh surfaces
        // midside nodes, and re-enriching it would treat those as corners.
        // Cheap sentinel — midside-ness is uniform, so tet 0 stands for all.
        debug_assert!(
            mesh.n_tets() == 0 || mesh.tet_midside_nodes(0).is_none(),
            "from_tet4 expects a linear (Tet4) mesh, but the source already \
             surfaces midside nodes (an enriched mesh) — re-enrichment would \
             treat its midsides as corners",
        );

        // Corner-derived caches are enrichment-invariant — copy, don't
        // re-derive (see module docs). Cloning preserves them bit-for-bit.
        let q = mesh.quality().clone();
        let material_cache = mesh.materials().to_vec();
        let interface_flags = mesh.interface_flags().to_vec();
        let boundary_faces = mesh.boundary_faces().to_vec();

        let corner_tets: Vec<[VertexId; 4]> = (0..mesh.n_tets() as TetId)
            .map(|tet| mesh.tet_vertices(tet))
            .collect();

        let enriched = enrich_tet4_to_tet10(mesh.positions(), &corner_tets);
        let boundary_faces6 = boundary_faces6_from_tet10(&enriched.tets);

        Self {
            positions: enriched.positions,
            tets: enriched.tets,
            n_corners: enriched.n_corners,
            adj: MeshAdjacency,
            q,
            material_cache,
            interface_flags,
            boundary_faces,
            boundary_faces6,
        }
    }

    /// Number of corner vertices — every midside `VertexId` is `>= n_corners`.
    ///
    /// The corner/midside split rung 3b uses to keep corners free and
    /// midsides pinned.
    #[must_use]
    pub const fn n_corners(&self) -> usize {
        self.n_corners
    }

    /// Move the midside nodes off the straight edge midpoints, remapping each
    /// midside rest position through `project` — the seam that lets a mesh
    /// carry a *curved* (isoparametric) soft surface so the
    /// [`Tet10`](crate::element::Tet10) element honors it exactly ("exact
    /// geometry IS the exact physics").
    ///
    /// Only midside positions (indices `>= n_corners`) are remapped; corner
    /// positions and every tet's connectivity are unchanged, so a midside
    /// shared across tets stays conforming (the one node moves once). The
    /// solver picks up the curvature automatically:
    /// [`construct`](crate::solver::backward_euler) detects midsides moved off
    /// the midpoints and switches those elements to the per-Gauss-point
    /// isoparametric Jacobian; an identity `project` leaves every element
    /// straight-edged and byte-identical to the un-curved mesh.
    ///
    /// This is the geometry *carrier* only. Deciding WHERE a boundary midside
    /// belongs — projecting onto a rigid `Sdf`, boundary-only selection,
    /// inverted-element guards — is a separate mesher concern; here the caller
    /// supplies the map (the identity for any midside it wants left straight).
    #[must_use]
    pub fn with_curved_midsides(mut self, project: impl Fn(Vec3) -> Vec3) -> Self {
        for p in &mut self.positions[self.n_corners..] {
            *p = project(*p);
        }
        self
    }

    /// Move the named midside nodes toward caller-supplied targets, backing each move off
    /// just far enough to keep every incident element's rest Jacobian above a fraction
    /// `quality_floor` of its original value **everywhere in that element** — so no element
    /// inverts or collapses to a sliver.
    ///
    /// `moves` lists `(midside, target)` pairs. This is the quadratic companion to
    /// [`SdfMeshedTetMesh::with_projected_nodes`](crate::SdfMeshedTetMesh::with_projected_nodes)
    /// and the *intelligent-caller* companion to
    /// [`Self::with_sdf_projected_boundary`], differing from the latter in the one way a
    /// bonded anatomical surface needs:
    ///
    /// - **the caller supplies explicit targets**, so the projection can honour a direction
    ///   or anatomy gate this layer knows nothing about (which of two candidate surfaces, an
    ///   alignment test, a subset of the boundary left deliberately straight) rather than
    ///   projecting every boundary midside onto one [`Sdf`].
    ///
    /// ⚠ That is now the ONLY difference. An earlier revision of this list gave a second —
    /// that this method "is checked at eight sample points" while the sibling certifies,
    /// calling it "a deficit here, not a feature". It was, and it was fixed: both now hold
    /// the same bar by proof over the whole element ([`certify_rest`]), and both take a
    /// caller-supplied `quality_floor` and hold a *relative* floor rather than a bare
    /// `detJ > 0` — a bare `detJ > 0` bisects each backed-off node onto the `detJ → 0⁺`
    /// degeneracy boundary, manufacturing slivers exactly where the move was largest.
    ///
    /// For each move the full target is tried first; if it would drop an incident element
    /// below the floor **anywhere in that element**, the node is bisected back along the segment
    /// `straight → target` to the furthest point that keeps every incident element above the
    /// floor. The original position (`t = 0`) is feasible for `quality_floor < 1` whenever the
    /// input element is itself certified, so in the worst case a node simply stays put.
    /// Nodes are swept in ascending `VertexId` order, so the result is deterministic.
    /// The reference `detJ_rest` per element is captured once, from `self`, before any node
    /// moves — so curving several midsides of the same element still measures each against that
    /// element's original, healthy geometry.
    ///
    /// ⚠ That positivity proviso is exact rather than pedantic: `d ≥ floor·o` at `t = 0`
    /// reduces to `o·(1 − floor) ≥ 0`, i.e. to `o ≥ 0`. It holds unconditionally on the
    /// intended input — a [`Self::from_tet4`] mesh is straight, so its map is affine and
    /// all twenty Bernstein coefficients equal the same `6·V` of a positive-volume tet.
    ///
    /// ⚠⚠ **An element that arrives already inverted (`o ≤ 0`) is IMMOVABLE**, and the guard
    /// that makes it so is explicit rather than emergent. A relative floor is only a quality
    /// floor while its reference is healthy: for `o < 0` the bar `floor·o` is *less* negative
    /// than `o` itself, so the comparison inverts into "stay above a more-inverted number".
    /// Bisection would still find `t = 0` infeasible and leave the node alone, but the **fast
    /// path** — which tries the full target first — would accept any placement merely
    /// less-inverted than `floor·o`. Measured before the guard existed: a full target accepted
    /// on a pre-folded element, leaving it inverted, and a separate search found an accepted
    /// move that degraded a sample point which had arrived *healthy* by 94.5 %. That guard
    /// now lives inside [`certify_rest`], which refuses an invalid reference outright rather
    /// than leaving each caller to remember the conjunct; it is inert on every in-tree path,
    /// since each enriches a positive-volume Tet4 mesh. Pinned by
    /// `an_already_inverted_element_is_not_moved_at_all`.
    ///
    /// ⚠⚠ **A non-finite target is rejected without corrupting the node it rejects.** Every
    /// guard already handled `NaN`/`±∞` correctly — the fast path and all `BISECT_ITERS` probes
    /// reject them — but the final write then computed `straight + delta·lo` with `lo == 0` and
    /// a non-finite `delta`, and `NaN · 0.0` is `NaN`. The rejection path wrote a `NaN`
    /// coordinate into the mesh. It now writes the straight position itself on `lo == 0`.
    /// Pinned by `a_non_finite_target_is_rejected_without_poisoning_the_node`.
    ///
    /// # Validity is certified, not sampled
    ///
    /// A placement is admissible only where [`certify_rest`] **proves**
    /// `det J ≥ quality_floor · det J_original` over the element's whole volume, against
    /// [`ValidityBar::RelativeFloor`]. A failed proof is inadmissible just as a refutation is:
    /// absence of a proof is not a proof.
    ///
    /// # ⚠⚠ Why sampling was abandoned rather than widened
    ///
    /// This guard sampled four Gauss points, then eight (adding the four reference corners),
    /// and each step was forced by a measurement rather than by reasoning:
    ///
    /// - The four-point rule was claimed to stop "a corner of the element folding over".
    ///   **False, measured on the shipped anatomy**: the conformed L4–L5 disc carried
    ///   **18 of 6256 elements folded at a reference corner** (worst normalised −0.856), every
    ///   one invisible to it. Every Stroud point is strictly interior (barycentric weight
    ///   0.5854 on the nearest vertex), so no combination of them bounds the corner region.
    /// - The eight-point rule then read clean on that disc — and **still missed 5 folded
    ///   elements on the lofted disc, the worst at −1.09 normalised**, while reporting 0 folded
    ///   corners and a worst corner ratio of exactly `+0.400000`. A clean bill of health on a
    ///   mesh containing an element inverted past its own straight volume.
    ///
    /// That is not a bad choice of points. `det J` is a **cubic** in the parametric
    /// coordinates, so it is free to dip between any finite set of samples, and no larger set
    /// closes the gap in principle — only on geometry that has been censused, which is an
    /// argument that has to be re-made for every new mesh. The certificate does not.
    ///
    /// # ⚠ The floor is not redundant now that the bar is exact
    ///
    /// **The sampling rule did not merely miss those folds — it produced them.** The bisection
    /// walks each node to the furthest feasible blend, so a node whose target is infeasible
    /// lands *exactly on* the acceptance boundary; twelve of the original eighteen sat at a
    /// Gauss ratio of precisely `quality_floor`. Exactness does not change that: the search
    /// still lands on whatever bar it is given, and a bare `det J > 0` bar is the
    /// `det J → 0⁺` degeneracy boundary. Holding a fraction of the element's *original*
    /// quality is what gives the search a bar worth landing on.
    ///
    /// Vertices not named in `moves` are untouched, and the topology (connectivity, boundary
    /// faces, materials, interface flags) is unchanged. [`QualityMetrics`] are deliberately
    /// **not** recomputed: they are four-corner quantities (`quality::compute_metrics` reads
    /// `tet_vertices` only) and corners never move here, so recomputing them would be a
    /// no-op. That is also why [`Mesh::quality`] cannot serve as this method's validity
    /// oracle — it is structurally blind to midside-induced degeneracy. ⚠ Nor does
    /// `Element::rest_jacobian_dets`, which an earlier revision named as "the oracle that is
    /// not": it samples the four Gauss points, which is the rule this method had to abandon.
    /// [`certify_rest`] is the oracle.
    ///
    /// # Panics
    ///
    /// Panics if `quality_floor` is not in `[0, 1)` — a floor `≥ 1` would reject the original
    /// mesh and a negative floor is meaningless — if a move names a vertex out of range, or
    /// if a move names a **corner** (`VertexId < n_corners`). The corner case is rejected
    /// rather than honoured: moving a corner while its midsides stay at their old positions
    /// silently curves every incident element, which is a different (and much riskier)
    /// operation than curving a surface. Conform corners *before* enrichment, with
    /// [`SdfMeshedTetMesh::with_projected_nodes`](crate::SdfMeshedTetMesh::with_projected_nodes).
    #[must_use]
    pub fn with_projected_midsides(
        mut self,
        moves: &[(VertexId, Vec3)],
        quality_floor: f64,
    ) -> Self {
        /// Bisection steps for the back-off (~`2⁻⁴⁰` blend resolution).
        const BISECT_ITERS: usize = 40;

        assert!(
            (0.0..1.0).contains(&quality_floor),
            "quality_floor must be in [0, 1); got {quality_floor}"
        );
        for &(v, _) in moves {
            assert!(
                (v as usize) >= self.n_corners,
                "with_projected_midsides moves midside nodes only, but {v} is a corner \
                 (< n_corners {}) — conform corners before enrichment, with \
                 SdfMeshedTetMesh::with_projected_nodes",
                self.n_corners,
            );
            assert!(
                (v as usize) < self.positions.len(),
                "move names vertex {v} but the mesh has {} vertices",
                self.positions.len(),
            );
        }
        if moves.is_empty() {
            return self;
        }

        let to_project: HashSet<VertexId> = moves.iter().map(|&(v, _)| v).collect();
        // Incident tets per moved midside: validity is an element property, so a moved node
        // must keep every element that references it above the floor.
        let mut incident: HashMap<VertexId, Vec<usize>> = HashMap::new();
        for (ti, t) in self.tets.iter().enumerate() {
            for &v in &t[4..10] {
                if to_project.contains(&v) {
                    incident.entry(v).or_default().push(ti);
                }
            }
        }

        let tets = &self.tets;
        let nodes_of = |positions: &[Vec3], ti: usize| -> SMatrix<f64, 10, 3> {
            SMatrix::<f64, 10, 3>::from_fn(|a, k| positions[tets[ti][a] as usize][k])
        };

        // `tets` is borrowed above, so take `positions` out to mutate it in place through the
        // sweep (disjoint state), and put it back after.
        let mut positions = std::mem::take(&mut self.positions);

        // Reference geometry per incident element, captured from the ORIGINAL mesh before any
        // node moves — the healthy state each back-off is measured against. Capturing it once
        // is what stops a sequence of individually-admissible moves ratcheting an element down
        // without any single step failing.
        let mut original: HashMap<usize, SMatrix<f64, 10, 3>> = HashMap::new();
        for tis in incident.values() {
            for &ti in tis {
                original
                    .entry(ti)
                    .or_insert_with(|| nodes_of(&positions, ti));
            }
        }

        // A placement is admissible only where it is PROVEN to hold every incident element
        // above the floor over that element's whole volume — `det J ≥ quality_floor · det
        // J_original` everywhere, not at samples. `is_certified()` reads `false` for a failed
        // proof as well as for a refutation, which is the fail-closed reading.
        //
        // ⚠ The `o > 0` conjunct this predicate used to carry is now inside [`certify_rest`],
        // which refuses an invalid reference outright: a *relative* floor is only a quality
        // floor while the geometry it is relative to is healthy, since for `o < 0` the bar
        // `quality_floor · o` is LESS negative than `o` itself and the comparison silently
        // inverts into "stay above a more-inverted number". Measured before that guard existed,
        // it accepted a full target that degraded a *healthy* sample point by 94.5 % on a
        // pre-folded element.
        let incident_ok = |positions: &[Vec3], tis: &[usize]| -> bool {
            tis.iter().all(|&ti| {
                certify_rest(
                    &nodes_of(positions, ti),
                    ValidityBar::RelativeFloor {
                        original: &original[&ti],
                        floor: quality_floor,
                    },
                )
                .is_certified()
            })
        };

        // Deterministic sweep in ascending VertexId order.
        let mut sorted = moves.to_vec();
        sorted.sort_by_key(|&(v, _)| v);
        for (v, target) in sorted {
            let Some(tis) = incident.get(&v) else {
                // Unreachable for a well-formed Tet10Mesh (every midside is referenced by the
                // tet that created it), but a midside of no element has nothing to keep valid.
                continue;
            };
            let vi = v as usize;
            let straight = positions[vi];
            let delta = target - straight;
            // Fast path: the full target keeps every incident element above the floor.
            positions[vi] = target;
            if incident_ok(&positions, tis) {
                continue;
            }
            // Back off: largest blend `t ∈ [0, 1]` with `straight + t·delta` valid. `t = 0`
            // (straight) is feasible whenever the element arrived healthy, so `lo` stays a
            // valid lower bound throughout.
            let mut lo = 0.0_f64;
            let mut hi = 1.0_f64;
            for _ in 0..BISECT_ITERS {
                let t = 0.5 * (lo + hi);
                positions[vi] = straight + delta * t;
                if incident_ok(&positions, tis) {
                    lo = t;
                } else {
                    hi = t;
                }
            }
            // ⚠ `lo == 0.0` is written as the STRAIGHT position, not as `straight + delta·0`.
            // The two are not the same float: a non-finite `target` makes `delta` non-finite,
            // and `NaN · 0.0` is `NaN`, so the arithmetic form writes a NaN coordinate into the
            // mesh on the very path that exists to reject that target. Every guard above
            // behaves correctly — the fast path and all `BISECT_ITERS` probes reject it, which
            // is exactly why `lo` is still 0 — and then the rejection itself corrupted the
            // node. Measured before this line existed: one non-finite vertex and two elements
            // with non-finite `detJ` from a single `f64::NAN` target.
            positions[vi] = if lo == 0.0 {
                straight
            } else {
                straight + delta * lo
            };
        }
        self.positions = positions;
        self
    }

    /// Move the boundary midside nodes onto the true rigid surface `sdf` so the
    /// [`Tet10`](crate::element::Tet10) element integrates over the real curved
    /// geometry rather than the inscribed facet chords — the SDF-projection
    /// mesher rung of "exact geometry IS the exact physics". The intelligent
    /// counterpart of [`with_curved_midsides`](Self::with_curved_midsides),
    /// which takes a raw closure.
    ///
    /// # What moves
    ///
    /// Only the midside nodes that lie on the mesh boundary — the trailing
    /// three slots of every [`Mesh::boundary_faces6`] face — are candidates.
    /// Every interior midside and every corner stays exactly where enrichment
    /// (and, upstream, the stuffing mesher) placed it, so this touches only the
    /// surface curvature. Corners are left inscribed: a fully consistent
    /// corner-and-midside projection reshapes the whole boundary layer and
    /// carries far higher inversion risk, so it is a separate, later rung.
    ///
    /// # Projection and inversion back-off
    ///
    /// Each candidate is projected onto `sdf` with
    /// [`project_point_onto_sdf`]. A projected move smaller than a snap
    /// tolerance (larger than the Newton residual, far below any real curvature
    /// displacement) leaves the node exactly at its straight midpoint, so a
    /// boundary that already lies on — or within that tolerance of — the
    /// surface keeps the byte-identical affine fast path (the solver's
    /// `element_is_straight` bit-exact test). Otherwise the node is placed as
    /// far along the segment `straight → projected` as keeps every incident
    /// element **certified** above `quality_floor` — see below.
    /// Nodes are swept in ascending `VertexId` order, so the
    /// result is deterministic. A projection that fails to converge onto the
    /// surface (a gradient singularity, or a point too far away) also leaves
    /// the node straight.
    ///
    /// # The back-off is certified, not sampled
    ///
    /// Validity here is [`certify_rest`] against
    /// [`ValidityBar::RelativeFloor`]: a placement is admissible only when
    /// `det J ≥ quality_floor · det J_original` is *proven* over the whole
    /// element, and inadmissible otherwise — including when the proof merely
    /// fails, which is the fail-closed reading. `det J` is a cubic in the
    /// parametric coordinates, so no finite set of sample points could have
    /// established this.
    ///
    /// ⚠⚠ **This method used to sample four Gauss points and claim the result
    /// was a valid mesh. It was not, and the gap was measured on this crate's
    /// own canonical fixture** — censusing `straight_sphere_tet10()` before and
    /// after projection onto `body_sdf()`:
    ///
    /// ```text
    /// input     : 624 tets | corner-folded 0 | worst corner ratio  1.000000
    /// projected : 624 tets | corner-folded 8 | worst corner ratio -0.051117
    /// ```
    ///
    /// All eight folded elements kept **every Gauss point positive** (best of
    /// the folded read +0.309), which is why the old gate passed: it sampled
    /// the same four interior Stroud points the back-off did. The four-point
    /// rule cannot see a fold confined to a corner region.
    ///
    /// # ⚠ Why the floor, and not simply `det J > 0`
    ///
    /// Exactness alone would have made this *worse*. The bisection walks each
    /// node to the furthest feasible blend, so whatever bar it is given, it
    /// lands on it — and a bare positivity bar is the `det J → 0⁺` boundary.
    /// A sound positivity test would therefore have replaced eight folded
    /// elements with a set of exactly-degenerate ones, which is the defect
    /// [`Self::with_projected_midsides`] was fixed for in the same measurement
    /// (twelve of its eighteen folded elements sat at a ratio of precisely its
    /// `quality_floor`). Holding a *fraction of the original quality* gives the
    /// search a bar worth landing on. The two projectors now take the same
    /// argument and mean the same thing by it.
    ///
    /// # Precondition
    ///
    /// Assumes the input elements are positively oriented (as every in-tree
    /// mesher produces). A *pre-inverted* input element is now detected rather
    /// than silently used as its own quality reference — [`certify_rest`]
    /// refuses an invalid `original`, so no blend is feasible and the node
    /// stays straight.
    ///
    /// # Panics
    ///
    /// Panics if `quality_floor` is not in `[0, 1)` — a floor `≥ 1` would
    /// reject the unmoved mesh and a negative floor is meaningless.
    #[must_use]
    pub fn with_sdf_projected_boundary(mut self, sdf: &dyn Sdf, quality_floor: f64) -> Self {
        /// Newton convergence tolerance for the surface projection (metres).
        const PROJECT_TOL: f64 = 1e-12;
        /// Newton iteration cap; a node that fails to converge stays straight.
        const PROJECT_ITERS: usize = 32;
        /// A projected move below this keeps the node exactly straight (above
        /// the Newton residual, below any real curvature displacement).
        const SNAP: f64 = 1e-10;
        /// Bisection steps for the back-off (~`2⁻⁴⁰` blend resolution).
        const BISECT_ITERS: usize = 40;

        assert!(
            (0.0..1.0).contains(&quality_floor),
            "quality_floor must be in [0, 1); got {quality_floor}"
        );

        // Boundary midside VertexIds (trailing three slots of each 6-node
        // face), deduplicated and sorted for a deterministic sweep.
        let mut boundary: Vec<VertexId> = self
            .boundary_faces6
            .iter()
            .flat_map(|f| [f[3], f[4], f[5]])
            .collect();
        boundary.sort_unstable();
        boundary.dedup();
        let boundary_set: HashSet<VertexId> = boundary.iter().copied().collect();

        // Incident tets per boundary midside: validity is an element property,
        // so a moved node must keep every tet that references it non-inverted.
        let mut incident: HashMap<VertexId, Vec<usize>> = HashMap::new();
        for (ti, t) in self.tets.iter().enumerate() {
            for &v in &t[4..10] {
                if boundary_set.contains(&v) {
                    incident.entry(v).or_default().push(ti);
                }
            }
        }

        let tets = &self.tets;
        let nodes_of = |positions: &[Vec3], ti: usize| -> SMatrix<f64, 10, 3> {
            SMatrix::<f64, 10, 3>::from_fn(|a, k| positions[tets[ti][a] as usize][k])
        };

        // `tets`/`incident` borrow disjoint state, so take `positions` out to
        // mutate it in place through the sweep.
        let mut positions = std::mem::take(&mut self.positions);

        // The geometry each back-off is measured against, captured from the
        // ORIGINAL mesh before any node moves — not from the in-progress one,
        // which would let a sequence of individually-admissible moves ratchet
        // an element down without any single step failing.
        let mut original: HashMap<usize, SMatrix<f64, 10, 3>> = HashMap::new();
        for tis in incident.values() {
            for &ti in tis {
                original
                    .entry(ti)
                    .or_insert_with(|| nodes_of(&positions, ti));
            }
        }

        // A placement is admissible only where it is PROVEN to hold every
        // incident element above the floor over the element's whole volume.
        // `is_certified()` reads `false` for a failed proof as well as for a
        // refutation, which is the fail-closed reading — absence of a proof is
        // not a proof.
        let incident_valid = |positions: &[Vec3], m_tets: &[usize]| -> bool {
            m_tets.iter().all(|&ti| {
                certify_rest(
                    &nodes_of(positions, ti),
                    ValidityBar::RelativeFloor {
                        original: &original[&ti],
                        floor: quality_floor,
                    },
                )
                .is_certified()
            })
        };
        for m in boundary {
            let Some(m_tets) = incident.get(&m) else {
                // Unreachable for a well-formed Tet10Mesh: a boundary midside
                // is always referenced by the tet whose face carries it.
                continue;
            };
            let mi = m as usize;
            let straight = positions[mi];
            let projected = project_point_onto_sdf(sdf, straight, PROJECT_TOL, PROJECT_ITERS);
            if sdf.eval(Point3::from(projected)).abs() > PROJECT_TOL {
                continue; // did not reach the surface — leave straight
            }
            let delta = projected - straight;
            if delta.norm() < SNAP {
                continue; // already on the surface — keep the affine fast path
            }
            // Fast path: the full projection keeps every incident element valid.
            positions[mi] = projected;
            if incident_valid(&positions, m_tets) {
                continue;
            }
            // Back off: largest blend `t ∈ [0, 1]` with `straight + t·delta`
            // admissible.
            //
            // `t = 0` is feasible by induction, which is what makes `lo` a
            // valid lower bound throughout: the all-straight mesh certifies
            // trivially (`detJ_c = detJ_o`, so the bar reads
            // `(1 − floor)·detJ_o > 0`), and every placement this loop accepts
            // leaves each incident element certified. A later node of the same
            // element therefore starts from a state that already clears the
            // floor — the sweep never has to reason about a partially-moved
            // element being worse than its own reference.
            let mut lo = 0.0_f64;
            let mut hi = 1.0_f64;
            for _ in 0..BISECT_ITERS {
                let t = 0.5 * (lo + hi);
                positions[mi] = straight + delta * t;
                if incident_valid(&positions, m_tets) {
                    lo = t;
                } else {
                    hi = t;
                }
            }
            // ⚠ `lo == 0.0` writes the STRAIGHT position, not `straight + delta·0`. The two
            // are not the same float: a non-finite projection makes `delta` non-finite, and
            // `NaN · 0.0` is `NaN`, so the arithmetic form writes a NaN coordinate into the
            // mesh on the very path that exists to reject that projection. The surface and
            // snap guards above do not stop it either — both compare with `>` / `<`, and
            // every comparison against NaN is false, so a NaN projection falls straight
            // through to here. Same defect and same fix as the sibling
            // [`Self::with_projected_midsides`].
            positions[mi] = if lo == 0.0 {
                straight
            } else {
                straight + delta * lo
            };
        }
        self.positions = positions;
        self
    }
}

impl<M: Material + Clone> Mesh<M> for Tet10Mesh<M> {
    fn n_tets(&self) -> usize {
        self.tets.len()
    }

    fn n_vertices(&self) -> usize {
        self.positions.len()
    }

    fn tet_vertices(&self, tet: TetId) -> [VertexId; 4] {
        let t = &self.tets[tet as usize];
        [t[0], t[1], t[2], t[3]]
    }

    fn tet_midside_nodes(&self, tet: TetId) -> Option<[VertexId; 6]> {
        let t = &self.tets[tet as usize];
        Some([t[4], t[5], t[6], t[7], t[8], t[9]])
    }

    fn positions(&self) -> &[Vec3] {
        &self.positions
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

    fn boundary_faces6(&self) -> Option<&[[VertexId; 6]]> {
        Some(&self.boundary_faces6)
    }

    // Mirror of `HandBuiltTetMesh::equals_structurally`: same vertex count,
    // same tet count, same per-tet corner indices, and same per-tet midside
    // connectivity. Positions are excluded — those are the change-detection
    // signal, not structural identity (Ch 00 §02 mesh claim 3). Comparing
    // `tet_midside_nodes` explicitly guarantees symmetry across all `Mesh`
    // impls, including a linear `ImportedTetMesh` carrying unreferenced
    // vertices of the same vertex count.
    //
    // `as TetId` cast is the Mesh-trait API tax, as in `from_tet4` above.
    #[allow(clippy::cast_possible_truncation)]
    fn equals_structurally(&self, other: &dyn Mesh<M>) -> bool {
        if self.n_tets() != other.n_tets() {
            return false;
        }
        if self.n_vertices() != other.n_vertices() {
            return false;
        }
        for tet_id in 0..self.n_tets() as TetId {
            if self.tet_vertices(tet_id) != other.tet_vertices(tet_id)
                || self.tet_midside_nodes(tet_id) != other.tet_midside_nodes(tet_id)
            {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    // `as TetId` casts on these small hand-built meshes are trivially in
    // range — same Mesh-trait API tax as the impl above.
    #![allow(clippy::cast_possible_truncation)]
    // `.expect()` on the midside channel surfaces a `Tet10Mesh` contract
    // violation (it must return `Some`) as a test failure — matching the
    // crate's integration-test convention (e.g. `contact_passthrough.rs`).
    #![allow(clippy::expect_used)]

    use super::*;
    use crate::element::{Element, TET10_EDGE_NODES, Tet10};

    /// The four **reference corners** of the parametric simplex — `ξ` at the tet's vertices.
    ///
    /// ⚠ Test-only. Production no longer samples anything: both projectors certify over the
    /// whole element via `certify_rest`. These survive because the sampling helpers below are
    /// still useful as an INDEPENDENT readout — a spot value the certifier does not compute —
    /// and because several gates state their expectations in terms of the eight points the
    /// guard historically used.
    const REFERENCE_CORNERS: [Vec3; 4] = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    use crate::material::MaterialField;
    use crate::mesh::{HandBuiltTetMesh, SingleTetMesh};
    use crate::sdf_bridge::{SphereSdf, project_point_onto_sdf};
    use std::collections::BTreeSet;

    fn canonical_field() -> MaterialField {
        MaterialField::uniform(1.0e5, 4.0e5)
    }

    /// Corners + positions preserved verbatim, midsides appended after them.
    #[test]
    fn from_tet4_preserves_corners_and_appends_midsides() {
        let tet4 = HandBuiltTetMesh::two_tet_shared_face(&canonical_field());
        let tet10 = Tet10Mesh::from_tet4(&tet4);

        // Corner id-space unchanged.
        assert_eq!(tet10.n_corners(), tet4.n_vertices());
        assert_eq!(
            &tet10.positions()[..tet4.n_vertices()],
            tet4.positions(),
            "corner positions must be bit-identical to the source",
        );
        // Two tets sharing a face → 6 corner edges each, 3 shared (the
        // face's edges) → 6 + 6 - 3 = 9 unique midsides appended after the
        // 5 corners.
        assert_eq!(tet10.n_vertices(), 5 + 9);
        assert_eq!(tet10.n_tets(), tet4.n_tets());

        for tet_id in 0..tet10.n_tets() as TetId {
            assert_eq!(
                tet10.tet_vertices(tet_id),
                tet4.tet_vertices(tet_id),
                "tet_vertices must still return the four corners",
            );
            let mids = tet10
                .tet_midside_nodes(tet_id)
                .expect("Tet10Mesh surfaces the midside channel");
            for m in mids {
                assert!(
                    (m as usize) >= tet10.n_corners(),
                    "midside id {m} must be >= n_corners {}",
                    tet10.n_corners(),
                );
            }
        }
    }

    /// Mesh-level ordering detector: midside channel slot `i` is the midpoint
    /// of corner edge `TET10_EDGE_NODES[i]`. Mirrors the producer's
    /// `local_slots_match_canonical_table`, one layer up.
    #[test]
    fn tet_midside_nodes_match_canonical_table() {
        let tet4 = HandBuiltTetMesh::two_tet_shared_face(&canonical_field());
        let tet10 = Tet10Mesh::from_tet4(&tet4);
        let positions = tet10.positions();

        for tet_id in 0..tet10.n_tets() as TetId {
            let corners = tet10.tet_vertices(tet_id);
            let mids = tet10.tet_midside_nodes(tet_id).expect("midside channel");
            for (i, &(a, b)) in TET10_EDGE_NODES.iter().enumerate() {
                let expected =
                    (positions[corners[a] as usize] + positions[corners[b] as usize]) * 0.5;
                let got = positions[mids[i] as usize];
                assert!(
                    (got - expected).norm() < 1e-15,
                    "tet {tet_id} midside slot {i} (edge {a}-{b}): got {got:?}, \
                     expected {expected:?}",
                );
            }
        }
    }

    /// The four corner-derived caches are copied verbatim from the source.
    #[test]
    fn corner_caches_copied_from_source() {
        let tet4 = HandBuiltTetMesh::two_tet_shared_face(&canonical_field());
        let tet10 = Tet10Mesh::from_tet4(&tet4);

        // Per-tet caches keep their length (n_tets is unchanged).
        assert_eq!(tet10.materials().len(), tet4.materials().len());
        assert_eq!(tet10.interface_flags(), tet4.interface_flags());
        // The three-node `boundary_faces` stay corner-only, bit-identical to
        // the source (the six-node faces live in the separate `boundary_faces6`
        // cache — see `boundary_faces6_corner_triples_match_boundary_faces`).
        assert_eq!(tet10.boundary_faces(), tet4.boundary_faces());
        assert_eq!(tet10.quality().signed_volume, tet4.quality().signed_volume,);
    }

    /// A linear mesh returns `None` from the additive channel (the default),
    /// so it stays a pure Tet4 storage surface.
    #[test]
    fn linear_mesh_has_no_midside_channel() {
        let tet4 = HandBuiltTetMesh::two_tet_shared_face(&canonical_field());
        for tet_id in 0..tet4.n_tets() as TetId {
            assert_eq!(tet4.tet_midside_nodes(tet_id), None);
        }
        // A linear mesh also exposes no six-node boundary faces.
        assert!(tet4.boundary_faces6().is_none());
    }

    /// `with_curved_midsides` remaps only the midside positions (indices
    /// `>= n_corners`), leaving corners and connectivity untouched, and a
    /// shared midside moves exactly once (conforming preserved).
    #[test]
    fn with_curved_midsides_moves_only_midsides() {
        let tet4 = HandBuiltTetMesh::two_tet_shared_face(&canonical_field());
        let straight = Tet10Mesh::from_tet4(&tet4);
        let n_corners = straight.n_corners();
        let corners_before: Vec<Vec3> = straight.positions()[..n_corners].to_vec();

        // A deterministic non-identity map (push every point out along +z).
        let curved = straight
            .clone()
            .with_curved_midsides(|p| p + Vec3::new(0.0, 0.0, 0.1));

        // Corners are byte-identical; connectivity unchanged.
        assert_eq!(&curved.positions()[..n_corners], &corners_before[..]);
        assert_eq!(curved.n_vertices(), straight.n_vertices());
        for tet_id in 0..curved.n_tets() as TetId {
            assert_eq!(curved.tet_vertices(tet_id), straight.tet_vertices(tet_id));
            assert_eq!(
                curved.tet_midside_nodes(tet_id),
                straight.tet_midside_nodes(tet_id),
                "connectivity (node ids) must be unchanged — only positions move",
            );
        }
        // Every midside moved by exactly the map (once, even if shared).
        for (before, after) in straight.positions()[n_corners..]
            .iter()
            .zip(&curved.positions()[n_corners..])
        {
            assert_eq!(*after, before + Vec3::new(0.0, 0.0, 0.1));
        }
        // The identity map is a genuine no-op (byte-identical positions).
        let noop = straight.clone().with_curved_midsides(|p| p);
        assert_eq!(noop.positions(), straight.positions());
    }

    // --- with_sdf_projected_boundary: the SDF-projection mesher rung ---

    /// Quality floor these unit fixtures project at.
    ///
    /// Matched to `LAYERED_SPHERE_CONFORM_QUALITY_FLOOR`, the value swept on
    /// the canonical layered sphere in `tests/tet10_exact_validity.rs`, so the
    /// small hand-built meshes here exercise the bar the real geometry ships
    /// at rather than a second number nobody measured.
    const TEST_QUALITY_FLOOR: f64 = 0.2;

    /// A single reference tet enriched to Tet10: all four faces are boundary,
    /// so all six midsides are boundary candidates — a fully-controlled fixture
    /// for the projection and its inversion back-off.
    fn single_tet10() -> Tet10Mesh {
        Tet10Mesh::from_tet4(&SingleTetMesh::new(&canonical_field()))
    }

    /// Projecting onto an SDF moves only boundary midsides: every corner and
    /// every INTERIOR midside stays bit-identical. This is the topological
    /// boundary-selection guarantee — the element rung's false "degradation"
    /// came from a projector that also snapped interior midsides.
    #[test]
    fn projection_leaves_corners_and_interior_midsides_bit_identical() {
        let cube4 = HandBuiltTetMesh::uniform_block(2, 0.1, &canonical_field());
        let straight = Tet10Mesh::from_tet4(&cube4);
        let n_corners = straight.n_corners();

        let boundary: HashSet<VertexId> = straight
            .boundary_faces6()
            .expect("6-node faces")
            .iter()
            .flat_map(|f| [f[3], f[4], f[5]])
            .collect();

        // A sphere the inscribed boundary midsides do not already lie on, so
        // the projection genuinely moves them.
        let curved = straight
            .clone()
            .with_sdf_projected_boundary(&SphereSdf { radius: 0.12 }, TEST_QUALITY_FLOOR);

        assert_eq!(
            &curved.positions()[..n_corners],
            &straight.positions()[..n_corners],
            "corners must never move",
        );
        let mut moved = 0usize;
        for v in n_corners..straight.n_vertices() {
            assert!(
                curved.positions()[v].iter().all(|c| c.is_finite()),
                "curved midside {v} position is non-finite: {:?}",
                curved.positions()[v],
            );
            if boundary.contains(&(v as VertexId)) {
                if curved.positions()[v] != straight.positions()[v] {
                    moved += 1;
                }
            } else {
                assert_eq!(
                    curved.positions()[v],
                    straight.positions()[v],
                    "interior midside {v} must not move",
                );
            }
        }
        assert!(moved > 0, "the projection must move some boundary midside");
    }

    /// A boundary midside *exactly* on the surface is returned unchanged — the
    /// projector converges on its first iteration (`|eval| ≤ tol`) and returns
    /// the input bit-for-bit, so the node keeps the affine fast path. (This is
    /// projector idempotence; the SNAP skip's own teeth are in
    /// [`snap_back_keeps_a_near_surface_midside_exactly_straight`].)
    #[test]
    fn on_surface_boundary_midside_is_left_straight() {
        let straight = single_tet10();
        let before = straight.positions().to_vec();
        // The reference tet's edge-`(0,i)` midsides sit at radius 0.05 from the
        // origin, so a sphere of that radius already contains them.
        let curved =
            straight.with_sdf_projected_boundary(&SphereSdf { radius: 0.05 }, TEST_QUALITY_FLOOR);
        let mut snapped = 0usize;
        for (v, p) in before.iter().enumerate() {
            if (p.norm() - 0.05).abs() < 1e-12 {
                assert_eq!(
                    curved.positions()[v],
                    *p,
                    "an on-surface midside must be left straight (node {v})",
                );
                snapped += 1;
            }
        }
        assert!(
            snapped >= 3,
            "expected the three origin-edge midsides to snap"
        );
    }

    /// The SNAP skip has teeth only for a midside that is *near but not within
    /// the Newton tolerance* of the surface: the projector then takes a real
    /// step (larger than `PROJECT_TOL = 1e-12`) that SNAP (`1e-10`) must
    /// nonetheless discard to preserve the affine fast path. A sphere whose
    /// radius sits `5e-11` outside the origin-edge midsides (radius `0.05`)
    /// puts them in exactly that band: the projector would move them `~5e-11`,
    /// and SNAP must leave them bit-for-bit straight. Removing the SNAP skip
    /// fails this (the nodes then move `~5e-11`); the idempotence test above
    /// would not, because there the move is below `PROJECT_TOL`.
    #[test]
    fn snap_back_keeps_a_near_surface_midside_exactly_straight() {
        let straight = single_tet10();
        let before = straight.positions().to_vec();
        // 5e-11 is between PROJECT_TOL (1e-12) and SNAP (1e-10).
        let curved = straight.with_sdf_projected_boundary(
            &SphereSdf {
                radius: 0.05 + 5e-11,
            },
            TEST_QUALITY_FLOOR,
        );
        let mut checked = 0usize;
        for (v, p) in before.iter().enumerate() {
            if (p.norm() - 0.05).abs() < 1e-12 {
                assert_eq!(
                    curved.positions()[v],
                    *p,
                    "a within-SNAP midside must stay bit-for-bit straight (node {v})",
                );
                checked += 1;
            }
        }
        assert!(
            checked >= 3,
            "expected the three origin-edge midsides in band"
        );
    }

    /// The inversion back-off keeps the mesh valid even when a full projection
    /// would grossly invert an element, and it genuinely engages (a node ends
    /// short of its projected target, still on the straight→target segment).
    #[test]
    fn inversion_back_off_keeps_the_mesh_valid_and_engages() {
        let straight = single_tet10();
        let n_corners = straight.n_corners();
        let before = straight.positions().to_vec();
        // A sphere ten times the tet size: a full radial projection flings each
        // boundary midside far outside the tet, grossly inverting it.
        let sdf = SphereSdf { radius: 0.5 };
        let curved = straight.with_sdf_projected_boundary(&sdf, TEST_QUALITY_FLOOR);

        // 1. Every element is CERTIFIED valid over its whole volume — not
        //    merely positive at the four points the back-off used to sample,
        //    which is the check that let eight folded elements through on the
        //    canonical sphere.
        for t in 0..curved.n_tets() as TetId {
            let corners = curved.tet_vertices(t);
            let mids = curved.tet_midside_nodes(t).expect("midsides");
            let mut nodes = [Vec3::zeros(); 10];
            for (a, &c) in corners.iter().enumerate() {
                nodes[a] = curved.positions()[c as usize];
            }
            for (i, &m) in mids.iter().enumerate() {
                nodes[4 + i] = curved.positions()[m as usize];
            }
            let x_ref = SMatrix::<f64, 10, 3>::from_fn(|a, k| nodes[a][k]);
            assert!(
                certify_rest(&x_ref, ValidityBar::Positive).is_certified(),
                "tet {t} is not certified valid after back-off: {:?}",
                certify_rest(&x_ref, ValidityBar::Positive),
            );
        }

        // 2. Back-off engaged: at least one boundary midside ended short of its
        //    projected target, and every moved node stayed on the
        //    straight→target segment (never off it).
        let mut engaged = false;
        for (v, &s) in before.iter().enumerate().skip(n_corners) {
            let target = project_point_onto_sdf(&sdf, s, 1e-12, 32);
            let seg = target - s;
            let moved = curved.positions()[v] - s;
            assert!(
                moved.iter().all(|c| c.is_finite()),
                "node {v} displacement is non-finite: {moved:?}",
            );
            if seg.norm() < 1e-6 {
                continue; // no meaningful projection for this node
            }
            if moved.norm() < seg.norm() - 1e-9 {
                engaged = true;
            }
            if moved.norm() > 1e-12 {
                // Colinearity with the segment holds by construction (the code
                // places the node at `straight + delta·t`), so this cannot fail
                // for any output the current code produces — it is a guard
                // against a future refactor placing a backed-off node OFF the
                // straight→target ray, not independent evidence. The load-
                // bearing checks are the per-Gauss-point validity loop above
                // and the `engaged` flag below.
                let t = moved.dot(&seg) / seg.dot(&seg);
                assert!(
                    (moved - seg * t).norm() < 1e-9 * seg.norm(),
                    "node {v} left the straight→target segment",
                );
            }
        }
        assert!(engaged, "the aggressive projection must trigger back-off");
    }

    // --- with_projected_midsides: the caller-targeted, quality-floored rung ---

    /// Rest-Jacobian determinants of every element at eight points: the four Gauss points
    /// (`0..4`), then the four reference corners (`4..8`).
    ///
    /// ★ An **independent** readout, deliberately not the certifier. The projector holds
    /// its floor by proof over each element's whole volume ([`certify_rest`]), and these
    /// eight points are a strict subset of what that proof covers — so this can cross-check
    /// the proof without sharing its implementation, and can only ever agree with it. A
    /// disagreement would mean one of the two is wrong, which is the point of keeping a
    /// second route to the number.
    fn all_dets(mesh: &Tet10Mesh) -> Vec<[f64; 8]> {
        let element = Tet10;
        let corner_grads: [SMatrix<f64, 10, 3>; 4] =
            REFERENCE_CORNERS.map(|xi| element.shape_gradients(xi));
        (0..mesh.n_tets() as TetId)
            .map(|t| {
                let corners = mesh.tet_vertices(t);
                let mids = mesh.tet_midside_nodes(t).expect("midsides");
                let mut nodes = [Vec3::zeros(); 10];
                for (a, &c) in corners.iter().enumerate() {
                    nodes[a] = mesh.positions()[c as usize];
                }
                for (i, &m) in mids.iter().enumerate() {
                    nodes[4 + i] = mesh.positions()[m as usize];
                }
                let x_ref = SMatrix::<f64, 10, 3>::from_fn(|a, k| nodes[a][k]);
                let gauss = element.rest_jacobian_dets(&x_ref);
                let x_t = x_ref.transpose();
                std::array::from_fn(|i| {
                    if i < 4 {
                        gauss[i]
                    } else {
                        (x_t * corner_grads[i - 4]).determinant()
                    }
                })
            })
            .collect()
    }

    /// The worst `detJ / detJ_rest` over every element, restricted to the sample-point
    /// slots in `slots` — `0..4` for the Gauss points, `4..8` for the reference corners,
    /// `0..8` for the projector's full contract.
    fn worst_det_ratio_over(
        curved: &Tet10Mesh,
        straight: &Tet10Mesh,
        slots: std::ops::Range<usize>,
    ) -> f64 {
        // `f64::min` returns the OTHER operand on `NaN`, so the idiomatic fold would step over
        // a non-finite ratio — exactly what a degenerate straight element (`s[i] == 0`)
        // produces. The predicate this oracle verifies rejects non-finite determinants
        // explicitly; propagate here so the oracle is no weaker than its subject.
        all_dets(curved)
            .iter()
            .zip(all_dets(straight))
            .flat_map(|(c, s)| slots.clone().map(|i| c[i] / s[i]).collect::<Vec<_>>())
            .fold(f64::INFINITY, |m, x| {
                if m.is_nan() || x.is_nan() {
                    f64::NAN
                } else {
                    m.min(x)
                }
            })
    }

    /// The worst `detJ / detJ_rest` over every element and all eight sample points.
    ///
    /// ⚠ **Not** the quantity [`Tet10Mesh::with_projected_midsides`] promises — that is a
    /// bound over each element's whole volume. This is eight samples of it, so the promise
    /// implies this and not the reverse.
    fn worst_det_ratio(curved: &Tet10Mesh, straight: &Tet10Mesh) -> f64 {
        worst_det_ratio_over(curved, straight, 0..8)
    }

    /// A reachable target is delivered exactly, and nothing else moves: corners, unnamed
    /// midsides and the connectivity are all bit-identical.
    #[test]
    fn with_projected_midsides_moves_only_the_named_midsides() {
        let straight = single_tet10();
        let n_corners = straight.n_corners();
        let before = straight.positions().to_vec();

        // A small bulge on one midside — far below any inversion threshold, so the back-off
        // never engages and the node lands on its target bit-for-bit.
        let named = n_corners as VertexId;
        let target = before[named as usize] + Vec3::new(0.0, 0.0, 1.0e-4);
        let curved = straight
            .clone()
            .with_projected_midsides(&[(named, target)], 0.05);

        assert_eq!(
            curved.positions()[named as usize],
            target,
            "a feasible target must be delivered exactly (the coverage the FSU gate counts)",
        );
        for (v, p) in before.iter().enumerate() {
            if v as VertexId != named {
                assert_eq!(
                    curved.positions()[v],
                    *p,
                    "vertex {v} must not move — only the named midside does",
                );
            }
        }
        for t in 0..curved.n_tets() as TetId {
            assert_eq!(curved.tet_vertices(t), straight.tet_vertices(t));
            assert_eq!(
                curved.tet_midside_nodes(t),
                straight.tet_midside_nodes(t),
                "connectivity must be unchanged — only positions move",
            );
        }
        // An empty move list is a byte-identical no-op.
        let noop = straight.clone().with_projected_midsides(&[], 0.05);
        assert_eq!(noop.positions(), straight.positions());
    }

    /// The back-off engages on a grossly-inverting target and holds the quality floor at
    /// EVERY sample point — and the floor is what stops it, not slack: the worst
    /// determinant ratio lands just above `quality_floor`, where a bare `detJ > 0`
    /// predicate would have bisected onto the `detJ → 0⁺` degeneracy boundary instead.
    /// (⚠ An earlier revision called that "the `with_sdf_projected_boundary` rule". It is
    /// not: that method takes a `quality_floor` too, and holds a relative bar for the same
    /// reason this one does.)
    ///
    /// ★ **Which constraint binds is itself the measurement, and it moved.** While the
    /// acceptance test was Gauss-only, this fixture's worst Gauss ratio landed within a
    /// bisection sliver of the floor. With the reference corners added it is the CORNER
    /// that stops the bisection first, and the Gauss ratio settles well clear of the floor
    /// (0.3126 against a floor of 0.05 — six times it). Asserting on the Gauss ratio alone
    /// would now read as slack and mis-report the back-off as not binding, which is exactly
    /// what this test did when the corners went in. So it pins the *pair*: the full contract
    /// holds over all eight points, and the corner is the one sitting on the floor.
    #[test]
    fn with_projected_midsides_backs_off_to_the_quality_floor_not_to_degeneracy() {
        let floor = 0.05_f64;
        let cube4 = HandBuiltTetMesh::uniform_block(2, 0.1, &canonical_field());
        let straight = Tet10Mesh::from_tet4(&cube4);
        let n_corners = straight.n_corners();
        let before = straight.positions().to_vec();

        // Fling every boundary midside ten edge-lengths along +x: wildly infeasible, so every
        // move is decided by the back-off rather than by the target.
        let boundary: BTreeSet<VertexId> = straight
            .boundary_faces6()
            .expect("6-node faces")
            .iter()
            .flat_map(|f| [f[3], f[4], f[5]])
            .collect();
        let moves: Vec<(VertexId, Vec3)> = boundary
            .iter()
            .map(|&m| (m, before[m as usize] + Vec3::new(1.0, 0.0, 0.0)))
            .collect();
        let curved = straight.clone().with_projected_midsides(&moves, floor);

        // Corners never move; only the named midsides do.
        assert_eq!(
            &curved.positions()[..n_corners],
            &before[..n_corners],
            "corners must never move",
        );
        for (v, p) in before.iter().enumerate().skip(n_corners) {
            if !boundary.contains(&(v as VertexId)) {
                assert_eq!(
                    curved.positions()[v],
                    *p,
                    "interior midside {v} was not named and must not move",
                );
            }
        }

        // The floor holds everywhere — every element, every Gauss point AND every corner.
        let worst = worst_det_ratio(&curved, &straight);
        assert!(
            worst >= floor,
            "worst detJ/detJ_rest {worst:.4} fell below the quality floor {floor}",
        );
        // ...and it is the floor doing the work: at least one element sits within a
        // bisection-resolution sliver of it. A `detJ > 0` back-off would report ~0 here.
        assert!(
            worst < 2.0 * floor,
            "the back-off did not bind (worst ratio {worst:.4}) — this fixture must exercise it",
        );
        // ★ WHICH constraint binds. The corner is ON the floor; the Gauss points are not.
        //
        // ⚠ The corner assert is TWO-SIDED, and that is the whole of its value as a control.
        // It began as `worst_corner < 2.0 * floor` alone — an upper bound, which is
        // structurally incapable of witnessing a constraint being *removed*: delete the corner
        // slots from the acceptance test and `worst_corner` plunges to about −50, which
        // satisfies `< 2·floor` comfortably and passes. The comment here used to credit that
        // assert with catching the mutation; the assert that actually fired was `worst >= floor`
        // above it. Both sides are pinned now, so this one catches it on the lower bound and
        // says so for the right reason.
        let worst_corner = worst_det_ratio_over(&curved, &straight, 4..8);
        let worst_gauss = worst_det_ratio_over(&curved, &straight, 0..4);
        assert!(
            (floor..2.0 * floor).contains(&worst_corner),
            "the reference corners must be what stops this bisection, ON the floor and not \
             through it (corner {worst_corner:.4}, Gauss {worst_gauss:.4}, floor {floor}) — \
             below it the corner stage is absent, above it the corners are slack and this \
             fixture no longer isolates the stage it exists to exercise",
        );
        assert!(
            worst_gauss > 4.0 * floor,
            "with the corners binding, the Gauss ratio should settle well clear of the floor \
             (got {worst_gauss:.4}) — if it too is on the floor this fixture cannot tell the \
             two stages apart",
        );
        // The back-off engaged, and every node it moved stayed on the straight→target segment.
        // Not *every* node backs off, and that is a property of the oracle worth stating: the
        // rest Jacobian is sampled at four interior Gauss points, so a midside displaced away
        // from its element's interior can leave all four determinants comfortably positive.
        // The floor bounds degeneracy; it does not bound absurdity.
        let mut engaged = 0usize;
        for &(m, target) in &moves {
            let start = before[m as usize];
            let step = curved.positions()[m as usize] - start;
            let seg = target - start;
            if step.norm() < seg.norm() - 1e-9 {
                engaged += 1;
            }
            if step.norm() > 1e-12 {
                let t = step.dot(&seg) / seg.dot(&seg);
                assert!(
                    (step - seg * t).norm() < 1e-9 * seg.norm(),
                    "midside {m} left the straight→target segment",
                );
            }
        }
        assert!(
            engaged > 0,
            "this fixture must drive the back-off — none of {} moves was cut short",
            moves.len(),
        );
    }

    /// A corner id is rejected loudly rather than honoured: moving a corner while its
    /// midsides stay put silently curves every incident element.
    #[test]
    #[should_panic(expected = "moves midside nodes only")]
    fn with_projected_midsides_rejects_a_corner_id() {
        let straight = single_tet10();
        drop(straight.with_projected_midsides(&[(0, Vec3::new(0.0, 0.0, 1.0))], 0.05));
    }

    /// A floor `≥ 1` would reject the original mesh — rejected up front.
    #[test]
    #[should_panic(expected = "quality_floor must be in [0, 1)")]
    fn with_projected_midsides_rejects_an_out_of_range_floor() {
        let straight = single_tet10();
        let m = straight.n_corners() as VertexId;
        drop(straight.with_projected_midsides(&[(m, Vec3::zeros())], 1.0));
    }

    /// The six-node boundary faces' corner triples equal the three-node
    /// `boundary_faces` one-for-one and in the same order (rung 8b builds them
    /// with the identical winding + boundary cull), and each carries three
    /// trailing midsides.
    #[test]
    fn boundary_faces6_corner_triples_match_boundary_faces() {
        let cube = HandBuiltTetMesh::uniform_block(2, 0.1, &canonical_field());
        let tet10 = Tet10Mesh::from_tet4(&cube);
        let faces3 = tet10.boundary_faces();
        let faces6 = tet10
            .boundary_faces6()
            .expect("Tet10Mesh surfaces 6-node faces");
        assert_eq!(faces6.len(), faces3.len(), "same face count");
        for (f6, f3) in faces6.iter().zip(faces3) {
            assert_eq!(&[f6[0], f6[1], f6[2]], f3, "corner triple must match");
        }
        // A closed surface (cube boundary) has more than a handful of faces.
        assert!(faces6.len() >= 12, "unexpectedly few boundary faces");
    }

    /// Oracle-matches-SUT: each six-node face's trailing midsides are the actual
    /// edge midpoints of its edges `(c0,c1)`, `(c1,c2)`, `(c0,c2)` at rest, and
    /// each midside id equals the owning tet's `tet_midside_nodes` entry for that
    /// edge — the `[c0,c1,c2,m01,m12,m02]` order the face barrier relies on.
    #[test]
    fn boundary_faces6_midsides_are_edge_midpoints_in_canonical_order() {
        let cube = HandBuiltTetMesh::uniform_block(2, 0.1, &canonical_field());
        let tet10 = Tet10Mesh::from_tet4(&cube);
        let pos = tet10.positions();
        for f in tet10.boundary_faces6().expect("6-node faces") {
            let [c0, c1, c2, m01, m12, m02] = *f;
            let mid = |a: VertexId, b: VertexId| (pos[a as usize] + pos[b as usize]) * 0.5;
            for (m, (a, b)) in [(m01, (c0, c1)), (m12, (c1, c2)), (m02, (c0, c2))] {
                let got = pos[m as usize];
                let expected = mid(a, b);
                assert!(
                    (got - expected).norm() < 1e-14,
                    "midside {m} of edge ({a},{b}): got {got:?}, expected {expected:?}",
                );
            }
        }
    }

    /// **The corner stage, isolated**: a target every Gauss point accepts in full, that folds
    /// a reference corner — so the back-off engages for a reason the four-point rule cannot
    /// see, and lands where the corner floor says rather than on the target.
    ///
    /// This is the fixture the shipped anatomy motivated. On the conformed L4-L5 disc, 18
    /// elements were folded at a reference corner with every Gauss point positive; this
    /// reproduces that class on one tet, license-free, with an *analytic* expectation instead
    /// of a captured number.
    ///
    /// # Why the numbers here are derived, not searched
    ///
    /// Displace the midside of edge (0,1) along that edge by a fraction `f` of its length.
    /// The Tet10 shape gradient of that midside node at the corners it spans is `±4`, so the
    /// reference-corner determinant ratio is exactly `1 - 4f` — the corner folds at `f = 0.25`.
    /// The Gauss ratio falls far more slowly (measured `1 - 1.789f`, positive until
    /// `f = 0.559`), which is the whole blind spot in one line: **there is a band
    /// `0.25 < f < 0.559` where the element is folded at a corner and every Gauss point still
    /// reads comfortably positive.** `f = 0.30` sits inside it.
    ///
    /// The back-off therefore stops where `1 - 4f = quality_floor`, i.e. at
    /// `f = (1 - floor) / 4`, and the delivered blend is that over the requested `0.30`.
    /// Nothing here is a magic constant: change the floor and the assert follows it.
    ///
    /// ★ **Why a constant derived from corner SAMPLES survived the switch to certification.**
    /// This fixture displaces a *single* midside, and for one displaced midside `J` picks up a
    /// rank-1 update whose determinant is **linear** in `ξ` — not the general cubic. A linear
    /// function on a simplex attains its minimum at a vertex, so the four corner values bound
    /// it exactly and [`certify_rest`] agrees with them to the last bit. The expectation is
    /// unchanged because on this fixture the two oracles are provably the same one, which is a
    /// theorem rather than a coincidence. Measured on the multi-move sibling fixture too: the
    /// binding corner sits `6.1e-11` above the floor, i.e. on it to bisection resolution.
    #[test]
    fn a_fold_at_a_reference_corner_stops_a_projection_every_gauss_point_accepts() {
        let floor = 0.05_f64;
        let edge = 0.1_f64; // `SingleTetMesh` is the unit tet scaled by 0.1.
        let requested = 0.30_f64; // inside the blind band 0.25 < f < 0.559.

        let straight = single_tet10();
        let m = straight.n_corners() as VertexId; // midside slot 0 = edge (0,1)
        let base = straight.positions()[m as usize];
        let target = base + Vec3::new(edge * requested, 0.0, 0.0);

        // (0) THE PREMISE, asserted rather than assumed: at the FULL target every Gauss point
        // is comfortably above the floor, so a Gauss-only acceptance test delivers this move
        // untouched. Without this the test could pass while measuring an ordinary back-off.
        let unguarded = straight
            .clone()
            .with_curved_midsides(|p| if (p - base).norm() < 1e-15 { target } else { p });
        let gauss_at_target = worst_det_ratio_over(&unguarded, &straight, 0..4);
        let corner_at_target = worst_det_ratio_over(&unguarded, &straight, 4..8);
        assert!(
            gauss_at_target > floor,
            "premise broken: the full target must be acceptable to a Gauss-only rule, but the \
             worst Gauss ratio there is {gauss_at_target:.4} (floor {floor}) — this fixture no \
             longer isolates the corner stage",
        );
        assert!(
            corner_at_target < 0.0,
            "premise broken: the full target must FOLD a reference corner, but the worst corner \
             ratio there is {corner_at_target:.4}",
        );

        // (1) The shipped projector backs off, and stops exactly where the corner floor says.
        let curved = straight
            .clone()
            .with_projected_midsides(&[(m, target)], floor);
        let delivered = (curved.positions()[m as usize] - base).norm() / edge;
        let expected = (1.0 - floor) / 4.0;
        assert!(
            (delivered - expected).abs() < 1.0e-9,
            "the back-off must stop where `1 - 4f = floor` (f = {expected:.6}); it delivered \
             f = {delivered:.6}",
        );

        // (2) The contract holds, and it is the corner that is on the floor — not the Gauss
        // points, which the fold was invisible to all along.
        let worst_corner = worst_det_ratio_over(&curved, &straight, 4..8);
        let worst_gauss = worst_det_ratio_over(&curved, &straight, 0..4);
        assert!(
            (worst_corner - floor).abs() < 1.0e-9,
            "the corner must sit on the floor, got {worst_corner:.6}",
        );
        assert!(
            worst_gauss > 0.5,
            "the Gauss points never saw this fold and must still read healthy, got \
             {worst_gauss:.4}",
        );
    }

    /// A non-finite target is rejected **and leaves the mesh finite** — the rejection path used
    /// to corrupt the node it was rejecting, because `NaN · 0.0` is `NaN`.
    #[test]
    fn a_non_finite_target_is_rejected_without_poisoning_the_node() {
        let straight = single_tet10();
        let m = straight.n_corners() as VertexId;
        let before = straight.positions()[m as usize];
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let curved = straight
                .clone()
                .with_projected_midsides(&[(m, Vec3::new(bad, 0.0, 0.0))], 0.05);
            let after = curved.positions()[m as usize];
            assert!(
                after.iter().all(|c| c.is_finite()),
                "target {bad} left a non-finite node position {after:?}",
            );
            assert_eq!(
                after, before,
                "an unreachable target must leave the node exactly straight (target {bad})",
            );
            // ...and the whole mesh stays evaluable.
            let worst = worst_det_ratio(&curved, &straight);
            assert!(
                worst.is_finite() && worst > 0.0,
                "target {bad} left the mesh with a non-finite or folded determinant ({worst})",
            );
        }
    }

    /// An element that arrives **already inverted** is immovable rather than negotiable: the
    /// relative floor is only a quality floor while its reference is positive.
    ///
    /// Without the `o > 0` conjunct the bar `quality_floor · o` is *less* negative than `o`, so
    /// the fast path accepts targets that leave the element folded — and can degrade a sample
    /// point that arrived healthy.
    #[test]
    fn an_already_inverted_element_is_not_moved_at_all() {
        let floor = 0.05_f64;
        let straight = single_tet10();
        let m = straight.n_corners() as VertexId;
        let base = straight.positions()[m as usize];
        let edge = 0.1_f64;

        // Pre-fold it: f = 0.30 gives corner ratio 1 - 4f = -0.20 by the law this file derives.
        let folded = straight.clone().with_curved_midsides(|p| {
            if (p - base).norm() < 1e-15 {
                p + Vec3::new(edge * 0.30, 0.0, 0.0)
            } else {
                p
            }
        });
        let arrived = folded.positions()[m as usize];
        assert!(
            worst_det_ratio_over(&folded, &straight, 4..8) < 0.0,
            "fixture premise: the element must arrive inverted at a reference corner",
        );

        // Any further request must be refused outright, including one that would look
        // "less inverted" to a floor whose reference is negative.
        for f in [0.2510_f64, 0.10, 0.40] {
            let out = folded
                .clone()
                .with_projected_midsides(&[(m, base + Vec3::new(edge * f, 0.0, 0.0))], floor);
            assert_eq!(
                out.positions()[m as usize],
                arrived,
                "an inverted element must be immovable, but a request at f = {f} moved it",
            );
        }
    }
}
