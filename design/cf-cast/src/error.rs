//! Error type for cf-cast operations.

use std::fmt;
use std::path::PathBuf;

use mesh_io::IoError;
use mesh_repair::RepairError;

use crate::ribbon::PieceSide;

/// Identifies which geometry or output mesh a [`CastError`] refers to.
///
/// Carries the layer index for per-layer targets so multi-layer
/// failures pinpoint the offending entry in `CastSpec::layers`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CastTarget {
    /// Input geometry: the `body` field of a [`crate::CastLayer`].
    /// `layer_index` matches the entry's position in `CastSpec::layers`
    /// (innermost-first; `0` is the innermost shell).
    LayerBody {
        /// Index into `CastSpec::layers`.
        layer_index: usize,
    },
    /// Output mesh: one of the two v2 curve-following mold pieces for
    /// a given layer. Used by v2's
    /// [`crate::CastSpec::export_molds_v2`] pipeline.
    MoldPiece {
        /// Index into `CastSpec::layers`.
        layer_index: usize,
        /// Which side of the ribbon split surface this piece occupies.
        piece_side: PieceSide,
    },
    /// Input geometry: the shared `CastSpec::bounding_region`.
    BoundingRegion,
    /// Input geometry / output mesh: a per-layer plug. v1 + v2-pre-2.1
    /// shared one plug across the cast; v2.1 sub-leaf 2 ships one
    /// plug per layer for detachable-shell assembly. `layer_index` is
    /// `None` for v1's single-plug pipeline and `Some(N)` for v2's
    /// per-layer plug derived from `CastSpec::plug` (`N = 0`) or
    /// `layers[N - 1].body` (`N > 0`).
    Plug {
        /// Layer index for v2's per-layer plug; `None` for v1's
        /// single shared plug.
        layer_index: Option<usize>,
    },
    /// Output mesh: the workshop platform STL. Generated only when
    /// the ribbon enables plug pins ([`crate::plug::PlugPinKind::Axial`])
    /// — a flat support slab the workshop user sets the assembled
    /// mold on during pour + cure. Pre-S4 of the FDM-friendly
    /// geometry arc this carried a blind pocket sized to clear the
    /// plug's T-bar protrusion through the cup wall; post-S4 the
    /// plug-floor lock is interior to the cavity (no through-hole,
    /// no protrusion) so the slab is bare. Single artifact per
    /// cast (shared across layers).
    Platform,
    /// Output mesh: the workshop pour funnel STL.
    ///
    /// Generated only when the ribbon has a
    /// [`crate::pour::PourGateKind::Default`] pour gate enabled.
    /// Self-aligning nipple + flange + cone for honey-thick
    /// silicone pouring. Single artifact per cast (shared across
    /// layers).
    Funnel,
    /// Output mesh: a per-layer gasket mold STL
    /// (`gasket_mold_layer_N.stl`). Generated only when the ribbon
    /// has [`crate::GasketKind::Mold`] enabled. S3 of the seam-
    /// gasket-mold arc — flat tray with a closed-loop channel that
    /// the workshop user pours silicone into for a per-layer
    /// compressible seam seal.
    GasketMold {
        /// Innermost-first layer index (parallel to
        /// `CastSpec::layers`).
        layer_index: usize,
    },
    /// Output mesh: the printable dowel-array STL. Generated only
    /// when the ribbon has [`crate::dowel_hole::DowelHoleKind::Auto`]
    /// enabled — N cylindrical PLA rods that insert through the
    /// matching dowel-hole pockets on the cup-piece mating faces to
    /// register the two halves laterally at workshop assembly time.
    /// Single artifact per cast (re-used across all layer mating
    /// events). §M-S2 of
    /// [[project-cf-cast-unified-mating-plane-recon]].
    Dowel,
}

impl fmt::Display for CastTarget {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::LayerBody { layer_index } => write!(f, "layer {layer_index} body"),
            Self::MoldPiece {
                layer_index,
                piece_side,
            } => write!(f, "mold layer {layer_index} piece {piece_side:?}"),
            Self::BoundingRegion => write!(f, "bounding region"),
            Self::Plug { layer_index: None } => write!(f, "plug"),
            Self::Plug {
                layer_index: Some(n),
            } => write!(f, "plug layer {n}"),
            Self::Platform => write!(f, "platform"),
            Self::Funnel => write!(f, "funnel"),
            Self::GasketMold { layer_index } => write!(f, "gasket mold layer {layer_index}"),
            Self::Dowel => write!(f, "dowel array"),
        }
    }
}

/// Why a mesh-CSG step (Manifold) failed.
#[derive(thiserror::Error, Debug, Clone, Copy, PartialEq, Eq)]
pub enum CsgError {
    /// The mesh has no triangles.
    #[error("the mesh has no triangles")]
    EmptyMesh,
    /// Manifold reported an error status: on import most often
    /// `NotManifold`, an edge not shared by exactly two triangles; on
    /// a cutter, `InvalidConstruction`.
    #[error("Manifold reported an error: {0}")]
    Status(manifold_rust::types::Error),
    /// A mating feature's cutter or added shape built no solid: empty,
    /// flat (a hull of points on one plane), or wholly on the far side
    /// of the seam it is clipped to.
    /// Manifold takes an empty operand without complaint, so the boolean
    /// would leave the piece as it was, the feature missing and nothing
    /// downstream to notice.
    #[error("the {0} built no solid")]
    EmptyOperand(&'static str),
}

/// Errors that can occur during a cf-cast pipeline run.
#[derive(thiserror::Error, Debug)]
pub enum CastError {
    /// [`CastSpec::layers`] was empty. At least one [`crate::CastLayer`]
    /// must be supplied for [`crate::CastSpec::export_molds_v2`] to have
    /// work to do.
    ///
    /// [`CastSpec::layers`]: crate::CastSpec::layers
    #[error("CastSpec.layers must not be empty")]
    EmptyLayers,

    /// An input [`cf_design::Solid`] had unbounded extent (e.g., a bare
    /// half-space or a [`cf_design::Solid::user_fn`] without explicit
    /// bounds). The exporter cannot sample an unbounded SDF onto a
    /// finite scalar grid.
    #[error("infinite bounds on input Solid for {0}")]
    InfiniteBounds(CastTarget),

    /// Marching cubes produced an empty mesh for the target identified
    /// by the inner [`CastTarget`]. Usually means the sampled SDF
    /// never crosses zero inside the grid — i.e., the surface lies
    /// entirely outside the sampled region.
    #[error("marching cubes produced an empty mesh for {0}")]
    MeshingEmpty(CastTarget),

    /// The mesh failed the printability gate with one or more
    /// **blocking** Critical-severity issues — the cf-cast subset of
    /// `mesh-printability::IssueSeverity::Critical` that genuinely
    /// blocks printing (build-volume, watertight/manifold, thin
    /// walls, small features, trapped volumes). Tolerated Criticals
    /// (overhangs, bridges, MC self-intersection noise) do not
    /// trigger this variant; they surface via
    /// [`V2MoldExportReport`]'s validation fields for caller inspection.
    ///
    /// [`V2MoldExportReport`]: crate::V2MoldExportReport
    #[error("mesh failed printability gate for {target} ({issue_count} blocking issue(s), {path})")]
    PrintabilityCritical {
        /// Which output failed.
        target: CastTarget,
        /// Number of blocking Critical-severity issues found.
        issue_count: usize,
        /// Path the exporter was about to write when the gate fired.
        path: PathBuf,
    },

    /// STL write failed at the filesystem layer. Path is preserved
    /// across the boundary since [`IoError::Io`] does not carry it.
    #[error("STL write failed for {path}: {source}")]
    MeshIo {
        /// Path that was being written.
        path: PathBuf,
        /// Underlying [`IoError`] from `mesh-io`.
        #[source]
        source: IoError,
    },

    /// The v2 centerline polyline curves more sharply than v2's 2-piece
    /// mold can demold. Per
    /// `docs/CURVE_FOLLOWING_DESIGN.md` §"Piece count selection":
    /// max tangent rotation `> 120°` refuses with this error;
    /// the user must split the scan upstream (3+-piece molds are v3
    /// scope).
    ///
    /// Fires at the top of
    /// [`crate::CastSpec::export_molds_v2`] before any meshing —
    /// pre-write atomicity is preserved.
    #[error(
        "centerline max tangent rotation {max_rotation_rad:.4} rad ({max_rotation_deg:.1}°) \
         exceeds v2 2-piece threshold {threshold_rad:.4} rad ({threshold_deg:.1}°); \
         split the scan upstream or wait for v3 multi-piece molds"
    )]
    CenterlineTooCurved {
        /// Maximum tangent rotation observed in the centerline
        /// (radians; sourced from [`crate::Ribbon::max_tangent_rotation_rad`]).
        max_rotation_rad: f64,
        /// Same value in degrees for human-readable error display.
        max_rotation_deg: f64,
        /// The v2 refusal threshold (`2π/3` rad = 120°).
        threshold_rad: f64,
        /// Same in degrees.
        threshold_deg: f64,
    },

    /// Post-MC mesh-CSG operation (mating-features stage) failed.
    ///
    /// Raised when the input mesh fails Manifold's shared-index
    /// manifoldness requirement at `IndexedMesh → Manifold` conversion
    /// (recon §11 item 3), when a transform's cutter or added shape
    /// builds no solid or carries an error status, or when the
    /// result carries one. The live pipeline's `solid_to_mm_mesh`
    /// output is shared-index by construction and the
    /// empty-`Vec<MatingTransform>` case short-circuits before the
    /// conversion. `context` names the failing step, `source` says why.
    #[error("mesh-CSG operation failed for {target} ({context}): {source}")]
    MeshCsg {
        /// Which output failed.
        target: CastTarget,
        /// Short description of the failing step
        /// (e.g., `"mesh→manifold conversion"`).
        context: String,
        /// Why the step failed.
        #[source]
        source: CsgError,
    },

    /// Scan-mesh-direct repair pass (S1.1 of
    /// `docs/CF_CAST_SCAN_MESH_DIRECT_RECON.md`) failed before the
    /// mesh-CSG mating-features stage. Typically indicates a
    /// pathological boundary loop that `fill_holes` ear-clipping
    /// couldn't resolve.
    #[error("scan-mesh-direct repair failed for {target}: {source}")]
    ScanMeshRepair {
        /// Which output failed.
        target: CastTarget,
        /// Underlying mesh-repair error.
        #[source]
        source: RepairError,
    },

    /// A layer's computed pour mass exceeds the per-pour
    /// [`crate::CastSpec::mass_budget_kg`] gate. Fires before any
    /// meshing or STL write — pre-write atomicity guarantees no
    /// side effects.
    ///
    /// Compared per-layer (single pour event), not aggregated
    /// across same-material layers. The aggregate-holdings check
    /// is not enforced; F3 procedure-spec generation surfaces it
    /// as a "verify total holdings against the per-material sums"
    /// reminder for the workshop user.
    #[error(
        "layer {layer_index} ({material_display_name}) pour mass {mass_kg:.4} kg \
         exceeds budget {budget_kg:.4} kg"
    )]
    MassBudgetExceeded {
        /// Index into [`crate::CastSpec::layers`].
        layer_index: usize,
        /// Carried-through layer material display name.
        material_display_name: String,
        /// Computed pour mass in kilograms for this layer's shell.
        mass_kg: f64,
        /// Per-pour budget the layer overran ([`crate::CastSpec::mass_budget_kg`]).
        budget_kg: f64,
    },

    /// The canal plug debris filter found a **substantial** disconnected
    /// component and refused to drop it. The filter is meant to remove
    /// tiny floating marching-cubes fragments (SDF sign-noise specks)
    /// while keeping the single real plug body; a large detached
    /// component instead signals a genuine geometry defect (e.g., the
    /// floor cap or a feature region tore off the main body), which the
    /// filter must surface rather than silently delete. The threshold is
    /// a small fraction of the main body — see
    /// [`crate::canal::CANAL_DEBRIS_MAX_DROP_FRACTION`].
    #[error(
        "canal plug debris filter refused to run for {target}: a detached component has \
         {detached_faces} faces ({detached_fraction:.1}% of the {main_faces}-face main body) — \
         too large to be MC debris, this is a real geometry tear. Inspect the plug before casting."
    )]
    CanalPlugDetachedComponent {
        /// Which plug failed.
        target: CastTarget,
        /// Face count of the largest detached (non-main) component.
        detached_faces: usize,
        /// That component as a percentage of the main body's face count.
        detached_fraction: f64,
        /// Face count of the largest (kept) component.
        main_faces: usize,
    },

    /// A plug's mating features did not fuse to the plug body.
    ///
    /// The plug-floor lock is placed at the ribbon's cap-plane, and the
    /// ribbon is the cleaned scan's centerline — it does not move when
    /// `cavity_inset_m` does. The plug is the scan offset inward by that
    /// inset, so past a threshold its base has climbed clear of the lock
    /// and the two mesh as separate bodies: a loose pyramid in the print,
    /// and a plug with nothing to seat it in the mold.
    ///
    /// ⚠ The message names that mechanism but does not claim the detached
    /// piece IS the lock — the check knows only that a lock was placed and
    /// that something did not fuse. A torn scan would land here too, and
    /// telling its operator to reduce the inset would be wrong.
    ///
    /// ⚠ Not a size heuristic, unlike [`Self::CanalPlugDetachedComponent`].
    /// The lock is a feature this pipeline deliberately unioned in, so ANY
    /// detachment is a defect no matter how few faces it has — at a fine
    /// cell size the 20-face lock falls under the debris filter's 2% drop
    /// ceiling and would be silently deleted instead.
    ///
    /// The threshold is not a property of the geometry alone: it moves
    /// with the mesh cell size, because what bridges the last of the gap
    /// is the thin tip of the offset solid, and a coarse grid cannot
    /// resolve it. Measured 2026-09-07 on a 25-degree cone, the plug
    /// detaches from 6 mm of inset at 3 mm cells, 7 mm at 1.5, and 8 mm at
    /// 1.0 — which is why both levers are in the message.
    #[error(
        "{target} came out in {piece_count} pieces — a {main_faces}-face body with a \
         {detached_faces}-face piece not fused to it. The floor lock sits at the scan's \
         cap-plane and does not move with the cavity inset, so past a threshold the plug's \
         base climbs clear of it. Reduce the cavity inset, or mesh finer."
    )]
    PlugMatingFeatureDetached {
        /// Which plug failed.
        target: CastTarget,
        /// How many connected pieces the emitted plug would have had.
        piece_count: usize,
        /// Face count of the largest component — the plug body.
        main_faces: usize,
        /// Face count of the largest detached component.
        detached_faces: usize,
    },
}
