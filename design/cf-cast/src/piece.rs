//! Per-piece SDF composition for v2 curve-following multi-piece molds.
//!
//! Step 5 of `docs/CURVE_FOLLOWING_DESIGN.md` §Algorithm §"Per-piece
//! SDF construction": for each layer × piece pair the mold-piece
//! geometry is the CSG composition
//!
//! ```text
//! piece_sdf      = bounding_region ∖ layer_body
//!                  ∩ ribbon_side(side)
//!                  ∖ plug-floor-lock socket          (both sides)
//! piece_meshcsg  = [pour-gate + vent SubtractCylinder]
//!                  + [dowel-hole SubtractCylinder]   (§M-S2)
//! ```
//!
//! §M-S4 (2026-05-27) retired the legacy prismatic-pin registration
//! path (`MatingTransform::UnionTruncatedPyramid` /
//! `SubtractTruncatedPyramid` from the registration module) entirely;
//! the dowel-hole pattern shipped in §M-S2 replaces it. See
//! [[project-cf-cast-unified-mating-plane-recon]] §M-S4.
//!
//! The cup-piece [`Solid`] is **side-specific**: each
//! [`PieceSide`] returns its own half-shell via
//! [`Ribbon::halfspace_solid`]'s SDF half-space intersect (post-§M-S1
//! 2026-05-27 uses `overlap_m = 0` for flush mating; pre-§M used
//! `RIBBON_PIECE_OVERLAP_M = 0.5 mm` inward bias for 1 mm overlap
//! at the seam), then (pre-§M-S4) unioned/subtracted the legacy
//! registration [`crate::PrismaticPin`][`crate::prismatic_pin`]
//! solids per side. Post-§M-S4 the legacy registration path is
//! retired, and the plug-floor-lock socket is **no longer a per-side
//! SDF op either** — it rides the post-MC transforms with everything
//! else (see `compose_piece_solid`, which pushes
//! `build_plug_lock_socket_transform` into the returned Vec rather
//! than subtracting a Solid). It stays side-agnostic: one primitive,
//! each piece carving whichever half of cup-wall material it owns.
//! Marching-cubes meshes the composed half-shell; the mating ops
//! (plug-lock socket, dowel holes, bolt pattern, and the pour gate
//! — except under the apex-axial layout, where the integral split
//! funnel carves the bore in SDF and the post-MC pour leg is
//! dropped so it is not carved twice) then apply post-MC via
//! [`crate::mesh_csg::apply_mating_transforms`]. See
//! `docs/CF_CAST_SEAM_FACE_FILM_RECON_PLAN.md` §F-2 for the
//! recon-4 (P) seam architectural-correction rationale.
//!
//! ⚠ **This paragraph used to say the mating primitives "live
//! entirely SDF-side per the §G-7 probe-spike outcome". They do
//! not, and §G-7 no longer says what it was quoted as saying.**
//! The plug-floor lock composes **post-MC as mesh-CSG**
//! (`MatingTransform::UnionTruncatedPyramid` / `SubtractTruncatedPyramid`),
//! and the cup-pin registration path was retired outright in §M-S4
//! — see the `crate::mesh_csg` and [`crate::prismatic_pin`] module
//! docs for the two independent reasons (workshop cf-view found
//! sub-MC-cell features erased; the §G-7 evidence was measured on a
//! tree with inside-out MC winding and retracted by #764).
//!
//! # The mold cup
//!
//! The cup is carved by ribbon-side intersection: the mold pieces
//! separate along the ribbon's curved surface, so the cup is closed
//! at every face and only opens where the pieces themselves come
//! apart. No `+Z` axis is privileged.
//!
//! # Inter-piece seam mating (post-§M-S1 flush)
//!
//! Post-§M-S1 (2026-05-27) the two halves mate FLUSH at the ribbon
//! seam plane (cast y=0 in production frame): each piece's halfspace
//! cut uses `overlap_m = 0`, the cup-wall's MC samples produce
//! vertices on the mating face plane to FP precision, and the two
//! halves' mating faces are coplanar with zero gap. Gasket carries
//! all sealing load.
//!
//! Pre-§M-S1 the cup-wall halfspace used `RIBBON_PIECE_OVERLAP_M =
//! 0.5 mm` inward bias so the two halves overlapped by 1 mm at the
//! cup-wall seam (PLA-on-PLA compression backstop at the body cavity
//! rim); the flange's halfspace was already at zero overlap (flush
//! mating for gasket precision). The cup-wall vs flange mismatch
//! produced a workshop-visible stepped mating face — see
//! [[project-cf-cast-flange-continuity-s1]] §F-S2 cf-view smoke +
//! Y-bin STL diagnostic. §M-S1 unified to zero overlap throughout
//! per [[project-cf-cast-unified-mating-plane-recon]] Candidate A.
//! If iter-1 physical print surfaces a need for the cup-wall
//! compression backstop, Candidate B (1 mm overlap throughout — both
//! cup-wall + flange) is the ready-made fallback.
//!
//! # Architectural history
//!
//! S4 of `docs/CF_CAST_MATING_FEATURES_PLAN.md` (2026-05-22)
//! migrated the seam from the SDF half-space intersect described
//! above to a post-MC mesh-trim against an exact plane via
//! `MatingTransform::SeamTrim`, making the cup-piece [`Solid`]
//! side-agnostic. Workshop iter-1 cf-view smoke surfaced an
//! orthogonal seam-face film bug (a thin membrane of cup-wall
//! material capping the body-cavity opening at the seam plane) that
//! bisected to S4 `93aaa0c2`. Recon-4 (P) (2026-05-23) reverted the
//! seam to the SDF form per `docs/CF_CAST_SEAM_FACE_FILM_RECON_PLAN.md`
//! §F-2: the body-cavity opening at the seam is established by SDF
//! arithmetic (`bounding ∖ body ∩ halfspace` evaluates linearly at
//! the seam plane), so MC interpolates seam-cap vertices exactly on
//! the plane (§F-4 audit: bit-precise to f64 precision).
//! [`crate::mesh_csg::MatingTransform::SeamTrim`] remains in the
//! enum as a defensive primitive but is no longer emitted here.
//!
//! S3/S4 of the FDM-friendly geometry arc (2026-05-24) replaced the
//! cup-pin cylinders and the S6 plug-shaft + T-bar + T-slot mechanism
//! with the shared [`crate::prismatic_pin`] truncated pyramid
//! (recon-1 §G-1 — see [`crate::plug`] for the cup-wall-penetration
//! leak-path failure mode the pyramid lock eliminates). ⚠ Those
//! sessions also moved emission SDF-side, pre-MC; **that move was
//! reverted the same night** and the pyramid composes post-MC as
//! mesh-CSG. §M-S4 later retired the cup-pin path entirely. The
//! mesh-CSG `MatingTransform` variants stay for
//! the cup pour-gate carve (S7 of the prior mating-features arc).

use cf_design::{Aabb, Sdf, Solid};
use nalgebra::{Point3, Unit, Vector3};

use crate::error::{CastError, CastTarget};
use crate::mesh_csg::{FloorSlabParams, MatingTransform};
use crate::plug::build_plug_lock_socket_transform;
use crate::pour::{IntegralPourChannel, build_integral_pour_channel, build_pour_gate_transforms};
use crate::ribbon::{PieceSide, Ribbon};
use crate::silhouette_2d::Point2;

// §M-S1 (2026-05-27): `RIBBON_PIECE_OVERLAP_M` deleted per
// [[project-cf-cast-unified-mating-plane-recon]]. Cup-wall halfspace
// now uses overlap_m=0 throughout (matching the flange's existing
// zero overlap), producing a SINGLE flush mating plane at cast y=0
// per `Ribbon::seam_plane_reference`. Pre-§M architecture had cup-
// wall 0.5 mm overlap (PLA-on-PLA compression backstop at cavity rim)
// + flange 0 mm overlap (gasket-precision flush mating) → workshop-
// visible stepped mating face. Post-§M: flush mating throughout,
// gasket carries all seal load. Iter-1 physical print gates whether
// the cup-wall backstop absence matters; Candidate B (1 mm overlap
// throughout) is the ready-made fallback.

/// MC bounds padding (1 mm) added to `max(wall_thickness_m, flange_width_m)`
/// when computing the cup-piece's MC sampling region. Ensures the MC
/// grid extends past the cup-wall outer surface AND the flange outer
/// edge by at least 1 mm so MC samples the SDF's "exterior" region
/// adjacent to every iso-surface (required for `marching_cubes` to
/// resolve the outer surface vertices, not just emit a clipped mesh
/// at the sampling-region boundary).
const MC_BOUNDS_PAD_M: f64 = 0.001;

/// SDF adapter that defines the cup-wall as a body-tracking SHELL of
/// thickness `wall_thickness_m` around `body`, rather than the
/// pre-§Q-1 `bounding_region.subtract(body)` cuboid-bounded form.
///
/// **Why this exists** (§Q-1, 2026-05-26): the old form used the
/// `bounding_region` cuboid as the cup-wall's outer boundary. When
/// the seam-flange S1 added a flange that extends 15+ mm laterally
/// from the body perimeter (20 mm at iter-1 defaults) — wider than the cuboid's `wall_thickness_m`
/// (5 mm) padding — the cuboid's faces ended up passing THROUGH the
/// flange's interior. At 2 mm MC cells, this produced topology-
/// ambiguous MC sample configurations at the cuboid-face × flange-
/// thickness-boundary intersection on Layer 2 cup pieces, surfacing
/// as 20-22 boundary edges (a closed-loop hole on the bounding
/// cuboid's face). See [[project-cf-cast-geometry-crispness-q1-finer-cells-blocked]].
///
/// The shell SDF replaces `bounding_region.subtract(body)` with
/// `max(body_dist - wall_thickness_m, -body_dist)` — the cup-wall is
/// the set of points OUTSIDE the body but within `wall_thickness_m`
/// of its surface. The cuboid disappears as an SDF surface; only the
/// body's outer surface and the shell's outer offset surface remain
/// as SDF zero-sets. No cuboid face × flange interior intersection
/// can exist.
///
/// **Behavior change**: pre-§Q-1, cup-wall thickness varied per
/// layer (because all layers shared the outer-most-layer-sized
/// bounding cuboid → inner layers had thicker walls). Post-§Q-1,
/// cup-wall thickness is uniform `wall_thickness_m` per layer.
/// Inner-layer molds become smaller / lighter; outer mold dims
/// vary per layer instead of being uniform. Workshop clamps grip
/// the flange face (body-tracking), not the cuboid outer, so this
/// is a workshop-neutral change.
///
/// SDF math (where `body_dist = body.evaluate(p)`):
/// - inside body (`body_dist < 0`): `max(neg - wall, pos) = pos`
///   → exterior (cup-wall doesn't extend into body cavity) ✓
/// - in shell (`0 < body_dist < wall_thickness_m`): `max(neg, neg)`
///   → interior (cup-wall material) ✓
/// - outside shell (`body_dist > wall_thickness_m`): `max(pos, neg)
///   = pos` → exterior ✓
///
/// Mirrors the `crate::flange::FlangeSdf` pattern — wraps a
/// `Solid` body's `evaluate` + composes via `max()`.
#[derive(Debug, Clone)]
struct CupWallShellSdf {
    body: Solid,
    wall_thickness_m: f64,
}

impl Sdf for CupWallShellSdf {
    fn eval(&self, p: Point3<f64>) -> f64 {
        let body_dist = self.body.evaluate(&p);
        (body_dist - self.wall_thickness_m).max(-body_dist)
    }

    fn grad(&self, _p: Point3<f64>) -> Vector3<f64> {
        // `max()` composition's analytical gradient is multi-valued at
        // facet boundaries. `Solid::from_sdf`'s `FieldNode::UserFn`
        // bridges via finite-differences, so this analytical grad is
        // unused. Pick +Z arbitrarily (matches `FlangeSdf::grad`'s
        // convention of an arbitrary unit vector).
        Vector3::new(0.0, 0.0, 1.0)
    }
}

/// Compose the per-(layer × piece) mold-piece geometry as the pair
/// `(Solid, Vec<MatingTransform>)`:
///
/// - **Solid** = `CupWallShellSdf(layer_body, wall_thickness_m)
///   ∩ ribbon.halfspace_solid(side, ...) [∪ flange]`
///   — side-specific half-shell tracking the body's outer surface.
///   Each [`PieceSide`] returns its own halfspace intersect with
///   `overlap_m = 0` (post-§M-S1 flush mating; pre-§M used 0.5 mm
///   `RIBBON_PIECE_OVERLAP_M` for 1 mm seam-overlap). The
///   optional flange union (when `ribbon.flange` is
///   [`FlangeKind::Plate`][crate::flange::FlangeKind::Plate]) adds a
///   clamp-grip plate at the seam plane per
///   `docs/CF_CAST_SEAM_FLANGE_RECON.md` §F-13 S1.
///
/// **Post-§Q-1 (2026-05-26)**: the cup-wall is body-tracking via
/// `CupWallShellSdf`, not bounded by a `bounding_region` cuboid.
/// See the `CupWallShellSdf` docstring +
/// [[project-cf-cast-geometry-crispness-q1-finer-cells-blocked]]
/// for the architectural-correction rationale. Pre-§Q-1 form was
/// `bounding_region.subtract(layer_body).intersect(halfspace)`;
/// the cuboid faces produced MC topology ambiguity at finer cells
/// when the flange's lateral reach exceeded the cuboid's padding.
/// - **`Vec<MatingTransform>`** =
///   1. Pour-gate + vent
///      [`crate::mesh_csg::MatingTransform::SubtractCylinder`] ops
///      (S7). The full-length cylinder is subtracted from the
///      half-shell; the SDF halfspace handles per-side bisection by
///      construction (cylinder portion outside the half-shell is a
///      no-op).
///
/// ⚠ **This paragraph used to say that post-S3/S4 "all mating
/// features other than the pour-gate live SDF-side … NOT in the
/// `Vec<MatingTransform>`", citing §G-12 #2. It is backwards now.**
/// The mating features — pour gate, plug-lock socket, dowel holes,
/// bolt pattern — apply **post-MC**, through the
/// `Vec<MatingTransform>` this function returns. The plug-lock
/// socket is a side-agnostic single primitive and each piece carves
/// whichever half of cup-wall material it owns; see
/// [`crate::plug::build_plug_lock_socket_transform`]. The cup-pin
/// union/subtract path the old text described was retired whole in
/// §M-S4 along with the `crate::registration` module, replaced by
/// the symmetric dowel-hole pattern.
///
/// What genuinely remains SDF-side is the seam cut. The cup-piece
/// Solid's SDF is **negative inside the cup-wall material** on the
/// half-shell side, and the side-specific cut is already baked in
/// via the ribbon's half-space intersect, so per-side bisection
/// happens by construction rather than by a per-side op.
/// `apply_mating_transforms` then runs the mating ops post-MC
/// against the half-shell mesh; primitive portions lying outside
/// the half-shell volume contribute nothing (a no-op for the
/// subtract variants).
///
/// Recon-4 (P) reverted the seam cut from a post-MC
/// [`crate::mesh_csg::MatingTransform::SeamTrim`] back to this SDF
/// half-space intersect; see
/// `docs/CF_CAST_SEAM_FACE_FILM_RECON_PLAN.md` §F-2 + the module
/// docstring for the architectural-correction rationale.
/// [`crate::mesh_csg::MatingTransform::SeamTrim`] remains in the
/// enum as a defensive primitive (its `apply_one` arm still runs)
/// but is no longer emitted here.
///
/// `layer_body` is taken by reference and cloned into the result;
/// the underlying [`cf_design::Solid`] is internally `Arc`-shared
/// so cloning is cheap (no geometry duplication).
///
/// # Errors
///
/// - [`CastError::InfiniteBounds`] with [`CastTarget::LayerBody`]
///   (post-§Q-1, 2026-05-26) if `layer_body.bounds()` returns
///   `None`. The cup-piece's MC sampling bounds derive from the
///   body's AABB expanded by `max(wall_thickness_m,
///   flange_width_m) + [MC_BOUNDS_PAD_M]`. Pre-§Q-1 the bounds came
///   from `bounding_region` and an unbounded `layer_body` was
///   allowed; post-§Q-1 the body must be bounded. The error's
///   `layer_index` is hardcoded to `0` because `compose_piece_solid`
///   doesn't receive the caller's layer index — in production all
///   per-layer bodies are bounded so this defensive guard only
///   fires in test fixtures that explicitly construct unbounded
///   `Solid::plane` bodies.
pub fn compose_piece_solid(
    layer_body: &Solid,
    wall_thickness_m: f64,
    ribbon: &Ribbon,
    side: PieceSide,
) -> Result<(Solid, Vec<MatingTransform>), CastError> {
    // Single-piece composer (v1 export + tests). The seam-placement solver is a
    // whole-layer-stack operation in the v2 pipeline (it shares one pattern across
    // layers, §3.8); here the single body IS the stack, so it's a 1-layer solve.
    // Dowels first, then bolts exclude their footprints (§3.6); empty slices (no
    // flange, or nothing placed) yield no fasteners.
    let bounds = layer_mc_bounds(layer_body, wall_thickness_m, ribbon)?;
    // Placement happens iff a flange exists (ANY kind — `lateral_reach_m`, not the
    // Plate-only `spec()`). The planners take the `FlangeKind` and derive the
    // per-kind feasibility regime internally.
    let (dowel_plan, bolt_plan, demand_flange) = if ribbon.flange.lateral_reach_m().is_some() {
        let bodies = [layer_body];
        let layer_bounds = [bounds];
        // Shared seam loop (S5d-(A)): build the single layer's loop once, feed both
        // planners — same dedup as the v2 stack path, here a 1-element stack.
        let layer_loops = crate::seam_placement::build_layer_loops(
            &bodies,
            &layer_bounds,
            ribbon,
            &ribbon.flange,
        );
        let dowels = ribbon.dowel_hole.spec().map(|dowel_spec| {
            crate::dowel_hole::plan_smart_dowel_placements(
                &layer_loops,
                dowel_spec,
                &ribbon.flange,
                wall_thickness_m,
            )
        });
        let dowel_footprint_r = ribbon
            .dowel_hole
            .spec()
            .map(crate::dowel_hole::smart_dowel_footprint);
        let bolts = ribbon.bolt_pattern.spec().map(|bolt_spec| {
            crate::bolt_pattern::plan_smart_bolt_placements(
                &layer_loops,
                bolt_spec,
                &ribbon.flange,
                wall_thickness_m,
                dowel_footprint_r,
                dowels.as_deref(),
            )
        });
        // Demand flange (§4): generate the single layer's scalloped flange to fit
        // the placed fasteners, reusing the shared loop's profile for the seal ring
        // (consume `layer_loops` after the planners borrowed it). `Plate`/`None`
        // leave this `None` (the plate flange is built in `compose_piece_shared`).
        let demand_flange = if let crate::flange::FlangeKind::Demand(demand_spec) = &ribbon.flange {
            let land_outer = demand_spec.land_inner_offset_m + demand_spec.land_width_m;
            let bolt_boss_r =
                crate::bolt_pattern::BOLT_WASHER_RADIUS_M + demand_spec.boss_wall_margin_m;
            let dowel_boss_r = dowel_footprint_r.map(|f| f + demand_spec.boss_wall_margin_m);
            layer_loops
                .into_iter()
                .next()
                .flatten()
                .map(|(profile, _excl)| {
                    let mut fasteners: Vec<(Point2, f64)> = Vec::new();
                    if let (Some(plan), Some(boss_r)) = (dowels.as_ref(), dowel_boss_r)
                        && let Some(centers) = plan.first()
                    {
                        fasteners.extend(centers.iter().map(|&c| (c, boss_r)));
                    }
                    if let Some(centers) = bolts.as_ref().and_then(|p| p.first()) {
                        fasteners.extend(centers.iter().map(|&c| (c, bolt_boss_r)));
                    }
                    let tadpoles =
                        crate::seam_placement::build_tadpoles(&profile, &fasteners, land_outer);
                    crate::flange::build_demand_flange_solid(
                        &profile,
                        ribbon,
                        demand_spec,
                        &tadpoles,
                        bounds,
                    )
                })
        } else {
            None
        };
        (dowels, bolts, demand_flange)
    } else {
        (None, None, None)
    };
    let dowel_slice: &[Point2] = dowel_plan
        .as_ref()
        .and_then(|d| d.first())
        .map_or(&[], Vec::as_slice);
    let bolt_slice: &[Point2] = bolt_plan
        .as_ref()
        .and_then(|b| b.first())
        .map_or(&[], Vec::as_slice);
    let shared = compose_piece_shared(
        layer_body,
        wall_thickness_m,
        ribbon,
        dowel_slice,
        bolt_slice,
        demand_flange,
    )?;
    compose_piece_with_shared(layer_body, wall_thickness_m, ribbon, side, &shared)
}

/// Side-independent precompute shared by both [`PieceSide`]s of a
/// layer. Built once by [`compose_piece_shared`] and consumed by
/// [`compose_piece_with_shared`] for each half.
///
/// §MA-S1a (`docs/CF_CAST_MESHING_ARCHITECTURE_RECON.md` §MA-6 option
/// G): the flange's `Silhouette2d` extraction is the dominant
/// per-piece cost (S0 profile §MA-7, ~70% of compose) and is the body
/// seam-plane cross-section — **identical for both halves**. Holding
/// it here removes the redundant per-side recomputation with
/// bit-identical output (each side only adds the cheap halfspace
/// intersect + body subtract).
#[derive(Debug, Clone)]
pub struct PieceShared {
    /// MC sampling bounds (`body_bounds` expanded by the cup-wall /
    /// flange reach) — side-independent, reused by both halves.
    mc_bounds: Aabb,
    /// The symmetric (pre-halfspace-cut) flange solid, with its 2D
    /// silhouette already extracted. `None` when the ribbon has no
    /// flange. Each side cheaply `.intersect`s its own halfspace; the
    /// expensive `Silhouette2d` build happens ONCE here, not per side.
    flange_unsplit: Option<Solid>,
    /// Post-MC mesh-CSG transforms (pour gate, plug-lock socket, dowel
    /// holes, bolt pattern). All side-agnostic by construction, so
    /// they are built once and cloned into each side's result.
    transforms: Vec<MatingTransform>,
}

/// MC sampling bounds for a layer: `body_bounds` expanded by
/// `max(wall_thickness, flange_width) + ε`.
///
/// §Q-1 (2026-05-26): the cup-wall shell SDF + flange SDF must BOTH sample
/// within this region for MC to resolve their outer surfaces correctly.
/// Pre-§Q-1 the bounds came from `bounding_region.bounds()` (a cuboid sized only
/// for `wall_thickness_m` past the body) — too small to enclose the flange's
/// 20 mm lateral reach. See
/// [[project-cf-cast-geometry-crispness-q1-finer-cells-blocked]].
///
/// Shared by [`compose_piece_shared`] and the smart-placement planner
/// (`spec::plan_smart_bolt_placements`) so both build silhouettes over the same
/// region.
///
/// # Errors
///
/// [`CastError::InfiniteBounds`] with [`CastTarget::LayerBody`] if
/// `layer_body.bounds()` is `None`.
pub(crate) fn layer_mc_bounds(
    layer_body: &Solid,
    wall_thickness_m: f64,
    ribbon: &Ribbon,
) -> Result<Aabb, CastError> {
    let body_bounds =
        layer_body
            .bounds()
            .ok_or(CastError::InfiniteBounds(CastTarget::LayerBody {
                layer_index: 0,
            }))?;
    let flange_extent = ribbon.flange.lateral_reach_m().unwrap_or(0.0);
    let mc_pad = wall_thickness_m.max(flange_extent) + MC_BOUNDS_PAD_M;
    Ok(body_bounds.expanded(mc_pad))
}

/// Build the side-independent half of [`compose_piece_solid`].
///
/// Returns the MC bounds, the un-split flange solid (with its
/// silhouette), and the post-MC `MatingTransform`s — all computed ONCE
/// per layer and reused for both [`PieceSide`]s via
/// [`compose_piece_with_shared`].
///
/// The `Silhouette2d::from_body_in_plane` extraction (the dominant
/// per-piece cost, S0 profile §MA-7) samples the same body
/// cross-section for both halves, so factoring it here removes the
/// redundant per-side recomputation with bit-identical output. See
/// `docs/CF_CAST_MESHING_ARCHITECTURE_RECON.md` §MA-6 option G / §MA-10
/// S1a. The pour-gate, plug-lock socket, dowel-hole, and bolt-pattern
/// transform builders are all side-agnostic (none take a `PieceSide`),
/// so they likewise move here.
///
/// `smart_dowels` / `smart_bolts`, when `Some`, carry the seam-placement
/// solver's per-layer dowel (S4) / bolt (S3) centers; `None` uses the legacy
/// uniform loop. See [`crate::dowel_hole::build_dowel_hole_transforms`] /
/// [`crate::bolt_pattern::build_bolt_pattern_transforms`].
///
/// # Errors
///
/// - [`CastError::InfiniteBounds`] with [`CastTarget::LayerBody`] if
///   `layer_body.bounds()` returns `None` (same condition as
///   [`compose_piece_solid`]).
pub fn compose_piece_shared(
    layer_body: &Solid,
    wall_thickness_m: f64,
    ribbon: &Ribbon,
    smart_dowels: &[Point2],
    smart_bolts: &[Point2],
    demand_flange: Option<Solid>,
) -> Result<PieceShared, CastError> {
    let mc_bounds = layer_mc_bounds(layer_body, wall_thickness_m, ribbon)?;

    // §MA-S1a: build the symmetric (pre-halfspace) flange solid ONCE
    // here — its `Silhouette2d` extraction (the S0-dominant cost) is
    // the body's seam-plane cross-section, identical for both halves.
    // Each side applies the cheap halfspace intersect + body subtract
    // in `compose_piece_with_shared`.
    //
    // Plate → built here from the body silhouette. Demand → the per-layer
    // scalloped flange the seam-placement solver pre-built from the placed
    // fasteners (`spec::compute_smart_placements`), passed in as `demand_flange`
    // (it needs the placement, which is solved before composing). `None` → no
    // flange (`FlangeKind::None`, or an empty-silhouette demand layer).
    let flange_unsplit =
        match &ribbon.flange {
            crate::flange::FlangeKind::None => None,
            crate::flange::FlangeKind::Plate(flange_spec) => Some(
                crate::flange::build_flange_solid(layer_body, ribbon, flange_spec, mc_bounds),
            ),
            crate::flange::FlangeKind::Demand(_) => demand_flange,
        };

    // Post-mortem salvage (2026-05-24): the S4 plug-floor-lock socket
    // is emitted as a POST-MC mesh-CSG transform via
    // [`MatingTransform::SubtractTruncatedPyramid`]. Restores the
    // prior mating-features arc S6 architecture (POST-MC primitives
    // carry their own native hull resolution; pose discipline per
    // the recon-4 (P) framework keeps placement CONTAINED /
    // PROTRUDING). The plug-lock socket is **side-agnostic** —
    // both Negative + Positive cup pieces apply the same
    // SubtractTruncatedPyramid to carve the matching cavity from
    // whichever half of cup-wall material exists on each piece.
    // See [[feedback-read-prior-arc-memory-before-architectural-decisions]]
    // for the post-mortem on why pre-MC SDF composition (the prior
    // S3/S4 architecture) was abandoned.
    //
    // §M-S4 (2026-05-27): the legacy cup-pin registration path is
    // retired (`build_registration_transforms` deleted along with
    // the entire `crate::registration` module). The symmetric dowel-
    // hole pattern shipped in §M-S2 (below) replaces it. See
    // [[project-cf-cast-unified-mating-plane-recon]] §M-S4.
    // Apex-axial carves its bore via the integral split funnel in the cup
    // SDF (`compose_piece_with_shared`), NOT a post-MC cylinder — so DROP the
    // pour leg from the post-MC carve set for that layout (else the bore is
    // carved twice). `build_pour_gate_transforms` still returns the leg for
    // the seam-placement solver's pour-exclusion footprint; only the carve is
    // suppressed here. V-at-dome keeps its post-MC pour + vent legs.
    let apex_axial = matches!(
        &ribbon.pour_gate,
        crate::pour::PourGateKind::Default(spec)
            if spec.layout == crate::pour::PourGateLayout::ApexAxial
    );
    let mut transforms = if apex_axial {
        Vec::new()
    } else {
        build_pour_gate_transforms(ribbon)
    };
    if let Some(plug_lock_socket) = build_plug_lock_socket_transform(ribbon) {
        transforms.push(plug_lock_socket);
    }
    // §M-S2 (2026-05-27): symmetric dowel-hole registration. Same
    // transforms for both Negative + Positive sides — each
    // SubtractCylinder spans the seam plane and carves matching
    // holes from whichever cup-half material exists. Workshop user
    // inserts loose PLA dowels at assembly time to register the two
    // halves laterally. Per [[project-cf-cast-unified-mating-plane-recon]] §M-S2.
    //
    // Seam-placement solver: `smart_dowels` are the per-layer seam-plane centers
    // the solver resolved + cross-layer-validated. Dowels are solved FIRST across
    // the whole layer stack (`spec::plan_smart_dowel_placements`) and the bolt run
    // excludes their footprints (§3.6), so they thread in here. An empty slice
    // (the solve placed nothing) emits no dowels.
    if let Some(dowel_spec) = ribbon.dowel_hole.spec() {
        transforms.extend(crate::dowel_hole::build_dowel_hole_transforms(
            smart_dowels,
            ribbon,
            dowel_spec,
        ));
    }
    // §B (2026-05-27): M5 through-bolt clamp pattern. Identical
    // SubtractCylinder set on both Negative + Positive sides —
    // each cylinder spans the seam plane through both halves' flange
    // material so a single M5 bolt passes through the corresponding
    // holes to clamp the assembled mold. Workshop user supplies the
    // M5 bolts + washers + nuts. Per
    // [[project-cf-cast-flange-continuity-bolt-pattern-recon]] §B-S1.
    //
    // Seam-placement solver: `smart_bolts` are the per-layer seam-plane centers
    // resolved once over the whole layer stack (`spec::plan_smart_bolt_placements`)
    // so all layers share one pattern, excluding the dowel footprints (§3.6). An
    // empty slice emits no bolts.
    if let Some(bolt_spec) = ribbon.bolt_pattern.spec() {
        // The bolt cylinder's half-length needs the flange's per-half thickness,
        // read via `thickness_m()` (Some for ANY flange kind — Plate + Demand —
        // not the Plate-only `spec()`). No flange → no material to clamp →
        // silently no-op (cf-cast-cli's validate surfaces it as a config error).
        if let Some(flange_thickness_m) = ribbon.flange.thickness_m() {
            transforms.extend(crate::bolt_pattern::build_bolt_pattern_transforms(
                smart_bolts,
                ribbon,
                bolt_spec,
                flange_thickness_m,
            ));
        }
    }
    // **Cup-side cap-plane trim STAYS DISABLED.** A `SeamTrim` is a
    // HALFSPACE cut, but the cup STRADDLES the cap plane (cavity walls
    // above it, floor base below it). Empirically (S2 of
    // CF_CAST_ORGANIC_PARTS_RECON.md, 2026-05-28): re-enabling the
    // SeamTrim — even with the plug-side's 1 µm bias — bisected the cup
    // (a 172 mm full half collapsed to a 23 mm floor stub), because the
    // halfspace deletes everything on one side. Flattening an INTERNAL
    // cavity floor while keeping material on both sides needs a BOUNDED
    // op (C-B2 `UnionCuboid`-style slab), not a halfspace. See the recon
    // §4.2 / §9 C2. `build_cup_cap_trim_transform` is retained (dormant,
    // with the bias) for that future slab-anchored reuse.

    Ok(PieceShared {
        mc_bounds,
        flange_unsplit,
        transforms,
    })
}

/// Assemble one [`PieceSide`]'s mold-piece from a [`PieceShared`].
///
/// The cheap, side-dependent half of [`compose_piece_solid`]: the
/// cup-wall shell ∩ this side's halfspace, ∪ the shared flange clipped
/// to this side. The transforms are cloned from `shared` (side-agnostic).
///
/// Factoring the silhouette-bearing invariant work into
/// [`compose_piece_shared`] lets a layer's two halves share it
/// (§MA-S1a). This path is bit-identical to the pre-split
/// `compose_piece_solid`: the per-side flange is exactly
/// `build_flange_solid(...) ∩ halfspace(side) ∖ body`, which is what
/// `build_flange_solid_for_side(...).subtract(body)` computed before —
/// only now the `build_flange_solid` silhouette is built once and the
/// resulting `Solid` is cloned per side (clone is `Arc`-cheap and
/// evaluates identically, so MC samples the same field).
///
/// # Errors
///
/// Infallible in practice (always returns `Ok`); the `Result` return
/// mirrors [`compose_piece_solid`] for a uniform call site and to keep
/// room for future fallible per-side composition steps.
pub fn compose_piece_with_shared(
    layer_body: &Solid,
    wall_thickness_m: f64,
    ribbon: &Ribbon,
    side: PieceSide,
    shared: &PieceShared,
) -> Result<(Solid, Vec<MatingTransform>), CastError> {
    // Integral split funnel + pour bore (apex-axial only — recon §7.8): an
    // SDF cone+bore fused into the cup so the seam halfspace intersect
    // bisects it (its axis lies IN the seam plane). `None` for the legacy
    // V-at-dome layout (its bore is the post-MC `SubtractCylinder` in
    // `shared.transforms`) or a ribbon without a pour gate. Sized to the
    // ribbon's gate radius (commit 1: one radius for all layers; per-layer
    // override threads in here later).
    let bore_radius_m = match &ribbon.pour_gate {
        crate::pour::PourGateKind::Default(spec) => spec.gate_radius_m,
        crate::pour::PourGateKind::None => 0.0,
    };
    let channel = build_integral_pour_channel(ribbon, layer_body, bore_radius_m);

    // Expand the cup MC bounds to enclose the funnel protrusion (it sticks
    // out past the body+flange box). LOCAL to this final cup MC — the
    // placement/silhouette bounds in `shared` are untouched, so fastener
    // placement is unaffected by the funnel.
    let mut mc_bounds = shared.mc_bounds;
    if let Some(IntegralPourChannel {
        funnel_cone: Some(cone),
        ..
    }) = &channel
        && let Some(cb) = cone.bounds()
    {
        mc_bounds = Aabb::new(
            Point3::new(
                mc_bounds.min.x.min(cb.min.x),
                mc_bounds.min.y.min(cb.min.y),
                mc_bounds.min.z.min(cb.min.z),
            ),
            Point3::new(
                mc_bounds.max.x.max(cb.max.x),
                mc_bounds.max.y.max(cb.max.y),
                mc_bounds.max.z.max(cb.max.z),
            ),
        );
    }

    // Pre-S4 / recon-4 (P) SDF seam: side-specific half-space
    // intersect at the SDF level. The biased halfspace's SDF is
    // exactly linear; MC interpolates seam-cap vertices on the seam
    // plane to f64 precision per §F-4. S5/S6/S7 mating-features
    // mesh-CSG cylinder primitives compose post-MC against the
    // resulting half-shell mesh.
    // §M-S1 (2026-05-27): overlap_m = 0 throughout (flush mating).
    // Pre-§M used `RIBBON_PIECE_OVERLAP_M = 0.5 mm` which created a
    // stepped mating face vs the flange's already-zero overlap.
    let halfspace = ribbon.halfspace_solid(side, mc_bounds, 0.0);

    // §Q-1: cup-wall as body-tracking shell, not bounding cuboid.
    // See [`CupWallShellSdf`] docstring for the architectural
    // rationale. The shell SDF + `mc_bounds` give MC a clean
    // sampling region around the body's outer shell with no
    // cuboid SDF zero-set passing through flange interior.
    let shell = Solid::from_sdf(
        CupWallShellSdf {
            body: layer_body.clone(),
            wall_thickness_m,
        },
        mc_bounds,
    );
    let mut base_piece = shell.intersect(halfspace);

    // S1 of `docs/CF_CAST_SEAM_FLANGE_RECON.md` §F-13: when
    // `ribbon.flange` is `FlangeKind::Plate(spec)`, union the
    // per-side flange SDF into the cup-piece base. The flange is a
    // flat slab at the seam plane extending OUTWARD from the body
    // cavity perimeter. Pre-§Q-1 the flange's halfspace cut
    // explicitly used zero overlap_m so the cup-wall × flange
    // junction was flush; post-§Q-1 the cup-wall is body-tracking
    // (shell SDF) and the flange's outer reach is fully inside
    // `mc_bounds`, so no cuboid face × flange interaction can
    // produce MC ambiguity. `FlangeKind::None` short-circuits
    // (`shared.flange_unsplit` is `None`).
    //
    // §F-S1 follow-up (2026-05-27): subtract the layer body from the
    // flange before unioning. The §F-S1 silhouette-based FlangeSdf
    // uses 2D point-to-silhouette-curve distance, which has no
    // awareness of the body's 3D extent — at points where the body
    // bulges in ±Y past the seam-plane silhouette (sock fabric
    // bunching on top of capsule curves), the flange would otherwise
    // extend into the body's 3D interior and create floating shards
    // of cup material inside the body cavity after the cup-piece
    // union. `flange ∖ body` clips the flange to "outside body in
    // 3D", restoring 3D-body-respect without losing the §F-S1
    // concavity fix (flange material in the seam plane outside the
    // silhouette curve = outside body in 3D too). See workshop
    // cf-view smoke after §F-S2 production regen for the shard
    // diagnostic that triggered this follow-up.
    if let Some(flange_unsplit) = &shared.flange_unsplit {
        let flange = flange_unsplit
            .clone()
            .intersect(ribbon.halfspace_solid(side, mc_bounds, 0.0));
        let flange_clipped = flange.subtract(layer_body.clone());
        base_piece = base_piece.union(flange_clipped);
    }

    // Fuse the integral split funnel (recon §7.8): union this side's
    // half-cone (the seam halfspace bisects the full cone, its axis lying IN
    // the seam plane), then subtract the full pour lumen — carving the bore
    // through the wall into the cavity AND the widened funnel lumen. The
    // full-lumen subtract from a half-piece is side-safe (it only removes
    // material that exists on this side), so the channel re-registers into
    // one round hole on assembly and the cured sprue lifts out of the open
    // half-troughs. `None` (V-at-dome / no pour gate) leaves `base_piece`
    // unchanged — that layout's bore stays the post-MC `SubtractCylinder`.
    if let Some(channel) = channel {
        if let Some(cone) = channel.funnel_cone {
            let half_cone = cone.intersect(ribbon.halfspace_solid(side, mc_bounds, 0.0));
            base_piece = base_piece.union(half_cone);
        }
        base_piece = base_piece.subtract(channel.lumen);
    }

    // §MA-S1b: prepend the exact post-MC cavity-floor flattening ops
    // (dip-fill union + bump-cut subtract) BEFORE the shared transforms
    // so they run ahead of the plug-lock socket subtract — the socket
    // then carves into a flat exact floor (crisp floor↔socket junction).
    // Empty unless `ribbon.flat_cavity_floor` is set AND the ribbon has a
    // planar seam + cap-plane hint (else a no-op).
    let mut transforms =
        build_cavity_floor_slab_transforms(layer_body, ribbon, wall_thickness_m, side);
    transforms.extend(shared.transforms.iter().cloned());
    Ok((base_piece, transforms))
}

/// §MA-S1b spike: build the post-MC cavity-floor flattening ops for `side`.
///
/// Returns a (dip-filler UNION, bump-cutter SUBTRACT) pair that together
/// force the cavity floor flat at the cap plane: the union fills MC
/// undershoot dips, the subtract shaves MC overshoot bumps. Both
/// footprints follow the body's cap-plane cross-section (ray-sampled)
/// and are seam-clipped (1 µm CONTAINED bias) to this piece's side, so
/// the floor↔socket↔seam junction comes out crisp without adding
/// material past the mating face or notching the organic wall. Returns
/// an empty `Vec` for a ribbon lacking a planar seam or cap-plane.
// The ray-march below casts small bounded loop indices (k < SAMPLES = 48,
// step counts < r_max/step ≈ 300) to f64 and the step bound to usize —
// all exact / in-range, no meaningful precision or truncation loss.
#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss
)]
fn build_cavity_floor_slab_transforms(
    layer_body: &Solid,
    ribbon: &Ribbon,
    wall_thickness_m: f64,
    side: PieceSide,
) -> Vec<MatingTransform> {
    const BIAS_M: f64 = 1.0e-6;
    const SAMPLES: usize = 48;
    if !ribbon.flat_cavity_floor {
        return Vec::new();
    }
    let Some((cap_centroid, cap_normal_vec)) = ribbon.pour_end_hint else {
        return Vec::new();
    };
    let Some((seam_point, seam_normal)) = ribbon.planar_seam else {
        return Vec::new();
    };
    let n = Unit::new_normalize(cap_normal_vec).into_inner();

    // In-cap-plane orthonormal basis for cross-section ray sampling.
    let seed = if n.z.abs() < 0.9 {
        Vector3::z()
    } else {
        Vector3::x()
    };
    let u = (seed - n * n.dot(&seed)).normalize();
    let v = n.cross(&u);

    // Ray-sample the body's cap-plane cross-section. Sample 0.5 mm toward
    // the cavity (−cap_normal = body interior) so the section is cleanly
    // inside (body.evaluate < 0); march outward to the exit. Each
    // direction's exit becomes a footprint boundary radius.
    let p0 = cap_centroid - n * 0.0005;
    // Precondition: the seed point must be INSIDE the body. The march steps
    // OUTWARD only, so it finds a wall only when it starts inside. If the
    // cap centroid is not interior (a concavity/hole, or the convex-hull
    // centroid of a lobed cross-section landing in a gap), every ray exits
    // at step 0, collapsing the footprint to a degenerate sub-mm prism
    // sitting at the centroid (a floating sliver once applied). No-op
    // instead of emitting that garbage.
    debug_assert!(
        layer_body.evaluate(&p0) < 0.0,
        "flat_cavity_floor: cap centroid not interior to the body — \
         cross-section ray sampling would collapse",
    );
    if layer_body.evaluate(&p0) >= 0.0 {
        return Vec::new();
    }
    let step = 0.0005_f64;
    // Upper bound on any in-plane reach from an interior point: the body's
    // own AABB diagonal (capped at a generous fixed ceiling, and used as
    // the fallback when the body is unbounded). A ray that fails to find a
    // wall within this bound is a runaway — a body wider than expected, or
    // a tangent ray skimming solid material — and is DROPPED below rather
    // than contributing an r_max-radius point to the convex-hull prism.
    // Without this a single missed ray ballooned the slab to a ~150 mm
    // prism unioned/subtracted far past the cavity wall.
    let r_max = layer_body
        .bounds()
        .map_or(0.150_f64, |b| (b.max - b.min).norm())
        .min(0.150_f64);
    let margin_m = 0.0005_f64;
    // Dip-filler depth into the floor base; stay within the floor depth.
    let total_thick = (wall_thickness_m * 0.8).min(0.004);
    let max_steps = (r_max / step).ceil() as usize;
    let mut reaches: Vec<(Vector3<f64>, f64)> = Vec::with_capacity(SAMPLES);
    for k in 0..SAMPLES {
        let theta = std::f64::consts::TAU * (k as f64) / (SAMPLES as f64);
        let dir = u * theta.cos() + v * theta.sin();
        // March outward until the body cross-section exits (evaluate > 0).
        // A direction that never exits within r_max is a runaway: drop it
        // (don't fall back to r_max, which would balloon the hull prism).
        let mut reach = None;
        for s in 0..max_steps {
            let r = step * (s as f64);
            if layer_body.evaluate(&(p0 + dir * r)) > 0.0 {
                reach = Some(r);
                break;
            }
        }
        if let Some(r) = reach {
            reaches.push((dir, r));
        }
    }
    // Require a wall in at least half the directions. A footprint built from
    // a handful of surviving rays (the rest runaway) would chord across huge
    // gaps and mis-shape the slab; below half coverage, no-op rather than
    // emit a malformed prism.
    if reaches.len() < SAMPLES / 2 {
        return Vec::new();
    }

    // Seam clip: keep this piece's side, biased 1 µm in (CONTAINED).
    // Negative keeps (p − seam_point)·seam_normal < 0; Positive > 0 →
    // keep-normal = −side.sign() · seam_normal.
    let seam_keep_normal = Unit::new_normalize(seam_normal.into_inner() * (-side.sign()));
    let seam_offset_m = seam_keep_normal.into_inner().dot(&seam_point.coords) + BIAS_M;

    // Dip-filler prism: footprint = cross-section + 0.5 mm (reaches into
    // the cup wall = CONTAINED), spanning d ∈ [−1 µm (cavity), +thick].
    let mut fill_pts: Vec<[f64; 3]> = Vec::with_capacity(SAMPLES * 2);
    // Bump-cutter prism: footprint = cross-section − 0.5 mm (inset off the
    // wall), spanning d ∈ [−3 mm (cavity), +1 µm (just into floor base)].
    let mut cut_pts: Vec<[f64; 3]> = Vec::with_capacity(SAMPLES * 2);
    for &(dir, r) in &reaches {
        let fill_lat = cap_centroid + dir * (r + margin_m);
        let fill_top = fill_lat - n * BIAS_M;
        let fill_bot = fill_lat + n * total_thick;
        fill_pts.push([fill_top.x, fill_top.y, fill_top.z]);
        fill_pts.push([fill_bot.x, fill_bot.y, fill_bot.z]);

        let cut_r = (r - margin_m).max(0.0);
        let cut_lat = cap_centroid + dir * cut_r;
        let cut_top = cut_lat - n * 0.003; // 3 mm into the cavity (above bumps)
        let cut_bot = cut_lat + n * BIAS_M; // 1 µm into the floor base
        cut_pts.push([cut_top.x, cut_top.y, cut_top.z]);
        cut_pts.push([cut_bot.x, cut_bot.y, cut_bot.z]);
    }

    vec![
        MatingTransform::UnionFloorSlab {
            params: FloorSlabParams {
                hull_points_m: fill_pts,
                seam_keep_normal,
                seam_offset_m,
            },
        },
        MatingTransform::SubtractFloorCap {
            params: FloorSlabParams {
                hull_points_m: cut_pts,
                seam_keep_normal,
                seam_offset_m,
            },
        },
    ]
}

#[cfg(test)]
mod tests {
    // Workspace lint policy allows unwrap/panic in tests for clean
    // assertion-failure prose; matches `spec.rs` + `ribbon.rs`.
    #![allow(clippy::unwrap_used, clippy::panic, clippy::expect_used)]

    use super::*;
    use crate::ribbon::SplitNormal;
    use cf_design::Solid;
    use nalgebra::{Point3, Vector3};

    /// Standard v2 piece test fixture:
    /// - layer body: 20 × 20 × 20 mm cuboid at origin
    /// - bounding region: 60 × 60 × 60 mm cuboid at origin (so the
    ///   cup wall is 20 mm thick on every face)
    /// - ribbon: 10 cm centerline along +X passing through origin
    ///   (so the body's centerline lies on it); +Y split-normal so
    ///   the binormal is +Z and the ribbon cuts at z = 0
    fn fixture() -> (Solid, Solid, Ribbon) {
        let layer_body = Solid::cuboid(Vector3::new(0.010, 0.010, 0.010));
        let bounding_region = Solid::cuboid(Vector3::new(0.030, 0.030, 0.030));
        let centerline = vec![Point3::new(-0.05, 0.0, 0.0), Point3::new(0.05, 0.0, 0.0)];
        let split = SplitNormal::new(Vector3::new(0.0, 1.0, 0.0)).unwrap();
        let ribbon = Ribbon::new(centerline, split).unwrap();
        (layer_body, bounding_region, ribbon)
    }

    /// Negative-side piece: covers the cup wall on the `-Z` side of
    /// the ribbon (binormal `+Z`, sign `+1` → SDF negative where
    /// `ribbon.sdf < +bias`, i.e., at and below the body's bottom).
    /// A query point in the cup wall below the body must be INSIDE
    /// (SDF < 0). Post-(P) the cup-piece [`Solid`] is side-specific
    /// again — the half-space intersect lives at the SDF level.
    #[test]
    fn negative_piece_contains_cup_wall_below_ribbon() {
        let (body, _region, ribbon) = fixture();
        let (piece, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Negative).unwrap();
        // Inside bounding region (-30 ≤ z ≤ +30 mm), outside body
        // (body z ∈ [-10, +10]), below ribbon (z < 0):
        let q = Point3::new(0.0, 0.0, -0.020);
        assert!(
            piece.evaluate(&q) < 0.0,
            "negative-side piece must contain cup-wall point at z = -20 mm; got {}",
            piece.evaluate(&q),
        );
    }

    /// Same negative-side piece: a cup-wall query ABOVE the ribbon
    /// must be OUTSIDE (the body's top hemisphere belongs to the
    /// positive piece). Restored from the pre-S4 form by recon-4
    /// (P) — the side-specific Solid distinguishes the two halves
    /// at the SDF level.
    #[test]
    fn negative_piece_excludes_cup_wall_above_ribbon() {
        let (body, _region, ribbon) = fixture();
        let (piece, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Negative).unwrap();
        let q = Point3::new(0.0, 0.0, 0.020);
        assert!(
            piece.evaluate(&q) > 0.0,
            "negative-side piece must exclude cup-wall point at z = +20 mm; got {}",
            piece.evaluate(&q),
        );
    }

    /// Body interior: every point inside the layer body must be
    /// OUTSIDE the piece (the body has been subtracted out).
    #[test]
    fn neither_piece_contains_layer_body_interior() {
        let (body, _region, ribbon) = fixture();
        // A point well inside the body but offset to one side of the
        // ribbon — without the body subtraction the negative piece
        // would CONTAIN this point.
        let q = Point3::new(0.0, 0.0, -0.005);
        let (neg, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Negative).unwrap();
        let (pos, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Positive).unwrap();
        assert!(
            neg.evaluate(&q) > 0.0,
            "negative piece must not contain body interior; got {}",
            neg.evaluate(&q),
        );
        assert!(
            pos.evaluate(&q) > 0.0,
            "positive piece must not contain body interior; got {}",
            pos.evaluate(&q),
        );
    }

    /// Outside the bounding region: both pieces must report outside
    /// (the `bounding_region` minuend pins the outer envelope).
    #[test]
    fn neither_piece_contains_points_outside_bounding_region() {
        let (body, _region, ribbon) = fixture();
        // Far outside the 30 mm half-extent bounding region.
        let q = Point3::new(0.10, 0.0, 0.0);
        let (neg, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Negative).unwrap();
        let (pos, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Positive).unwrap();
        assert!(
            neg.evaluate(&q) > 0.0,
            "neg piece must exclude far-out point"
        );
        assert!(
            pos.evaluate(&q) > 0.0,
            "pos piece must exclude far-out point"
        );
    }

    /// Negative and Positive pieces partition the cup material:
    /// at a cup-wall point on the `-Z` side, the negative piece is
    /// inside (SDF < 0) and the positive piece is outside (SDF > 0),
    /// with opposite signs at the symmetric `+Z` point. Restored
    /// from the pre-S4 form by recon-4 (P) — side-specific Solid
    /// makes the partition observable at the SDF layer.
    #[test]
    fn pieces_partition_cup_material_symmetrically() {
        let (body, _region, ribbon) = fixture();
        let (neg, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Negative).unwrap();
        let (pos, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Positive).unwrap();

        let q_below = Point3::new(0.0, 0.0, -0.020);
        let q_above = Point3::new(0.0, 0.0, 0.020);

        // Below: in negative piece, out of positive piece.
        assert!(neg.evaluate(&q_below) < 0.0);
        assert!(pos.evaluate(&q_below) > 0.0);
        // Above: out of negative, in positive.
        assert!(neg.evaluate(&q_above) > 0.0);
        assert!(pos.evaluate(&q_above) < 0.0);
    }

    /// §M-S1 (2026-05-27): at the ribbon seam (z = 0 inside the cup
    /// wall), BOTH pieces' SDFs evaluate to exactly 0 — the flush
    /// mating plane invariant. Pre-§M this test asserted the seam
    /// overlap (SDF = -0.5 mm both sides); post-§M asserts coplanar
    /// flush mating (SDF = 0 both sides, ±FP-precision). Per
    /// [[project-cf-cast-unified-mating-plane-recon]] §M-S1.
    #[test]
    fn both_pieces_meet_flush_at_ribbon_seam() {
        let (body, _region, ribbon) = fixture();
        let (neg, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Negative).unwrap();
        let (pos, _) = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Positive).unwrap();
        // Cup wall on the ribbon seam: y outside body, x within
        // bounding, z = 0 (the ribbon's zero plane).
        let q_seam = Point3::new(0.0, 0.020, 0.0);
        let neg_sdf = neg.evaluate(&q_seam);
        let pos_sdf = pos.evaluate(&q_seam);
        // Both pieces' SDFs at the exact seam plane should be 0
        // (boundary). With overlap_m = 0, the halfspace SDF is 0 at
        // z=0 and the cup-piece SDF = max(shell_sdf, 0) = max(negative,
        // 0) = 0 at any seam-plane point inside the shell.
        assert!(
            neg_sdf.abs() < 1e-12,
            "Negative piece SDF at seam plane must be 0 ± FP precision; \
             got {neg_sdf}",
        );
        assert!(
            pos_sdf.abs() < 1e-12,
            "Positive piece SDF at seam plane must be 0 ± FP precision; \
             got {pos_sdf}",
        );
        // Symmetry: both report identical SDF at seam.
        assert!(
            (neg_sdf - pos_sdf).abs() < 1e-12,
            "both pieces' SDFs at the seam must match by symmetry; \
             got neg={neg_sdf} pos={pos_sdf}",
        );
    }

    /// Mesh-level test fixture pipeline: compose Solid → MC →
    /// post-CSG mating-features. Returns the post-CSG `IndexedMesh`
    /// in mm world coords, exactly the geometry that flows to F4 +
    /// STL-export in the live `mesh_and_gate_v2_*` sites.
    fn mesh_piece_through_p_pipeline(
        body: &Solid,
        _bounding: &Solid,
        ribbon: &Ribbon,
        side: PieceSide,
        cell_size_m: f64,
    ) -> mesh_types::IndexedMesh {
        use crate::mesh_csg::apply_mating_transforms;
        use crate::mesher::solid_to_mm_mesh;
        let target = CastTarget::MoldPiece {
            layer_index: 0,
            piece_side: side,
        };
        let (solid, transforms) = compose_piece_solid(body, 0.020, ribbon, side).unwrap();
        let mesh = solid_to_mm_mesh(&solid, cell_size_m, target).expect("MC must succeed");
        apply_mating_transforms(mesh, &transforms, target).expect("CSG must succeed")
    }

    /// Recon-4 (P) §F-4 falsification gate, promoted from the
    /// synthetic `mesh_csg::tests::f4_synthetic_presdf_seam_is_bit_precise_flat`
    /// probe to a production-fixture gate (mirrors the S4-era
    /// `s4_mating_face_is_mathematically_flat_and_coplanar` test
    /// structure on the pre-S4 SDF form).
    ///
    /// The SDF formula `bounding ∖ body ∩ halfspace` evaluates to
    /// the halfspace SDF (signed distance to a plane) at the seam
    /// plane: bounding interior negative; body exterior positive;
    /// the intersect's max-operator surfaces the halfspace's
    /// exactly-zero value. MC interpolates linearly between adjacent
    /// cell-corner SDF values, so for a linear SDF the interpolated
    /// vertex lands ON the SDF = 0 surface (to f64 precision modulo
    /// gradient + max-operator noise). The seam plane is at
    /// `signed_dist = 0`; each side's cap-vertex extreme along the
    /// kept-side normal lies at `signed_dist = 0` (post-§M-S1 flush
    /// mating; pre-§M this was `±RIBBON_PIECE_OVERLAP_M`).
    ///
    /// Verifies the three pre-S4 form invariants:
    ///
    /// 1. Each piece's seam-cap vertex extreme is at
    ///    `signed_dist = 0` to within 1 µm (the synthetic §F-4 probe
    ///    hit 0.000000 mm; production curved geometry may add small
    ///    noise — kept at 1 µm strict, with the 10 µm relaxed
    ///    fallback documented in
    ///    `docs/CF_CAST_SEAM_FACE_FILM_RECON_PLAN.md` §F-5 #2).
    /// 2. The two pieces' cap planes are coplanar at `signed_dist`
    ///    = 0 (post-§M-S1: zero offset between caps; pre-§M offset
    ///    was `2 × RIBBON_PIECE_OVERLAP_M = 1 mm`).
    /// 3. No vertex escapes the kept half-space.
    ///
    /// Locks the §F-4 architectural-claim audit (pre-S4 SDF seam is
    /// bit-precise flat, contrary to S4's implicit premise that
    /// pre-S4 was NOT flat). Future seam-mechanism migrations can't
    /// silently regress.
    #[test]
    fn mating_face_is_mathematically_flat_and_coplanar() {
        let (body, region, ribbon) = fixture();
        // For the fixture, binormal = +Z and midpoint = origin, so
        // the seam plane is z = 0. Post-§M-S1 both caps are at z = 0
        // exactly (was: Negative at +0.5 mm, Positive at -0.5 mm).
        let (midpoint, binormal) = ribbon.seam_plane_reference();
        let normal_v = binormal.into_inner();
        let plane_d_mm = midpoint.coords.dot(&normal_v) * 1000.0;
        let overlap_mm = 0.0_f64;

        let neg =
            mesh_piece_through_p_pipeline(&body, &region, &ribbon, PieceSide::Negative, 0.005);
        let pos =
            mesh_piece_through_p_pipeline(&body, &region, &ribbon, PieceSide::Positive, 0.005);

        let signed_dist = |v: &Point3<f64>| -> f64 { v.coords.dot(&normal_v) - plane_d_mm };

        // (1) Negative kept where signed_dist < +overlap. Cap
        // vertices sit AT signed_dist = +overlap by MC's linear-SDF
        // interpolation property.
        assert!(
            neg.vertices
                .iter()
                .all(|v| v.coords.iter().all(|c| c.is_finite())),
            "Negative mesh contains non-finite vertices"
        );
        assert!(
            pos.vertices
                .iter()
                .all(|v| v.coords.iter().all(|c| c.is_finite())),
            "Positive mesh contains non-finite vertices"
        );
        let neg_max = neg
            .vertices
            .iter()
            .map(signed_dist)
            .fold(f64::MIN, f64::max);
        let neg_min = neg
            .vertices
            .iter()
            .map(signed_dist)
            .fold(f64::MAX, f64::min);
        let cap_tol_mm = 1.0e-3; // 1 µm — §F-4 strict gate
        assert!(
            (neg_max - overlap_mm).abs() < cap_tol_mm,
            "Negative cap vertices must lie on signed_dist = +{overlap_mm:.4} mm \
             (pre-S4 SDF seam is bit-precise flat by MC's linear-SDF interpolation, \
             per recon-4 §F-4); got max = {neg_max:.6} mm",
        );
        assert!(
            neg_min >= -50.0,
            "Negative should still have far-side material (bounding floor); got min = {neg_min:.3} mm",
        );

        // (2) Positive: mirror.
        let pos_max = pos
            .vertices
            .iter()
            .map(signed_dist)
            .fold(f64::MIN, f64::max);
        let pos_min = pos
            .vertices
            .iter()
            .map(signed_dist)
            .fold(f64::MAX, f64::min);
        assert!(
            (pos_min - -overlap_mm).abs() < cap_tol_mm,
            "Positive cap vertices must lie on signed_dist = -{overlap_mm:.4} mm; \
             got min = {pos_min:.6} mm",
        );
        assert!(
            pos_max <= 50.0,
            "Positive should still have far-side material; got max = {pos_max:.3} mm",
        );

        // (3) No vertex past the cap (the SDF halfspace intersect
        // bounds the kept-side mesh to `signed_dist ≤ +overlap` for
        // Negative and `signed_dist ≥ -overlap` for Positive).
        assert!(
            neg_max <= overlap_mm + cap_tol_mm,
            "Negative mesh must not extend past the cap",
        );
        assert!(
            pos_min >= -overlap_mm - cap_tol_mm,
            "Positive mesh must not extend past the cap",
        );

        // (4) Co-planarity across pieces: cap offsets differ by 0
        // (post-§M-S1 flush mating; pre-§M was 2 × 0.5 = 1 mm).
        let cap_offset_difference_mm = neg_max - pos_min;
        let expected_difference_mm = 2.0 * overlap_mm;
        assert!(
            (cap_offset_difference_mm - expected_difference_mm).abs() < cap_tol_mm,
            "Co-planarity gate: Negative.cap.signed_dist - Positive.cap.signed_dist \
             must equal 2 × overlap = {expected_difference_mm:.4} mm; \
             got {cap_offset_difference_mm:.6} mm",
        );
    }

    /// §F-4 flatness gate under a curved centerline — locks the
    /// contract for the production iter-1 ribbon shape (curved-
    /// centerline + ribbon binormal numerics introduce small
    /// deviations from the synthetic axis-aligned case). The
    /// `Ribbon::halfspace_solid` SDF samples the ribbon's binormal
    /// per-segment, so curvature can in principle introduce
    /// piecewise-linear-SDF noise. The gate stays at 1 µm strict
    /// (the synthetic §F-4 audit cleared 0.000000 mm); if production
    /// noise grows under aggressive curvature, the recon-4 §F-5 #2
    /// fallback is to relax to 10 µm (still ≪ FDM 0.4 mm bead).
    #[test]
    fn mating_face_is_mathematically_flat_under_curved_centerline() {
        // Bend the centerline mid-span (10° turn): tangent rotates
        // so segment binormals along the polyline vary.
        let centerline = vec![
            Point3::new(-0.060, 0.0, 0.0),
            Point3::new(-0.020, 0.0, 0.0),
            Point3::new(0.020, 0.007, 0.0), // ~10° kink
            Point3::new(0.060, 0.014, 0.0),
        ];
        let split = crate::ribbon::SplitNormal::new(Vector3::new(0.0, 1.0, 0.0)).unwrap();
        let ribbon = Ribbon::new(centerline, split).unwrap();
        let body = Solid::cuboid(Vector3::new(0.010, 0.010, 0.010));
        let region = Solid::cuboid(Vector3::new(0.080, 0.030, 0.030));

        let (midpoint, binormal) = ribbon.seam_plane_reference();
        let normal_v = binormal.into_inner();
        let plane_d_mm = midpoint.coords.dot(&normal_v) * 1000.0;
        let overlap_mm = 0.0_f64;

        let neg =
            mesh_piece_through_p_pipeline(&body, &region, &ribbon, PieceSide::Negative, 0.005);
        let pos =
            mesh_piece_through_p_pipeline(&body, &region, &ribbon, PieceSide::Positive, 0.005);

        let signed_dist = |v: &Point3<f64>| v.coords.dot(&normal_v) - plane_d_mm;
        assert!(
            neg.vertices
                .iter()
                .all(|v| v.coords.iter().all(|c| c.is_finite())),
            "curved Negative mesh contains non-finite vertices"
        );
        assert!(
            pos.vertices
                .iter()
                .all(|v| v.coords.iter().all(|c| c.is_finite())),
            "curved Positive mesh contains non-finite vertices"
        );
        let neg_max = neg
            .vertices
            .iter()
            .map(signed_dist)
            .fold(f64::MIN, f64::max);
        let pos_min = pos
            .vertices
            .iter()
            .map(signed_dist)
            .fold(f64::MAX, f64::min);
        // The piecewise-linear segment binormal stays exactly linear
        // within each segment, so cap-vertex deviation from the
        // arc-midpoint segment's binormal plane is small. Strict
        // gate 1 µm; loosen if production exceeds (recon-4 §F-5 #2).
        let cap_tol_mm = 1.0e-3;
        assert!(
            (neg_max - overlap_mm).abs() < cap_tol_mm,
            "curved-centerline Negative cap must still be flat at +{overlap_mm:.4} mm; \
             got max = {neg_max:.6} mm (relax to 10 µm per §F-5 #2 if production hits this)",
        );
        assert!(
            (pos_min - -overlap_mm).abs() < cap_tol_mm,
            "curved-centerline Positive cap must still be flat at -{overlap_mm:.4} mm; \
             got min = {pos_min:.6} mm",
        );
    }

    /// Unbounded layer body surfaces as
    /// `CastError::InfiniteBounds(LayerBody {layer_index: 0})` —
    /// post-§Q-1 (2026-05-26) the cup-piece's MC bounds derive
    /// from `layer_body.bounds()`, not `bounding_region.bounds()`.
    /// An unbounded body (e.g., a bare `Solid::plane`) can't be
    /// expanded by `wall_thickness_m`, so `compose_piece_solid`
    /// errors at the entry. Pre-§Q-1 this test exercised the
    /// opposite — unbounded bounding region was the error, unbounded
    /// body was OK.
    #[test]
    fn unbounded_layer_body_returns_infinite_bounds_error() {
        let body = Solid::plane(Vector3::new(0.0, 0.0, 1.0), 0.0);
        let centerline = vec![Point3::new(-0.05, 0.0, 0.0), Point3::new(0.05, 0.0, 0.0)];
        let split = SplitNormal::new(Vector3::new(0.0, 1.0, 0.0)).unwrap();
        let ribbon = Ribbon::new(centerline, split).unwrap();
        let err = compose_piece_solid(&body, 0.020, &ribbon, PieceSide::Negative).unwrap_err();
        assert!(
            matches!(
                err,
                CastError::InfiniteBounds(CastTarget::LayerBody { layer_index: 0 })
            ),
            "expected InfiniteBounds(LayerBody), got {err:?}",
        );
    }

    // ----- Sub-leaf A regression: workshop iter-1 mold visual-gate -
    //
    // §M-S4 (2026-05-27) retired the legacy prismatic-pin
    // registration path along with the `crate::registration` module
    // and its `cup_pin_sdf_centre_stays_in_cup_wall_for_wide_body`
    // test. The dowel-hole pattern (§M-S2) does not carve into the
    // cup wall, so the annulus-midpoint regression no longer applies.

    /// Workshop iter-1 plug-socket regression preserved post-salvage.
    ///
    /// Pre-S6 this verified the SDF-era plug-shaft socket carved
    /// cup-wall material at the cap-plane centroid. Post-S6 the
    /// invariant moved to the mesh-CSG `SubtractCylinder`
    /// transform's parent center. Pre-2026-05-24-salvage S4 the
    /// plug-floor lock socket lived SDF-side again (§G-12 #2)
    /// and this asserted on the cup-piece SDF reporting EXTERIOR
    /// at the probe. Post-2026-05-24-salvage the socket is back
    /// on the mesh-CSG post-MC path per
    /// [[feedback-read-prior-arc-memory-before-architectural-decisions]]
    /// — the invariant moves to the transform-parameter layer:
    /// `compose_piece_solid` emits a `SubtractTruncatedPyramid`
    /// transform whose `params.pose.center_m` anchors at the
    /// cap-plane centroid (NOT at the trimmed centerline tip),
    /// and the transform's params shape match the plug-side lock
    /// pyramid (modulo the symmetric `/2` clearance inflate).
    #[test]
    fn plug_lock_socket_carves_cup_material_at_cap_plane_centroid_past_trimmed_centerline_tip() {
        use crate::mesh_csg::MatingTransform;
        use crate::plug::{PlugPinKind, PlugPinSpec};

        let centerline = vec![
            Point3::new(0.0, 0.0, 0.073),
            Point3::new(0.0, 0.0, 0.020),
            Point3::new(0.0, 0.0, -0.013), // trimmed end (40 mm above cap)
        ];
        let split = SplitNormal::new(Vector3::new(1.0, 0.0, 0.0)).unwrap();
        let cap_centroid = Point3::new(0.0, 0.0, -0.054);
        let cap_normal = Vector3::new(0.0, 0.0, -1.0);
        let ribbon = Ribbon::new(centerline, split)
            .unwrap()
            .with_pour_end_hint(cap_centroid, cap_normal)
            .with_plug_pins(PlugPinKind::Axial(PlugPinSpec::iter1()));

        let body = Solid::cuboid(Vector3::new(0.020, 0.020, 0.040)).translate(Vector3::new(
            0.0,
            0.0,
            -0.054 + 0.040,
        ));
        let _bounding = Solid::cuboid(Vector3::new(0.030, 0.030, 0.090));

        for side in [PieceSide::Negative, PieceSide::Positive] {
            let (_piece, transforms) = compose_piece_solid(&body, 0.020, &ribbon, side).unwrap();

            let socket_transform = transforms
                .iter()
                .find_map(|t| match t {
                    MatingTransform::SubtractTruncatedPyramid { params } => Some(params),
                    _ => None,
                })
                .unwrap_or_else(|| {
                    panic!(
                        "{side:?} compose_piece_solid must emit a SubtractTruncatedPyramid for \
                         the plug-lock socket; got transforms = {transforms:#?}",
                    )
                });

            // Cap-plane-centroid anchor regression: pose center
            // lands at cap_centroid (z = -0.054), NOT at the
            // trimmed centerline tip (z = -0.013).
            assert!(
                (socket_transform.pose.center_m.z - cap_centroid.z).abs() < 1e-12,
                "{side:?} socket pose centre must anchor at cap_centroid \
                 (z = {}); got centre z = {} (cap-plane regression — pre-salvage was at \
                 trimmed centerline tip z = -0.013)",
                cap_centroid.z,
                socket_transform.pose.center_m.z,
            );
            assert!(
                (socket_transform.pose.axis_unit.z - 1.0).abs() < 1e-12,
                "{side:?} socket pose axis must align with -cap_normal = +Z post-2026-05-24 \
                 base-down captive-lock flip; got axis.z = {}",
                socket_transform.pose.axis_unit.z,
            );

            // Spec-match invariant: the socket's params come from
            // `PrismaticPinSpec::socket_params` (i.e., the spec's
            // inflated extents). half_length must equal
            // `lock_spec.pin_half_length_m + axial_clearance_m / 2`.
            let spec = PlugPinSpec::iter1();
            let expected_half_length =
                spec.lock_spec.pin_half_length_m + spec.lock_spec.axial_clearance_m / 2.0;
            assert!(
                (socket_transform.half_length_m - expected_half_length).abs() < 1e-12,
                "{side:?} socket half_length must match the spec's pin half-length + \
                 axial_clearance/2; expected {expected_half_length}, got {}",
                socket_transform.half_length_m,
            );
        }
    }

    // S4 (FDM-friendly geometry arc) deleted the
    // `t_bar_halves_share_coplanar_seam_face` test — the T-bar
    // mesh-CSG mechanism was retired along with the entire plug-
    // shaft + T-bar + T-slot retention path (replaced by the
    // truncated-pyramid plug-floor lock per recon-1 §G-1). The
    // post-S4 analog of "seam bisects the plug-retention feature
    // through its center" is captured by the cup-piece SDF subtract
    // in `compose_piece_solid` — both cup halves' halfspace
    // intersect bisect the side-agnostic socket SDF laterally,
    // verified at the SDF level by
    // `plug_lock_socket_carves_cup_material_at_cap_plane_centroid_past_trimmed_centerline_tip`.

    /// Cup-piece SDF half-shell connectivity guard — locks the
    /// recon-4 §F-3b invariant at the lib-test level: the SDF
    /// halfspace intersect `bounding ∖ body ∩ halfspace(side)`
    /// must mesh as 1 connected component (the kept half-shell,
    /// with the halfspace cap closing the body-cavity tube). The
    /// pre-S4 form was already verified on a synthetic axis-aligned
    /// cuboid by `crate::mesh_csg::tests::f3b_synthetic_presdf_seam_baseline_is_one_component`;
    /// this test extends the invariant to the production composition
    /// path (`compose_piece_solid` → MC) for BOTH `PieceSide`s
    /// without registration pins (the bare half-shell connectivity
    /// is the load-bearing recon-4 §F-2 architectural claim).
    ///
    /// Full mating-features connectivity (cup body + plug-floor-lock
    /// socket + dowel holes via mesh-CSG) is verified at the
    /// integration tier — `~/scans/cast_iter1/mold_layer_{0..2}_piece_{0,1}.stl`
    /// regen post-recon-4 shows all 6 production cup-piece STLs
    /// PASS the §R1 inspector at 1 connected component each
    /// (~50k verts / ~17k tris each — production scale + capsule-
    /// body curvature). The half-shell baseline captured here is
    /// the load-bearing recon-4 (P) regression guard. Pre-§M-S4
    /// (now retired) the legacy prismatic-pin path participated in
    /// this invariant; post-§M-S4 only the half-shell + plug-lock +
    /// dowel-hole transforms remain.
    #[test]
    fn cup_piece_half_shell_is_single_connected_component() {
        use mesh_repair::components::find_connected_components;

        let (layer_body, bounding_region, ribbon) = fixture();

        for side in [PieceSide::Negative, PieceSide::Positive] {
            // 3 mm cells: matches iter-1's production
            // `mesh_cell_size_m` (workshop cast.toml default).
            let mesh =
                mesh_piece_through_p_pipeline(&layer_body, &bounding_region, &ribbon, side, 0.003);
            let analysis = find_connected_components(&mesh);
            assert_eq!(
                analysis.component_count,
                1,
                "{side:?} cup-piece SDF half-shell must mesh as 1 connected \
                 component (recon-4 (P) §F-2 architectural claim: the SDF \
                 halfspace intersect closes the body-cavity tube into one closed \
                 half-shell, replacing S4's 2-shell-hollow-cuboid + film artifact); \
                 got {} components ({} verts / {} faces). A regression here means \
                 the SDF seam reverted to S4's post-MC SeamTrim (the recon-4 (P) \
                 architectural correction was undone).",
                analysis.component_count,
                mesh.vertices.len(),
                mesh.faces.len(),
            );
        }
    }

    // ─── Seam-flange S1 paired-baseline tests (recon §F-13) ──────────
    // Per [[feedback-load-bearing-test-fixtures]]: pair every "with
    // flange" probe with a "without flange" probe, on the same probe
    // coordinate. Tests verify (1) FlangeKind::None preserves the
    // pre-S1 SDF bit-for-bit (backward-compat), (2) FlangeKind::Plate
    // ADDS material in the flange's lateral+vertical region (union
    // semantics with non-empty contribution), and (3) at the body
    // perimeter (gasket strip region) the flange contributes NO
    // material per the §F-4 lateral-disjoint invariant.
    //
    // **Fixture choice (cold-read pass-1 of S1):** these tests use
    // `flange_test_fixture()` with `split_normal = (0, 0, 1)` →
    // binormal = -Y → seam plane perpendicular to Y. This matches
    // `FlangeSdf::eval`'s `|p.y - seam_plane_y| - thickness` Y-axis
    // hardcoding (recon §F-1 simplification). The piece-level
    // `fixture()` used by other tests in this module has
    // `split_normal = +Y` → binormal = +Z → seam plane perpendicular
    // to Z, which would rotate the flange 90° from the actual seam
    // boundary — invalid for flange validation. Production
    // `cast.toml` uses `split_normal = +X` (binormal also -Y), so
    // `flange_test_fixture()` is geometrically equivalent to the
    // production setup.

    /// Flange-test fixture aligned with the `FlangeSdf` Y-hardcoding:
    /// - body: cylinder along X (10 mm radius, 30 mm half-length —
    ///   total 60 mm long; caps at |X| = 30 mm) — matches gasket-
    ///   mold S1 synthetic-fixture body
    /// - bounding region: cuboid (100, 15, 12) half-extents = 200 ×
    ///   30 × 24 mm — body fits inside with cup-wall thickness ~5 mm
    ///   in the radial direction
    /// - ribbon: centerline along +X through origin, `split_normal =
    ///   +Z` → binormal = -Y → seam plane = XZ (Y=0). Matches
    ///   `FlangeSdf`'s Y-hardcoded seam-plane convention.
    fn flange_test_fixture() -> (Solid, Solid, Ribbon) {
        let layer_body =
            Solid::cylinder(0.010, 0.030).rotate(nalgebra::UnitQuaternion::from_axis_angle(
                &Vector3::y_axis(),
                std::f64::consts::FRAC_PI_2,
            ));
        let bounding_region = Solid::cuboid(Vector3::new(0.100, 0.015, 0.012));
        let centerline = vec![Point3::new(-0.05, 0.0, 0.0), Point3::new(0.05, 0.0, 0.0)];
        let split = SplitNormal::new(Vector3::new(0.0, 0.0, 1.0)).unwrap();
        let ribbon = Ribbon::new(centerline, split).unwrap();
        (layer_body, bounding_region, ribbon)
    }

    #[test]
    #[allow(clippy::float_cmp)]
    fn flange_kind_none_preserves_cup_piece_sdf_bit_for_bit() {
        // §F-5 backward-compat invariant (rewritten post-§Q-1
        // 2026-05-26): `FlangeKind::None` (default post-S1) MUST
        // produce a cup-piece SDF bit-identical to the bare cup-wall
        // shell path. Pre-§Q-1 the bare form was
        // `region.subtract(body).intersect(halfspace)`; post-§Q-1 the
        // bare form is `CupWallShellSdf.intersect(halfspace)` because
        // the cup-wall is body-tracking, not cuboid-bounded. See
        // [[project-cf-cast-geometry-crispness-q1-finer-cells-blocked]].
        let (body, _region, ribbon) = fixture();
        assert_eq!(ribbon.flange, crate::flange::FlangeKind::None);

        let wall_thickness_m = 0.020;
        let (piece_none, _) =
            compose_piece_solid(&body, wall_thickness_m, &ribbon, PieceSide::Negative).unwrap();

        // Spot-check probes spanning inside-wall + outside + at-seam.
        // Coords picked relative to body extent (10 mm half-extent →
        // body_dist 10 mm at probe (0, 0.020, 0) etc) so they don't
        // depend on the pre-§Q-1 bounding-cuboid extent.
        let probes = [
            Point3::new(0.0, 0.0, 0.020),  // outside body Z, in cup wall
            Point3::new(0.0, -0.020, 0.0), // outside body Y, in Negative-side cup wall
            Point3::new(0.0, 0.0, 0.040),  // outside cup wall entirely
            Point3::new(0.0, 0.0, 0.005),  // inside body cavity
        ];

        // Hand-roll the post-§Q-1 "bare" composition: shell SDF
        // intersected with halfspace, NO flange union.
        let body_bounds = body.bounds().unwrap();
        let mc_bounds = body_bounds.expanded(wall_thickness_m + MC_BOUNDS_PAD_M);
        let halfspace = ribbon.halfspace_solid(PieceSide::Negative, mc_bounds, 0.0);
        let shell = Solid::from_sdf(
            CupWallShellSdf {
                body,
                wall_thickness_m,
            },
            mc_bounds,
        );
        let bare = shell.intersect(halfspace);

        for probe in &probes {
            let v_none = piece_none.evaluate(probe);
            let v_bare = bare.evaluate(probe);
            assert_eq!(
                v_none, v_bare,
                "FlangeKind::None must be bit-identical to bare shell-based cup-piece SDF \
                 at {probe:?}; got piece-with-None={v_none} vs bare={v_bare}"
            );
        }
    }

    #[test]
    fn flange_plate_adds_material_outside_cup_wall_at_seam_plane() {
        // §F-13 S1 paired-baseline test for "Plate adds material
        // where None has none". The probe is positioned OUTSIDE the
        // cup-wall shell (body_dist > wall_thickness — shell has no
        // material there) BUT INSIDE the flange's lateral+vertical
        // region. Under None: piece_sdf > 0 (no material). Under
        // Plate: the flange union adds material → piece_sdf < 0.
        //
        // Fixture: cylinder body along X (radius 10 mm in YZ). The
        // flange extends `flange_width_m` = 20 mm radially from the
        // cylinder surface; we use `wall_thickness_m` = 0.005 (5 mm)
        // so the band body_dist ∈ [5 mm, 20 mm] is "outside cup-wall
        // shell" but "inside flange lateral reach". A probe at
        // Z = +0.020 m (body_dist = 0.020 - 0.010 = 0.010 = 10 mm)
        // lands in that band.
        //
        // Post-§Q-1 (2026-05-26): pre-refactor this used wall_thickness
        // derived from a bounding cuboid; post-refactor the cup-wall
        // is a body-tracking shell, so the probe coordinates moved
        // from "past bounding cuboid face" to "past shell outer
        // surface in body_dist sense". See
        // [[project-cf-cast-geometry-crispness-q1-finer-cells-blocked]].
        let (body, _region, ribbon_none) = flange_test_fixture();
        let spec = crate::flange::FlangeSpec::iter1();
        let ribbon_plate = ribbon_none
            .clone()
            .with_flange(crate::flange::FlangeKind::Plate(spec));
        let wall_thickness_m = 0.005;

        // Probe in flange-only band (5 mm < body_dist < 20 mm).
        // body_dist at (0, 0.001, 0.020) ≈ sqrt(0.001² + 0.020²) -
        // 0.010 ≈ 0.010 m = 10 mm. Y=+0.001 is on Negative side
        // for this fixture (split=+Z → binormal=-Y → Negative covers
        // +Y region per §F-test "per-side halfspace cut" finding).
        let probe = Point3::new(0.0, 0.001, 0.020);

        let (piece_none, _) =
            compose_piece_solid(&body, wall_thickness_m, &ribbon_none, PieceSide::Negative)
                .unwrap();
        let (piece_plate, _) =
            compose_piece_solid(&body, wall_thickness_m, &ribbon_plate, PieceSide::Negative)
                .unwrap();

        let sdf_none = piece_none.evaluate(&probe);
        let sdf_plate = piece_plate.evaluate(&probe);

        assert!(
            sdf_none > 0.0,
            "FlangeKind::None: probe at body_dist≈10 mm (outside 5 mm cup-wall shell) \
             must be OUTSIDE cup material; got sdf_none={sdf_none}"
        );
        assert!(
            sdf_plate < 0.0,
            "FlangeKind::Plate: probe at body_dist≈10 mm (inside flange's [2 mm, 20 mm] \
             lateral reach + thickness region) must be INSIDE material via flange \
             union; got sdf_plate={sdf_plate}"
        );
        assert!(
            sdf_plate < sdf_none,
            "Plate must produce more-inside SDF than None at flange-only probe \
             (union added material); plate={sdf_plate} vs none={sdf_none}"
        );
    }

    #[test]
    fn flange_plate_does_not_extend_to_body_perimeter() {
        // §F-4 gasket-disjoint invariant: at the body cavity perimeter
        // (body_dist = 0), the flange's `inner_offset_m` guard
        // ensures NO flange material is present (so the gasket strip
        // can sit at body_dist ≈ 0 without PLA pinching it). Under
        // both None and Plate the cup-piece SDF at body_dist = 0
        // must be identical within FP precision.
        let (body, _region, ribbon_none) = flange_test_fixture();
        let ribbon_plate = ribbon_none
            .clone()
            .with_flange(crate::flange::FlangeKind::Plate(
                crate::flange::FlangeSpec::iter1(),
            ));

        // Probe AT body cavity perimeter on the seam plane: cylinder
        // along X with radius 10 mm; at (0, 0, 0.010) the radial
        // distance from the cylinder axis is exactly 10 mm = body
        // surface. body_dist = 0.
        let probe = Point3::new(0.0, 0.0, 0.010);

        let (piece_none, _) =
            compose_piece_solid(&body, 0.020, &ribbon_none, PieceSide::Negative).unwrap();
        let (piece_plate, _) =
            compose_piece_solid(&body, 0.020, &ribbon_plate, PieceSide::Negative).unwrap();

        let sdf_none = piece_none.evaluate(&probe);
        let sdf_plate = piece_plate.evaluate(&probe);

        let dt = (sdf_none - sdf_plate).abs();
        assert!(
            dt < 1e-9,
            "Flange must NOT alter SDF at body perimeter (gasket-disjoint \
             invariant §F-4); diff {dt} between plate={sdf_plate} and none={sdf_none}"
        );
    }

    /// §F-S1 shard-prevention regression: workshop cf-view smoke on
    /// the §F-S2 production regen surfaced floating shards of cup
    /// material inside the body cavity. Root cause: the §F-S1
    /// silhouette-based `FlangeSdf` uses 2D point-to-silhouette-curve
    /// distance, which has no awareness of the body's 3D extent — at
    /// (X, Y, Z) points where the body bulges in ±Y past the
    /// seam-plane silhouette curve, the flange's lateral+vertical
    /// band returns "inside flange material" while the body in 3D
    /// also contains the point. The cup-piece `(bounding ∖ body) ∪
    /// flange` then leaves cup material inside the body cavity. Fix
    /// is `flange ∖ body` before the union — see
    /// `compose_piece_solid`'s §F-S1-follow-up comment.
    ///
    /// Fixture mirrors the §F-S1 falsification's C-shape body: outer
    /// cuboid 80×30×40 mm with thin-Y notch on +Z face. Body has
    /// "lids" at Y ∈ [-15, -1.5] ∪ [1.5, 15] mm. Probe at (0, +2, 0)
    /// is INSIDE the body's 3D lid AND outside the seam-plane
    /// silhouette curve (which has a notch at Z ∈ [-3, +20]). Without
    /// the body-subtract, flange material would be present here →
    /// cup-piece SDF goes negative → shard. With body-subtract, no
    /// shard.
    #[test]
    fn flange_does_not_create_shards_inside_body_3d_extent() {
        use crate::flange::{FlangeKind, FlangeSpec};

        let outer = Solid::cuboid(Vector3::new(0.040, 0.015, 0.020));
        let notch = Solid::cuboid(Vector3::new(0.020, 0.0015, 0.013))
            .translate(Vector3::new(0.0, 0.0, 0.010));
        let body = outer.subtract(notch);
        let centerline = vec![Point3::new(-0.05, 0.0, 0.0), Point3::new(0.05, 0.0, 0.0)];
        let split = SplitNormal::new(Vector3::new(0.0, 0.0, 1.0)).unwrap();
        let ribbon = Ribbon::new(centerline, split)
            .unwrap()
            .with_flange(FlangeKind::Plate(FlangeSpec::iter1()));

        // Probe at (0, +2 mm, 0): inside the body's +Y lid (Y=2 ∈
        // [1.5, 15]), outside the seam-plane silhouette in 2D
        // (silhouette has a notch at this XZ, nearest perimeter point
        // is the notch floor at Z=-3 mm, distance ≈ 3 mm).
        let probe = Point3::new(0.0, 0.002, 0.0);

        // Sanity-check: bare body-only SDF says probe is INSIDE body.
        assert!(
            body.evaluate(&probe) < 0.0,
            "fixture precondition: body must contain probe (0, +2, 0) in 3D — \
             the +Y lid extends past the seam-plane silhouette; got body SDF \
             = {}",
            body.evaluate(&probe),
        );

        // Run with Negative side (covers +Y region for this fixture
        // per the existing `flange_per_side_halfspace_cut_keeps_only_one_y_half`
        // analysis in flange.rs tests).
        let (piece, _) = compose_piece_solid(&body, 0.005, &ribbon, PieceSide::Negative).unwrap();
        let sdf = piece.evaluate(&probe);
        assert!(
            sdf > 0.0,
            "REGRESSION: cup-piece must NOT contain probe (0, +2 mm, 0) which \
             is inside the body's 3D lid — without `flange ∖ body` clip, the \
             §F-S1 silhouette-based flange creates a floating shard of cup \
             material inside the body cavity (the §F-S2 workshop cf-view \
             smoke finding). Got piece SDF = {sdf} (negative = wrongly inside \
             cup material at body-interior probe = shard)."
        );
    }

    /// §MA-S1b: `build_cavity_floor_slab_transforms` emits the dip-fill
    /// UNION + bump-cut SUBTRACT pair (in that order) only when the flag
    /// is set AND the ribbon has a planar seam + cap-plane hint; empty
    /// otherwise (a clean no-op so default casts are unchanged).
    #[test]
    fn flat_cavity_floor_emits_union_then_subtract_pair_only_when_enabled() {
        // Cuboid body 20 mm; cap = the −Z bottom face with cap_normal −Z
        // (into the floor-base, AWAY from the body interior — the
        // production convention), planar seam at Y = 0, wall 5 mm.
        let body = Solid::cuboid(Vector3::new(0.010, 0.010, 0.010));
        let centerline = vec![Point3::new(-0.05, 0.0, 0.0), Point3::new(0.05, 0.0, 0.0)];
        let mk_split = || crate::ribbon::SplitNormal::new(Vector3::new(0.0, 1.0, 0.0)).unwrap();
        let cap_centroid = Point3::new(0.0, 0.0, -0.010);
        let cap_normal = Vector3::new(0.0, 0.0, -1.0);
        let seam_normal = Vector3::new(0.0, 1.0, 0.0);

        let base = Ribbon::new(centerline.clone(), mk_split())
            .unwrap()
            .with_pour_end_hint(cap_centroid, cap_normal)
            .with_planar_seam_at(Point3::origin(), seam_normal);

        // Flag OFF → no-op.
        assert!(
            build_cavity_floor_slab_transforms(&body, &base, 0.005, PieceSide::Negative).is_empty(),
            "no floor ops without the flat_cavity_floor flag",
        );

        // Flag ON → exactly [UnionFloorSlab, SubtractFloorCap].
        let on = base.with_flat_cavity_floor();
        let ops = build_cavity_floor_slab_transforms(&body, &on, 0.005, PieceSide::Negative);
        assert_eq!(ops.len(), 2, "dip-fill union + bump-cut subtract pair");
        assert!(
            matches!(ops[0], MatingTransform::UnionFloorSlab { .. }),
            "first op must be the dip-fill union (runs before the socket subtract)",
        );
        assert!(
            matches!(ops[1], MatingTransform::SubtractFloorCap { .. }),
            "second op must be the bump-cut subtract",
        );
        // Side-agnostic feature (per-side seam clip): Positive also emits the pair.
        assert_eq!(
            build_cavity_floor_slab_transforms(&body, &on, 0.005, PieceSide::Positive).len(),
            2,
        );

        // Flag ON but NO cap-plane hint → no-op (needs the cap plane).
        let no_cap = Ribbon::new(centerline, mk_split())
            .unwrap()
            .with_planar_seam_at(Point3::origin(), seam_normal)
            .with_flat_cavity_floor();
        assert!(
            build_cavity_floor_slab_transforms(&body, &no_cap, 0.005, PieceSide::Negative)
                .is_empty(),
            "no floor ops without a pour_end_hint cap plane",
        );
    }

    /// §MA-S1b: the emitted [`FloorSlabParams`] must pin the load-bearing
    /// geometry invariants the op-count test above cannot — the 1 µm
    /// paradigm-boundary bias SIGNS (union fills dips, subtract shaves
    /// bumps, both CONTAINED), the per-side seam-keep normal + 1 µm-inboard
    /// offset (so the slab never crosses the flat mating face, §F-4), and
    /// that the footprint followed the body wall (ray-march hit a wall, not
    /// the `r_max` runaway fallback). A sign flip on `BIAS_M` or `-side.sign()`
    /// would survive the count/order test but fail here.
    #[test]
    fn flat_cavity_floor_params_pin_bias_containment_and_seam_side() {
        const BIAS_M: f64 = 1.0e-6;
        let body = Solid::cuboid(Vector3::new(0.010, 0.010, 0.010));
        let centerline = vec![Point3::new(-0.05, 0.0, 0.0), Point3::new(0.05, 0.0, 0.0)];
        let split = SplitNormal::new(Vector3::new(0.0, 1.0, 0.0)).unwrap();
        let cap_centroid = Point3::new(0.0, 0.0, -0.010);
        let cap_normal = Vector3::new(0.0, 0.0, -1.0);
        let seam_normal = Vector3::new(0.0, 1.0, 0.0);
        let n = cap_normal.normalize();
        // total_thick = (wall * 0.8).min(0.004) — matches the emitter.
        let total_thick = (0.005_f64 * 0.8).min(0.004);

        let ribbon = Ribbon::new(centerline, split)
            .unwrap()
            .with_pour_end_hint(cap_centroid, cap_normal)
            .with_planar_seam_at(Point3::origin(), seam_normal)
            .with_flat_cavity_floor();

        // Borrow the FloorSlabParams out of either floor-slab variant.
        let params = |t: &MatingTransform| -> FloorSlabParams {
            match t {
                MatingTransform::UnionFloorSlab { params }
                | MatingTransform::SubtractFloorCap { params } => params.clone(),
                _ => panic!("expected a floor-slab transform"),
            }
        };
        // Signed offset of a hull point off the cap plane along +n
        // (+n into the floor base, −n into the cavity).
        let cap_d = |p: &[f64; 3]| (Point3::new(p[0], p[1], p[2]) - cap_centroid).dot(&n);
        // Lateral radius of a hull point in the cap plane.
        let lateral_r = |p: &[f64; 3]| {
            let d = Point3::new(p[0], p[1], p[2]) - cap_centroid;
            (d - n * d.dot(&n)).norm()
        };

        for side in [PieceSide::Negative, PieceSide::Positive] {
            let ops = build_cavity_floor_slab_transforms(&body, &ribbon, 0.005, side);
            assert_eq!(ops.len(), 2, "{side:?}: dip-fill + bump-cut pair");
            let fill = params(&ops[0]); // UnionFloorSlab
            let cut = params(&ops[1]); // SubtractFloorCap

            // (a) bias SIGNS. fill rings interleave [top, bot, …]: top 1 µm
            // INTO the cavity (−BIAS), bot +total_thick into the floor base
            // → the union fills dips while staying CONTAINED. cut rings: top
            // 3 mm into the cavity (above every bump), bot 1 µm into the
            // floor base → the subtract shaves bumps, base CONTAINED.
            for (i, p) in fill.hull_points_m.iter().enumerate() {
                let want = if i % 2 == 0 { -BIAS_M } else { total_thick };
                assert!(
                    (cap_d(p) - want).abs() < 1.0e-9,
                    "{side:?} fill[{i}] cap-offset {} != {want}",
                    cap_d(p),
                );
            }
            for (i, p) in cut.hull_points_m.iter().enumerate() {
                let want = if i % 2 == 0 { -0.003 } else { BIAS_M };
                assert!(
                    (cap_d(p) - want).abs() < 1.0e-9,
                    "{side:?} cut[{i}] cap-offset {} != {want}",
                    cap_d(p),
                );
            }

            // (b) seam clip keeps THIS side, biased 1 µm INBOARD. Negative
            // keeps −seam_normal, Positive keeps +seam_normal; offset =
            // keep·seam_point (=0 here) + 1 µm so the cut stays strictly
            // inboard of the flat mating face (never eats it, §F-4).
            let expect_keep = seam_normal.normalize() * (-side.sign());
            assert!(
                (fill.seam_keep_normal.into_inner() - expect_keep).norm() < 1.0e-12,
                "{side:?} seam_keep_normal must be -side.sign()·seam_normal",
            );
            assert!(
                (fill.seam_offset_m - BIAS_M).abs() < 1.0e-12,
                "{side:?} seam offset must be 1 µm inboard of the seam point",
            );
            // Both ops clip identically (same seam plane).
            assert!(
                (fill.seam_keep_normal.into_inner() - cut.seam_keep_normal.into_inner()).norm()
                    < 1.0e-12
            );
            assert!((fill.seam_offset_m - cut.seam_offset_m).abs() < 1.0e-12);

            // (c) footprint followed the wall: finite lateral radius well
            // under r_max (proves the march hit a wall, not the runaway
            // fallback) and the fill footprint sits OUTSIDE the cut footprint
            // (fill = reach + 0.5 mm into the wall, cut = reach − 0.5 mm).
            for (i, p) in fill.hull_points_m.iter().enumerate() {
                let r_fill = lateral_r(p);
                assert!(
                    r_fill > 0.005 && r_fill < 0.05,
                    "{side:?} fill[{i}] lateral radius {r_fill} off the wall (or runaway)",
                );
                let r_cut = lateral_r(&cut.hull_points_m[i]);
                assert!(
                    r_fill > r_cut,
                    "{side:?} fill radius {r_fill} must exceed cut radius {r_cut}",
                );
            }
        }
    }

    /// End-to-end demand-flange composition (S4.5 review gap): drive the production
    /// default path — `FlangeKind::Demand` + a bolt/dowel pattern through
    /// `compose_piece_solid` (fasteners → tadpoles → demand flange → halfspace cut →
    /// body subtract). The bare `DemandFlangeSdf` is unit-tested in `flange.rs`; this
    /// pins the actual fasteners→flange→compose chain the CLI default now takes.
    #[test]
    fn demand_flange_composes_through_the_piece_pipeline() {
        use crate::bolt_pattern::{BoltPatternKind, BoltPatternSpec};
        use crate::dowel_hole::{DowelHoleKind, DowelHoleSpec};
        use crate::flange::{DemandFlangeSpec, FlangeKind};

        // Cylinder along X (R = 10 mm); seam plane = XZ (split_normal +Z, binormal
        // −Y), so the Negative side keeps the +Y half.
        let body = Solid::cylinder(0.010, 0.030).rotate(nalgebra::UnitQuaternion::from_axis_angle(
            &Vector3::y_axis(),
            std::f64::consts::FRAC_PI_2,
        ));
        let centerline = vec![Point3::new(-0.050, 0.0, 0.0), Point3::new(0.050, 0.0, 0.0)];
        let split = SplitNormal::new(Vector3::new(0.0, 0.0, 1.0)).unwrap();
        let ribbon = Ribbon::new(centerline, split)
            .unwrap()
            .with_flange(FlangeKind::Demand(DemandFlangeSpec::iter1()))
            .with_dowel_hole(DowelHoleKind::Auto(DowelHoleSpec::iter1()))
            .with_bolt_pattern(BoltPatternKind::Auto(BoltPatternSpec::iter1()));

        let (piece, transforms) =
            compose_piece_solid(&body, 0.005, &ribbon, PieceSide::Negative).unwrap();

        // The solver placed fasteners → the carve transforms are non-empty (bolt
        // holes at least), proving the demand placement+emission fired.
        assert!(
            !transforms.is_empty(),
            "demand placement must emit fastener carve transforms"
        );

        // A seal-land point: just outside the +Z silhouette edge (Z = 13 mm → seal
        // signed-distance 3 mm, inside the [0.5, 6.5] mm land), on the Negative
        // (+Y) half, within the thickness slab. The demand flange must be SOLID
        // there — the continuous seal ring composed into the cup.
        let in_land_neg = Point3::new(0.0, 0.001, 0.013);
        assert!(
            piece.evaluate(&in_land_neg) < 0.0,
            "demand seal-ring land must be solid on the kept (Negative/+Y) half; got {}",
            piece.evaluate(&in_land_neg),
        );

        // The SAME land point on the −Y (Positive) half must be OUTSIDE the Negative
        // piece — the flange is clipped to this side's halfspace and does NOT cross
        // the flat seam into the opposite half (review point 3).
        let in_land_pos = Point3::new(0.0, -0.001, 0.013);
        assert!(
            piece.evaluate(&in_land_pos) > 0.0,
            "Negative piece's demand flange must not cross the seam into the −Y half; got {}",
            piece.evaluate(&in_land_pos),
        );
    }
}
