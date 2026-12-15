//! The **coupled** L4–L5 FSU: disc + ligaments + facet contact solved as ONE
//! quasi-static equilibrium.
//!
//! Rung 7 characterised the segment by *analytic superposition* — it imposed a
//! flexion angle, read each structure's restoring moment separately, and summed
//! them. This module instead ASSEMBLES the three structures into a single model and
//! **solves for the equilibrium pose** under an applied moment, so the pieces
//! genuinely feel each other: the facets constrain the motion, the ligaments engage
//! at the solved pose, the disc resists — all coupled.
//!
//! The three ingredients, each a piece rung 7 already validated in isolation:
//! - **disc bending** → a hinge spring ([`BondedDisc`]'s small-strain `k_disc`, a
//!   linearised bushing, so across the ROM it is exactly the linear extrapolation rung 7
//!   uses — the equilibrium solve reads this spring, never the FEM. ⚠ Not because the FEM
//!   *cannot* reach those angles: it walks the full ±ROM in [`CoupledFsu::capture_ramp`]. The
//!   limit is on the size of a single step, not the angle reached, and the linearisation is
//!   what keeps the equilibrium bisection cheap enough to run ~60 times per frame);
//! - **ligaments** → two pull-only `<spatial>` tendons (anterior ALL + posterior
//!   interspinous), field-derived attachment sites;
//! - **facets** → an SDF penalty over the two articular `ShapeConcave` grids, with
//!   each repulsive force **oriented along the fixed vertebra's outward SDF gradient**
//!   so it genuinely separates the bodies (rung 7 left the raw-grid normal's sign
//!   unvalidated and kept the facet term out of its headline; orienting it makes the
//!   contact restoring by construction — the fix this module adds).
//!
//! ## Sign convention
//!
//! All angles here are **flexion-positive**: the ML axis is oriented (via the facet
//! engagement asymmetry — facets open in flexion, engage in extension) so that a
//! positive angle is flexion and a negative angle is extension. An applied moment is
//! likewise positive for flexion. Callers never handle a raw handedness.

use std::cell::RefCell;
use std::sync::Arc;

use anyhow::{Context, Result};
use cf_fsu_geometry::{
    BODY_RADIUS, FACET_CELL, FACET_MAX_CONTACTS, MeshOracle, SegmentFrame,
    conform_disc_to_endplates, extreme_vertex, facet_grid, oracle, segment_frame,
};
use cf_geometry::IndexedMesh;
use mujoco::{MjData, MjModel};
use nalgebra::{Point3, Unit, UnitQuaternion, Vector3};
use sim_bridge::{
    Pose, SdfContact, SdfGrid, ShapeConcave, compute_shape_contact, forward_checked, load_xml,
};
use sim_soft::{Element, Mesh, SdfMeshedTetMesh, Tet4, Tet10Mesh, element::Tet10};

use crate::{BondedDisc, DiscParams, build_bonded_disc, build_bonded_disc_tet10};

/// The flexion-probe angle (rad) at which the disc's small-strain bending stiffness
/// `k_disc` is measured.
///
/// ⚠ **Reached in `CAPTURE_SUBSTEP` steps, not as a single jump** (see `drive_disc`).
/// At 0.86° this angle is past every from-rest jump the conformed disc has been *measured*
/// to survive: rung 2 found the conformed Tet4 disc failing a single ±0.5° jump the raw one
/// survives, and rung 3's floor table records the curved Tet10 disc solving a single 0.5°
/// jump — the largest tested, not a demonstrated ceiling. Either way 0.86° is outside what
/// is known to work. The stepped path is warm-started and converges to the same quasi-static
/// equilibrium — rung 2 measured the stepped and single-jump arms agreeing to four
/// decimals on the raw disc, which is why the probe angle itself did not have to move.
const K_DISC_PROBE: f64 = 0.86_f64 * std::f64::consts::PI / 180.0;
/// Sub-step (rad) for the incremental disc-render sweep in [`CoupledFsu::capture_ramp`]. Each
/// warm-started soft solve advances at most this far, so the disc FEM stays inside its validity
/// region all the way to the full ROM — the "sub-degree wall" is only a from-rest-jump artifact.
///
/// Visible to the crate (the module itself is private, so this is not exported) so the
/// drivability gates walk at the **production** step rather than a test-local one. "This mesh is drivable" is only a useful claim if it means drivable by the
/// thing that actually drives it; before rung 4 each gate picked its own step and the resulting
/// tables were not comparable to each other.
pub const CAPTURE_SUBSTEP: f64 = 0.1_f64 * std::f64::consts::PI / 180.0;
/// Angular bracket for the equilibrium bisection (rad). Comfortably spans the
/// physiological ROM (flexion ~6°, extension ~4.5°) on both sides of neutral.
const EQUILIBRIUM_BRACKET: f64 = 12.0_f64 * std::f64::consts::PI / 180.0;
/// Base residual tolerance (N·m) for accepting a bisection root — physically negligible,
/// far above the ~1e-5 N·m sub-grid jitter of the discretised facet moment at the built-in
/// `k_facet`. A `k_facet` sensitivity sweep scales the facet moment (and hence its jitter),
/// so the effective tolerance scales with that factor (see `equilibrium_with_facet_scale`).
const RESIDUAL_TOL: f64 = 1.0e-3;

/// The physiologic sagittal moment (N·m) an FSU replay is driven to — the ±bound of the
/// default [`moment_ramp`] (7.5 N·m, the standard in-vitro flexion/extension test load).
pub const PHYSIOLOGIC_MOMENT: f64 = 7.5;
/// Frame count of the default replay [`moment_ramp`].
pub const RAMP_FRAMES: usize = 25;

/// The default applied-moment ramp for a coupled replay.
///
/// [`RAMP_FRAMES`] evenly-spaced moments from −[`PHYSIOLOGIC_MOMENT`] (extension) to
/// +[`PHYSIOLOGIC_MOMENT`] (flexion), N·m — the sweep [`CoupledFsu::capture_ramp`] consumes.
/// Shared by the viewer and the validation test so the two can never sweep different grids.
#[must_use]
pub fn moment_ramp() -> Vec<f64> {
    (0..RAMP_FRAMES)
        .map(|i| {
            #[allow(clippy::cast_precision_loss)] // RAMP_FRAMES is tiny; the ratio is exact.
            let t = i as f64 / (RAMP_FRAMES - 1) as f64;
            -PHYSIOLOGIC_MOMENT + t * (2.0 * PHYSIOLOGIC_MOMENT)
        })
        .collect()
}

/// Tunable stiffnesses for the coupled FSU assembly.
///
/// [`Default`] reproduces the rung-5/6c/7 recipe (`k_lig` = 20 N/mm, `k_facet` = 200
/// N/mm, both uncalibrated; the disc recipe is [`DiscParams::default`]).
#[derive(Debug, Clone, Copy)]
pub struct CoupledParams {
    /// Disc tet-mesh + material recipe (drives the measured `k_disc` bushing).
    pub disc: DiscParams,
    /// Ligament tendon stiffness (N/mm).
    pub k_lig: f64,
    /// Facet penalty stiffness (N/mm) — the uncalibrated contact wall.
    pub k_facet: f64,
}

impl Default for CoupledParams {
    fn default() -> Self {
        Self {
            disc: DiscParams::default(),
            k_lig: 20.0,
            k_facet: 200.0,
        }
    }
}

/// The assembled coupled L4–L5 FSU.
///
/// Build with [`CoupledFsu::build`], then query the restoring moments or solve for
/// equilibrium ([`CoupledFsu::equilibrium`]) under an applied moment. Retains the live
/// bonded disc so a viewer can capture the coupled ROM together with the disc's
/// deformation ([`CoupledFsu::capture_ramp`]).
///
/// **The default element is the quadratic disc** (`Tet10` on a [`Tet10Mesh`], rung 4 of
/// `docs/FSU_TET10_COUPLING_MIGRATION_PLAN.md`): the segment's disc physics runs on a
/// curved-capable element instead of a bend-locking linear one. Every existing call site still
/// names the type unparameterized (including `cf-spine-studio`'s `pub fsu: CoupledFsu` field),
/// so the flip is a change of *which element the default is*, not a source break.
///
/// ⚠ The bonded disc is **straight** — seating it on the real endplate is rung 4b, deferred on
/// a measurement rather than a preference. See [`CoupledFsu::build`].
///
/// The linear arm remains constructible as [`CoupledFsuTet4`], which reproduces the
/// pre-rung-4 assembly exactly (raw, un-conformed Tet4). It is not dead weight: it is what
/// makes the segment-level effect of the flip a **measurement** rather than an inference —
/// the plan (§0.3) predicts a ~0.0018° ROM shift (~0.008° pre-α.1), and only two live arms can check it.
pub struct CoupledFsu<Msh = Tet10Mesh, E = Tet10, const N: usize = 10, const G: usize = 4>
where
    Msh: Mesh,
    E: Element<N, G>,
{
    /// Disc bushing (hinge spring) + the two ligament tendons, in native mm.
    model: MjModel,
    /// Reused solver scratch for [`Self::restoring_moment`], so the equilibrium bisection
    /// does not allocate a fresh `MjData` on every evaluation. `RefCell` because the moment
    /// queries take `&self` (single-threaded use — the FSU is built and swept on one thread).
    scratch: RefCell<MjData>,
    /// The segment's anatomical frame (body centres + SI/posterior/ML axes), retained so a
    /// viewer can build the ligament/co-registration overlays without recomputing it.
    frame: SegmentFrame,
    /// Superior (L4) articular SDF grid — rotates with flexion.
    g4: Arc<SdfGrid>,
    /// Inferior (L5) articular SDF grid — fixed; its outward gradient orients contact.
    g5: Arc<SdfGrid>,
    /// Shared flexion pivot (disc AABB centre, native mm).
    pivot: Point3<f64>,
    /// Flexion-positive ML axis (oriented so +θ = flexion).
    axis: Vector3<f64>,
    /// Facet penalty stiffness (N/mm).
    k_facet: f64,
    /// The disc's small-strain bending stiffness (N·m/rad, negative = restoring), measured from
    /// [`Self::render_disc`] and baked into `model`'s hinge (the equilibrium the ROM solve uses).
    k_disc: f64,
    /// The live bonded disc. [`Self::capture_ramp`] drives it to each equilibrium angle and
    /// reads the REAL deformed nodes, which the whole-face-conformed
    /// [`Self::conformed_disc_surface`] is skinned onto. Also the source of `k_disc` — so the
    /// element this is built with is the element the segment's disc bushing is measured on,
    /// not merely the one it is *drawn* from.
    render_disc: BondedDisc<Msh, E, N, G>,
    /// The flexion angle (rad) the `render_disc`'s FEM currently sits at. Tracked because a
    /// conformed disc must be *walked* to a new angle rather than jumped there, so every
    /// driver needs to know where the disc is starting from. Either `build` leaves it at 0.
    disc_theta: f64,
    /// The disc surface (native mm) with its WHOLE top/bottom face conformed onto the real
    /// L4/L5 surfaces — the exact contact geometry, retained so a viewer renders *this* (not
    /// the raw STL) and the drawn disc IS what the bond sits on (rendered === contacts).
    conformed_disc_surface: IndexedMesh,
}

/// The linear-disc coupled FSU — the **pre-rung-4 baseline**: a raw, un-conformed [`Tet4`]
/// bonded disc, exactly the assembly that shipped before the segment moved onto the curved
/// quadratic element.
///
/// Retained deliberately, and for one purpose: the flip's effect on segment ROM and on
/// `k_disc` is then something this repo can **measure** with both arms live in one run,
/// instead of a number inferred from a band that used to pass. It is also the named fallback
/// if a cost measurement ever forces the studio back to a linear disc — in which case the
/// coupling this type makes explicit (the render disc *is* the `k_disc` source) is the thing
/// that must be decided deliberately rather than inherited.
pub type CoupledFsuTet4 = CoupledFsu<SdfMeshedTetMesh, Tet4, 4, 1>;

/// The element-agnostic prologue of a coupled build: both vertebra oracles, the segment
/// frame derived from them, and the whole-face-conformed disc *render* surface.
///
/// Split out so the two element arms share one geometry derivation by construction — the
/// same discipline `prepare_disc` applies one level down (`lib.rs`), and for the same reason:
/// a difference between the arms should be the element, not an accident of two code paths.
struct SegmentPrologue {
    /// Native-mm signed-distance oracle of the superior (L4) vertebra.
    o4: MeshOracle,
    /// Native-mm signed-distance oracle of the inferior (L5) vertebra.
    o5: MeshOracle,
    /// The segment's anatomical frame (body centres + SI/posterior/ML axes).
    frame: SegmentFrame,
    /// The disc surface with its whole top/bottom face conformed onto the real L4/L5
    /// surfaces — the exact contact geometry a viewer draws.
    conformed_disc_surface: IndexedMesh,
}

impl SegmentPrologue {
    /// Derive the oracles, the segment frame, and the conformed render surface.
    ///
    /// # Errors
    /// Propagates an oracle or segment-frame failure.
    fn build(l4: &IndexedMesh, l5: &IndexedMesh, disc_mesh: &IndexedMesh) -> Result<Self> {
        let o4 = oracle(l4).context("L4 oracle")?;
        let o5 = oracle(l5).context("L5 oracle")?;
        let frame = segment_frame(l4, l5, &o4, &o5).context("segment frame")?;
        // The RENDER SURFACE conforms onto the real endplates (rendered === contacts) — its
        // whole top/bottom face is seated on the bone so the drawn disc hugs it edge-to-edge.
        let conformed_disc_surface = conform_disc_to_endplates(disc_mesh, &o4, &o5, &frame, None);
        Ok(Self {
            o4,
            o5,
            frame,
            conformed_disc_surface,
        })
    }
}

impl CoupledFsu<Tet10Mesh, Tet10, 10, 4> {
    /// Assemble the coupled FSU from the three meshes (native mm): conform the disc's endplate
    /// face onto the real L4/L5 surfaces **for rendering**, tet-mesh + bond the disc, measure
    /// its `k_disc` bushing, build the ligament + bushing hinge model, and sample the two
    /// articular SDF grids. The flexion sense is derived from the
    /// facet engagement asymmetry (never hardcoded).
    ///
    /// **The bonded FEM disc is the quadratic one** (`build_bonded_disc_tet10`, rung 4): the
    /// segment's disc physics runs on a curved-capable element instead of a bend-locking linear
    /// one, which softens the standalone disc ~17 % (ratio 0.827) and is why the arc re-anchors
    /// `RUNG7_K_DISC`. ⚠ That softening read ~33 % until α.1: phantom material inflated the
    /// Tet4↔Tet10 gap, so the *element* effect was overstated by the geometry.
    ///
    /// It moves segment ROM far less: the disc is only **~0.17 %** of the flexion restoring
    /// moment at ROM (measured, `rung7_fsu_validation`), which is ligament-dominated. That
    /// share is linear in `|k_disc|`, so it fell with it — it read ~0.4 % pre-α.1.
    ///
    /// ## ⚠ The bonded disc is STRAIGHT — the endplate conform is deliberately not applied here
    ///
    /// `build_bonded_disc_tet10(.., None)`, not `Some(..)`. The node conform exists and is
    /// gated (`build_bonded_disc*(.., Some(..))`, rungs 2–3), and seating this path on the real
    /// bone is the arc's stated payoff — but it is **not validated across the disc geometries
    /// this constructor accepts**, and rung 4 measured exactly how it fails:
    ///
    /// | lofted (painted) disc, ±6° in 0.1° steps | flexion | extension |
    /// |---|---|---|
    /// | Tet4 raw / Tet10 raw | +6.00° | −6.00° |
    /// | Tet4 **conformed** | inverts at **+3.70°** | −6.00° |
    /// | Tet10 **curved** | inverts at **+2.40°** | inverts at **−2.80°** |
    ///
    /// Both raw arms are fine, so this is the **conform**, not the element — the same
    /// discriminator that a separate small-angle failure had (fixed by raising
    /// `DISC_CONFORM_QUALITY_FLOOR`; this one survives that fix and is a distinct mechanism,
    /// deformation-time inversion rather than rest-mesh conditioning). Since `cf-spine-studio`
    /// paints and lofts its disc, conforming here would break the flagship viewer at production
    /// angles.
    ///
    /// **So rung 4 moves ONE variable — the element — and the conform becomes rung 4b**, whose
    /// entry criterion is measured and stated: *a conformed lofted disc completes ±6° on both
    /// elements*. That is the ladder's own discipline, which the plan's original rung-4 wording
    /// quietly broke by flipping element and conform together (`CoupledFsu` previously passed
    /// `None`, so "flip to the curved conformed disc" was always two changes).
    ///
    /// The render surface is unaffected: [`Self::conformed_disc_surface`] is whole-face
    /// conformed onto the real bone as before, so the *drawn* disc still sits on the endplates.
    /// What waits for 4b is the *solved* disc joining it.
    ///
    /// [`CoupledFsuTet4::build_baseline`] assembles the pre-rung-4 linear baseline.
    ///
    /// # Errors
    /// Propagates a failure to derive the segment frame, build the bonded disc, or
    /// build the ligament MJCF model, and errors if the facets do not engage on exactly
    /// one rotation sense (a degenerate or mislabelled articular geometry).
    pub fn build(
        l4: &IndexedMesh,
        l5: &IndexedMesh,
        disc_mesh: &IndexedMesh,
        params: &CoupledParams,
    ) -> Result<Self> {
        let pro = SegmentPrologue::build(l4, l5, disc_mesh)?;
        // `None`, not `Some(..)` — see the ⚠ section above. A measured deferral to rung 4b,
        // not an oversight. Rung 4b builds an `EndplateConform` from `pro`'s two oracles and
        // `pro.frame.superior_axis` (all three are already here) and passes it instead.
        let render_disc = build_bonded_disc_tet10(disc_mesh.clone(), &params.disc, None)
            .context("build quadratic bonded disc")?;
        Self::assemble(l4, l5, pro, render_disc, params)
    }
}

impl CoupledFsuTet4 {
    /// Assemble the **pre-rung-4 linear baseline**: a raw, un-conformed [`Tet4`] bonded disc.
    ///
    /// Identical to [`CoupledFsu::build`] in every other respect — same prologue, same
    /// `k_disc` probe, same ligament/facet assembly — so a difference between the two arms is
    /// the disc, and nothing else. See [`CoupledFsuTet4`] for why this arm is kept.
    ///
    /// ⚠ **Deliberately not called `build`.** A type parameter's *default* does not
    /// disambiguate inherent-method resolution: with a `build` on both concrete impls, every
    /// existing `CoupledFsu::build(..)` call site fails to compile with `E0034 multiple
    /// applicable items in scope` (measured, not predicted — it is what made this rename
    /// necessary). Defaults keep the *type* `CoupledFsu` source-compatible, which is what
    /// rung 0 proved; they do not extend that to an overloaded associated function.
    ///
    /// # Errors
    /// As [`CoupledFsu::build`].
    pub fn build_baseline(
        l4: &IndexedMesh,
        l5: &IndexedMesh,
        disc_mesh: &IndexedMesh,
        params: &CoupledParams,
    ) -> Result<Self> {
        let pro = SegmentPrologue::build(l4, l5, disc_mesh)?;
        let render_disc = build_bonded_disc(disc_mesh.clone(), &params.disc, None)
            .context("build raw Tet4 bonded disc")?;
        Self::assemble(l4, l5, pro, render_disc, params)
    }
}

impl<Msh, E, const N: usize, const G: usize> CoupledFsu<Msh, E, N, G>
where
    Msh: Mesh,
    E: Element<N, G> + Default,
{
    /// Assemble the segment around an already-built bonded disc — everything in a coupled
    /// build that does not depend on the element: the `k_disc` probe, the flexion-sense
    /// derivation, and the ligament/bushing model.
    ///
    /// # Errors
    /// Propagates the ligament MJCF build, and errors if the facets do not engage on exactly
    /// one rotation sense.
    fn assemble(
        l4: &IndexedMesh,
        l5: &IndexedMesh,
        pro: SegmentPrologue,
        mut render_disc: BondedDisc<Msh, E, N, G>,
        params: &CoupledParams,
    ) -> Result<Self> {
        let SegmentPrologue {
            o4,
            o5,
            frame,
            conformed_disc_surface,
        } = pro;
        let pivot = render_disc.center_native();
        let ml = render_disc.ml_axis();
        // Small-strain disc bending stiffness (linear bushing). WALKED to the probe angle and
        // back to rest: a conformed disc does not survive a single from-rest jump this far
        // (see K_DISC_PROBE), and leaving the disc anywhere but rest would hand the next
        // driver a jump of its own.
        let (m, _) = drive_disc(&mut render_disc, 0.0, K_DISC_PROBE);
        let k_disc = m / K_DISC_PROBE;
        drive_disc(&mut render_disc, K_DISC_PROBE, 0.0);

        // Orient the ML axis so +θ is flexion: probe the facet engagement asymmetry —
        // the articular surfaces open in flexion and engage in extension.
        let g4 = facet_grid(l4, &o4);
        let g5 = facet_grid(l5, &o5);
        let probe = 6.0_f64.to_radians();
        let n_pos = facet_engaged(&g4, &g5, pivot, ml, probe);
        let n_neg = facet_engaged(&g4, &g5, pivot, ml, -probe);
        anyhow::ensure!(
            (n_pos == 0) ^ (n_neg == 0),
            "facets must engage on exactly one rotation sense (extension): +{n_pos} / −{n_neg}"
        );
        // Flexion = the sense the facets OPEN. Fold that handedness into the axis so the
        // rest of the API is flexion-positive.
        let axis = if n_pos == 0 { ml } else { -ml };

        let model = build_coupled_model(l4, l5, &frame, axis, pivot, params.k_lig, -k_disc * 1e3)
            .context("build coupled ligament/bushing model")?;
        let scratch = RefCell::new(mujoco::make_data(&model));

        Ok(Self {
            model,
            scratch,
            frame,
            g4,
            g5,
            pivot,
            axis,
            k_facet: params.k_facet,
            k_disc,
            render_disc,
            disc_theta: 0.0,
            conformed_disc_surface,
        })
    }

    /// The segment's anatomical frame (body centres + SI/posterior/ML axes).
    #[must_use]
    pub const fn frame(&self) -> &SegmentFrame {
        &self.frame
    }

    /// The disc surface (native mm) with its endplate bands conformed onto the real L4/L5
    /// surfaces — the exact geometry the disc bonds to and deforms against. A viewer renders
    /// THIS (displaced by the per-frame FEM field) instead of the raw disc STL, so the drawn
    /// disc coincides with the bone at the endplates (rendered === contacts, no disc-lift seam).
    #[must_use]
    pub const fn conformed_disc_surface(&self) -> &IndexedMesh {
        &self.conformed_disc_surface
    }

    /// The render disc's tet-mesh boundary faces — the fragmentation signal available
    /// **immediately after the build**, before the far more expensive
    /// [`Self::capture_ramp`] (measured on the shipped straight quadratic disc: **557 s** of
    /// capture against a **63 s** build; on the linear one, 28 s against 6 s). This is exactly the
    /// triangulation `capture_ramp` copies
    /// into [`CoupledTrajectory::boundary_faces`] (it is tet-mesh topology, fixed at build
    /// and invariant under deformation), so a caller can run its degeneracy / fragmentation
    /// guard on the build and reject a bad painting without paying for the full ramp.
    #[must_use]
    pub fn render_boundary_faces(&self) -> &[[crate::VertexId; 3]] {
        self.render_disc.boundary_faces()
    }

    /// The shared flexion pivot (disc AABB centre, native mm).
    #[must_use]
    pub const fn pivot(&self) -> Point3<f64> {
        self.pivot
    }

    /// The flexion-positive ML axis (unit; +θ about it is flexion).
    #[must_use]
    pub const fn axis(&self) -> Vector3<f64> {
        self.axis
    }

    /// The disc's measured small-strain bending stiffness (N·m/rad, negative = restoring).
    #[must_use]
    pub const fn k_disc(&self) -> f64 {
        self.k_disc
    }

    /// The spring restoring moment (disc bushing + ligaments) about the flexion axis at
    /// angle `theta` (rad), in N·m. Reads the coupled model's `qfrc_spring` — the sum of
    /// the disc joint spring and both tendon springs (native mm → N·m). Negative opposes
    /// a positive (flexion) `theta`. Excludes facet contact (see [`Self::facet_moment`]).
    ///
    /// # Panics
    /// Panics if the coupled model's forward solve fails — unreachable for this fixed,
    /// valid 1-DOF model (no contacts, no actuators, gravity off).
    #[must_use]
    pub fn restoring_moment(&self, theta: f64) -> f64 {
        let mut data = self.scratch.borrow_mut();
        data.qpos[0] = theta;
        // `forward` is a full recompute from `qpos` (position-dependent spring; `qvel`
        // stays 0 so no damper term), so reusing the scratch `Data` across calls is exact.
        // Infallible for this static 1-DOF model (see the `# Panics` note): a forward solve
        // of two bodies + a hinge + tendons has no failure mode to recover from.
        #[allow(clippy::expect_used)]
        forward_checked(&self.model, &mut data).expect("coupled forward");
        data.qfrc_spring[0] * 1e-3
    }

    /// Facet contact at flexion `theta` (rad): `(engaged contact count, restoring moment
    /// about the flexion axis in N·m)`. Each repulsive force is oriented along L5's
    /// outward SDF gradient, so the moment genuinely opposes penetration (restoring).
    /// Zero in flexion (`theta > 0`), engaging in extension. This is the equilibrium
    /// solver's hot path, so it only COUNTS the contacts — it skips the per-contact point
    /// `Vec` that [`Self::facet_response`] collects (the SDF query itself still allocates a
    /// contact set; making that allocation-free is a `compute_shape_contact` change).
    #[must_use]
    pub fn facet_moment(&self, theta: f64) -> (usize, f64) {
        let mut n = 0;
        let moment = facet_oriented(
            &self.g4,
            &self.g5,
            self.pivot,
            self.axis,
            theta,
            self.k_facet,
            |_| {
                n += 1;
            },
        );
        (n, moment)
    }

    /// Facet contact at flexion `theta`: the penetrating contact **points** (native mm) and
    /// the restoring **moment** about the flexion axis (N·m), from one SDF query. The
    /// engaged count is `points.len()`; a viewer draws the points to show where the bones
    /// actually touch at that pose.
    #[must_use]
    pub fn facet_response(&self, theta: f64) -> (Vec<Point3<f64>>, f64) {
        let mut points = Vec::new();
        let moment = facet_oriented(
            &self.g4,
            &self.g5,
            self.pivot,
            self.axis,
            theta,
            self.k_facet,
            |p| points.push(p),
        );
        (points, moment)
    }

    /// Total coupled restoring moment (disc + ligaments + oriented facet contact) about
    /// the flexion axis at `theta` (rad), N·m. Monotone decreasing in `theta`. This is the
    /// SAME quantity the equilibrium solver balances (both route through the private
    /// `total_moment_scaled`), so a diagnostic reading of it can never drift from the
    /// solved root.
    #[must_use]
    pub fn total_moment(&self, theta: f64) -> f64 {
        self.total_moment_scaled(theta, 1.0)
    }

    /// Total restoring moment with the facet penalty scaled by `facet_scale` (N·m). The
    /// single definition of the coupled restoring the solver roots on and `total_moment`
    /// reports (`facet_scale = 1.0`).
    fn total_moment_scaled(&self, theta: f64, facet_scale: f64) -> f64 {
        self.restoring_moment(theta) + facet_scale * self.facet_moment(theta).1
    }

    /// Solve the coupled quasi-static equilibrium under an `applied` moment (N·m,
    /// positive = flexion): the angle `theta` (rad) at which the total restoring moment
    /// balances it (`total_moment(theta) = −applied`). Flexion-positive; extension is a
    /// negative applied moment and a negative `theta`, capped by facet contact.
    ///
    /// The total restoring moment is monotone in `theta`, so a bracketed bisection over
    /// `±EQUILIBRIUM_BRACKET` converges to the unique root. Returns `None` when no
    /// equilibrium exists within `±EQUILIBRIUM_BRACKET` (the applied moment exceeds what
    /// the segment can balance in range) — the caller must decide, never a silent
    /// bracket-edge angle.
    #[must_use]
    pub fn equilibrium(&self, applied: f64) -> Option<f64> {
        self.equilibrium_with_facet_scale(applied, 1.0)
    }

    /// Like [`Self::equilibrium`], but the facet penalty is scaled by `facet_scale`
    /// (`1.0` = the built-in `k_facet`). Because the oriented facet moment is exactly
    /// linear in `k_facet`, this evaluates a stiffer/softer facet contact **without
    /// rebuilding** — the primitive a `k_facet` sensitivity/convergence sweep needs.
    /// `facet_scale = 0.0` is the contact-free (spring-only) equilibrium. Returns `None`
    /// when no equilibrium lies within `±EQUILIBRIUM_BRACKET`.
    #[must_use]
    pub fn equilibrium_with_facet_scale(&self, applied: f64, facet_scale: f64) -> Option<f64> {
        // Balance: restoring + facet_scale·facet = −applied. Monotone DECREASING in theta,
        // so bisect over ±EQUILIBRIUM_BRACKET for the unique root. Scaling the facet moment
        // scales its jitter, so the residual tolerance scales with it too (never below the
        // base) — otherwise a stiff sweep point could reject a valid root as a false gap.
        let tol = RESIDUAL_TOL * facet_scale.max(1.0);
        solve_decreasing(-applied, EQUILIBRIUM_BRACKET, tol, |t| {
            self.total_moment_scaled(t, facet_scale)
        })
    }

    /// Capture a coupled force-driven trajectory for replay: for each `applied` moment
    /// (N·m, positive = flexion), solve the equilibrium angle and record the disc's REAL
    /// deformed shape at that angle.
    ///
    /// The render disc's soft FEM is driven **incrementally** to each equilibrium angle —
    /// warm-started from the previous solve so every step is sub-degree — and the genuinely
    /// deformed tet nodes are read back. There is NO extrapolation: the "sub-degree
    /// convergence wall" is a from-rest-jump artifact, and a fine monotone sweep reaches the
    /// full ±ROM cleanly. The disc bonds to its endplate boxes, which rotate with the flexion,
    /// so the real deformation is attached to both vertebrae by construction (top face follows
    /// L4, bottom follows L5) — the viewer just skins the clean surface onto these real nodes.
    /// The sweep is ONE continuous chain from rest — for the sorted moment ramp its
    /// consumers pass, monotone down to the extension peak then up through neutral to the
    /// flexion peak — and every warm-started sub-step stays ≤ `CAPTURE_SUBSTEP` regardless
    /// of input order. Chaining the legs (rather than resetting to rest between them) is
    /// load-bearing: a reset would warm-start the next solve from the far-deformed state,
    /// a big jump.
    ///
    /// # Errors
    /// Returns an error if a swept `applied` moment has no equilibrium within
    /// `±EQUILIBRIUM_BRACKET` ([`Self::equilibrium`] returns `None`) — e.g. a hypermobile
    /// segment or a supra-physiologic moment beyond the ~6° flexion / ~4.5° extension ROM.
    /// A physiologic ramp (`|moment| ≤ 7.5 N·m`) is always in range.
    ///
    /// # Panics
    /// Panics if the incremental soft solve fails to converge at a sub-degree step — it does
    /// not on the validated geometry (a fine warm-started sweep reaches the full ROM).
    pub fn capture_ramp(&mut self, applied_moments: &[f64]) -> Result<CoupledTrajectory> {
        // Equilibrium angle per applied moment (monotone increasing: extension → flexion).
        let thetas: Vec<f64> = applied_moments
            .iter()
            .map(|&applied| {
                self.equilibrium(applied).with_context(|| {
                    format!("no equilibrium within the ROM bracket for {applied} N·m")
                })
            })
            .collect::<Result<_>>()?;
        // Engaged facet points per frame — queried before borrowing the render disc.
        let mut facet_points: Vec<Vec<Point3<f64>>> =
            thetas.iter().map(|&t| self.facet_response(t).0).collect();

        // Drive the RENDER disc's FEM incrementally to each equilibrium angle and read the REAL
        // deformed nodes (no extrapolation). One continuous chain from rest keeps every step small.
        let n = thetas.len();
        let mut deformed: Vec<Vec<Point3<f64>>> = vec![Vec::new(); n];
        let mut det_ratio: Vec<f64> = vec![f64::NAN; n];
        let (rest_nodes_native, boundary_faces) = {
            let disc = &mut self.render_disc;
            // Walk (never jump) back to rest from wherever the disc was left, then read the
            // rest surface. On a freshly built FSU this is already rest and costs one solve.
            drive_disc(disc, self.disc_theta, 0.0);
            let rest = disc.deformed_nodes_native();
            let faces = disc.boundary_faces().to_vec();
            // ONE continuous monotone sweep from rest: down to the extension peak, then up
            // through neutral to the flexion peak. Chaining the legs (rather than resetting to 0
            // between them) is load-bearing: a reset would warm-start the next solve from the
            // far-deformed state, a big jump that over-stretches a boundary tet — whereas every
            // step here is ≤ CAPTURE_SUBSTEP, so the FEM stays valid across the whole ±ROM.
            let ext: Vec<usize> = (0..n).filter(|&i| thetas[i] < 0.0).rev().collect(); // 0 → −peak
            let flex: Vec<usize> = (0..n).filter(|&i| thetas[i] >= 0.0).collect(); // −peak → +peak
            let mut cur = 0.0;
            for &fi in ext.iter().chain(&flex) {
                drive_disc(disc, cur, thetas[fi]);
                cur = thetas[fi];
                deformed[fi] = disc.deformed_nodes_native();
                det_ratio[fi] = disc.min_jacobian_ratio();
            }
            self.disc_theta = cur;
            (rest, faces)
        };

        let frames = (0..n)
            .map(|i| CoupledFrame {
                applied: applied_moments[i],
                theta: thetas[i],
                deformed_nodes_native: std::mem::take(&mut deformed[i]),
                facet_points: std::mem::take(&mut facet_points[i]),
                min_jacobian_ratio: det_ratio[i],
            })
            .collect();

        Ok(CoupledTrajectory {
            pivot: self.pivot,
            axis: self.axis,
            rest_nodes_native,
            boundary_faces,
            frames,
        })
    }
}

/// One captured coupled equilibrium pose: the applied moment, the solved angle, the disc's
/// REAL deformed tet nodes (native mm), and the engaged facet contact points.
pub struct CoupledFrame {
    /// The applied moment about the flexion axis (N·m, positive = flexion).
    pub applied: f64,
    /// The solved equilibrium flexion angle (rad; negative = extension).
    pub theta: f64,
    /// The disc's deformed tet-node positions at `theta` (native mm) — the genuinely-solved
    /// FEM shape (incremental, not extrapolated). A viewer skins its clean surface onto these.
    pub deformed_nodes_native: Vec<Point3<f64>>,
    /// The penetrating facet contact points (native mm) at `theta` — where the bones
    /// actually touch. Empty in flexion (facets open); grows into extension. The engaged
    /// count a viewer reports is `facet_points.len()`.
    pub facet_points: Vec<Point3<f64>>,
    /// Element validity **at this frame's deformed configuration**: the worst
    /// `detJ / detJ_rest` over every element and Gauss point of the disc
    /// ([`BondedDisc::min_jacobian_ratio`]). `≤ 0` means an element folded to reach this pose.
    ///
    /// ⚠ The converse does **not** hold, and this line used to assert it: strictly positive
    /// means no fold *at the four Gauss points*, which are all strictly interior. A
    /// corner-region fold is invisible to them — measured, on this crate's own rest meshes.
    /// See [`BondedDisc::min_jacobian_ratio`] for the deferral.
    ///
    /// Recorded per frame because it is the invariant the rest-configuration quality floors
    /// cannot see: they bound the mesh the projectors *produce*, not what a drive to ±ROM
    /// does to it. Newton converging is necessary but not sufficient — it can converge onto
    /// a folded element.
    pub min_jacobian_ratio: f64,
}

/// A replayable capture of the coupled FSU swept over a moment ramp.
///
/// Native millimetres throughout (the vertebra/ligament/facet frame). Mirrors
/// [`crate::FlexionTrajectory`] but the frames are *force-driven equilibria* (a
/// solved angle per applied moment) rather than prescribed angles, and each carries
/// the facet engagement count so a viewer can show the bones stopping on the facets.
pub struct CoupledTrajectory {
    /// The flexion pivot (disc AABB centre, native mm).
    pub pivot: Point3<f64>,
    /// The flexion-positive ML axis (the axis L4 rotates about at each frame's angle).
    pub axis: Vector3<f64>,
    /// The disc's rest (θ = 0) tet-vertex positions, native mm.
    pub rest_nodes_native: Vec<Point3<f64>>,
    /// The disc surface triangulation, indexing every frame's node buffers.
    pub boundary_faces: Vec<[crate::VertexId; 3]>,
    /// The captured equilibria, one per applied moment.
    pub frames: Vec<CoupledFrame>,
}

// ─────────────────────────── internal assembly helpers ───────────────────────────

/// Drive a bonded disc's FEM from flexion `from` to `to` (rad) in warm-started steps of at
/// most [`CAPTURE_SUBSTEP`], returning the final step's `(restoring moment, conservation
/// residual)`.
///
/// **The single driver in this module** — the `k_disc` probe, the return to rest, and every
/// leg of [`CoupledFsu::capture_ramp`] all route through it, so no path can accidentally
/// jump the disc somewhere in one step. That matters because the drivable envelope is a
/// property of the *mesh*, not of the angle reached: the **scanned** conformed disc walks to
/// ±6° happily and stalls on a single 0.5° jump from rest (rung 2/3 measured both). ⚠ That is
/// mesh-specific, not general — the **lofted** conformed disc inverts at +3.70° (Tet4,
/// flexion only) and +2.40°/−2.80° (Tet10, both senses) even when walked, which is why rung 4
/// ships a straight disc. A caller that knows
/// its start angle can always reach any end angle; one that does not, cannot.
///
/// # Panics
/// Panics if the soft solve fails to converge at a sub-step — see
/// [`BondedDisc::set_flexion`].
// usize→f64 casts are small sub-step counts, exact in f64.
#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss
)]
fn drive_disc<Msh, E, const N: usize, const G: usize>(
    disc: &mut BondedDisc<Msh, E, N, G>,
    from: f64,
    to: f64,
) -> (f64, f64)
where
    Msh: Mesh,
    E: Element<N, G> + Default,
{
    let steps = ((to - from).abs() / CAPTURE_SUBSTEP).ceil().max(1.0) as usize;
    let mut last = (0.0, 0.0);
    for s in 1..=steps {
        last = disc.flexion_moment(from + (to - from) * (s as f64 / steps as f64));
    }
    last
}

/// Build the coupled 1-DOF model: L5 fixed, L4 on a flexion hinge about `axis` through
/// `pivot` carrying the disc bushing (`disc_stiffness_nmm`, N·mm/rad) plus the two
/// pull-only ligament tendons (anterior ALL + posterior interspinous), field-derived.
fn build_coupled_model(
    l4: &IndexedMesh,
    l5: &IndexedMesh,
    frame: &SegmentFrame,
    axis: Vector3<f64>,
    pivot: Point3<f64>,
    k_lig: f64,
    disc_stiffness_nmm: f64,
) -> Result<MjModel> {
    let (b4, b5, post) = (frame.b4, frame.b5, frame.posterior);
    let attach = |m: &IndexedMesh, o: Point3<f64>, d: Vector3<f64>, r: f64| {
        extreme_vertex(m, o, d, axis, r).context("ligament attachment site (no vertex qualifies)")
    };
    let all4 = attach(l4, b4, -post, BODY_RADIUS)?;
    let all5 = attach(l5, b5, -post, BODY_RADIUS)?;
    let isp4 = attach(l4, b4, post, f64::INFINITY)?;
    let isp5 = attach(l5, b5, post, f64::INFINITY)?;
    let slack = |a: Point3<f64>, b: Point3<f64>| (a - b).norm();
    let site = |p: Point3<f64>| format!("{} {} {}", p.x, p.y, p.z);
    let mjcf = format!(
        r#"<mujoco model="fsu_coupled"><option gravity="0 0 0"/><worldbody>
      <body name="L5" pos="0 0 0"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <site name="l5a" pos="{a5}"/><site name="l5i" pos="{i5}"/></body>
      <body name="L4" pos="0 0 0">
        <joint name="flex" type="hinge" axis="{mx} {my} {mz}" pos="{pv}" stiffness="{ks}" springref="0"/>
        <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <site name="l4a" pos="{a4}"/><site name="l4i" pos="{i4}"/></body></worldbody>
      <tendon>
        <spatial name="ALL" stiffness="{k}" springlength="0 {sa}" damping="0" width="0.5"><site site="l5a"/><site site="l4a"/></spatial>
        <spatial name="ISP" stiffness="{k}" springlength="0 {si}" damping="0" width="0.5"><site site="l5i"/><site site="l4i"/></spatial>
      </tendon></mujoco>"#,
        a5 = site(all5),
        i5 = site(isp5),
        a4 = site(all4),
        i4 = site(isp4),
        mx = axis.x,
        my = axis.y,
        mz = axis.z,
        pv = site(pivot),
        ks = disc_stiffness_nmm,
        k = k_lig,
        sa = slack(all4, all5),
        si = slack(isp4, isp5),
    );
    load_xml(&mjcf).context("coupled ligament/bushing model")
}

/// Bisect for the root of a **monotone-decreasing** `f` equal to `target` over
/// `[−bracket, +bracket]`.
///
/// Returns `None` in two cases, so a caller never receives a non-root angle:
/// - `target` is outside `[f(+bracket), f(−bracket)]` — no root in range (this stops a
///   bracketed bisection from silently returning the *bracket edge* as a solved root);
/// - the bisection converges but the **residual** `|f(root) − target|` exceeds `tol` —
///   which happens when the target falls in a discontinuity gap (no clean crossing, e.g. a
///   segment that would snap rather than balance). `tol` must sit above the numerical
///   jitter of `f` at a real root but below any physical gap.
fn solve_decreasing(target: f64, bracket: f64, tol: f64, f: impl Fn(f64) -> f64) -> Option<f64> {
    // Monotone decreasing ⇒ f(−bracket) is the max, f(+bracket) the min; a root exists
    // iff f(+bracket) ≤ target ≤ f(−bracket).
    if target > f(-bracket) || target < f(bracket) {
        return None;
    }
    let (mut lo, mut hi) = (-bracket, bracket);
    // Halve until the interval reaches f64 precision (~52 steps for a ~0.4 rad bracket);
    // 60 is a safe cap. Each iteration evaluates `f` (an SDF contact query here), so
    // stopping at convergence avoids ~20+ wasted queries per solve.
    for _ in 0..60 {
        if hi - lo < 1e-12 {
            break;
        }
        let mid = 0.5 * (lo + hi);
        if f(mid) > target {
            lo = mid; // still above target → move toward the decreasing (hi) end
        } else {
            hi = mid;
        }
    }
    let root = 0.5 * (lo + hi);
    // A converged bisection on a continuous `f` drives the residual to ~0. A residual that
    // stays above `tol` means the target fell in a discontinuity gap (no static equilibrium
    // — the segment would snap) → signal no-equilibrium.
    ((f(root) - target).abs() < tol).then_some(root)
}

/// The two articular SDF grids posed at flexion `theta` (superior `g4` rotated by `theta`
/// about `axis` through `pivot`, inferior `g5` fixed), and the resulting contact set.
///
/// The single source of the "pose the articular grids and query their contact" convention
/// (cell size [`FACET_CELL`], cap [`FACET_MAX_CONTACTS`]) shared by the coupled solver and
/// the rung-7 validation harness — so the convention lives in one place.
#[must_use]
pub fn posed_facet_contacts(
    g4: &Arc<SdfGrid>,
    g5: &Arc<SdfGrid>,
    pivot: Point3<f64>,
    axis: Vector3<f64>,
    theta: f64,
) -> Vec<SdfContact> {
    let r = UnitQuaternion::from_axis_angle(&Unit::new_normalize(axis), theta);
    let pose_a = Pose {
        position: Point3::from(pivot.coords - r * pivot.coords),
        rotation: r,
    };
    let pose_b = Pose {
        position: Point3::origin(),
        rotation: UnitQuaternion::identity(),
    };
    compute_shape_contact(
        &ShapeConcave::new(Arc::clone(g4)),
        &pose_a,
        &ShapeConcave::new(Arc::clone(g5)),
        &pose_b,
        FACET_CELL,
        FACET_MAX_CONTACTS,
    )
}

/// Whether a facet contact is **engaged** — the bones genuinely interpenetrate
/// (`penetration > 0`).
///
/// The single definition of "engaged" shared by the engagement asymmetry probe, the
/// oriented moment, and the rung-7 harness, so they can never disagree on the threshold.
#[must_use]
pub fn is_engaged(c: &SdfContact) -> bool {
    c.penetration > 0.0
}

/// Number of penetrating facet contacts at flexion `theta` (the engagement asymmetry).
fn facet_engaged(
    g4: &Arc<SdfGrid>,
    g5: &Arc<SdfGrid>,
    pivot: Point3<f64>,
    axis: Vector3<f64>,
    theta: f64,
) -> usize {
    posed_facet_contacts(g4, g5, pivot, axis, theta)
        .iter()
        .filter(|c| is_engaged(c))
        .count()
}

/// Oriented facet penalty **moment** about `axis` (N·m) at flexion `theta`, invoking
/// `on_point` for each penetrating (engaged) contact point (native mm). Each repulsive
/// force is oriented along L5's outward SDF gradient at the contact point, so the moment
/// genuinely separates L4 from L5 (restoring). The callback lets the caller COUNT contacts
/// (allocation-free — the equilibrium solver's hot path) or COLLECT the points (the
/// viewer's capture) from one SDF query, without this function committing to a `Vec`.
fn facet_oriented(
    g4: &Arc<SdfGrid>,
    g5: &Arc<SdfGrid>,
    pivot: Point3<f64>,
    axis: Vector3<f64>,
    theta: f64,
    k_facet: f64,
    mut on_point: impl FnMut(Point3<f64>),
) -> f64 {
    let mut m = Vector3::zeros();
    for c in posed_facet_contacts(g4, g5, pivot, axis, theta) {
        if !is_engaged(&c) {
            continue;
        }
        on_point(c.point);
        let g = g5.gradient_clamped(c.point);
        if g.norm() > 1e-9 {
            let f = g.normalize() * (k_facet * c.penetration);
            m += (c.point - pivot).cross(&f);
        }
    }
    m.dot(&axis) * 1e-3
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)] // tests may unwrap/panic.

    use super::*;
    use crate::test_support::synthetic_disc;
    use sim_bridge::validation::{max_or_nan, min_or_nan};

    #[test]
    fn solve_decreasing_finds_a_linear_spring_root() {
        // A pure restoring spring: total_moment(θ) = −k·θ. Equilibrium under an applied
        // moment M is θ* = M/k. Here target = −applied, and f(θ) = −k·θ.
        let k = 3.0_f64;
        let applied = 0.6_f64;
        let theta = solve_decreasing(-applied, 1.0, RESIDUAL_TOL, |t| -k * t).expect("root");
        assert!(
            (theta - applied / k).abs() < 1e-9,
            "expected θ = M/k = {:.6}, got {theta:.6}",
            applied / k
        );
        // A negative (extension) applied moment gives a negative angle.
        let theta_ext = solve_decreasing(applied, 1.0, RESIDUAL_TOL, |t| -k * t).expect("root");
        assert!((theta_ext + applied / k).abs() < 1e-9, "sign symmetry");
    }

    #[test]
    fn solve_decreasing_signals_no_root_outside_bracket() {
        // The bracket guard: when the true root (M/k = 2.0) lies beyond the ±1.0 bracket,
        // return None rather than silently handing back the bracket edge as a "root".
        let k = 3.0_f64;
        assert_eq!(
            solve_decreasing(-6.0, 1.0, RESIDUAL_TOL, |t| -k * t),
            None,
            "a root at θ=2.0 outside the ±1.0 bracket must yield None, not the edge"
        );
        assert_eq!(
            solve_decreasing(6.0, 1.0, RESIDUAL_TOL, |t| -k * t),
            None,
            "the extension side out-of-bracket case must also yield None"
        );
    }

    /// Two overlapping unit spheres one native-mm cell apart along +x, so their SDF
    /// grids interpenetrate → a facet contact query fires. `g5` is the fixed sphere at
    /// the origin; its outward gradient orients the repulsion.
    fn overlapping_spheres() -> (Arc<SdfGrid>, Arc<SdfGrid>) {
        let g5 = Arc::new(SdfGrid::sphere(Point3::origin(), 10.0, 24, 2.0));
        let g4 = Arc::new(SdfGrid::sphere(Point3::new(15.0, 0.0, 0.0), 10.0, 24, 2.0));
        (g4, g5)
    }

    #[test]
    fn facet_engagement_detects_overlap_only() {
        let (g4, g5) = overlapping_spheres();
        let pivot = Point3::origin();
        let axis = Vector3::z();
        // At θ=0 the spheres (centres 15 mm apart, radii 10) overlap by 5 mm → contacts.
        assert!(
            facet_engaged(&g4, &g5, pivot, axis, 0.0) > 0,
            "overlapping grids must produce facet contacts"
        );
        // Pull g4's grid far away by rotating it 90° about a far pivot → no overlap.
        let far_pivot = Point3::new(500.0, 0.0, 0.0);
        assert_eq!(
            facet_engaged(
                &g4,
                &g5,
                far_pivot,
                Vector3::z(),
                std::f64::consts::FRAC_PI_2
            ),
            0,
            "separated grids must produce no facet contacts"
        );
    }

    /// A synthetic vertebra point cloud: near-midline (x ≈ 0) vertices spread along the
    /// anterior/posterior (y) axis and vertically, so `extreme_vertex` can locate a
    /// body-rim (−y) and a spinous (+y) ligament site. `zc` is the body-centre height.
    fn vertebra_cloud(zc: f64) -> IndexedMesh {
        let vertices = [
            [0.0, -18.0, zc], // anterior body rim (−y)
            [0.0, 22.0, zc],  // posterior spinous tip (+y)
            [3.0, 0.0, zc],   // near-midline filler
            [-3.0, 0.0, zc + 4.0],
            [0.0, 5.0, zc - 4.0],
        ]
        .iter()
        .map(|&[x, y, z]| Point3::new(x, y, z))
        .collect();
        IndexedMesh {
            vertices,
            faces: vec![[0, 1, 2]],
        }
    }

    /// Assemble a synthetic [`CoupledFsuTet4`] directly (the test submodule can name the
    /// private fields), exercising `build_coupled_model` + a real (synthetic) bonded disc
    /// + overlapping facet grids — without the licensed anatomy `build` needs.
    fn synthetic_fsu() -> CoupledFsuTet4 {
        synthetic_fsu_with(
            build_bonded_disc(synthetic_disc(), &DiscParams::default(), None)
                .expect("synthetic Tet4 render disc"),
        )
    }

    /// The **quadratic** sibling of [`synthetic_fsu`]: a synthetic coupled FSU over a Tet10
    /// bonded disc.
    ///
    /// This is the license-free arm that puts rung 4's flipped path into a CI job. Every real
    /// consumer of the quadratic `CoupledFsu` is `#[ignore]`d and env-gated on the `BodyParts3D`
    /// triad, so without this the generic `impl`, the shared `drive_disc`, and the per-frame
    /// deformed-configuration validity readout would execute in **no** CI run at all — the
    /// plan's §4.7 point, applied to the rung that finally has a `CoupledFsu` consumer.
    fn synthetic_fsu_tet10() -> CoupledFsu {
        synthetic_fsu_with(
            build_bonded_disc_tet10(synthetic_disc(), &DiscParams::default(), None)
                .expect("synthetic Tet10 render disc"),
        )
    }

    /// The shared synthetic assembly, over whatever bonded disc it is handed — so the two
    /// fixtures above differ in the element and in nothing else, by construction.
    fn synthetic_fsu_with<Msh, E, const N: usize, const G: usize>(
        render_disc: BondedDisc<Msh, E, N, G>,
    ) -> CoupledFsu<Msh, E, N, G>
    where
        Msh: Mesh,
        E: Element<N, G> + Default,
    {
        let (l4, l5) = (vertebra_cloud(20.0), vertebra_cloud(0.0));
        let frame = SegmentFrame {
            b4: Point3::new(0.0, 0.0, 20.0),
            b5: Point3::new(0.0, 0.0, 0.0),
            superior_axis: Vector3::z(),
            posterior: Vector3::y(),
            ml: Vector3::x(),
        };
        let axis = Vector3::x();
        let pivot = Point3::new(0.0, 0.0, 10.0);
        let k_disc = -0.28;
        let model = build_coupled_model(&l4, &l5, &frame, axis, pivot, 20.0, -k_disc * 1e3)
            .expect("synthetic coupled model");
        // Well-separated grids → facets inactive, so the equilibrium here is the clean
        // spring-only (monotone) root. The engaged/oriented facet path is covered by the
        // `overlapping_spheres` tests.
        let g5 = Arc::new(SdfGrid::sphere(Point3::origin(), 10.0, 24, 2.0));
        let g4 = Arc::new(SdfGrid::sphere(Point3::new(80.0, 0.0, 0.0), 10.0, 24, 2.0));
        let scratch = RefCell::new(mujoco::make_data(&model));
        CoupledFsu {
            model,
            scratch,
            frame,
            g4,
            g5,
            pivot,
            axis,
            k_facet: 200.0,
            k_disc,
            render_disc,
            disc_theta: 0.0,
            conformed_disc_surface: synthetic_disc(),
        }
    }

    #[test]
    fn coupled_queries_and_capture_on_synthetic_parts() {
        let mut fsu = synthetic_fsu();
        // Accessors reflect what was assembled.
        assert_eq!(fsu.pivot(), Point3::new(0.0, 0.0, 10.0));
        assert_eq!(fsu.axis(), Vector3::x());
        assert!((fsu.k_disc() - (-0.28)).abs() < 1e-12);

        // The spring (disc + ligaments) is force-free at neutral and restoring off it.
        assert!(
            fsu.restoring_moment(0.0).abs() < 1e-6,
            "neutral must be force-free"
        );
        assert!(
            fsu.restoring_moment(3.0_f64.to_radians()) < 0.0,
            "a +θ (flexion) tilt must be opposed by a restoring (−) spring moment"
        );

        // Equilibrium under an applied flexion moment exists and is what total_moment
        // balances; an out-of-range moment (past the bracket) returns None.
        let theta = fsu
            .equilibrium(1.0)
            .expect("a 1 N·m flexion moment has an equilibrium in the bracket");
        assert!(theta.is_finite(), "equilibrium must be a finite angle");
        assert!(
            (fsu.total_moment(theta) + 1.0).abs() < 1e-2,
            "at equilibrium total_moment(θ) ≈ −applied"
        );
        assert_eq!(
            fsu.equilibrium(1.0e6),
            None,
            "a moment far beyond the ROM must return None, not a bracket-edge angle"
        );
        // With well-separated grids the facets never engage, so any facet scale gives the
        // same (spring-only) equilibrium as the built-in path — exercises the sweep method.
        assert_eq!(
            fsu.equilibrium_with_facet_scale(1.0, 5.0),
            fsu.equilibrium(1.0),
            "facet scaling must not change a contact-free equilibrium"
        );

        // The post-build fragmentation signal is present before any ramp and is exactly
        // what the ramp will copy into the trajectory (the split's load-bearing invariant:
        // the build can guard on this without paying for the far longer capture).
        let boundary_post_build = fsu.render_boundary_faces().to_vec();
        assert!(
            !boundary_post_build.is_empty(),
            "the boundary surface must be available immediately after build"
        );

        // Capture a small ramp: one frame per applied moment, sharing the disc surface.
        let traj = fsu
            .capture_ramp(&[-0.5, 0.0, 0.5])
            .expect("all three moments have equilibria in the bracket");
        assert_eq!(traj.frames.len(), 3);
        assert_eq!(traj.pivot, fsu.pivot());
        assert_eq!(traj.axis, fsu.axis());
        assert!(!traj.boundary_faces.is_empty(), "disc must have a surface");
        assert_eq!(
            traj.boundary_faces, boundary_post_build,
            "the post-build boundary must match the ramp's captured triangulation"
        );
        assert!(
            traj.frames
                .iter()
                .all(|f| f.deformed_nodes_native.len() == traj.rest_nodes_native.len()),
            "every frame's deformed surface matches the rest node count"
        );
    }

    /// Rung 4's flipped path, license-free: a coupled FSU over a **quadratic** disc captures a
    /// ramp, and every captured frame is valid at its **deformed** configuration.
    ///
    /// The deformed-configuration check is the invariant nothing in this arc had before rung 4.
    /// The mesh projectors' quality floors bound the mesh they *produce* (`detJ ≥ floor ·
    /// detJ_rest` at rest); the ±6° sweeps gate the same rest mesh at more angles. Neither
    /// looks at whether driving the disc folds an element, and a converged Newton solve does
    /// not rule that out — it can converge onto a folded one.
    #[test]
    fn coupled_tet10_ramp_stays_valid_in_the_deformed_configuration() {
        let mut fsu = synthetic_fsu_tet10();
        // A quadratic disc carries midside DOFs the linear one does not, so the node buffer
        // must genuinely be the bigger one — otherwise this fixture is silently a Tet4 test.
        let corners = synthetic_fsu().render_disc.deformed_nodes_native().len();
        let quadratic = fsu.render_disc.deformed_nodes_native().len();
        assert!(
            quadratic > corners,
            "the quadratic fixture must carry midside nodes ({quadratic} vs {corners} linear)"
        );

        // A deliberately NARROW ramp. What needs covering here is the flipped code — the
        // generic methods, `drive_disc`'s stepping, the per-frame readout, the angle tracking —
        // and every one of those runs identically at 0.4° as at 4°. Widening it only buys more
        // Tet10 solves: at ±0.5 N·m this test cost 99 s of a CI job and exercised no line this
        // one does not. Large-angle Tet10 behaviour is the anatomy gates' job (rungs 2/3's ±6°
        // sweeps, rung 4's full ramp).
        let traj = fsu
            .capture_ramp(&[-0.1, 0.0, 0.1])
            .expect("all three moments have equilibria in the bracket");
        assert_eq!(traj.frames.len(), 3);
        // ⚠ `> 0` alone does NOT test that the readout sees the deformed configuration: one
        // wired to the REST mesh reports exactly 1.0 every frame and is comfortably positive.
        // Measured, not supposed — this arm SURVIVED that mutant until this assert existed,
        // while sim-soft's unit test, sim-coupling's bonded probe and the anatomy ramp all
        // caught it. The gate whose whole purpose is putting this path in CI was the weakest
        // of the four.
        let worst = traj
            .frames
            .iter()
            .map(|f| f.min_jacobian_ratio)
            .fold(f64::INFINITY, min_or_nan);
        assert!(
            worst < 1.0,
            "worst detJ/detJ_rest is {worst:.4} — at or above 1.0 means the readout is not \
             seeing deformation at all"
        );
        assert!(
            traj.frames
                .iter()
                .flat_map(|f| f.deformed_nodes_native.iter().zip(&traj.rest_nodes_native))
                .map(|(d, r)| (d - r).norm())
                .fold(0.0, max_or_nan)
                > 1e-9,
            "the ramp must actually deform the disc — a validity check over an undeformed \
             configuration is vacuous"
        );
        for f in &traj.frames {
            // ⚠ Cross-check, not a discovery: `sim-soft`'s step-boundary gate now
            // CERTIFIES `det F > 0` over each element's whole volume, so a frame that
            // exists at all was already proven fold-free — a folded pose would have
            // failed `capture_ramp` above rather than arriving here with a negative
            // ratio. This asserts the four-point readout agrees with that proof;
            // disagreement would mean the readout is not reading the solved pose.
            assert!(
                f.min_jacobian_ratio > 0.0,
                "the readout says an element folded at {:.3}° (worst deformed \
                 detJ/detJ_rest = {:.4}) at a pose the solver's certified gate passed — \
                 the two disagree, so one of them is not reading the solved state",
                f.theta.to_degrees(),
                f.min_jacobian_ratio
            );
            assert_eq!(
                f.deformed_nodes_native.len(),
                traj.rest_nodes_native.len(),
                "every frame carries the full (corner + midside) node buffer"
            );
        }
        // A second capture must also succeed and reproduce the first.
        //
        // ⚠ **This does NOT gate the walk-back to rest, and an earlier version of this comment
        // claimed it did.** `capture_ramp` derives its angles from `equilibrium`, which roots
        // on the analytic bushing plus the facet SDF and never touches `render_disc` or
        // `disc_theta` — so the two runs produce bit-identical `theta` by construction, whatever
        // the driver does. Deleting the `disc_theta` bookkeeping entirely leaves this test
        // green. What it does gate is that a second capture RUNS (the disc is left usable, not
        // wedged) and is deterministic. The walk-back itself is exercised where the angles are
        // large enough for a jump to matter: the anatomy full-ROM ramp, at ±6°.
        let again = fsu.capture_ramp(&[-0.1, 0.0, 0.1]).expect("second capture");
        for (a, b) in again.frames.iter().zip(&traj.frames) {
            assert!(
                (a.theta - b.theta).abs() < 1e-12,
                "a re-capture must reproduce the same equilibria: {:.6}° vs {:.6}°",
                a.theta.to_degrees(),
                b.theta.to_degrees()
            );
        }
    }

    #[test]
    fn oriented_facet_moment_is_linear_in_stiffness() {
        // f = ĝ·(k·penetration), so the moment scales exactly linearly with k_facet —
        // a deterministic property of the oriented penalty, independent of the geometry.
        let (g4, g5) = overlapping_spheres();
        let pivot = Point3::new(0.0, 0.0, -5.0); // offset so the contact has a lever arm
        let axis = Vector3::z();
        let (mut n1, mut n2) = (0usize, 0usize);
        let m1 = facet_oriented(&g4, &g5, pivot, axis, 0.0, 100.0, |_| n1 += 1);
        let m2 = facet_oriented(&g4, &g5, pivot, axis, 0.0, 200.0, |_| n2 += 1);
        assert!(n1 > 0 && n1 == n2, "same geometry → same engaged count");
        assert!(
            (m2 - 2.0 * m1).abs() < 1e-9 * m1.abs().max(1e-12),
            "oriented facet moment must be linear in k_facet: m(200)={m2:.4}, 2·m(100)={:.4}",
            2.0 * m1
        );
    }
}
