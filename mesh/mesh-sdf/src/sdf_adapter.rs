//! `cf_geometry::Sdf` adapter blankets for mesh-sdf's signed-distance
//! types.
//!
//! Hosts the two adapter impls that bridge mesh-sdf's
//! [`Signed`](crate::Signed) composition + [`CachedGridSdf`](crate::CachedGridSdf)
//! cached grid to the workspace-wide [`Sdf`](cf_geometry::Sdf) trait.
//! Orphan-rule-clean: `Signed` and `CachedGridSdf` are mesh-sdf's own
//! types, so the impls live wherever mesh-sdf decides — and putting
//! them next to the trait import in this module keeps the surface
//! self-contained.

use cf_geometry::Sdf;
use nalgebra::{Point3, Vector3};

use crate::{CachedGridSdf, Sign, Signed, UnsignedDistance};

/// Every composed [`Signed<D, S>`] satisfies the [`Sdf`] contract —
/// blanket adapter spanning the decomposed [`UnsignedDistance`] +
/// [`Sign`] traits.
///
/// `eval` delegates to [`Signed::evaluate`] (negative inside, positive
/// outside, zero on the surface).
///
/// `grad` is a central finite-difference approximation with step size
/// `1e-6` (matching cf-design's existing `Solid::user_fn` finite-diff
/// fallback). Mesh SDFs have piecewise-smooth gradients with
/// discontinuities across face boundaries, so an analytic gradient is
/// not available in closed form. Within `1e-6` of a face boundary the
/// computed gradient may be biased toward one side's outward normal;
/// consumers requiring boundary-stable gradients should query at points
/// well within face interiors.
///
/// **Sign-oracle caveat.** The reliability of `eval`'s sign branch is
/// determined by the wrapped `S: Sign` oracle.
/// [`crate::PseudoNormalSign`] is reliable on watertight, well-formed
/// meshes but **fragile** on decimated / cleaned scans with cap fans
/// whose winding flipped during reconstruction or high-valence apex
/// vertices. Consumers deriving an SDF from a cf-scan-prep cleaned
/// scan should prefer [`crate::FloodFillSign`] in place of
/// [`crate::PseudoNormalSign`]. See
/// `docs/MESH_SDF_ORACLE_DECOMPOSITION_SPEC.md` for the rationale.
impl<D, S> Sdf for Signed<D, S>
where
    D: UnsignedDistance,
    S: Sign,
{
    fn eval(&self, p: Point3<f64>) -> f64 {
        self.evaluate(p)
    }

    fn grad(&self, p: Point3<f64>) -> Vector3<f64> {
        let eps = 1e-6;
        let inv_2eps = 0.5 / eps;
        Vector3::new(
            (self.evaluate(Point3::new(p.x + eps, p.y, p.z))
                - self.evaluate(Point3::new(p.x - eps, p.y, p.z)))
                * inv_2eps,
            (self.evaluate(Point3::new(p.x, p.y + eps, p.z))
                - self.evaluate(Point3::new(p.x, p.y - eps, p.z)))
                * inv_2eps,
            (self.evaluate(Point3::new(p.x, p.y, p.z + eps))
                - self.evaluate(Point3::new(p.x, p.y, p.z - eps)))
                * inv_2eps,
        )
    }
}

/// [`CachedGridSdf`] implements [`Sdf`] via its native trilinear-
/// interpolated signed distance + analytic-on-the-trilinear gradient.
/// The grid IS the smoothed source, so `eval` reads directly and
/// `grad` central-differences the trilinear interpolant at the lattice
/// spacing — exact for the piecewise-trilinear representation, no
/// `Signed::grad`-style 1e-6 finite-difference step needed.
impl Sdf for CachedGridSdf {
    fn eval(&self, p: Point3<f64>) -> f64 {
        self.signed_distance(p)
    }

    fn grad(&self, p: Point3<f64>) -> Vector3<f64> {
        self.gradient(p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_fixtures::unit_tetrahedron;
    use approx::assert_relative_eq;

    /// Construct the canonical `Signed<TriMeshDistance, PseudoNormalSign>`
    /// composition — the blanket `impl<D, S> Sdf for Signed<D, S>`
    /// is what these tests pin.
    #[allow(clippy::expect_used)]
    fn mesh_sdf_for_tetrahedron() -> Signed<crate::TriMeshDistance, crate::PseudoNormalSign> {
        let distance = crate::TriMeshDistance::new(unit_tetrahedron())
            .expect("tetrahedron fixture has four faces");
        let sign = crate::PseudoNormalSign::from_distance(&distance);
        Signed { distance, sign }
    }

    #[test]
    fn mesh_sdf_eval_sign_convention_in_contact_band() {
        let sdf = mesh_sdf_for_tetrahedron();

        // Strictly inside (negative): on the bottom-centroid → apex
        // axis halfway up.
        let interior = Point3::new(0.5, 0.289, 0.4);
        assert!(Sdf::eval(&sdf, interior) < 0.0);

        // Strictly outside (positive): one unit below the bottom-face
        // centroid — the closest face is unambiguously the bottom
        // (outward `-z`), and the signed distance is exactly 1.
        let exterior_below = Point3::new(0.5, 0.289, -1.0);
        assert_relative_eq!(Sdf::eval(&sdf, exterior_below), 1.0, epsilon = 1e-12,);
    }

    #[test]
    fn mesh_sdf_grad_below_bottom_face_approximates_outward_normal() {
        let sdf = mesh_sdf_for_tetrahedron();

        // Probe directly below the bottom-face centroid (0.5, 0.289, 0)
        // at z = -1 — the closest face is the bottom triangle (winding
        // `[0, 2, 1]`, outward normal -z), and the central-difference
        // gradient should match that normal up to the float-equality
        // tolerance of mesh-sdf's distance computation.
        let p = Point3::new(0.5, 0.289, -1.0);
        let g = Sdf::grad(&sdf, p);
        assert_relative_eq!(g, -Vector3::z(), epsilon = 1e-6);
    }

    /// **The scale regime `Sdf::grad`'s absolute `1e-6` step is valid in — measured, because
    /// nothing has ever pinned it.**
    ///
    /// The blanket `grad` above central-differences with a **hardcoded absolute** step. That is
    /// the same shape of defect as the pseudo-normal area floor pinned in `sdf.rs`: a constant
    /// with a dimension, applied to geometry of unknown size. And the two pull in **opposite**
    /// directions — the area floor wants coordinates large enough for triangle areas to clear
    /// `f32::EPSILON/2`, while this step wants them small enough that a `1e-6` displacement is
    /// still resolvable. Any proposal to normalise mesh coordinates internally has to satisfy
    /// both at once, so both regimes have to be known.
    ///
    /// ## Why `‖∇φ‖` is the right instrument
    ///
    /// A tessellated sphere's signed distance is a genuine distance function — to the
    /// *polyhedron*, not the ideal sphere — so `‖∇φ‖ = 1` **exactly**, everywhere it is
    /// differentiable, at every radius. The polyhedral gradient's *direction* differs from the
    /// ideal radial one by the facet's angular deviation, and that error is scale-invariant, so
    /// direction cannot separate tessellation from precision. **Magnitude can**: any departure
    /// from 1 is numerical and nothing else.
    ///
    /// The mechanism under test: `TriMeshDistance::distance` computes an `f64` norm between the
    /// query point and a projection that came back through **`f32`**, so the projection carries
    /// ~`6e-8` *relative* error — which at extent `E` is ~`6e-8·E` absolute. Dividing that by
    /// the fixed `2h = 2e-6` gives a gradient error growing **linearly in `E`**. Probes sit at a
    /// fixed *relative* position (`1.5·r`) so the geometry is identical across the sweep and
    /// only the coordinate magnitude changes.
    ///
    /// ## Measured — the band now runs from 1e-3, and the **upper** end is the live defect
    ///
    /// | radius | h/radius | max ‖g‖−1 | max ang° | |
    /// |---|---|---|---|---|
    /// | 1e-3 | 1.0e-3 | 5.566e-5 | 2.91 | **repaired by α.1** — was 8.7e2 / 179.94 |
    /// | 1e-2 | 1.0e-4 | 5.25e-4 | 2.92 | |
    /// | 5e-2 | 2.0e-5 | 2.17e-3 | 2.92 | *the FSU disc's own metre-frame extent* |
    /// | 1e-1 | 1.0e-5 | 5.61e-3 | 2.93 | |
    /// | 1e0 | 1.0e-6 | 3.80e-2 | 4.83 | |
    /// | 1e1 | 1.0e-7 | 5.41e-1 | 23.95 | |
    /// | 1e2 | 1.0e-8 | 2.86e0 | 114.23 | |
    /// | 1e3 | 1.0e-9 | 2.62e1 | 129.93 | |
    ///
    /// **There used to be two failure modes, one at each end. α.1 removed the lower one.**
    /// Below the band the *area floor* killed the sign, and because `grad`
    /// central-differences a **signed** value a flip between the two probes yielded a spurious
    /// gradient of order `φ/h` — the 179.94° was the gradient pointing backwards. Internal
    /// normalisation (`choose_scale`) lifts the mesh clear of that floor, and the row's angular
    /// error fell to **2.91°, indistinguishable from the tessellation deviation of every other
    /// row** — i.e. what remains there is facet geometry, with no numerical contribution left.
    ///
    /// ⚠ **The rows from 1e-2 up did not move by a single bit.** That is the point: the repair
    /// is confined to where the answer was already wrong. Confirmed twice over — by
    /// `internal_normalisation_leaves_grad_bit_identical` before the rule shipped, and by this
    /// table reading identical values after it did.
    ///
    /// ⚠⚠ **The upper end is still open, and it is `h`'s to fix, not normalisation's.** An
    /// earlier version of this doc claimed the opposite — that internal normalisation would
    /// land `grad` at ~19 % error and therefore had to wait for a relative `h`. **That was
    /// refuted in #713**: the 19 % came from a test adapter (`cf_fsu_model`'s
    /// `NormalisedOracle`) that queries the inner oracle *in the scaled frame*, which
    /// normalisation does not do. The two constants are independent; `h` is still absolute and
    /// still owed a fix, and its real home is `cf-design`'s `FieldNode::UserFn`, since
    /// `Solid::from_sdf` captures `eval` and discards this `grad` entirely.
    ///
    /// ## What is asserted, and what deliberately is not
    ///
    /// The anchor is **1e-2**, the measured best, at 2× headroom. The large-`E` rows are
    /// **not** pinned by magnitude: they are a defect this crate intends to remove, and
    /// freezing their values would document the bug as intended behaviour. Instead the
    /// **presence** of the defect is asserted — so when `h` becomes relative that assert fires,
    /// and whoever fixes it is forced to restate this regime rather than quietly widen it.
    ///
    /// ⚠ An earlier version anchored at radius 1.0 on the grounds that `sdf.rs`'s sibling gate
    /// covers it. It does — for the **sign**. The sign and gradient regimes are different
    /// bands, and 1.0 is comfortable for one while already 3.8 % wrong for the other.
    #[test]
    #[allow(clippy::cast_precision_loss)]
    fn grad_step_scale_regime() {
        // Deterministic, well-spread probe directions; no RNG, no trig-table coincidences with
        // the sphere's own tessellation seams.
        let dirs: Vec<Vector3<f64>> = (0..64)
            .map(|i| {
                let z = 2.0f64.mul_add(f64::from(i) / 63.0, -1.0) * 0.98;
                let phi = f64::from(i) * 2.399_963_229_728_653; // golden angle
                let r = (1.0 - z * z).sqrt();
                Vector3::new(r * phi.cos(), r * phi.sin(), z).normalize()
            })
            .collect();

        println!(
            "\n{:>10} {:>12} {:>14} {:>14} {:>12}",
            "radius", "h/radius", "max |‖g‖-1|", "rms |‖g‖-1|", "max ang°"
        );
        let (mut anchor_mag_err, mut disc_mag_err, mut large_e_mag_err) =
            (f64::NAN, f64::NAN, f64::NAN);
        // 0.05 is the FSU disc's own extent once `prepare_disc_at` has rescaled it to metres.
        for radius in [1e-3_f64, 1e-2, 5e-2, 1e-1, 1.0, 10.0, 100.0, 1000.0] {
            let distance =
                crate::TriMeshDistance::new(crate::test_fixtures::uv_sphere(radius, 24, 48))
                    .expect("sphere fixture is non-empty");
            let sign = crate::PseudoNormalSign::from_distance(&distance);
            let sdf = Signed { distance, sign };

            let (mut max_mag, mut sum_sq, mut max_ang) = (0.0_f64, 0.0_f64, 0.0_f64);
            for d in &dirs {
                let p = Point3::from(d * (1.5 * radius));
                let g = Sdf::grad(&sdf, p);
                assert!(
                    g.iter().all(|c| c.is_finite()),
                    "radius {radius:e}: non-finite gradient {g:?} at {p:?}"
                );
                let mag_err = (g.norm() - 1.0).abs();
                max_mag = max_or_nan(max_mag, mag_err);
                sum_sq += mag_err * mag_err;
                if g.norm() > 0.0 {
                    let cos = (g.normalize().dot(d)).clamp(-1.0, 1.0);
                    max_ang = max_or_nan(max_ang, cos.acos().to_degrees());
                }
            }
            assert!(
                max_mag.is_finite() && max_ang.is_finite(),
                "radius {radius:e}: non-finite gradient stats (max_mag={max_mag:?}, max_ang={max_ang:?})"
            );
            let rms = (sum_sq / dirs.len() as f64).sqrt();
            println!(
                "{radius:>10.0e} {:>12.2e} {max_mag:>14.3e} {rms:>14.3e} {max_ang:>12.4}",
                1e-6 / radius,
            );
            if (radius - 1e-2).abs() < 1e-12 {
                anchor_mag_err = max_mag;
            }
            if (radius - 5e-2).abs() < 1e-12 {
                disc_mag_err = max_mag;
            }
            if (radius - 100.0).abs() < 1e-12 {
                large_e_mag_err = max_mag;
            }
        }

        // (1) THE ANCHOR — the measured best of the band, at ~2x headroom. A distance
        //     function's gradient is a unit vector by definition, so this is the floor of what
        //     the adapter must deliver anywhere it is usable at all.
        assert!(
            anchor_mag_err < 1e-3,
            "at radius 1e-2 the gradient magnitude must be 1 to within 1e-3 — got \
             {anchor_mag_err:.3e}"
        );

        // (2) THE REGIME THE FSU DISC ACTUALLY RUNS IN. Its metre-frame extent is 0.0502, and
        //     every endplate projection in that arc walks points along this gradient. Pinned
        //     loosely (1e-2) because the point is that it is USABLE, not that it is precise.
        assert!(
            disc_mag_err < 1e-2,
            "at radius 5e-2 — the FSU disc's own metre-frame extent — the gradient must still \
             be usable, got {disc_mag_err:.3e}"
        );

        // (3) ⚠ THE DEFECT, ASSERTED AS PRESENT RATHER THAN PINNED BY VALUE.
        //     A fixed absolute step cannot survive large coordinates, and today it does not.
        //     This is deliberately NOT a magnitude pin: freezing 2.86e0 would document the bug
        //     as intended behaviour. Asserting only that the defect EXISTS means that when `h`
        //     is made relative to the geometry, THIS ASSERT FAILS — forcing whoever fixes it to
        //     come here and restate the regime instead of quietly widening a tolerance.
        assert!(
            large_e_mag_err > 1.0,
            "at radius 1e2 the fixed 1e-6 step is expected to be swamped by f32 projection \
             error (measured 2.86e0), but the error is now {large_e_mag_err:.3e}. If `grad`'s \
             step has been made relative to the geometry, this test has done its job — delete \
             this assert and re-measure the whole band, do NOT relax it."
        );
    }

    // ── α.0: is remedy D independent of remedy F? ────────────────────────────────────
    //
    // An earlier design note carried "★★ ORDER IS FORCED: F then D" on the
    // grounds that normalising to clear the area floor puts `grad` at ~19 % error. The
    // three tests below exist to check that, because the claim was measured on an
    // adapter (`cf_fsu_model`'s test-only `NormalisedOracle`) that queries the inner
    // oracle **in the scaled frame** — and remedy D does not.

    /// Scale every vertex of `m` by exactly `s`. Mirrors `sdf.rs`'s helper of the same
    /// name; duplicated rather than shared because the two modules pin different
    /// properties and a shared fixture would couple them.
    fn scaled(m: &mesh_types::IndexedMesh, s: f64) -> mesh_types::IndexedMesh {
        let mut out = m.clone();
        for v in &mut out.vertices {
            *v = mesh_types::Point3::new(v.x * s, v.y * s, v.z * s);
        }
        out
    }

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

    /// Smallest triangle area in `m` — the quantity parry's `DEFAULT_EPSILON / 2` area
    /// floor is applied to.
    ///
    /// ⚠ Third copy of this computation in the crate (`sdf.rs` inlines it twice). Left
    /// duplicated **here** on purpose: α.1 needs it as *production* code — remedy C's
    /// construction-time guard and D's scale rule both key off it — so consolidating it
    /// into a test helper now would only have to be undone. Consolidate when it moves out
    /// of `#[cfg(test)]`, not before.
    fn min_triangle_area(m: &mesh_types::IndexedMesh) -> f64 {
        m.faces
            .iter()
            .map(|f| {
                let (a, b, c) = (
                    m.vertices[f[0] as usize],
                    m.vertices[f[1] as usize],
                    m.vertices[f[2] as usize],
                );
                0.5 * (b - a).cross(&(c - a)).norm()
            })
            .fold(f64::INFINITY, min_or_nan)
    }

    /// **The pre-α.1 oracle**: BVH built at the caller's own coordinates, no internal
    /// normalisation, queried in the caller's frame.
    ///
    /// ⚠ Pinned to `with_scale(mesh, 1.0)` rather than `new`, and the distinction is the
    /// whole reason these gates still measure anything. Once `new` chooses a scale, an
    /// arm built with `new` would be internally normalised too, both arms would be
    /// normalised, and every comparison below would pass **tautologically**. `1.0` makes
    /// each lift and unlift an exact no-op, so this stays the behaviour #712 measured —
    /// and `with_scale_1_reproduces_the_committed_pre_normalisation_column` is what
    /// proves that claim rather than asserting it.
    #[allow(clippy::expect_used)]
    fn plain_sdf(
        mesh: &mesh_types::IndexedMesh,
    ) -> Signed<crate::TriMeshDistance, crate::PseudoNormalSign> {
        let distance =
            crate::TriMeshDistance::with_scale(mesh.clone(), 1.0).expect("fixture is non-empty");
        let sign = crate::PseudoNormalSign::from_distance(&distance);
        Signed { distance, sign }
    }

    /// **Remedy D's composition — the production seam, not a replica of it.**
    ///
    /// Until α.1 this was a pair of test-only `UnsignedDistance` / `Sign` adapters that
    /// reproduced what an internal normalisation *would* do. `TriMeshDistance::with_scale`
    /// now does it, so the gates measure the shipped code path directly and the replica
    /// is deleted.
    ///
    /// That is not tidying. The arc's "F must precede D" error came from measuring a
    /// test-only adapter (`cf_fsu_model`'s `NormalisedOracle`) and reading its behaviour
    /// as the primitive's; a replica that can drift from what ships is the same hazard
    /// one crate over. There is now nothing to drift.
    #[allow(clippy::expect_used)]
    fn normalised_sdf(
        mesh: &mesh_types::IndexedMesh,
        s: f64,
    ) -> Signed<crate::TriMeshDistance, crate::PseudoNormalSign> {
        let distance =
            crate::TriMeshDistance::with_scale(mesh.clone(), s).expect("fixture is non-empty");
        let sign = crate::PseudoNormalSign::from_distance(&distance);
        Signed { distance, sign }
    }

    /// **The anchor that keeps `plain_sdf` honest once `new` starts normalising.**
    ///
    /// Every gate in this module contrasts a pre-normalisation arm against a normalised
    /// one, and both arms now come from the same constructor. If `with_scale(m, 1.0)`
    /// were not *exactly* the pre-α.1 oracle, every one of those contrasts would be
    /// comparing two normalised oracles and passing for no reason.
    ///
    /// The check costs nothing to state because the reference numbers already exist:
    /// `grad_step_scale_regime`'s committed column was measured in #712, **before any of
    /// this existed**, by a different function on a different sweep. Reproducing it is
    /// therefore evidence about the seam, not a restatement of the seam's own arithmetic
    /// — and it commits **no new golden literals**, which matters because the pre-α.1
    /// value at the low end *is the bug* and freezing it would document a defect as
    /// intended behaviour.
    #[test]
    fn with_scale_1_reproduces_the_committed_pre_normalisation_column() {
        let dirs = probe_dirs();
        for (radius, committed) in [
            (1e-2_f64, 5.25e-4),
            (5e-2, 2.17e-3),
            (1e-1, 5.61e-3),
            (1.0, 3.80e-2),
            (10.0, 5.41e-1),
            (100.0, 2.86e0),
        ] {
            let mesh = crate::test_fixtures::uv_sphere(radius, 24, 48);
            let got = max_grad_magnitude_error(&plain_sdf(&mesh), radius, &dirs);
            assert!(
                (got - committed).abs() <= 0.02 * committed,
                "r={radius}: `with_scale(mesh, 1.0)` reads {got:.3e}, but #712 committed \
                 {committed:.3e} for the un-normalised oracle. Then scale 1.0 is not a no-op \
                 and every pre-vs-post contrast in this module is comparing the wrong thing."
            );
        }
    }

    /// The 64 deterministic probe directions `grad_step_scale_regime` uses — same
    /// spread, no RNG, no coincidence with the sphere's own tessellation seams.
    fn probe_dirs() -> Vec<Vector3<f64>> {
        (0..64)
            .map(|i| {
                let z = 2.0f64.mul_add(f64::from(i) / 63.0, -1.0) * 0.98;
                let phi = f64::from(i) * 2.399_963_229_728_653; // golden angle
                let r = (1.0 - z * z).sqrt();
                Vector3::new(r * phi.cos(), r * phi.sin(), z).normalize()
            })
            .collect()
    }

    /// Largest `|‖∇φ‖ − 1|` over the probe set at `1.5·radius` — the instrument
    /// `grad_step_scale_regime` established. A polyhedron's signed distance is a genuine
    /// distance function, so any departure from 1 is numerical and nothing else.
    fn max_grad_magnitude_error<S: Sdf>(sdf: &S, radius: f64, dirs: &[Vector3<f64>]) -> f64 {
        dirs.iter().fold(0.0_f64, |acc, d| {
            let p = Point3::from(d * (1.5 * radius));
            max_or_nan(acc, (Sdf::grad(sdf, p).norm() - 1.0).abs())
        })
    }

    /// **α.0 — the arc's "F must precede D" is refuted, and this is the measurement.**
    ///
    /// ## The claim being tested
    ///
    /// An earlier design note records "★★ ORDER IS FORCED: F then D", reasoning
    /// that a target extent chosen to clear the area floor lands `grad` at ~19 % error.
    /// That number came from `cf_fsu_model`'s test-only `NormalisedOracle`, whose own
    /// doc comment says what it does: it queries the inner oracle **in the scaled
    /// frame**, so the effective step becomes `1e-6 / s` *in that frame*.
    ///
    /// Remedy D is not that. D normalises **internally** — scale at construction,
    /// unscale at query — so the frame the caller queries in never moves. `Sdf::grad`
    /// still central-differences at `h = 1e-6` in caller units; the `f32` projection
    /// error is still `~6e-8·E·s` internally and `~6e-8·E` after the unscale. Both
    /// terms of the gradient's error budget are unchanged, so D should be **exactly**
    /// neutral for `grad` — not approximately, bit for bit.
    ///
    /// ## What is asserted
    ///
    /// Componentwise `to_bits` equality between today's oracle and the internally
    /// normalised one, at every radius in the band `grad_step_scale_regime` measured,
    /// for three non-trivial scales (2³, 2¹⁰, 2¹³). Bit-identity is the right strength
    /// here: an approximate assert would pass for a normalisation that perturbs results
    /// slightly, and "does not perturb results" is the entire claim.
    ///
    /// ⚠ **Anchored to a known value first.** Comparing two arms measured by the same
    /// helper is blind to a bug in that helper — it would corrupt both equally and the
    /// comparison would still pass. So the plain arm is checked against
    /// `grad_step_scale_regime`'s already-committed column before the arms are compared
    /// to each other.
    ///
    /// ⚠ **This includes the radii where `grad` is already badly wrong** (1e1, 1e2 carry
    /// 5.4e-1 and 2.9e0 of magnitude error today). Bit-identity there says the
    /// normalised oracle is **equally wrong**, which is the honest statement of the
    /// finding: **D neither helps nor hurts `grad`.** It does not license shipping D as
    /// a gradient fix — F remains owed. It licenses shipping them in either order.
    #[test]
    fn internal_normalisation_leaves_grad_bit_identical() {
        let dirs = probe_dirs();
        // ⚠ Every failure is COLLECTED, never asserted inside the sweep. This gate's value
        //   is the whole 18-row table — which radii moved and which did not — and an assert
        //   in the loop destroys rows 7..18 exactly when a failure at row 6 makes them most
        //   worth reading. The table prints in full, then the three verdicts fire below in
        //   precondition order: non-vacuity, then anchor, then bit-identity.
        let mut anchor_failures: Vec<String> = Vec::new();
        let mut bit_failures: Vec<String> = Vec::new();
        let (mut total_compared, mut total_bit_equal) = (0usize, 0usize);

        println!(
            "\n{:>10} {:>6} {:>14} {:>14} {:>16}",
            "radius", "scale", "plain max err", "norm max err", "bit-equal comps"
        );
        for (radius, committed_plain_err) in [
            (1e-2_f64, 5.25e-4),
            (5e-2, 2.17e-3),
            (1e-1, 5.61e-3),
            (1.0, 3.80e-2),
            (10.0, 5.41e-1),
            (100.0, 2.86e0),
        ] {
            let mesh = crate::test_fixtures::uv_sphere(radius, 24, 48);
            let plain = plain_sdf(&mesh);
            let plain_err = max_grad_magnitude_error(&plain, radius, &dirs);
            // The known-value anchor — see this test's doc comment for why it is here.
            if !plain_err.is_finite()
                || (plain_err - committed_plain_err).abs() > 0.02 * committed_plain_err
            {
                anchor_failures.push(format!(
                    "r={radius}: harness reads {plain_err:.3e}, `grad_step_scale_regime` \
                     committed {committed_plain_err:.3e}"
                ));
            }

            // ⚠ Only `s >= 1` is swept, deliberately. D's job is to LIFT geometry off the
            //   area floor, so the shipping rule is `k = max(0, …)` and a shrinking scale is
            //   out of its contract — a mesh already clear of the floor could be pushed under
            //   it. Nothing here licenses a shrink; α.1 must not read one in.
            //
            //   2^10 is here because `caller_frame_rescale_moves_grad_where_internal_…`
            //   runs its three arms at that scale and can only compare a MAX statistic.
            //   Field identity at 2^10 has to come from this sweep or it is not established.
            for k in [3_i32, 10, 13] {
                let s = 2.0_f64.powi(k);
                let norm = normalised_sdf(&mesh, s);
                // ⚠ Compared and COUNTED first; the row prints before any verdict. An
                //   `assert_eq!` inside this loop would make the printed count structurally
                //   incapable of reading anything but `3 * dirs.len()` — a constant wearing a
                //   number's clothes, which is the defect this column has already had twice:
                //   once as a hardcoded "yes", once as a counter incremented after the assert.
                let mut bit_equal = 0usize;
                let mut compared = 0usize;
                let mut first_mismatch: Option<String> = None;
                for d in &dirs {
                    let p = Point3::from(d * (1.5 * radius));
                    let gp = Sdf::grad(&plain, p);
                    let gn = Sdf::grad(&norm, p);
                    for (axis, (a, b)) in [(gp.x, gn.x), (gp.y, gn.y), (gp.z, gn.z)]
                        .into_iter()
                        .enumerate()
                    {
                        compared += 1;
                        if a.is_finite() && b.is_finite() && a.to_bits() == b.to_bits() {
                            bit_equal += 1;
                        } else if first_mismatch.is_none() {
                            first_mismatch = Some(format!(
                                "axis {axis} at {p:?} — plain {a:.17e}, normalised {b:.17e}"
                            ));
                        }
                    }
                }
                total_compared += compared;
                total_bit_equal += bit_equal;

                let norm_err = max_grad_magnitude_error(&norm, radius, &dirs);
                println!(
                    "{radius:>10.0e} {:>6} {plain_err:>14.3e} {norm_err:>14.3e} {:>16}",
                    format!("2^{k}"),
                    format!("{bit_equal}/{compared}"),
                );
                if bit_equal != compared {
                    bit_failures.push(format!(
                        "r={radius}, 2^{k}: {} of {compared} components moved — first at {}",
                        compared - bit_equal,
                        first_mismatch.unwrap_or_else(|| "<none recorded>".to_string()),
                    ));
                }
            }
        }

        // ── Three verdicts, in precondition order. Each one is meaningless unless the
        //    one before it holds, which is why they are ordered rather than combined.

        // (1) Non-vacuity, stated on the quantity the table reports rather than on a
        //     weaker proxy: 6 radii × 3 scales × 64 probes × 3 axes = 3456 components.
        //     First, because on a collapsed sweep `bit_failures` is empty for the wrong
        //     reason and (3) would pass vacuously. The threshold bites: dropping one
        //     radius gives 2880 and dropping one scale gives 2304, both under it.
        assert!(
            total_compared >= 3000,
            "only {total_compared} components were compared — the sweep collapsed and this \
             test proves nothing"
        );

        // (2) The known-value anchor. If this harness disagrees with the committed column
        //     then it is measuring something other than what it claims, and (3)'s verdict
        //     — pass or fail — says nothing about normalisation either way.
        assert!(
            anchor_failures.is_empty(),
            "this harness disagrees with `grad_step_scale_regime`'s committed column at \
             {} radii, so one of the two is measuring something else — resolve that before \
             reading the bit-identity result:\n  {}",
            anchor_failures.len(),
            anchor_failures.join("\n  "),
        );

        // (3) The claim itself.
        assert!(
            bit_failures.is_empty(),
            "internal normalisation moved the gradient ({} of {total_compared} components \
             across {} rows). Then D is NOT neutral for `grad` and the arc's forced \
             F-then-D order stands:\n  {}",
            total_compared - total_bit_equal,
            bit_failures.len(),
            bit_failures.join("\n  "),
        );
    }

    /// **α.0's second half: D fixes what it is for, and the fix is visible in `grad`.**
    ///
    /// At radius 1e-3 this fixture's smallest triangles sit under parry's area floor, so
    /// the pseudo-normal is zeroed and the sign reads "inside" at any distance.
    /// `grad` central-differences a **signed** value, so a flip between the two probes
    /// yields a spurious gradient of order `φ/h` — the 8.7e2 / 179.94° row of
    /// `grad_step_scale_regime`.
    ///
    /// Internal normalisation lifts the mesh clear of the floor, and the scale is
    /// **derived from the mesh's own smallest triangle** rather than fixed — which is
    /// what makes D's constant dimensionless. `MARGIN` is deliberately generous and is
    /// **not** the shipping value: R1's disc sweep showed targets that leave the
    /// smallest triangle at 0.05× and 0.74× of the floor still meshing correctly, so
    /// margin — not success — is the criterion, and choosing it is α.1's job.
    #[test]
    #[allow(clippy::cast_possible_truncation)]
    fn internal_normalisation_repairs_the_sub_floor_grad() {
        const MARGIN: f64 = 1.0e4;
        let dirs = probe_dirs();
        let radius = 1e-3;
        let mesh = crate::test_fixtures::uv_sphere(radius, 24, 48);

        let floor = f64::from(f32::EPSILON) / 2.0;
        let min_area = min_triangle_area(&mesh);
        // Precondition, checked rather than assumed: this radius really is in the broken
        // regime. If the fixture ever changes so it is not, the repair assert below would
        // pass vacuously.
        assert!(
            min_area < floor,
            "r={radius}: fixture's smallest triangle ({min_area:.3e}) already clears the floor \
             ({floor:.3e}) — this test is measuring nothing"
        );
        // ⚠ The rule below divides by `min_area`, and `min_area == 0` satisfies the
        //   precondition above. A zero-area triangle would send `sqrt(x/0)` to `inf`,
        //   `inf as i32` saturates to `i32::MAX`, `2^i32::MAX` is `inf`, and every vertex
        //   would become `inf` — a silently meaningless run. Unreachable for this fixture,
        //   but this is the exact computation α.1 promotes to production, where a real
        //   decimated scan CAN carry one. There is no scale that lifts a zero off the
        //   floor, so that input belongs to remedy C's construction-time error, not to a
        //   scale factor.
        assert!(
            min_area > 0.0,
            "r={radius}: fixture carries a zero-area triangle — no power of two lifts it off \
             the floor; that case is remedy C's loud construction-time failure"
        );

        // s ≥ sqrt(MARGIN · floor / min_area), rounded up to a power of two so the rescale
        // is a pure exponent shift. `min_area > 0` above is what keeps `k` finite, and the
        // cast therefore in range.
        let k = (MARGIN * floor / min_area).sqrt().log2().ceil();
        let s = 2.0_f64.powi(k as i32);
        let norm = normalised_sdf(&mesh, s);
        let plain = plain_sdf(&mesh);

        let plain_err = max_grad_magnitude_error(&plain, radius, &dirs);
        let norm_err = max_grad_magnitude_error(&norm, radius, &dirs);
        println!(
            "\nr={radius:.0e}  min_area {min_area:.3e} vs floor {floor:.3e}  ->  2^{k} = {s}\n\
             plain max |‖g‖-1| {plain_err:.3e}   normalised {norm_err:.3e}"
        );

        assert!(
            plain_err > 1.0,
            "at r={radius} today's oracle is expected to be sign-broken (measured 8.7e2), got \
             {plain_err:.3e} — if the area floor no longer bites here, re-measure the whole band"
        );
        // Predicted before running: the surviving error is the f32 projection term,
        // ~6e-8·E/(2h) ≈ 4.5e-5 at E ≈ 1.5e-3. Asserted at 1e-3 — 20x headroom over the
        // prediction, and still three decades below the broken value it replaces.
        assert!(
            norm_err < 1e-3,
            "internal normalisation should put r={radius} back inside the usable band, got \
             {norm_err:.3e}"
        );
    }

    /// **α.0's control — and the half that explains where the arc's 19 % came from.**
    ///
    /// Without this, the bit-identity above would be consistent with "scaling a mesh
    /// does not affect `grad`", which is false and would make the first test prove
    /// nothing specific.
    ///
    /// ## Three arms, one variable
    ///
    /// All three use the **same fixture** and the **same `s = 2¹⁰`**, and arms B and C
    /// build their BVH over the **same scaled mesh**. The only thing that differs between
    /// B and C is the frame the caller queries in:
    ///
    /// | arm | oracle built on | queried at | |
    /// |---|---|---|---|
    /// | A — today | `mesh` | `p` | the baseline |
    /// | B — remedy D | `mesh · s` | `p` (caller's frame) | its **max statistic** must match A bit-for-bit |
    /// | C — caller-side rescale | `mesh · s` | `p · s` (scaled frame) | must **degrade** |
    ///
    /// C is what remedy A, or `cf_fsu_model`'s `NormalisedOracle`, does. Holding the mesh
    /// and `s` fixed across B and C is what makes "they differ in one thing only" a
    /// property of the code rather than a claim in a comment — the earlier version of this
    /// test compared C against A at a different scale from the bit-identity sweep, which
    /// demonstrated the same fact but did not isolate the variable.
    ///
    /// ⚠ **What arm B checks here is weaker than it looks, and that is why 2¹⁰ is in the
    /// sweep above.** `max_grad_magnitude_error` reduces 64 probes to a maximum, and two
    /// different gradient fields can share a maximum while differing everywhere else. So
    /// this assert establishes only that the statistic agrees at 2¹⁰. **Field identity at
    /// 2¹⁰ comes from `internal_normalisation_leaves_grad_bit_identical`**, which compares
    /// every component — the scale was added there specifically so this arm rests on it
    /// rather than on a reduction that could hide a difference.
    ///
    /// The degradation is expected to be ≈ linear in coordinate magnitude — `2¹⁰` is 3.01
    /// decades, so ≈ ×1000. It is asserted only as "≥ ×10", because the instrument is a
    /// **max over 64 probes** and the max of a sample is noisy; pinning the ratio would
    /// freeze sampling noise as if it were the law.
    #[test]
    fn caller_frame_rescale_moves_grad_where_internal_normalisation_does_not() {
        let dirs = probe_dirs();
        let radius = 1.0;
        let s = 1024.0; // 2^10
        let mesh = crate::test_fixtures::uv_sphere(radius, 24, 48);

        // A — today: built and queried in the caller's frame.
        let a_err = max_grad_magnitude_error(&plain_sdf(&mesh), radius, &dirs);
        // B — remedy D: built on `mesh · s`, queried in the CALLER'S frame.
        let b_err = max_grad_magnitude_error(&normalised_sdf(&mesh, s), radius, &dirs);
        // C — caller-side rescale: built on `mesh · s`, queried in the SCALED frame.
        let c_err = max_grad_magnitude_error(&plain_sdf(&scaled(&mesh, s)), radius * s, &dirs);

        println!(
            "\nsame fixture, same s = {s}\n  A today                {a_err:.3e}\n  \
             B remedy D  (caller frame) {b_err:.3e}\n  C rescaled  (scaled frame) {c_err:.3e}"
        );

        // ⚠ This is the MAX statistic, not the field — see the doc comment. Field identity
        //   at this scale is established by the sweep in
        //   `internal_normalisation_leaves_grad_bit_identical`, which includes 2^10.
        assert!(
            a_err.is_finite() && b_err.is_finite() && c_err.is_finite(),
            "grad errors must be finite — A {a_err:?}, B {b_err:?}, C {c_err:?}"
        );
        assert_eq!(
            b_err.to_bits(),
            a_err.to_bits(),
            "arm B (internal normalisation) must leave `grad`'s max |‖g‖-1| untouched — \
             A {a_err:.17e}, B {b_err:.17e}"
        );
        assert!(
            c_err > 10.0 * a_err,
            "arm C (caller-frame rescale by {s}) must visibly degrade `grad` — the fixed 1e-6 \
             step is now 1024x smaller relative to the geometry. Got A {a_err:.3e}, C \
             {c_err:.3e}. If C does not degrade, then B's bit-identity is consistent with \
             `grad` being scale-insensitive in general and proves nothing specific."
        );
    }

    /// `impl Sdf for CachedGridSdf` — `eval` reads the cached signed
    /// grid directly; `grad` central-differences the trilinear
    /// interpolant. Verifies the adapter honors the [`Sdf`] sign
    /// convention end-to-end on a known fixture (signed-distance
    /// negative interior, positive below the bottom face, outward
    /// gradient pointing -z below).
    #[allow(clippy::expect_used)]
    #[test]
    fn cached_grid_sdf_adapter_honors_sdf_sign_convention() {
        let distance = crate::TriMeshDistance::new(unit_tetrahedron())
            .expect("tetrahedron fixture has four faces");
        let bounds =
            mesh_types::Aabb::new(Point3::new(-1.0, -1.0, -1.5), Point3::new(2.0, 2.0, 2.0));
        let (cached, report) = crate::CachedGridSdf::build(
            &distance,
            bounds,
            0.1,
            crate::WALL_THRESHOLD_FACTOR_DEFAULT,
        )
        .expect("CachedGridSdf builds for the tetrahedron fixture");
        assert_eq!(report.inside_components, 1);

        // Interior probe (negative).
        let interior = Point3::new(0.5, 0.289, 0.4);
        assert!(Sdf::eval(&cached, interior) < 0.0);

        // Exterior probe below the bottom face — gradient should
        // point predominantly -z (outward from the body).
        let below = Point3::new(0.5, 0.289, -1.0);
        assert!(Sdf::eval(&cached, below) > 0.0);
        let g = Sdf::grad(&cached, below);
        assert!(
            g.z < -0.5,
            "below-bottom-face gradient should point -z, got {g:?}"
        );
    }
}
