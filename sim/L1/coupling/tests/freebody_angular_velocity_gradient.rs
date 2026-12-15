//! Free-body contact-MOMENT gradient gate (Layer-2 keystone, differentiable wrench carry).
//!
//! [`StaggeredCoupling::coupled_trajectory_angular_velocity_gradient`] differentiates a free
//! body's final spin `ω_N` (the angular velocity an off-centre strike drives) w.r.t. the soft
//! block's material parameter — the contact moment made differentiable. It routes the full
//! contact wrench `[τ; f]` through the multi-DOF `RigidStateCarryVjp` carry (the free joint's
//! tangent-space loaded `J_state` + the SO(3) `G_pos`), the orientation-aware successor to the
//! scalar `z_N` path.
//!
//! ## Why ω, not z
//! The free body's z-translation and the flat-plane contact never see its orientation (the
//! mass matrix is block-diagonal for a centred geom; `plane_height` depends only on `xpos.z`),
//! so the moment leaves `z_N`/`peak_fz` bit-identical — `coupled_trajectory_material_gradient`
//! is already exact there, and *cannot* exercise the wrench carry. The final spin `ω_N` is the
//! target that depends on the moment, so it is the one that gates it.
//!
//! The single-length FD-match + forward-consistency + engagement coverage (n = 16) is the
//! `freebody·angular-velocity[μ]` (half-plane) and `sphere-freebody·angular-velocity[μ]` (curved
//! `SphereSdf`, the `f_mag·H` moment term) rows of `coupling_grad_harness.rs`, the
//! channel-agnostic FD matrix. What lives HERE is the one check that matrix does not subsume: the
//! plane spin gradient is machine-exact (~1e-7 rel, the FD floor) at EVERY rollout length
//! (n = 4, 8, 16, 24) — an all-lengths sweep on the off-centre strike that pins the wrench moment
//! carry (`τ → ω`) across horizons.

#![allow(
    // A missing/malformed fixture (MJCF load, body index) surfaces as a test panic —
    // the canonical fixture idiom in this workspace's integration tests.
    clippy::expect_used
)]

use sim_bridge::{forward_checked, load_xml as load_model};
use sim_coupling::StaggeredCoupling;

const EDGE: f64 = 0.1;
const MASS: f64 = 0.2;
const HALF_X: f64 = 0.06;
const HALF_Z: f64 = 0.005;
const DT: f64 = 1.0e-3;
const PEN: f64 = 1.0e-4;
const MU0: f64 = 3.0e4;
const AXIS: usize = 1; // ω about body-y (an off-centre +x strike spins about y)

/// An off-centre platen (COM at x = 0.07, block centroid at 0.05) so the contact moment — and
/// thus `ω_N` — is large, pre-penetrated and released from rest. `rigid_damping = 0` (the wrench
/// carry's v1 scope) and the moment routed (the FD oracle must see the spin).
fn build(mu: f64) -> StaggeredCoupling {
    let com_z = EDGE + HALF_Z - PEN;
    let mjcf = format!(
        r#"<mujoco>
  <option gravity="0 0 -9.81" timestep="{DT}"/>
  <worldbody>
    <body name="platen" pos="0.07 0.05 {com_z}">
      <freejoint/>
      <geom type="box" size="{HALF_X} {HALF_X} {HALF_Z}" mass="{MASS}"/>
    </body>
  </worldbody>
</mujoco>"#
    );
    let model = load_model(&mjcf).expect("platen MJCF loads");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("initial forward");
    StaggeredCoupling::new(model, data, 1, HALF_Z, 4, EDGE, mu, DT, 3.0e4, 1.0e-2, 0.0)
        .with_contact_moment(true)
}

/// Final spin `ω_N = qvel[3 + AXIS]` after `n` steps of the REAL coupled (moment-on) dynamics.
fn final_omega(mu: f64, n: usize) -> f64 {
    let mut c = build(mu);
    for _ in 0..n {
        c.step();
    }
    c.data().qvel[3 + AXIS]
}

/// Machine-exact at every rollout length — the spin's gradient is well-defined as the off-centre
/// platen reaches its steady spin rate, not only asymptotically. The single-length (n = 16)
/// FD-match, forward-consistency, and engagement coverage (plane and curved sphere) is the
/// `freebody·angular-velocity[μ]` / `sphere-freebody·angular-velocity[μ]` rows of
/// `coupling_grad_harness.rs`; this sweep extends the plane row across horizons (n = 4, 8, 16, 24).
#[test]
fn angular_velocity_gradient_machine_exact_at_all_lengths() {
    for &n in &[4_usize, 8, 16, 24] {
        let g = build(MU0)
            .coupled_trajectory_angular_velocity_gradient(n, 0, AXIS)
            .1
            + 4.0
                * build(MU0)
                    .coupled_trajectory_angular_velocity_gradient(n, 1, AXIS)
                    .1;
        let eps = MU0 * 5e-4;
        let fd = (final_omega(MU0 + eps, n) - final_omega(MU0 - eps, n)) / (2.0 * eps);
        let rel = (g - fd).abs() / fd.abs().max(1e-30);
        let abs = (g - fd).abs();
        eprintln!("n={n}: rel={rel:.3e} abs={abs:.3e}");
        assert!(
            rel < 1e-6 || abs < 1e-11,
            "dω_N/dμ at n={n} should be machine-exact vs full-coupled FD, got rel {rel:e} abs {abs:e}"
        );
    }
}
