//! `IpcRigidContact` — IPC (Incremental Potential Contact, Li et al. 2020)
//! barrier contact between soft-body vertices and kinematic rigid primitives.
//!
//! The soft-body architecture's committed contact formulation
//! (`docs/studies/soft_body_architecture/src/40-contact/00-why-ipc.md`), replacing
//! the stepping-stone [`PenaltyRigidContact`](super::PenaltyRigidContact). IPC adds
//! a `C²`-smooth divergent **barrier energy** to the total potential the Newton
//! solver already minimizes, so contact is enforced by infinite energy at zero gap
//! (structural non-penetration) and is smoothly differentiable through the
//! make/break boundary (the property penalty lacks — its force is `C⁰`, so its
//! derivative kinks at the tolerance boundary; see `docs/ipc/recon.md` and the
//! keystone time-adjoint's measured 5–25% gradient degradation).
//!
//! ## Barrier
//!
//! For a vertex at signed distance `d = sd` from a rigid primitive, with contact
//! tolerance `d̂` and stiffness `κ`, the per-pair energy is `κ·b(d, d̂)` with
//!
//! ```text
//!     b(d, d̂) = −(d − d̂)²·ln(d / d̂)      for 0 < d < d̂,   0 for d ≥ d̂
//!     b'(d)   = −2(d − d̂)·ln(d/d̂) − (d − d̂)²/d
//!     b''(d)  = −2·ln(d/d̂) − 4(d − d̂)/d + (d − d̂)²/d²
//! ```
//!
//! with the three load-bearing properties: (a) `b → ∞` as `d → 0⁺` (non-penetration
//! by infinite energy, not projection); (b) `C²` on `(0, d̂]` (well-defined Newton
//! tangent + autograd VJP); (c) `b(d̂) = b'(d̂) = b''(d̂) = 0` (toggling a pair at the
//! tolerance boundary introduces no discontinuity in energy, force, or tangent —
//! the fix for the penalty kink).
//!
//! ## Scope (v1)
//!
//! Vertex-vs-rigid-primitive, one-way coupling (rigid kinematic; soft side feels the
//! barrier force) — the keystone-coupling case. The barrier is `−κ·b'·n̂` (force on
//! soft) with rank-1 Hessian `κ·b''·n̂⊗n̂` for the constant-normal plane case. **No
//! CCD** (a fast body could tunnel in one step) and **fixed κ** (no adaptive
//! schedule) in v1 — adequate for the small-`dt` keystone scene; both are deferred
//! robustness follow-ons (`40-contact/01-ipc-internals/{01-adaptive-kappa,02-ccd}.md`).
//! The barrier is undefined at `d ≤ 0`; a Newton / line-search trial may probe there
//! (no CCD), so the evaluation floors `d` at a tiny fraction of `d̂` — keeping the
//! barrier finite and strongly repulsive so the line search rejects penetrating
//! trials (a poor-man's filtering until CCD lands). A converged solve stays `d > 0`.

use super::{
    ContactGradient, ContactHessian, ContactModel, ContactPair, ContactPairReadout, RigidTwist,
    face::{self, FaceBarrierEval},
};
use crate::{
    Vec3,
    mesh::{Mesh, VertexId},
    sdf_bridge::Sdf,
};
use nalgebra::{Matrix3, Point3};
use std::collections::BTreeMap;

/// Default barrier stiffness (the `κ` multiplier on `b`).
pub(crate) const IPC_KAPPA_DEFAULT: f64 = 1.0e4;
/// Default contact tolerance `d̂` (m) — the gap below which the barrier activates.
pub(crate) const IPC_DHAT_DEFAULT: f64 = 1.0e-3;

/// Per-pair scalar barrier contributions at a signed distance — the IPC analog of
/// `PenaltyRigidContact`'s `PairContribution`, consumed identically by
/// energy / gradient / Hessian / pose / readout.
struct BarrierContribution {
    energy: f64,
    d_energy_d_sd: f64,
    d2_energy_d_sd2: f64,
}

/// IPC log-barrier contact between soft-body vertices and a set of kinematic rigid
/// primitives (heap-erased [`Sdf`] trait objects). See the [module docs](self).
pub struct IpcRigidContact {
    primitives: Vec<Box<dyn Sdf>>,
    kappa: f64,
    d_hat: f64,
}

impl IpcRigidContact {
    /// Construct with the default `(κ, d̂)` (`IPC_KAPPA_DEFAULT` /
    /// `IPC_DHAT_DEFAULT`).
    #[must_use]
    pub fn new<I>(primitives: I) -> Self
    where
        I: IntoIterator,
        I::Item: Sdf + 'static,
    {
        Self::with_params(primitives, IPC_KAPPA_DEFAULT, IPC_DHAT_DEFAULT)
    }

    /// Construct with explicit barrier stiffness `κ` and contact tolerance `d̂`.
    ///
    /// # Panics
    /// Panics if `kappa` or `d_hat` is not strictly positive and finite (the
    /// barrier `ln(d/d̂)` and the `κ` scaling require both).
    #[must_use]
    pub fn with_params<I>(primitives: I, kappa: f64, d_hat: f64) -> Self
    where
        I: IntoIterator,
        I::Item: Sdf + 'static,
    {
        assert!(
            kappa > 0.0 && kappa.is_finite(),
            "IPC kappa must be positive and finite, got {kappa}",
        );
        assert!(
            d_hat > 0.0 && d_hat.is_finite(),
            "IPC d_hat must be positive and finite, got {d_hat}",
        );
        let primitives: Vec<Box<dyn Sdf>> = primitives
            .into_iter()
            .map(|p| Box::new(p) as Box<dyn Sdf>)
            .collect();
        Self {
            primitives,
            kappa,
            d_hat,
        }
    }

    /// Pair-inclusion gate: active iff the signed distance is below `d̂` (the
    /// barrier support). Penetration (`sd ≤ 0`) is active too — it is the deepest
    /// contact, handled by the floored evaluation in [`Self::barrier`].
    fn pair_is_active(&self, sd: f64) -> bool {
        sd < self.d_hat
    }

    /// Per-pair barrier scalars `(κ·b, κ·b', κ·b'')` at signed distance `sd`, or
    /// `None` if outside the support (`sd ≥ d̂`). The barrier is defined for
    /// `0 < d < d̂`; `sd` is floored at `d̂·1e-6` so a penetrating trial yields a
    /// finite, strongly-repulsive value rather than `NaN` (see the module docs'
    /// scope note).
    fn barrier(&self, sd: f64) -> Option<BarrierContribution> {
        if !self.pair_is_active(sd) {
            return None;
        }
        // b = −(d−d̂)²·ln(d/d̂);  b' = −2(d−d̂)ln − (d−d̂)²/d;
        // b'' = −2 ln − 4(d−d̂)/d + (d−d̂)²/d². One implementation, in
        // `super::barrier`, shared with the design arithmetic that derives κ —
        // see that module's header for why a re-typed copy is a liability.
        Some(BarrierContribution {
            energy: self.kappa * super::barrier_value(sd, self.d_hat),
            d_energy_d_sd: self.kappa * super::barrier_derivative(sd, self.d_hat),
            d2_energy_d_sd2: self.kappa * super::barrier_second_derivative(sd, self.d_hat),
        })
    }

    /// Per-active-pair readout (position, signed distance, contact-force
    /// direction, and barrier force on the soft side) — the IPC analog of
    /// `PenaltyRigidContact::per_pair_readout`, the surface the coupling and the
    /// keystone factors consume.
    ///
    /// **Element-order aware (rung 8d).** On a linear (Tet4) mesh — no six-node
    /// boundary faces — this is the historical **per-vertex** walk: each vertex
    /// tested against every primitive, the per-vertex barrier force
    /// `−κ·b'·n̂`, and a `boundary_vertex_areas` tributary (same walk order /
    /// band gate as [`ActivePairsFor::active_pairs`](super::ActivePairsFor::active_pairs)
    /// on a linear mesh, minus the tet-incidence filter — see
    /// [`PenaltyRigidContact::per_pair_readout`](super::PenaltyRigidContact::per_pair_readout)
    /// for why readouts keep the raw list). On a quadratic (Tet10) mesh — where the *solver*
    /// contact is the surface-integrated [`ContactPair::Face`] barrier (corners
    /// carry ~0, midsides carry the load) — a per-vertex readout would report the
    /// wrong force distribution and NaN-drop the loaded midsides (they lie on no
    /// three-node corner face → zero tributary). So a Tet10 mesh takes the
    /// **face-consistent** path (`per_face_node_readout`): per-node forces
    /// reconstructed from the same face barrier the solver scatters, with a
    /// consistent-P2 deformed tributary. The two paths coincide on a linear mesh
    /// (which has no `boundary_faces6`), so Tet4 output is byte-identical to the
    /// pre-8d path.
    ///
    /// # Panics
    ///
    /// `positions` must cover the mesh's full `VertexId` space (see
    /// [`PenaltyRigidContact::per_pair_readout`](super::PenaltyRigidContact::per_pair_readout)
    /// for the shared precondition) — both paths index `positions` by
    /// `VertexId` (the per-vertex path additionally indexes
    /// `mesh.boundary_faces()`; the face path `mesh.boundary_faces6()`).
    #[must_use]
    pub fn per_pair_readout<M: crate::material::Material>(
        &self,
        mesh: &dyn Mesh<M>,
        positions: &[Vec3],
    ) -> Vec<ContactPairReadout> {
        mesh.boundary_faces6().map_or_else(
            || self.per_vertex_readout(mesh, positions),
            |faces6| self.per_face_node_readout(faces6, mesh, positions),
        )
    }

    /// The historical per-vertex readout — the pre-rung-8d path, unchanged.
    /// Selected by [`Self::per_pair_readout`] for any mesh without six-node
    /// boundary faces (every linear mesh), so its output stays byte-identical.
    // `vid as VertexId` / `pid as u32` are Vec-iteration indices, bounded by mesh /
    // primitive counts that fit in u32 (mirrors the penalty/active_pairs idiom).
    #[allow(clippy::cast_possible_truncation)]
    fn per_vertex_readout<M: crate::material::Material>(
        &self,
        mesh: &dyn Mesh<M>,
        positions: &[Vec3],
    ) -> Vec<ContactPairReadout> {
        // Deformed-surface tributary areas, indexed by VertexId — one
        // pass over the boundary faces, computed lazily on the first
        // active pair so no-contact steps pay nothing (mirrors the
        // penalty producer; see `super::contact_pressure`).
        let mut areas: Option<Vec<f64>> = None;
        let mut readouts = Vec::new();
        for (vid, &p) in positions.iter().enumerate() {
            let p_pt = Point3::from(p);
            for (pid, prim) in self.primitives.iter().enumerate() {
                let sd = prim.eval(p_pt);
                if let Some(c) = self.barrier(sd) {
                    let normal = prim.grad(p_pt);
                    let force_on_soft = -c.d_energy_d_sd * normal;
                    let tributary_area = areas.get_or_insert_with(|| {
                        crate::boundary_vertex_areas(positions, mesh.boundary_faces())
                    })[vid];
                    readouts.push(ContactPairReadout {
                        pair: ContactPair::Vertex {
                            vertex_id: vid as VertexId,
                            primitive_id: pid as u32,
                        },
                        position: p,
                        sd,
                        normal,
                        force_on_soft,
                        tributary_area,
                        pressure: super::contact_pressure(force_on_soft, tributary_area),
                    });
                }
            }
        }
        readouts
    }

    /// Face-consistent per-node readout (rung 8d) — one readout per
    /// `(node, primitive)` reached by an active six-node boundary face.
    ///
    /// For each active `(face, primitive)` (any of the six nodes within the
    /// barrier band — the same predicate as
    /// [`active_face_pairs`](Self::active_face_pairs)) this accumulates, per
    /// node:
    /// - **force** `= −Σ_faces face_gradient_i` — the negation of the *same*
    ///   [`face::face_gradient`] the solver scatters as the contact residual, so
    ///   the reported per-node forces match the FACE-integrated contact
    ///   (corners ~0, midsides loaded), *not* the per-vertex barrier;
    /// - **tributary** `= Σ_faces ∫ N_i dA_def` — the consistent-P2 deformed
    ///   tributary ([`face::face_node_areas`]) over the node's active incident
    ///   faces (a partition of the deformed contact surface).
    ///
    /// The reported `normal` is the **contact-force direction** `force / ‖force‖`
    /// (a corner's ~0 force falls back to the SDF normal). The per-node force is
    /// a Gauss-point sum whose direction is not any single SDF normal on a
    /// *curved* primitive, so reporting the force direction is what makes
    /// `pressure · area · n̂` reconstruct `force_on_soft` exactly (the
    /// faithful-decomposition invariant); on a flat/near-flat face it equals the
    /// primitive normal. Corner nodes report a `NaN` pressure (`area ≤ 0`) and
    /// are filtered from [`peak_contact_pressure`](super::peak_contact_pressure)
    /// — matching the solver, which loads them ~0.
    ///
    /// Emit order is ascending `(vertex_id, primitive_id)` (the `BTreeMap` key),
    /// so the readout is deterministic.
    // `pid as u32` is a Vec-iteration index (see `per_vertex_readout`).
    #[allow(clippy::cast_possible_truncation)]
    fn per_face_node_readout<M: crate::material::Material>(
        &self,
        faces6: &[[VertexId; 6]],
        mesh: &dyn Mesh<M>,
        positions: &[Vec3],
    ) -> Vec<ContactPairReadout> {
        let rest_positions = mesh.positions();
        // Per (node, primitive): accumulated (force_on_soft, deformed tributary),
        // over the node's active incident faces. BTreeMap → deterministic order.
        let mut acc: BTreeMap<(VertexId, u32), (Vec3, f64)> = BTreeMap::new();
        for face in faces6 {
            // Barrier weight = REST area (rung 8b); the tributary below is the
            // DEFORMED patch — the two differ on purpose (see the readout docs).
            let rest_area = Self::face_rest_area(face, rest_positions);
            let deformed = Self::gather_face(face, positions);
            let areas = face::face_node_areas(&deformed);
            for (pid, prim) in self.primitives.iter().enumerate() {
                let pid = pid as u32;
                // Match the SOLVER's active-face set exactly (node-based
                // predicate, as in `active_face_pairs`) so the reported forces
                // reconstruct its residual.
                let node_active = face.iter().any(|&vid| {
                    self.pair_is_active(prim.eval(Point3::from(positions[vid as usize])))
                });
                if !node_active {
                    continue;
                }
                let g = face::face_gradient(&deformed, rest_area, self.face_eval(pid));
                // A node-active face whose Gauss points are all outside the band
                // (e.g. a side face merely touching the contact edge) exerts no
                // barrier force — its gradient is exactly zero. It contributes ~0
                // to the solver residual, so to keep the pressure tributary the
                // genuine contact patch it must not spread phantom area either;
                // skip it (`norm_squared > 0.0` is a relational test — not a
                // float-equality lint site).
                if !g.iter().any(|gi| gi.norm_squared() > 0.0) {
                    continue;
                }
                for i in 0..6 {
                    let entry = acc
                        .entry((face[i], pid))
                        .or_insert_with(|| (Vec3::zeros(), 0.0));
                    entry.0 -= g[i]; // force_on_soft = −gradient
                    entry.1 += areas[i];
                }
            }
        }
        acc.into_iter()
            .map(
                |((vertex_id, primitive_id), (force_on_soft, tributary_area))| {
                    let position = positions[vertex_id as usize];
                    let prim = &self.primitives[primitive_id as usize];
                    let sd = prim.eval(Point3::from(position));
                    let fmag = force_on_soft.norm();
                    let normal = if fmag > 0.0 {
                        force_on_soft / fmag
                    } else {
                        prim.grad(Point3::from(position))
                    };
                    ContactPairReadout {
                        pair: ContactPair::Vertex {
                            vertex_id,
                            primitive_id,
                        },
                        position,
                        sd,
                        normal,
                        force_on_soft,
                        tributary_area,
                        pressure: super::contact_pressure(force_on_soft, tributary_area),
                    }
                },
            )
            .collect()
    }

    /// Per-point barrier evaluator for a P2 face against primitive
    /// `primitive_id` — the `(n̂, κb, κb', κb'')` closure the
    /// [`face`](super::face) machinery samples at its Gauss points. All SDF and
    /// κ knowledge stays here; the area/quadrature math stays in `face`. An
    /// inactive point (`sd ≥ d̂`) returns zero scalars (continuously — the
    /// barrier and its two derivatives vanish at `d̂`).
    fn face_eval(&self, primitive_id: u32) -> impl Fn(Vec3) -> FaceBarrierEval + '_ {
        let prim = &self.primitives[primitive_id as usize];
        move |x: Vec3| {
            let p = Point3::from(x);
            let normal = prim.grad(p);
            // Curved-SDF term `∇²sd = ∂n̂/∂x` (rung 8c) — `0` for a plane, so the
            // face Hessian reduces to the pre-8c `b''·n̂⊗n̂`. Cheap to sample even
            // for an inactive point; the Hessian scales it by `b'`, which is `0`
            // there, so it costs nothing.
            let curvature = prim.hessian(p);
            self.barrier(prim.eval(p)).map_or_else(
                || FaceBarrierEval {
                    normal,
                    curvature,
                    b: 0.0,
                    b_d: 0.0,
                    b_dd: 0.0,
                },
                |c| FaceBarrierEval {
                    normal,
                    curvature,
                    b: c.energy,
                    b_d: c.d_energy_d_sd,
                    b_dd: c.d2_energy_d_sd2,
                },
            )
        }
    }

    /// Gather the six face-node positions into the `[c0,c1,c2,m01,m12,m02]`
    /// array the [`face`](super::face) machinery expects.
    fn gather_face(nodes: &[VertexId; 6], positions: &[Vec3]) -> [Vec3; 6] {
        nodes.map(|vid| positions[vid as usize])
    }
}

impl ContactModel for IpcRigidContact {
    fn energy(&self, pair: &ContactPair, positions: &[Vec3]) -> f64 {
        match pair {
            ContactPair::Vertex {
                vertex_id,
                primitive_id,
            } => {
                let p = Point3::from(positions[*vertex_id as usize]);
                let sd = self.primitives[*primitive_id as usize].eval(p);
                self.barrier(sd).map_or(0.0, |c| c.energy)
            }
            ContactPair::Face {
                nodes,
                primitive_id,
                rest_area,
            } => {
                // Surface-integrated barrier E = A_rest · Σ ŵ b(sd) over the P2 face.
                let nodes6 = Self::gather_face(nodes, positions);
                face::face_energy(&nodes6, *rest_area, self.face_eval(*primitive_id))
            }
        }
    }

    fn gradient(&self, pair: &ContactPair, positions: &[Vec3]) -> ContactGradient {
        match pair {
            ContactPair::Vertex {
                vertex_id,
                primitive_id,
            } => {
                let p = Point3::from(positions[*vertex_id as usize]);
                let prim = &self.primitives[*primitive_id as usize];
                let sd = prim.eval(p);
                self.barrier(sd).map_or_else(ContactGradient::default, |c| {
                    // Residual contribution +∂E/∂x = (κ·b')·n̂ (∂sd/∂x = n̂).
                    let n = prim.grad(p);
                    ContactGradient {
                        contributions: vec![(*vertex_id, c.d_energy_d_sd * n)],
                    }
                })
            }
            ContactPair::Face {
                nodes,
                primitive_id,
                rest_area,
            } => {
                // +∂E/∂x_i distributed over all six P2 face nodes, purely along
                // the SDF normal (rest-area weight → no tangential term).
                let nodes6 = Self::gather_face(nodes, positions);
                let g = face::face_gradient(&nodes6, *rest_area, self.face_eval(*primitive_id));
                ContactGradient {
                    contributions: (0..6).map(|i| (nodes[i], g[i])).collect(),
                }
            }
        }
    }

    fn hessian(&self, pair: &ContactPair, positions: &[Vec3]) -> ContactHessian {
        match pair {
            ContactPair::Vertex {
                vertex_id,
                primitive_id,
            } => {
                let p = Point3::from(positions[*vertex_id as usize]);
                let prim = &self.primitives[*primitive_id as usize];
                let sd = prim.eval(p);
                self.barrier(sd).map_or_else(ContactHessian::default, |c| {
                    // ∂(g_v)/∂x_v = b''·n̂n̂ᵀ + b'·∂n̂/∂x_v. The first term is the
                    // rank-1 barrier block; the second is the GEOMETRIC stiffness —
                    // as the vertex slides over a CURVED primitive its contact
                    // normal turns, `∂n̂/∂x_v = ∇²sd` ([`Sdf::hessian`]). `∇²sd = 0`
                    // for a plane (constant normal) → the historical `b''·n̂n̂ᵀ`;
                    // for a sphere it adds `b'·∇²sd` (rung 8c — reconciled with the
                    // `PenaltyRigidContact` vertex path, which already carries it).
                    // Indefinite in the band (`b' < 0`, `∇²sd` PSD) — the true
                    // tangent the differentiable adjoint needs. PD is not required:
                    // the forward solve's `is_llt`→LU fallback handles a non-PD
                    // assembled tangent.
                    let n = prim.grad(p);
                    let block: Matrix3<f64> =
                        c.d2_energy_d_sd2 * (n * n.transpose()) + c.d_energy_d_sd * prim.hessian(p);
                    ContactHessian {
                        contributions: vec![(*vertex_id, *vertex_id, block)],
                    }
                })
            }
            ContactPair::Face {
                nodes,
                primitive_id,
                rest_area,
            } => {
                // 6×6 cross-node blocks (rank-1 b''·n̂⊗n̂ per Gauss point,
                // distributed via the P2 shape functions). All 36 emitted; the
                // assembler applies its own free-DOF lower-triangle filter and
                // the block set is symmetric.
                let nodes6 = Self::gather_face(nodes, positions);
                let h = face::face_hessian(&nodes6, *rest_area, self.face_eval(*primitive_id));
                let mut contributions = Vec::with_capacity(36);
                for (i, &row) in nodes.iter().enumerate() {
                    for (j, &col) in nodes.iter().enumerate() {
                        contributions.push((row, col, h[i][j]));
                    }
                }
                ContactHessian { contributions }
            }
        }
    }

    fn ccd_toi(&self, _pair: &ContactPair, _x0: &[Vec3], _x1: &[Vec3]) -> f64 {
        // v1: no CCD (deferred robustness follow-on). See the module docs.
        f64::INFINITY
    }

    fn pose_residual_derivative(
        &self,
        pair: &ContactPair,
        positions: &[Vec3],
        twist: RigidTwist,
    ) -> ContactGradient {
        match pair {
            ContactPair::Vertex {
                vertex_id,
                primitive_id,
            } => {
                let (vertex_id, primitive_id) = (*vertex_id, *primitive_id);
                let p = Point3::from(positions[vertex_id as usize]);
                let prim = &self.primitives[primitive_id as usize];
                let sd = prim.eval(p);
                self.barrier(sd).map_or_else(ContactGradient::default, |c| {
                    // Under an infinitesimal rigid motion (spatial twist `(ω, v)`; the
                    // primitive's velocity at the fixed world point `p` is `u = v + ω×p`)
                    // the per-vertex residual derivative is
                    // `d²E/dsd²·(∂sd/∂s)·n̂ + (dE/dsd)·δn̂` (`d²E/dsd² = κ·b''`), with
                    //   `∂sd/∂s = p·(ω×n̂) − v·n̂`   (= `−u·n̂`)
                    //   `δn̂     = ω×n̂ − H·u`        (`H = ∇²sd`, the [`Sdf::hessian`])
                    // The normal both ROTATES with the primitive (`ω×n̂`) and CONVECTS as
                    // the contact point slides over a CURVED primitive (`−H·u`, rung 8c —
                    // reconciled with `PenaltyRigidContact`). For a PLANE `H = 0` and a
                    // pure translation `ω = 0`, recovering `κ·b''·(−n̂·dir)·n̂` exactly.
                    let n = prim.grad(p);
                    let omega_x_n = twist.angular.cross(&n);
                    let dsd = p.coords.dot(&omega_x_n) - twist.linear.dot(&n);
                    let u = twist.linear + twist.angular.cross(&p.coords);
                    let dn = omega_x_n - prim.hessian(p) * u;
                    ContactGradient {
                        contributions: vec![(
                            vertex_id,
                            c.d2_energy_d_sd2 * dsd * n + c.d_energy_d_sd * dn,
                        )],
                    }
                })
            }
            ContactPair::Face {
                nodes,
                primitive_id,
                rest_area,
            } => {
                // Surface-integrated rigid-pose derivative over all six P2 face nodes:
                // same per-Gauss-point traction derivative as the vertex path, weighted
                // by `A_rest · ŵ_q · N_i(ξ_q)`.
                let nodes6 = Self::gather_face(nodes, positions);
                let d = face::face_pose_residual_derivative(
                    &nodes6,
                    *rest_area,
                    twist.angular,
                    twist.linear,
                    self.face_eval(*primitive_id),
                );
                ContactGradient {
                    contributions: (0..6).map(|i| (nodes[i], d[i])).collect(),
                }
            }
        }
    }

    fn normal_curvature(&self, pair: &ContactPair, positions: &[Vec3]) -> Matrix3<f64> {
        let ContactPair::Vertex {
            vertex_id,
            primitive_id,
        } = pair
        else {
            // A `Face` pair only reaches `normal_curvature` through the friction
            // path, which is frictionless-guarded (fail-loud) for face contact
            // (rung 8b) — so this is unreachable in the current wiring. Face
            // friction (with its own face normal-curvature) is a deferred rung.
            unreachable!(
                "ContactPair::Face normal_curvature is unreachable (face contact is \
                 frictionless-guarded); face-friction reconciliation is a deferred rung"
            )
        };
        // The curvature of the contact-FORCE direction `∂n̂/∂x_v` for
        // `n̂ = force.normalize() = sign(dE/dsd)·n̂_sdf`, so `∂n̂/∂x_v =
        // sign(dE/dsd)·∇²sd`. Same `∇²sd` the Hessian folds into `b'·∇²sd`; the
        // sign is load-bearing because the friction normal-rotation Jacobian
        // chains w.r.t. that exact force direction (rung 8c — matches
        // `PenaltyRigidContact::normal_curvature`). Zero off the active band.
        let p = Point3::from(positions[*vertex_id as usize]);
        let prim = &self.primitives[*primitive_id as usize];
        self.barrier(prim.eval(p)).map_or_else(Matrix3::zeros, |c| {
            c.d_energy_d_sd.signum() * prim.hessian(p)
        })
    }
}

impl<M: crate::material::Material> super::ActivePairsFor<M> for IpcRigidContact {
    // `vid as VertexId` / `pid as u32` are Vec-iteration indices (see per_pair_readout).
    #[allow(clippy::cast_possible_truncation)]
    fn active_pairs(&self, mesh: &dyn Mesh<M>, positions: &[Vec3]) -> Vec<ContactPair> {
        // A quadratic (Tet10) mesh surfaces six-node boundary faces → the
        // surface-integrated face barrier (contact restricted to the boundary
        // surface). A linear mesh returns `None` → the per-vertex loop, which
        // is byte-identical to the pre-rung-8b path (Tet4 unchanged).
        //
        // Only the vertex path takes an incidence mask. `boundary_faces6` is
        // derived from tet connectivity, so a face structurally cannot name a
        // vertex that no tet references — the face path needs no filter, and
        // building a mask for it would be pure cost.
        mesh.boundary_faces6().map_or_else(
            || self.active_vertex_pairs(positions, &crate::mesh::referenced_vertex_mask(mesh)),
            |faces6| self.active_face_pairs(faces6, positions, mesh.positions()),
        )
    }
}

impl IpcRigidContact {
    /// Per-vertex barrier pairs, skipping any vertex `referenced` marks as
    /// named by no tet.
    ///
    /// `positions()` is the mesh's storage array, not its body —
    /// `SdfMeshedTetMesh` retains the full BCC lattice, and those orphan
    /// corners sit at rest lattice coordinates that routinely land inside a
    /// rigid primitive. Same rule and same rationale as
    /// [`PenaltyRigidContact::active_pairs`](crate::PenaltyRigidContact); see
    /// [`referenced_vertex_mask`](crate::mesh::referenced_vertex_mask) for why
    /// it counts midside nodes.
    ///
    /// ⚠ The log barrier floors `d` at `d̂·1e-6` (`Self::barrier`), so an
    /// orphan buried deep inside a primitive does not produce a force that
    /// grows with depth — it produces the FLOOR's, `O(κ·d̂·1e6)`, the same
    /// whether it sits 1 mm or 40 mm inside. Penalty's `κ·(d̂ − sd)` grows
    /// linearly instead, so the two models degrade differently on the same
    /// dead vertex; neither reaches the free system.
    // `vid as VertexId` / `pid as u32` are Vec-iteration indices (see per_pair_readout).
    #[allow(clippy::cast_possible_truncation)]
    fn active_vertex_pairs(&self, positions: &[Vec3], referenced: &[bool]) -> Vec<ContactPair> {
        let mut pairs = Vec::new();
        for (vid, &p) in positions.iter().enumerate() {
            // `positions` longer than the mesh's vertex array can only be
            // indices no tet names, so `false` is the right answer there.
            if !referenced.get(vid).copied().unwrap_or(false) {
                continue;
            }
            let p_pt = Point3::from(p);
            for (pid, prim) in self.primitives.iter().enumerate() {
                if self.pair_is_active(prim.eval(p_pt)) {
                    pairs.push(ContactPair::Vertex {
                        vertex_id: vid as VertexId,
                        primitive_id: pid as u32,
                    });
                }
            }
        }
        pairs
    }

    // `pid as u32` is a Vec-iteration index (see per_pair_readout).
    #[allow(clippy::cast_possible_truncation)]
    fn active_face_pairs(
        &self,
        faces6: &[[VertexId; 6]],
        positions: &[Vec3],
        rest_positions: &[Vec3],
    ) -> Vec<ContactPair> {
        let mut pairs = Vec::new();
        for face in faces6 {
            // Rest (reference) area weight — the straight-edged rest face's
            // corner-triangle area (rest positions, not the deformed ones), so
            // the barrier weight is a per-face constant.
            let rest_area = Self::face_rest_area(face, rest_positions);
            for (pid, prim) in self.primitives.iter().enumerate() {
                // Emit the face for this primitive if any of its six nodes is
                // within the barrier band. A conservative over-approximation:
                // an included-but-marginally-inactive face contributes ~0
                // (every Gauss point outside the band yields zero scalars), so
                // over-inclusion is harmless while never dropping an active
                // face. (An interior-only dip below d̂ with all six nodes above
                // is not represented — acceptable for the near-flat contact
                // faces rung 8b targets; the curved surface is rung 8c.)
                let active = face.iter().any(|&vid| {
                    self.pair_is_active(prim.eval(Point3::from(positions[vid as usize])))
                });
                if active {
                    pairs.push(ContactPair::Face {
                        nodes: *face,
                        primitive_id: pid as u32,
                        rest_area,
                    });
                }
            }
        }
        pairs
    }

    /// Rest-configuration physical area of a P2 face — the corner triangle's
    /// area at the rest positions (the straight-edged rest face is planar, so
    /// the midsides sit at edge midpoints and do not change the area).
    fn face_rest_area(face: &[VertexId; 6], rest_positions: &[Vec3]) -> f64 {
        let x0 = rest_positions[face[0] as usize];
        let x1 = rest_positions[face[1] as usize];
        let x2 = rest_positions[face[2] as usize];
        0.5 * (x1 - x0).cross(&(x2 - x0)).norm()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Absolute pin on the rest-area weight: a right triangle with legs 3 and 4
    /// has area 6. `rest_area` is a shared multiplicative scale on the face
    /// energy/gradient/Hessian, so every self-consistency and FD gate cancels
    /// it — only this independent check guards the `0.5·|cross|` formula
    /// (triangle, not parallelogram) and the corner-node triple.
    #[test]
    fn face_rest_area_is_the_triangle_area() {
        let pos = [
            Vec3::new(0.0, 0.0, 0.0), // c0
            Vec3::new(3.0, 0.0, 0.0), // c1
            Vec3::new(0.0, 4.0, 0.0), // c2
            Vec3::new(1.5, 0.0, 0.0), // midsides — not read by the corner-area formula
            Vec3::new(1.5, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let face = [0, 1, 2, 3, 4, 5];
        let a = IpcRigidContact::face_rest_area(&face, &pos);
        assert!((a - 6.0).abs() < 1e-14, "expected triangle area 6, got {a}");
    }

    // ---- Rung 8c: the reconciled curved vertex path (Hessian / pose /
    // normal_curvature) FD-gated directly on a sphere, so no lifted `∇²sd` term
    // ships unverified. `∇²sd = 0` for a plane makes each a `+0`, so these gate
    // exactly the new curved contribution. ----

    use crate::sdf_bridge::{SphereSdf, TranslatedSdf};

    const SPHERE_R: f64 = 0.12;
    const SP_KAPPA: f64 = 1.0e4;
    const SP_DHAT: f64 = 0.05;

    /// A vertex off-axis over a sphere at `centre`, at a gap inside the band, so
    /// `n̂` and `∇²sd` are non-trivial (off-diagonal `∇²sd`).
    fn sphere_vertex(centre: Vec3) -> Vec3 {
        centre + Vec3::new(0.018, -0.011, SPHERE_R + 0.020)
    }

    /// IPC vertex Hessian on a sphere matches a central FD of its gradient — the
    /// gate on the lifted `b'·∇²sd` term. Non-vacuous: also asserts the flat
    /// (`b''·n̂n̂ᵀ` only) block misses the FD by far more than the full block.
    // Conventional single-letter names for the geometry/FD loop (vertex `v`,
    // Hessian `h`, normal `n`, perturbed `vp`/`vm`, axes `d`/`e`) read clearest;
    // renaming them would obscure the finite-difference structure.
    #[allow(clippy::many_single_char_names)]
    #[test]
    fn vertex_hessian_matches_fd_on_sphere() {
        let contact =
            IpcRigidContact::with_params(vec![SphereSdf { radius: SPHERE_R }], SP_KAPPA, SP_DHAT);
        let v = sphere_vertex(Vec3::zeros());
        let pair = ContactPair::Vertex {
            vertex_id: 0,
            primitive_id: 0,
        };
        let grad_force = |x: Vec3| -> Vec3 { contact.gradient(&pair, &[x]).contributions[0].1 };
        let h = contact.hessian(&pair, &[v]).contributions[0].2;
        let eps = 1e-7;
        let mut max_diff = 0.0f64;
        let mut max_mag = 0.0f64;
        for e in 0..3 {
            let (mut vp, mut vm) = (v, v);
            vp[e] += eps;
            vm[e] -= eps;
            let fd = (grad_force(vp) - grad_force(vm)) / (2.0 * eps);
            for d in 0..3 {
                assert!(
                    h[(d, e)].is_finite() && fd[d].is_finite(),
                    "IPC vertex Hessian non-finite at ({d},{e})"
                );
                max_diff = crate::max_or_nan(max_diff, (h[(d, e)] - fd[d]).abs());
                max_mag = crate::max_or_nan(max_mag, h[(d, e)].abs());
            }
        }
        assert!(
            max_diff < 1e-5 * max_mag,
            "IPC vertex Hessian on a sphere must match FD: {max_diff:e} vs {max_mag:e}",
        );
        // Non-vacuity: the block is INDEFINITE (a negative eigenvalue). The flat
        // `b''·n̂n̂ᵀ` term is PSD rank-1 and can NEVER be indefinite, so a negative
        // eigenvalue proves the curved `b'·∇²sd` term (`b' < 0`, `∇²sd` PSD) is
        // present and non-negligible.
        let eigs = h.symmetric_eigenvalues();
        assert!(
            eigs.iter().all(|e| e.is_finite()) && eigs.min() < 0.0,
            "curved vertex Hessian must be finite and indefinite (flat n̂n̂ᵀ is PSD), eigs = {eigs:?}",
        );
    }

    /// IPC vertex pose derivative (translation twist) matches a central FD of the
    /// residual under translating the sphere — gates the lifted `−H·u` term.
    #[test]
    fn vertex_pose_derivative_matches_fd_on_sphere_translation() {
        let centre = Vec3::new(0.0, 0.0, 0.0);
        let v = sphere_vertex(centre);
        let dir = Vec3::new(0.4, -0.6, 0.7).normalize();
        let sphere = |offset: Vec3| TranslatedSdf {
            inner: SphereSdf { radius: SPHERE_R },
            offset,
        };
        let contact = IpcRigidContact::with_params(vec![sphere(centre)], SP_KAPPA, SP_DHAT);
        let pair = ContactPair::Vertex {
            vertex_id: 0,
            primitive_id: 0,
        };
        // Analytic: residual sensitivity to a pure translation of the primitive.
        let an = contact
            .pose_residual_derivative(&pair, &[v], RigidTwist::translation(dir))
            .contributions[0]
            .1;
        // FD: translate the sphere offset by ±ε·dir, re-read the residual (gradient).
        let eps = 1e-7;
        let residual = |offset: Vec3| -> Vec3 {
            IpcRigidContact::with_params(vec![sphere(offset)], SP_KAPPA, SP_DHAT)
                .gradient(&pair, &[v])
                .contributions[0]
                .1
        };
        let fd = (residual(centre + eps * dir) - residual(centre - eps * dir)) / (2.0 * eps);
        let diff = (an - fd).norm();
        let mag = crate::max_or_nan(an.norm(), fd.norm());
        assert!(
            diff < 1e-5 * crate::max_or_nan(mag, 1e-6),
            "IPC vertex pose derivative on a sphere must match FD: {diff:e} vs mag {mag:e}",
        );
    }

    /// IPC `normal_curvature` on a sphere equals `∂(force.normalize())/∂x_v` by
    /// FD — gates the overridden `sign(b')·∇²sd` (was the default zeros).
    #[test]
    fn vertex_normal_curvature_matches_fd_on_sphere() {
        let contact =
            IpcRigidContact::with_params(vec![SphereSdf { radius: SPHERE_R }], SP_KAPPA, SP_DHAT);
        let v = sphere_vertex(Vec3::zeros());
        let pair = ContactPair::Vertex {
            vertex_id: 0,
            primitive_id: 0,
        };
        let force_dir =
            |x: Vec3| -> Vec3 { contact.gradient(&pair, &[x]).contributions[0].1.normalize() };
        let c = contact.normal_curvature(&pair, &[v]);
        let eps = 1e-7;
        let mut max_diff = 0.0f64;
        let mut max_mag = 0.0f64;
        for e in 0..3 {
            let (mut vp, mut vm) = (v, v);
            vp[e] += eps;
            vm[e] -= eps;
            let fd = (force_dir(vp) - force_dir(vm)) / (2.0 * eps);
            for d in 0..3 {
                // Assert finiteness BEFORE the max-reduction: `f64::max(x, NaN)==x`
                // would otherwise let a NaN slip through as a false green (matching
                // the finiteness-first guard in the sibling Hessian FD gates).
                assert!(
                    c[(d, e)].is_finite() && fd[d].is_finite(),
                    "normal_curvature[{d}][{e}] non-finite: analytic {}, fd {}",
                    c[(d, e)],
                    fd[d],
                );
                max_diff = crate::max_or_nan(max_diff, (c[(d, e)] - fd[d]).abs());
                max_mag = crate::max_or_nan(max_mag, c[(d, e)].abs());
            }
        }
        assert!(
            max_diff < 1e-5 * crate::max_or_nan(max_mag, 1e-6),
            "IPC normal_curvature on a sphere must match FD: {max_diff:e} vs {max_mag:e}",
        );
        // And it is non-zero (was the default zeros before 8c).
        assert!(
            max_mag > 1.0,
            "normal_curvature must be non-trivial, got {max_mag:e}"
        );
    }

    /// A PLANE keeps every curved term at exactly `∇²sd = 0` — the pre-8c path,
    /// bit-for-bit. `normal_curvature` is the zero matrix; the Hessian is the
    /// pure rank-1 `b''·n̂n̂ᵀ`.
    #[test]
    fn plane_curved_terms_are_exactly_zero() {
        let plane = super::super::rigid::RigidPlane::new(Vec3::new(0.0, 0.0, 1.0), 0.0);
        let contact = IpcRigidContact::with_params(vec![plane], SP_KAPPA, SP_DHAT);
        let v = Vec3::new(0.01, -0.02, 0.4 * SP_DHAT); // inside the band above the plane
        let pair = ContactPair::Vertex {
            vertex_id: 0,
            primitive_id: 0,
        };
        let nc = contact.normal_curvature(&pair, &[v]);
        assert_eq!(
            nc,
            Matrix3::zeros(),
            "plane normal_curvature must be exactly zero"
        );
        // With the curved term at exactly `∇²sd = 0`, the Hessian is the pure
        // rank-1 `b''·n̂n̂ᵀ` with `n̂ = ẑ` — i.e. `diag(0, 0, h_zz)`. Every off-`z`
        // entry must be BIT-exactly zero (a leaked curvature term would perturb
        // them); `h_zz` is the only non-zero entry.
        let h = contact.hessian(&pair, &[v]).contributions[0].2;
        for d in 0..3 {
            for e in 0..3 {
                if d == 2 && e == 2 {
                    assert!(h[(2, 2)] > 0.0, "b''·n̂n̂ᵀ z-block must be positive");
                } else {
                    assert_eq!(
                        h[(d, e)].to_bits(),
                        0.0_f64.to_bits(),
                        "plane Hessian off-z entry ({d},{e}) must be exactly zero",
                    );
                }
            }
        }
    }

    /// Face pose derivative on a sphere matches central FD of `gradient` under
    /// both a linear translation and an angular twist (rigid rotation of the
    /// off-origin sphere), gating both `b''·(∂sd/∂s)·n̂` and `b'·(ω×n̂ − H·u)`
    /// across all six P2 face nodes.
    #[test]
    fn face_pose_derivative_matches_fd_on_sphere_translation_and_rotation() {
        let centre = Vec3::new(0.02, -0.015, 0.0);
        // Six-node flat P2 triangle hovering inside the barrier band above the sphere.
        let z = SPHERE_R + 0.018;
        let c0 = Vec3::new(0.005, -0.010, z);
        let c1 = Vec3::new(0.038, -0.006, z + 0.002);
        let c2 = Vec3::new(0.014, 0.022, z - 0.001);
        let nodes = [
            c0,
            c1,
            c2,
            0.5 * (c0 + c1),
            0.5 * (c1 + c2),
            0.5 * (c0 + c2),
        ];
        let face = [0_u32, 1, 2, 3, 4, 5];
        let rest_area = IpcRigidContact::face_rest_area(&face, &nodes);
        let pair = ContactPair::Face {
            nodes: face,
            primitive_id: 0,
            rest_area,
        };
        let sphere = |offset: Vec3| TranslatedSdf {
            inner: SphereSdf { radius: SPHERE_R },
            offset,
        };
        let contact = IpcRigidContact::with_params(vec![sphere(centre)], SP_KAPPA, SP_DHAT);
        let eps = 1e-7;

        // (1) Pure translation along an oblique axis.
        let dir = Vec3::new(0.4, -0.6, 0.7).normalize();
        let an_lin = contact
            .pose_residual_derivative(&pair, &nodes, RigidTwist::translation(dir))
            .contributions;
        let grad_at = |offset: Vec3| -> Vec<(VertexId, Vec3)> {
            IpcRigidContact::with_params(vec![sphere(offset)], SP_KAPPA, SP_DHAT)
                .gradient(&pair, &nodes)
                .contributions
        };
        let gp = grad_at(centre + eps * dir);
        let gm = grad_at(centre - eps * dir);
        let mut max_diff = 0.0_f64;
        let mut max_mag = 0.0_f64;
        for i in 0..6 {
            assert_eq!(an_lin[i].0, face[i], "node id ordering must match face");
            let fd = (gp[i].1 - gm[i].1) / (2.0 * eps);
            for d in 0..3 {
                assert!(
                    an_lin[i].1[d].is_finite() && fd[d].is_finite(),
                    "face translation pose deriv non-finite at node {i} axis {d}"
                );
                max_diff = crate::max_or_nan(max_diff, (an_lin[i].1[d] - fd[d]).abs());
                max_mag = crate::max_or_nan(max_mag, fd[d].abs());
            }
        }
        assert!(
            max_mag > 1.0,
            "face translation pose deriv must be non-trivial"
        );
        assert!(
            max_diff < 1e-5 * max_mag,
            "face translation pose deriv must match FD: {max_diff:e} vs {max_mag:e}"
        );

        // (2) General spatial twist (rotation around origin + translation): rotating
        // a sphere around the world origin moves its centre by `R(ε·ω)·c`, and
        // spherical symmetry means the rotated sphere equals `TranslatedSdf` at `R(ε·ω)·c`.
        let omega = Vec3::new(0.7, -0.5, 0.3);
        let linear = Vec3::new(-0.2, 0.3, 0.5);
        let twist = RigidTwist {
            angular: omega,
            linear,
        };
        let an_tw = contact
            .pose_residual_derivative(&pair, &nodes, twist)
            .contributions;
        let rot = |angle: f64| nalgebra::Rotation3::from_scaled_axis(angle * omega);
        let plus_tw = grad_at(rot(eps) * centre + eps * linear);
        let minus_tw = grad_at(rot(-eps) * centre - eps * linear);
        let mut max_diff_tw = 0.0_f64;
        let mut max_mag_tw = 0.0_f64;
        for i in 0..6 {
            let fd = (plus_tw[i].1 - minus_tw[i].1) / (2.0 * eps);
            for d in 0..3 {
                assert!(
                    an_tw[i].1[d].is_finite() && fd[d].is_finite(),
                    "face twist pose deriv non-finite at node {i} axis {d}"
                );
                max_diff_tw = crate::max_or_nan(max_diff_tw, (an_tw[i].1[d] - fd[d]).abs());
                max_mag_tw = crate::max_or_nan(max_mag_tw, fd[d].abs());
            }
        }
        assert!(
            max_mag_tw > 1.0,
            "face twist pose deriv must be non-trivial"
        );
        assert!(
            max_diff_tw < 1e-5 * max_mag_tw,
            "face twist pose deriv must match FD: {max_diff_tw:e} vs {max_mag_tw:e}"
        );
    }

    /// Rotating a rigid plane around an off-face axis checks the `ω × n̂` term on
    /// `ContactPair::Face` where `∇²sd = 0` (pure normal rotation + lever-arm gap change).
    #[test]
    fn face_pose_derivative_matches_fd_on_rotating_plane() {
        let normal0 = Vec3::new(0.0, 0.0, 1.0);
        let offset0 = 0.0;
        let z = 0.35 * SP_DHAT;
        let c0 = Vec3::new(0.04, -0.02, z);
        let c1 = Vec3::new(0.08, -0.01, z + 0.002);
        let c2 = Vec3::new(0.05, 0.03, z - 0.001);
        let nodes = [
            c0,
            c1,
            c2,
            0.5 * (c0 + c1),
            0.5 * (c1 + c2),
            0.5 * (c0 + c2),
        ];
        let face = [0_u32, 1, 2, 3, 4, 5];
        let rest_area = IpcRigidContact::face_rest_area(&face, &nodes);
        let pair = ContactPair::Face {
            nodes: face,
            primitive_id: 0,
            rest_area,
        };
        let plane_at = |angle: f64, omega: Vec3, linear: Vec3| {
            let r = nalgebra::Rotation3::from_scaled_axis(angle * omega);
            let n = r * normal0;
            // Origin of plane moves by `angle * linear`; `sd(p) = n·(p - angle·linear) - offset0`.
            let offset = offset0 + n.dot(&(angle * linear));
            super::super::rigid::RigidPlane::new(n, offset)
        };
        let omega = Vec3::new(0.6, -0.8, 0.2);
        let linear = Vec3::new(0.1, -0.2, 0.4);
        let contact =
            IpcRigidContact::with_params(vec![plane_at(0.0, omega, linear)], SP_KAPPA, SP_DHAT);
        let an = contact
            .pose_residual_derivative(
                &pair,
                &nodes,
                RigidTwist {
                    angular: omega,
                    linear,
                },
            )
            .contributions;
        let eps = 1e-7;
        let gp =
            IpcRigidContact::with_params(vec![plane_at(eps, omega, linear)], SP_KAPPA, SP_DHAT)
                .gradient(&pair, &nodes)
                .contributions;
        let gm =
            IpcRigidContact::with_params(vec![plane_at(-eps, omega, linear)], SP_KAPPA, SP_DHAT)
                .gradient(&pair, &nodes)
                .contributions;
        let mut max_diff = 0.0_f64;
        let mut max_mag = 0.0_f64;
        for i in 0..6 {
            let fd = (gp[i].1 - gm[i].1) / (2.0 * eps);
            for d in 0..3 {
                assert!(
                    an[i].1[d].is_finite() && fd[d].is_finite(),
                    "plane face pose deriv non-finite at node {i} axis {d}"
                );
                max_diff = crate::max_or_nan(max_diff, (an[i].1[d] - fd[d]).abs());
                max_mag = crate::max_or_nan(max_mag, fd[d].abs());
            }
        }
        assert!(max_mag > 1.0, "plane face pose deriv must be non-trivial");
        assert!(
            max_diff < 1e-5 * max_mag,
            "plane face pose deriv must match FD: {max_diff:e} vs {max_mag:e}"
        );

        // Inactive face (all Gauss points outside d̂) returns exact finite zeros.
        let far_nodes = nodes.map(|p| p + Vec3::new(0.0, 0.0, 10.0 * SP_DHAT));
        let inactive = contact
            .pose_residual_derivative(
                &pair,
                &far_nodes,
                RigidTwist {
                    angular: omega,
                    linear,
                },
            )
            .contributions;
        assert_eq!(inactive.len(), 6, "face pose deriv emits all 6 face nodes");
        for (_, v) in &inactive {
            assert_eq!(
                *v,
                Vec3::zeros(),
                "inactive face must contribute exact zero"
            );
        }
    }
}
