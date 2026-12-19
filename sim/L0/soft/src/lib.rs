//! `sim-soft` — soft-body FEM crate.
//!
//! Scope: backward-Euler hyperelastic FEM on tetrahedral meshes with
//! per-element materials sourced from a per-mesh [`MaterialField`]
//! aggregator. Two material impls today — [`NeoHookean`] and [`Yeoh`].
//! Multi-element assembly, pure-Rust SDF→tet bridge via BCC plus
//! Labelle-Shewchuk Isosurface Stuffing, bonded multi-material via
//! spatial field aggregation, and rigid-contact FEM via penalty and IPC
//! C²-barrier models with friction.
//!
//! Mesh + solver are generic over `M: Material` (default
//! [`NeoHookean`]); Yeoh consumers write `M = Yeoh` explicitly via the
//! [`CpuTet4YeohSolver`] /
//! [`PenaltyRigidContactYeohSolver`] aliases.
//!
//! The `Tensor` and `Var` types in the solver's signatures come from the
//! `cortenforge-sim-autograd` crate (imported as `sim_autograd`), which this
//! crate does not re-export; [`CpuTape`] is an alias of that crate's `Tape`.
//! Through the `cortenforge` facade they are under `cortenforge::sim::autograd`.

// Lint policy for intentional placeholders is scoped per-module (not crate-wide)
// so the crate root can't silently mask unrelated dead code or panic-doc gaps:
//   - `clippy::unimplemented` is allowed only in the three files carrying genuine
//     `unimplemented!()` trait stubs (`differentiable/newton_vjp`, `observable/basic`,
//     `readout/reward_breakdown`).
//   - `dead_code` is allowed only in the files holding forward-riding placeholders.
//   - real public functions that can panic carry a `# Panics` doc section (not an allow).

pub mod autograd_ops;
pub mod contact;
pub mod differentiable;
pub mod element;
pub mod field;
pub mod lowering;
pub mod material;
pub mod mesh;
pub mod observable;
pub mod obstacle;
pub mod pairing;
pub mod profile;
pub mod readout;
pub mod sdf_bridge;
pub mod solver;
pub mod viz;

pub use autograd_ops::{DivOp, IndexOp};
pub use contact::{
    ActivePairsFor, BARRIER_GAP_FLOOR_FRACTION, ContactGradient, ContactHessian, ContactModel,
    ContactPair, ContactPairReadout, IpcRigidContact, NullContact, PenaltyRigidContact, RigidPlane,
    RigidTwist, barrier_derivative, barrier_second_derivative, barrier_value, face_barrier_kappa,
    face_barrier_standoff, face_barrier_traction, filter_pair_readouts_to_referenced,
    peak_contact_pressure,
};
pub use differentiable::{
    CpuDifferentiable, Differentiable, MaterialStepVjp, NewtonStepVjp, StateStepVjp, TapeNodeKey,
    TrajectoryStepVjp,
};
pub use element::{Element, Tet4};
pub use field::{BlendedScalarField, ConstantField, Field, LayeredScalarField};
pub use material::{
    ConstructionSource, DeformationMode, InversionHandling, Material, MaterialField,
    MaterialFieldKind, MeasuredMaterialError, NeoHookean, ShoreInterpolationError, ShoreReading,
    SiliconeMaterial, UniaxialResponse, ValidityDomain, Yeoh, fit_yeoh_uniaxial, free_transverse,
    free_transverse_uniaxial,
};
pub use mesh::{
    HandBuiltTetMesh, ImportedTetMesh, Mesh, MeshAdjacency, QualityMetrics, SingleTetMesh,
    Tet10Mesh, Tet10Topology, TetId, TetMeshImportError, VertexId, boundary_faces_on_isosurface,
    boundary_vertex_areas, enrich_tet4_to_tet10, export_tet_mesh, referenced_vertex_mask,
    referenced_vertices,
};
pub use observable::{BasicObservable, Observable, PressureField, StressField, TemperatureField};
pub use readout::{
    BoundaryConditions, EditResult, ForwardMap, GradientEstimate, LAYERED_SPHERE_BBOX_HALF_EXTENT,
    LAYERED_SPHERE_CONFORM_QUALITY_FLOOR, LAYERED_SPHERE_R_CAVITY, LAYERED_SPHERE_R_INNER_OUTER,
    LAYERED_SPHERE_R_OUTER, LAYERED_SPHERE_R_OUTER_INNER, LoadAxis, ResidualCorrections,
    RewardBreakdown, RewardWeights, SceneInitial, SkeletonForwardMap, SoftScene,
    pick_vertices_by_predicate,
};
pub use sdf_bridge::{
    Aabb3, CutPoints, DifferenceSdf, MeshingError, MeshingHints, Sdf, SdfMeshedTetMesh, SphereSdf,
    TranslatedSdf, project_point_onto_sdf,
};
pub use solver::{
    CpuNewtonSolver, CpuTape, FrictionReactionGradients, FrictionVertexForce, InitialGuess,
    LmConfig, NewtonStep, Solver, SolverConfig, SolverFailure,
};
pub use viz::{
    Plane, VizError, boundary_surface, boundary_surface_from_field_result, design_scene,
    design_scene_deformed, design_slab_cut, design_surface, design_surface_deformed, slab_cut,
    slab_cut_deformed,
};

/// Three-component column vector in world space, `f64`. Matches
/// `nalgebra::Vector3<f64>` so per-element locals can plug into
/// nalgebra's dense small-matrix operations.
pub type Vec3 = nalgebra::Vector3<f64>;

/// CPU backward-Euler Newton solver pinned to `Tet4` + `NullContact`
/// + `NeoHookean`, generic over the mesh impl.
///
/// The constitutive law is fixed at [`NeoHookean`] for this alias —
/// per-tet instances live on the mesh and are read at the assembly
/// hot points via `mesh.materials()`. The underlying
/// [`solver::CpuNewtonSolver`] is generic over `M: Material` (default
/// NH); the [`CpuTet4YeohSolver`] alias picks the Yeoh slot.
///
/// Phase 2's canonical solver type for any hand-built tet scene;
/// specialize via the `Msh` parameter (e.g.,
/// `CpuTet4NHSolver<HandBuiltTetMesh>` for the multi-tet gate scenes,
/// `CpuTet4NHSolver<SingleTetMesh>` for the 1-tet skeleton).
pub type CpuTet4NHSolver<Msh> =
    solver::CpuNewtonSolver<element::Tet4, Msh, contact::NullContact, material::NeoHookean, 4, 1>;

/// Yeoh-flavored sibling of [`CpuTet4NHSolver`]. Specialize via the
/// `Msh` parameter (typically `SdfMeshedTetMesh<Yeoh>`).
pub type CpuTet4YeohSolver<Msh> =
    solver::CpuNewtonSolver<element::Tet4, Msh, contact::NullContact, material::Yeoh, 4, 1>;

/// CPU backward-Euler Newton solver pinned to [`Tet10`](element::Tet10) +
/// `NullContact` + `NeoHookean`, generic over the mesh impl.
///
/// The quadratic (Tet10) sibling of [`CpuTet4NHSolver`], driven with a
/// [`Tet10Mesh`] (`CpuTet10NHSolver<Tet10Mesh>`). The forward solve
/// (`replay_step`) frees the midside DOFs and lumps their mass (HRZ). The
/// differentiable path (`step`, the sensitivities) runs on Tet10 and is checked
/// against finite differences, for example in
/// `tests/tet10_load_theta_gradcheck.rs` and
/// `tests/tet10_material_sensitivity.rs`. With `fbar` set, the forward solve and
/// the gradients panic (F-bar is Tet4 only). With a nonzero `friction_mu`, the
/// gradients panic (see [`SolverConfig::friction_mu`]).
pub type CpuTet10NHSolver<Msh> =
    solver::CpuNewtonSolver<element::Tet10, Msh, contact::NullContact, material::NeoHookean, 10, 4>;

/// Walking-skeleton solver alias — `CpuTet4NHSolver` over `SingleTetMesh`.
///
/// Concrete backward-Euler Newton with `NeoHookean` + `Tet4` +
/// `SingleTetMesh` + `NullContact`. One hot-path monomorphization, kept
/// as a stable alias for the walking-skeleton tests post-Phase-2 —
/// same behavior as before, now expressed as a [`CpuTet4NHSolver`]
/// flavor per Phase 2 scope memo Decision H.
pub type SkeletonSolver = CpuTet4NHSolver<mesh::SingleTetMesh>;

/// Contact-aware sibling of [`CpuTet4NHSolver`] — pinned to
/// [`PenaltyRigidContact`] instead of [`NullContact`], generic over
/// the mesh impl.
///
/// Penalty-active invariant tests (`tests/penalty_compressive_block.rs`,
/// `tests/hertz_sphere_plane.rs`, `tests/contact_drop_rest.rs`) drive
/// this flavor; walking-skeleton plus Phase 2/3/4 invariants continue
/// to use [`CpuTet4NHSolver`] (NullContact-pinned). Both flavors live
/// parallel: penalty is a stepping stone — a future contact upgrade
/// replaces penalty as the production baseline (the book's "no penalty
/// even as a baseline" commitment is narrowed to "no penalty as a
/// *production* baseline" — see
/// `docs/studies/soft_body_architecture/src/40-contact/00-why-ipc/00-penalty.md`).
///
/// Specialize via the `Msh` parameter — e.g.,
/// `PenaltyRigidContactSolver<HandBuiltTetMesh>` for the
/// compressive-block scene, `PenaltyRigidContactSolver<SdfMeshedTetMesh>`
/// for sphere-on-plane / drop-and-rest scenes.
pub type PenaltyRigidContactSolver<Msh> = solver::CpuNewtonSolver<
    element::Tet4,
    Msh,
    contact::PenaltyRigidContact,
    material::NeoHookean,
    4,
    1,
>;

/// Yeoh-flavored sibling of [`PenaltyRigidContactSolver`]. Row 23 (the
/// load-bearing F4 consumer of the Yeoh arc) builds against this alias.
pub type PenaltyRigidContactYeohSolver<Msh> =
    solver::CpuNewtonSolver<element::Tet4, Msh, contact::PenaltyRigidContact, material::Yeoh, 4, 1>;

/// IPC-flavored sibling of [`PenaltyRigidContactSolver`] — pinned to
/// [`IpcRigidContact`] (the C²-barrier successor to penalty).
///
/// `NeoHookean` + `Tet4`, generic over the mesh impl. Specialize via `Msh` (e.g.
/// `IpcRigidContactSolver<HandBuiltTetMesh>` for the keystone block scenes).
pub type IpcRigidContactSolver<Msh> = solver::CpuNewtonSolver<
    element::Tet4,
    Msh,
    contact::IpcRigidContact,
    material::NeoHookean,
    4,
    1,
>;

/// The smaller of `a` and `b`, or `NaN` when either operand is `NaN`.
#[inline]
#[must_use]
pub(crate) const fn min_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.min(b)
    }
}

/// The larger of `a` and `b`, or `NaN` when either operand is `NaN`.
#[cfg(test)]
#[inline]
#[must_use]
pub(crate) const fn max_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}
