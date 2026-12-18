//! # CortenForge SDK
//!
//! The single, stable public surface of the CortenForge SDK. Applications
//! depend on this one crate and reach the whole SDK through it — so the SDK's
//! internal crate structure can evolve behind one contract.
//!
//! This is a **facade**: each item below re-exports a constituent SDK crate (or
//! a domain umbrella) verbatim. It adds no logic of its own, and it is
//! deliberately **headless** — no Bevy, GUI, or GPU crate is pulled in, so
//! every app compiling against it stays headless too.
#![cfg_attr(
    all(feature = "sim", feature = "mesh"),
    doc = "\n```rust\n// The two domain umbrellas give you the whole toolkit through one dep:\nuse cortenforge::sim;   // rigid + soft physics, coupling, tape autograd\nuse cortenforge::mesh;  // load/repair/measure/print meshes\n```\n"
)]
//!
//! ## Capability map — start here
//!
//! ### Simulation & co-design (`feature = "sim"`, on by default)
//! The flagship headless spine, one umbrella (`cortenforge::sim`):
//! - `sim::mujoco` — pure-Rust MuJoCo 4.1+ physics engine and MJCF/URDF compiler.
//! - `sim::bridge` — Layer-0 adapter (`nalgebra` views, SDF/muscle plugins, parameter Jacobians).
//! - `sim::soft` — backward-Euler soft-body FEM with IFT gradients.
//! - `sim::coupling` — differentiable soft↔rigid coupling.
//! - `sim::autograd` — pure-Rust `Tensor`, reverse-mode `Tape`, and Adam optimizer.
//! - `sim::codesign` — pluggable ask–tell `DesignOptimizer` seam (`CoDesignProblem`, `ScalarObjective`, `InfeasibleDesign`, `AdamDesignOptimizer`, `FdGradientDescent`).
//!
//! ### Mesh processing (`feature = "mesh"`, on by default)
//! The full mesh toolkit, one umbrella (`cortenforge::mesh`):
//! - `mesh::types` — core mesh types (`IndexedMesh`, `Triangle`, `Aabb`).
//! - `mesh::io` — mesh I/O (STL/OBJ/PLY/3MF; `threemf` enabled).
//! - `mesh::repair` / `mesh::sdf` / `mesh::offset` / `mesh::shell` — core operations.
//! - `mesh::measure` / `mesh::printability` / `mesh::lattice` — analysis + 3D-printing.
//!
//! ### Foundation kernels (`feature = "sim"` or `feature = "fabrication"`)
//! - `cf_geometry` — geometry primitives (`Aabb`, `Shape`, `Sdf`).
//! - `cf_spatial` — spatial-math primitives.
//!
//! ### Design & fabrication (`feature = "fabrication"`, on by default)
//! - `cf_design` — implicit-surface design kernel.
//! - `cf_cap_planes` — cap-plane parsing.
//! - `cf_device_types` — shared device-design domain types.
//! - `cf_scan_prep_core` — headless scan-prep (repair / cap / centerline / trim).
//!
//! Mold generation (`cf-cast`) is not re-exported for now: it is not published
//! yet. Depend on it from the repository until it rejoins the `fabrication`
//! feature.

// =============================================================================
// Simulation & co-design
// =============================================================================

/// Headless simulation & co-design umbrella — `sim::mujoco`, `sim::bridge`,
/// `sim::soft`, `sim::coupling`, `sim::autograd`, and the rest of the headless spine.
///
/// Requires the `sim` feature (on by default).
#[cfg(feature = "sim")]
pub use sim;

// =============================================================================
// Mesh processing
// =============================================================================

/// Mesh-processing umbrella — `mesh::io`, `mesh::repair`, `mesh::sdf`, …
/// (`mesh-io/threemf` is enabled, so 3MF scans load through `mesh::io`).
///
/// Requires the `mesh` feature (on by default).
#[cfg(feature = "mesh")]
pub use mesh;

// =============================================================================
// Foundation kernels (shared by `sim` + `fabrication`)
// =============================================================================

/// Geometry primitives (`Aabb`, `Shape`, `Sdf`).
///
/// Available with either the `sim` or `fabrication` feature (both on by default).
#[cfg(any(feature = "sim", feature = "fabrication"))]
pub use cf_geometry;

/// Spatial-math primitives.
///
/// Available with either the `sim` or `fabrication` feature (both on by default).
#[cfg(any(feature = "sim", feature = "fabrication"))]
pub use cf_spatial;

// =============================================================================
// Design & fabrication (requires the `fabrication` feature, on by default)
// =============================================================================

/// Implicit-surface design kernel.
#[cfg(feature = "fabrication")]
pub use cf_design;

/// Cap-plane parsing.
#[cfg(feature = "fabrication")]
pub use cf_cap_planes;

/// Shared device-design domain types.
#[cfg(feature = "fabrication")]
pub use cf_device_types;

/// Headless scan-prep (repair / cap / centerline / trim).
#[cfg(feature = "fabrication")]
pub use cf_scan_prep_core;

// The README's Rust block runs as a doctest when all default domains are enabled,
// so the paths it shows stay real while `--no-default-features --doc` still passes.
#[cfg(all(doctest, feature = "sim", feature = "mesh", feature = "fabrication"))]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;

#[cfg(test)]
mod tests {
    // The facade is pure re-exports with no executable lines of its own; this
    // smoke test gives coverage something to measure and guards the headline
    // public paths (one per enabled domain) against silent breakage. Each
    // assertion is gated on the feature that re-exports its crate, so the test
    // compiles under any feature combination (including `--no-default-features`).
    #[test]
    fn public_paths_are_reachable() {
        #[cfg(feature = "sim")]
        {
            assert!(std::mem::size_of::<crate::sim::types::Pose>() < usize::MAX);
            assert!(std::mem::size_of::<crate::sim::codesign::RunConfig>() < usize::MAX);
        }
        #[cfg(feature = "mesh")]
        assert!(std::mem::size_of::<crate::mesh::types::IndexedMesh>() < usize::MAX);
        #[cfg(any(feature = "sim", feature = "fabrication"))]
        assert!(std::mem::size_of::<crate::cf_geometry::Aabb>() < usize::MAX);
        #[cfg(feature = "fabrication")]
        assert!(std::mem::size_of::<crate::cf_design::InfillKind>() < usize::MAX);
    }
}
