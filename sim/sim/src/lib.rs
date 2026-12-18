//! Headless simulation & differentiable co-design toolkit.
//!
//! This umbrella crate re-exports the headless CortenForge simulation spine
//! under one dependency, providing a unified entry point for physics
//! simulation, differentiable rollouts, and gradient-based co-design. Every
//! re-exported crate is Bevy-free and GPU-free (`sim-soft` is pulled without
//! its `gpu-probe` feature), so this toolkit runs in CLI tools, WASM, servers,
//! or headless training loops.
//!
//! # Module Organization
//!
//! ## Foundation
//! - [`autograd`] — pure-Rust `Tensor`, reverse-mode `Tape`/`Var`/`VjpOp`, and Adam optimizer.
//! - [`codesign`] — pluggable co-design optimization seam (`CoDesignProblem`, `ScalarObjective`, `DesignOptimizer`, built-in `AdamDesignOptimizer` and `FdGradientDescent`).
//! - [`types`] — shared simulation types: `BodyId`, `Pose`.
//!
//! ## Physics engines & model I/O
//! - [`mujoco`] — pure-Rust MuJoCo 4.1+ rigid/flex/tendon dynamics and MJCF/URDF compiler.
//! - [`bridge`] — Layer-0 adapter: `nalgebra` views, CSG SDF plugins, muscle plugins, parameter Jacobians, and validation trackers.
//! - [`soft`] — backward-Euler soft-body FEM with implicit-function-theorem gradients.
//! - [`coupling`] — staggered forward soft↔rigid coupling with one
//!   `tape.backward` across both engines.
//!
//! # Quick Start
//!
//! ```
//! use sim::bridge::{load_xml, step_checked};
//! use sim::mujoco;
//!
//! let xml = r#"
//! <mujoco model="pendulum">
//!   <option timestep="0.002" gravity="0 0 -9.81"/>
//!   <worldbody>
//!     <body name="bob" pos="0 0 1">
//!       <joint name="hinge" type="hinge" axis="0 1 0"/>
//!       <geom type="sphere" size="0.1" mass="1.0"/>
//!     </body>
//!   </worldbody>
//! </mujoco>"#;
//!
//! let model = load_xml(xml)?;
//! let mut data = mujoco::make_data(&model);
//! data.qpos[0] = 0.5;
//! for _ in 0..10 {
//!     step_checked(&model, &mut data)?;
//! }
//! assert!(data.time > 0.0);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

// =============================================================================
// Re-exports
// =============================================================================

/// Pure-Rust `Tensor`, reverse-mode `Tape`/`Var`/`VjpOp`, and Adam optimizer.
pub use sim_autograd as autograd;

/// Pluggable co-design optimization seam (`CoDesignProblem`, `ScalarObjective`,
/// `DesignOptimizer`, `AdamDesignOptimizer`, `FdGradientDescent`, and ask–tell drivers).
pub use sim_autograd::codesign;

/// Shared simulation types: `BodyId`, `Pose`.
pub use sim_types as types;

/// Pure-Rust MuJoCo 4.1+ rigid/flex/tendon physics engine and MJCF/URDF compiler.
pub use mujoco;

/// Layer-0 bridge: `nalgebra` views, CSG SDF plugins, muscle plugins, parameter Jacobians.
pub use sim_bridge as bridge;

/// Backward-Euler soft-body FEM with implicit-function-theorem gradients.
pub use sim_soft as soft;

/// The L1 keystone: staggered forward soft↔rigid coupling.
pub use sim_coupling as coupling;

// =============================================================================
// Prelude
// =============================================================================

/// Common imports for headless simulation.
///
/// # Usage
///
/// ```
/// use sim::prelude::*;
/// ```
pub mod prelude {
    // Pure-Rust MuJoCo core entry points
    pub use mujoco::{
        MjBatch, MjData, MjModel, MjSpec, compile_spec, forward, load_model_urdf_str,
        load_model_xml_str, make_data, reset_data, step,
    };

    // Checked stepping & XML/URDF loaders
    pub use sim_bridge::{forward_checked, load_urdf, load_xml, step_checked};

    // Foundation types
    pub use sim_types::{BodyId, Pose};

    // Pluggable co-design optimization seam
    pub use sim_autograd::codesign::{
        AdamConfig, AdamDesignOptimizer, CandidateEvaluation, CoDesignProblem, DesignOptimizer,
        EvaluatedPoint, FdConfig, FdGradientDescent, FiniteDiffProblem, InfeasibleDesign,
        IterRecord, Normalized, OptError, OptResult, ProblemSpec, RunConfig, ScalarObjective,
        StopReason, optimize_scalar_with, optimize_with, optimize_with_batch_evaluator,
    };

    // The coupling keystone driver
    pub use sim_coupling::StaggeredCoupling;
}

// =============================================================================
// Tests
// =============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn module_reexports_are_accessible() {
        assert!(std::mem::size_of::<types::Pose>() < usize::MAX);
        assert!(std::mem::size_of::<mujoco::MjModel>() < usize::MAX);
        assert!(std::mem::size_of::<bridge::DerivativeConfig>() < usize::MAX);
        assert!(std::mem::size_of::<coupling::CoupledStep>() < usize::MAX);
        assert!(std::mem::size_of::<codesign::RunConfig>() < usize::MAX);
    }

    #[test]
    fn prelude_imports_resolve() {
        use prelude::*;
        assert!(std::mem::size_of::<Pose>() < usize::MAX);
        assert!(std::mem::size_of::<BodyId>() < usize::MAX);
        assert!(std::mem::size_of::<MjModel>() < usize::MAX);
        assert!(std::mem::size_of::<MjData>() < usize::MAX);
    }
}
