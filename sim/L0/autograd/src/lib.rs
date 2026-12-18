//! # sim-autograd
//!
//! Pure-Rust tensor, reverse-mode tape automatic differentiation, and Adam
//! optimizer primitives for differentiable simulation.
//!
//! This crate is **Layer 0** — zero MuJoCo, zero Bevy, zero RNG, and zero ML
//! framework dependencies. Both CortenForge's differentiable soft-body /
//! coupling stack (`sim-soft`, `sim-coupling`, `cf-codesign`) and external RL
//! crates build on these shared types so gradients flow across engines on a
//! single [`Tape`].

// Safety lint: deny unwrap/expect in library code.
#![deny(clippy::unwrap_used, clippy::expect_used)]

pub mod codesign;
pub mod optimizer;
pub mod tape;
pub mod tensor;

pub use codesign::{
    AdamConfig, AdamDesignOptimizer, CandidateEvaluation, CoDesignProblem, DesignOptimizer,
    EvaluatedPoint, FdConfig, FdGradientDescent, FiniteDiffProblem, InfeasibleDesign, IterRecord,
    Normalized, OptConfig, OptError, OptResult, ProblemSpec, RunConfig, ScalarObjective,
    StopReason, optimize, optimize_scalar_with, optimize_with, optimize_with_batch_evaluator,
};
pub use optimizer::{Optimizer, OptimizerConfig, OptimizerSnapshot};
pub use tape::{Tape, Var, VjpOp};
pub use tensor::{Tensor, TensorError, TensorSpec};
