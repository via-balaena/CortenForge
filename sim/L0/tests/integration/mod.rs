//! Domain integration tests for the CortenForge simulation stack.
//!
//! Pure-Rust MuJoCo 4.1+ engine parity against C `libmujoco` lives in
//! `via-balaena/mujoco` (`mujoco-conformance`). This crate tests CortenForge's
//! own domain integrations end-to-end on top of `mujoco` and `sim-bridge`:
//! - Batched stepping determinism and Langevin parallel scheduler-independence
//! - Thermostat passive stacks across mixed joint layouts (`free`, `ball`, `hinge`, `slide`)
//! - Per-model thread-safe callbacks (`ModelCallbacks`)
//! - Opt-in `mujoco` extensions (`<equality><distance>`, degree-8 `polycoef`, `energy_initial`)
//! - `CsgSdfPlugin`, `HillMusclePlugin`, `MillardMusclePlugin` (OpenSim 4.6 curve cross-check), and `param_fd`
//! - MJCF & URDF loading pipelines and `sim_bridge::validation` trackers

#![allow(clippy::expect_used, clippy::unwrap_used, clippy::cast_precision_loss)]

pub mod batch_sim;
/// Per-model thread-safe `ModelCallbacks` tests.
pub mod callbacks;
pub mod extensions;
pub mod pipeline_and_validation;
pub mod sdf_and_muscles;
pub mod thermostat_joint_layout;
