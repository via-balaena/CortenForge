//! GPU physics pipeline infrastructure.
//!
//! Session 1: FK + tree scan primitive. Body poses, cinert, cdof, geom
//! poses, and subtree COM computed on GPU via level-order tree scan.
//!
//! Session 2: CRBA (mass matrix M + dense Cholesky) + velocity FK
//! (body spatial velocities cvel from qvel).
//!
//! Session 3: RNE (bias forces) + smooth dynamics (`qacc_smooth`) +
//! semi-implicit Euler integration. First full GPU physics loop.
//!
//! Session 4: `collision` — per-geom AABB + SDF-SDF / SDF-plane narrowphase,
//! producing contacts in a GPU buffer.
//!
//! Session 5: `constraint` — assemble pyramidal rows, run the primal Newton
//! solver, map forces back to joint space.
//!
//! Session 6: `orchestrator` ties every stage into a single GPU step
//! (`GpuPhysicsPipeline`), with optional implicit joint damping (`eulerdamp`)
//! folded into the integration substep.
//!
//! # GPU Contact & Capacity Conventions
//!
//! - **Contact margin:** Pairwise contact margin is `max(margin_a, margin_b)`
//!   (CPU MuJoCo sums margins); non-zero `geom_gap` is rejected during model
//!   validation.
//! - **Tangent frame:** Pyramidal friction tangents are built from reference
//!   axis `(1, 0, 0)` (or `(0, 1, 0)` when `|normal.x| > 0.9`), agreeing with
//!   MuJoCo on axis-aligned normals and rotating in-plane on oblique normals.
//! - **Contact pair ordering:** SDF–SDF pairs are ordered with
//!   `body(geom1) <= body(geom2)` and normal pointing `geom1 → geom2`;
//!   SDF–plane emits `(sdf_geom, plane_geom)` with upward plane normal.
//! - **Contact buffer capacity:** Single-env defaults to
//!   [`types::MAX_PIPELINE_CONTACTS`] (`32_768`), batched defaults to
//!   [`types::DEFAULT_BATCHED_MAX_CONTACTS`] (`1_024`), and callers may pick a
//!   custom capacity via [`GpuPhysicsPipeline::new_batched_with_max_contacts`].
//!   Overflow never writes or reads out of bounds; [`GpuPhysicsPipeline::step`]
//!   logs a warning, [`GpuPhysicsPipeline::step_with_stats`] returns the
//!   per-env counts in [`GpuStepStats`], and
//!   [`GpuPhysicsPipeline::step_checked`] returns
//!   [`GpuPipelineError::ContactBufferSaturated`].

pub mod collision;
#[cfg(test)]
mod conformance_tests;
pub mod constraint;
#[cfg(test)]
mod contact_conformance_tests;
pub mod crba;
pub mod eulerdamp;
pub mod fk;
pub mod integrate;
pub mod model_buffers;
pub mod orchestrator;
pub mod rne;
pub mod smooth;
pub mod state_buffers;
#[cfg(test)]
mod tests;
pub mod types;
pub mod velocity_fk;

pub use collision::GpuCollisionPipeline;
pub use constraint::GpuConstraintPipeline;
pub use crba::GpuCrbaPipeline;
pub use fk::GpuFkPipeline;
pub use integrate::GpuIntegratePipeline;
pub use model_buffers::GpuModelBuffers;
pub use orchestrator::{GpuPhysicsPipeline, GpuPipelineError, GpuStepStats};
pub use rne::GpuRnePipeline;
pub use smooth::GpuSmoothPipeline;
pub use state_buffers::GpuStateBuffers;
pub use velocity_fk::GpuVelocityFkPipeline;
