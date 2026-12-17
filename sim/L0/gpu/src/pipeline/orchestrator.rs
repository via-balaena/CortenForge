//! GPU physics pipeline orchestrator — unified struct holding all sub-pipelines.
//!
//! Session 6: Wraps FK, CRBA, velocity FK, RNE, smooth, collision, constraint,
//! and integration into a single `GpuPhysicsPipeline` that records N substeps
//! through a [`Recorder`], which submits them within its pass cap.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::too_many_lines
)]

use mujoco::{
    ConeType, DisableFlags, GeomType, Integrator, JointType, MjData, MjModel, SolverType,
};
use sim_bridge::{dim, geom_physics_shape};

use super::collision::GpuCollisionPipeline;
use super::constraint::{DEFAULT_SOLIMP, DEFAULT_SOLREF, GpuConstraintPipeline};
use super::crba::GpuCrbaPipeline;
use super::eulerdamp::GpuEulerdampPipeline;
use super::fk::GpuFkPipeline;
use super::integrate::GpuIntegratePipeline;
use super::model_buffers::GpuModelBuffers;
use super::rne::GpuRnePipeline;
use super::smooth::GpuSmoothPipeline;
use super::state_buffers::GpuStateBuffers;
use super::velocity_fk::GpuVelocityFkPipeline;
use crate::context::{GpuContext, GpuError};
use crate::submit::{Recorder, Recording};

// ── Error & step-report types ─────────────────────────────────────────

/// Errors from GPU pipeline creation or checked stepping.
#[derive(Debug)]
#[non_exhaustive]
pub enum GpuPipelineError {
    /// No GPU device available: the context's own error.
    NoGpu(GpuError),
    /// Model has nv > 60 (exceeds shared memory budget for Newton solver).
    NvTooLarge(usize),
    /// Model contains a non-free joint type.
    UnsupportedJointType(usize, JointType),
    /// Model sets `opt.disableflags` bits that the GPU pipeline does not honor.
    UnsupportedDisableFlags(u32),
    /// Model sets `opt.enableflags` bits that the GPU pipeline does not execute.
    UnsupportedEnableFlags(u32),
    /// An SDF geom lacks an attached [`sim_bridge::CsgSdfPlugin`] grid.
    MissingSdfGrid(usize),
    /// Model uses a subsystem, option, callback, or per-geom parameter not
    /// executed by the GPU pipeline.
    UnsupportedFeature(String),
    /// An environment's collision pass produced more contacts than the GPU
    /// per-env contact buffer capacity, dropping contacts beyond `capacity`.
    ContactBufferSaturated {
        /// Environment index that overflowed.
        env: usize,
        /// Unclamped atomic contact count produced on the last substep.
        produced: u32,
        /// Configured per-environment contact capacity.
        capacity: u32,
    },
}

impl std::fmt::Display for GpuPipelineError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoGpu(err) => write!(f, "GPU not available: {err}"),
            Self::NvTooLarge(nv) => write!(f, "nv={nv} exceeds GPU limit of 60"),
            Self::UnsupportedJointType(j, jt) => {
                write!(
                    f,
                    "joint {j} has unsupported type {jt:?} (GPU requires Free)"
                )
            }
            Self::UnsupportedDisableFlags(bits) => {
                write!(f, "unsupported opt.disableflags bits: 0x{bits:08x}")
            }
            Self::UnsupportedEnableFlags(bits) => {
                write!(f, "unsupported opt.enableflags bits: 0x{bits:08x}")
            }
            Self::MissingSdfGrid(g) => {
                write!(
                    f,
                    "SDF geom {g} has no attached CsgSdfPlugin grid for GPU narrowphase"
                )
            }
            Self::UnsupportedFeature(msg) => write!(f, "unsupported GPU model feature: {msg}"),
            Self::ContactBufferSaturated {
                env,
                produced,
                capacity,
            } => write!(
                f,
                "GPU contact buffer saturated in env {env}: produced {produced} contacts (capacity {capacity})"
            ),
        }
    }
}

impl std::error::Error for GpuPipelineError {}

/// Diagnostics read back from a [`GpuPhysicsPipeline::step_with_stats`] call.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GpuStepStats {
    /// Configured per-environment contact buffer capacity.
    pub max_contacts_capacity: u32,
    /// Unclamped contact count emitted per environment on the final substep
    /// (all zeros when `num_substeps == 0`).
    pub contact_counts: Vec<u32>,
    /// Pairs `(env_idx, produced_count)` for every environment whose final
    /// substep exceeded `max_contacts_capacity`.
    pub saturated_envs: Vec<(usize, u32)>,
}

impl GpuStepStats {
    /// Returns `true` if any environment saturated its per-env contact buffer
    /// on the final substep.
    #[must_use]
    pub const fn any_saturated(&self) -> bool {
        !self.saturated_envs.is_empty()
    }
}

// ── Model validation ──────────────────────────────────────────────────

/// Validate that `model` uses only subsystems, options, flags, and geom types
/// faithfully executed by [`GpuPhysicsPipeline`].
///
/// Runs before GPU adapter creation so unsupported models fail deterministically
/// on every host.
// Exact `!= 0.0` checks detect non-default model parameters (`jnt_stiffness`, `density`, `viscosity`, etc.).
#[allow(clippy::float_cmp)]
fn validate_model(model: &MjModel) -> Result<(), GpuPipelineError> {
    let nv = dim(model.nv);
    if nv > 60 {
        return Err(GpuPipelineError::NvTooLarge(nv));
    }

    // Joints & per-DOF passive/constraint features
    for j in 0..dim(model.njnt) {
        let jt = JointType::try_from(model.jnt_type[j]).map_err(|_| {
            GpuPipelineError::UnsupportedFeature(format!(
                "joint {j} has unrecognized discriminant {}",
                model.jnt_type[j]
            ))
        })?;
        if jt != JointType::Free {
            return Err(GpuPipelineError::UnsupportedJointType(j, jt));
        }
        if model.jnt_stiffness[j] != 0.0 {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "joint {j} has non-zero stiffness ({})",
                model.jnt_stiffness[j]
            )));
        }
        if model.jnt_limited[j] {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "joint {j} has joint limits enabled"
            )));
        }
    }
    if model.jnt_stiffnesspoly.iter().any(|&c| c != 0.0) {
        return Err(GpuPipelineError::UnsupportedFeature(
            "polynomial joint stiffness is not supported on GPU".to_owned(),
        ));
    }
    for d in 0..nv {
        if model.dof_frictionloss[d] != 0.0 {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "DOF {d} has non-zero frictionloss ({})",
                model.dof_frictionloss[d]
            )));
        }
    }
    if model.dof_dampingpoly.iter().any(|&c| c != 0.0) {
        return Err(GpuPipelineError::UnsupportedFeature(
            "polynomial DOF damping is not supported on GPU".to_owned(),
        ));
    }

    // Integrator, solver, friction cone, and option flags
    if model.opt.integrator != Integrator::Euler as i32 {
        return Err(GpuPipelineError::UnsupportedFeature(format!(
            "integrator {:?} is not supported (GPU supports Euler only)",
            Integrator::try_from(model.opt.integrator)
        )));
    }
    if model.opt.solver != SolverType::Newton as i32 {
        return Err(GpuPipelineError::UnsupportedFeature(format!(
            "solver {:?} is not supported (GPU supports Newton only)",
            SolverType::try_from(model.opt.solver)
        )));
    }
    if model.opt.cone != ConeType::Pyramidal as i32 {
        return Err(GpuPipelineError::UnsupportedFeature(format!(
            "friction cone {:?} is not supported (GPU supports Pyramidal only)",
            ConeType::try_from(model.opt.cone)
        )));
    }
    if model.opt.noslip_iterations > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "noslip solver post-processing is not supported on GPU".to_owned(),
        ));
    }

    let allowed_disable =
        (DisableFlags::DAMPER | DisableFlags::EULERDAMP | DisableFlags::FILTERPARENT).bits();
    let bad_disable = model.opt.disableflags.cast_unsigned() & !allowed_disable;
    if bad_disable != 0 {
        return Err(GpuPipelineError::UnsupportedDisableFlags(bad_disable));
    }
    if model.opt.enableflags != 0 {
        return Err(GpuPipelineError::UnsupportedEnableFlags(
            model.opt.enableflags.cast_unsigned(),
        ));
    }

    // Unsupported subsystems
    if model.nu > 0 || model.nactuator > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "actuators are not supported on GPU".to_owned(),
        ));
    }
    if model.ntendon > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "tendons are not supported on GPU".to_owned(),
        ));
    }
    if model.neq > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "equality constraints are not supported on GPU".to_owned(),
        ));
    }
    if model.nflex > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "flex deformables are not supported on GPU".to_owned(),
        ));
    }
    if model.npair > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "explicit <pair> definitions are not supported on GPU".to_owned(),
        ));
    }
    if model.nexclude > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "explicit <exclude> definitions are not supported on GPU".to_owned(),
        ));
    }
    if model.nsensor > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "sensors are not supported on GPU".to_owned(),
        ));
    }
    if model.nmocap > 0 {
        return Err(GpuPipelineError::UnsupportedFeature(
            "mocap bodies are not supported in GpuPhysicsPipeline".to_owned(),
        ));
    }

    // Fluid, gravity compensation, and callbacks
    if model.opt.density != 0.0
        || model.opt.viscosity != 0.0
        || model.opt.wind != [0.0; 3]
        || model
            .geom_fluid
            .as_chunks::<12>()
            .0
            .iter()
            .any(|f| f[0] != 0.0)
    {
        return Err(GpuPipelineError::UnsupportedFeature(
            "fluid forces are not supported on GPU".to_owned(),
        ));
    }
    if model.ngravcomp > 0 || model.body_gravcomp.iter().any(|&gc| gc != 0.0) {
        return Err(GpuPipelineError::UnsupportedFeature(
            "gravity compensation is not supported on GPU".to_owned(),
        ));
    }
    if model.callbacks.passive.is_some()
        || model.callbacks.control.is_some()
        || model.callbacks.contact_filter.is_some()
        || model.callbacks.sensor.is_some()
    {
        return Err(GpuPipelineError::UnsupportedFeature(
            "custom model callbacks are not supported on GPU".to_owned(),
        ));
    }

    // Per-geom checks: SDF plugins, supported colliding geom types, and default solref/solimp/gap
    for g in 0..dim(model.ngeom) {
        let gt = GeomType::try_from(model.geom_type[g]).map_err(|_| {
            GpuPipelineError::UnsupportedFeature(format!(
                "geom {g} has unrecognized type {}",
                model.geom_type[g]
            ))
        })?;
        if gt == GeomType::Sdf && geom_physics_shape(model, g).is_none() {
            return Err(GpuPipelineError::MissingSdfGrid(g));
        }
        let collides = model.geom_contype[g] != 0 || model.geom_conaffinity[g] != 0;
        if !collides {
            continue;
        }
        if !matches!(gt, GeomType::Plane | GeomType::Sdf) {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "colliding geom {g} has unsupported type {gt:?} (GPU collision supports Plane and CSG SDF)"
            )));
        }
        if model.geom_solref[2 * g..2 * g + 2] != DEFAULT_SOLREF {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "geom {g} has non-default solref {:?} (GPU uses {DEFAULT_SOLREF:?})",
                &model.geom_solref[2 * g..2 * g + 2]
            )));
        }
        if model.geom_solimp[5 * g..5 * g + 5] != DEFAULT_SOLIMP {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "geom {g} has non-default solimp {:?} (GPU uses {DEFAULT_SOLIMP:?})",
                &model.geom_solimp[5 * g..5 * g + 5]
            )));
        }
        if model.geom_gap[g] != 0.0 {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "geom {g} has non-zero gap ({}) which GPU narrowphase does not support",
                model.geom_gap[g]
            )));
        }
        if !matches!(model.geom_condim[g], 1 | 3 | 4) {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "geom {g} has unsupported condim {} (GPU supports 1, 3, or 4)",
                model.geom_condim[g]
            )));
        }
        if model.geom_adhesion[g] != 0.0 {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "geom {g} has non-zero adhesion ({})",
                model.geom_adhesion[g]
            )));
        }
        if model.geom_surfacevel[6 * g..6 * g + 6]
            .iter()
            .any(|&v| v != 0.0)
        {
            return Err(GpuPipelineError::UnsupportedFeature(format!(
                "geom {g} has non-zero surface velocity"
            )));
        }
    }

    Ok(())
}

// ── Pipeline ──────────────────────────────────────────────────────────

/// Unified GPU physics pipeline holding all sub-pipelines.
///
/// Records N substeps through a [`Recorder`], which submits them within its
/// pass cap, and reads the final qpos/qvel back.
pub struct GpuPhysicsPipeline {
    ctx: GpuContext,
    model_bufs: GpuModelBuffers,
    state_bufs: GpuStateBuffers,

    fk: GpuFkPipeline,
    crba: GpuCrbaPipeline,
    velocity_fk: GpuVelocityFkPipeline,
    rne: GpuRnePipeline,
    smooth: GpuSmoothPipeline,
    collision: GpuCollisionPipeline,
    constraint: GpuConstraintPipeline,
    eulerdamp: GpuEulerdampPipeline,
    integrate: GpuIntegratePipeline,

    // Cached model dimensions (single-env counts; per-env buffer strides).
    nq: u32,
    nv: u32,
    // Number of environments stepped in lockstep. 1 = the interactive path
    // (byte-identical to the legacy single-env pipeline); >1 batches every
    // stage across envs via the env-strided shaders.
    n_env: u32,

    /// Whether the eulerdamp stage runs: neither eulerdamp nor dampers disabled
    /// and some DOF damped positively (MuJoCo `engine_forward.c:956`). When
    /// false it is skipped entirely, so the undamped trajectory is
    /// byte-identical to the pre-wiring pipeline.
    has_damping: bool,
}

impl GpuPhysicsPipeline {
    /// Create the GPU physics pipeline for a single (interactive) environment.
    ///
    /// Validates the model, uploads static model data, allocates state buffers,
    /// and creates all sub-pipelines. Thin wrapper over [`Self::new_batched`]
    /// with `n_env = 1`.
    ///
    /// # Errors
    ///
    /// Returns [`GpuPipelineError`] if the model is incompatible or no GPU is available.
    pub fn new(model: &MjModel, data: &MjData) -> Result<Self, GpuPipelineError> {
        Self::new_batched(model, &[data])
    }

    /// Create the GPU physics pipeline for `datas.len()` environments stepped in
    /// lockstep. Every state buffer is sized `n_env ×` its single-env footprint
    /// and every stage dispatches `n_env` workgroup rows; the model is shared
    /// (identical across envs). At `n_env = 1` this is byte-identical to [`Self::new`].
    ///
    /// # Errors
    ///
    /// Returns [`GpuPipelineError`] if the model is incompatible or no GPU is available.
    ///
    /// # Panics
    ///
    /// Panics if `datas` is empty.
    pub fn new_batched(model: &MjModel, datas: &[&MjData]) -> Result<Self, GpuPipelineError> {
        let max_contacts = if datas.len() <= 1 {
            super::types::MAX_PIPELINE_CONTACTS
        } else {
            super::types::DEFAULT_BATCHED_MAX_CONTACTS
        };
        Self::new_batched_with_max_contacts(model, datas, max_contacts)
    }

    /// Create a batched GPU physics pipeline with an explicit per-environment
    /// contact buffer capacity (`max_contacts >= 1`).
    ///
    /// Useful when tuning memory footprint for high-env batches or bounding
    /// worst-case contact memory while surfacing overflow via
    /// [`Self::step_with_stats`] / [`Self::step_checked`].
    ///
    /// # Errors
    ///
    /// Returns [`GpuPipelineError`] if the model is incompatible or no GPU is available.
    ///
    /// # Panics
    ///
    /// Panics if `datas` is empty or `max_contacts == 0`.
    pub fn new_batched_with_max_contacts(
        model: &MjModel,
        datas: &[&MjData],
        max_contacts: u32,
    ) -> Result<Self, GpuPipelineError> {
        assert!(!datas.is_empty(), "new_batched: datas must be non-empty");
        assert!(max_contacts > 0, "max_contacts must be at least 1");
        let n_env = datas.len() as u32;

        // ── Validation (before adapter creation) ──────────────────
        validate_model(model)?;

        // ── GPU context ───────────────────────────────────────────
        let ctx = GpuContext::new().map_err(GpuPipelineError::NoGpu)?;

        // ── Upload model + state ──────────────────────────────────
        let model_bufs = GpuModelBuffers::upload(&ctx, model);
        let state_bufs =
            GpuStateBuffers::new_batched(&ctx, &model_bufs, n_env, datas, max_contacts);

        // ── Create all sub-pipelines ──────────────────────────────
        let fk = GpuFkPipeline::new(&ctx, &model_bufs, &state_bufs);
        let crba = GpuCrbaPipeline::new(&ctx, &model_bufs, &state_bufs);
        let velocity_fk = GpuVelocityFkPipeline::new(&ctx, &model_bufs, &state_bufs);
        let rne = GpuRnePipeline::new(&ctx, &model_bufs, &state_bufs, model);
        let smooth = GpuSmoothPipeline::new(&ctx, &model_bufs, &state_bufs);
        let collision = GpuCollisionPipeline::new(&ctx, model, &model_bufs, &state_bufs);
        let constraint = GpuConstraintPipeline::new(&ctx, &model_bufs, &state_bufs, model);
        let eulerdamp = GpuEulerdampPipeline::new(&ctx, &model_bufs, &state_bufs);
        let integrate = GpuIntegratePipeline::new(&ctx, &model_bufs, &state_bufs);

        let eulerdamp_mask = (DisableFlags::EULERDAMP | DisableFlags::DAMPER)
            .bits()
            .cast_signed();
        let has_damping = (model.opt.disableflags & eulerdamp_mask) == 0
            && model.dof_damping.iter().any(|&d| d > 0.0);

        let nq = dim(model.nq) as u32;
        let nv = dim(model.nv) as u32;

        Ok(Self {
            ctx,
            model_bufs,
            state_bufs,
            fk,
            crba,
            velocity_fk,
            rne,
            smooth,
            collision,
            constraint,
            eulerdamp,
            integrate,
            nq,
            nv,
            n_env,
            has_damping,
        })
    }

    /// Configured per-environment contact buffer capacity.
    #[must_use]
    pub const fn max_contacts(&self) -> u32 {
        self.state_bufs.max_contacts
    }

    /// Run `num_substeps` substeps on GPU for every environment in lockstep.
    ///
    /// Uploads each env's current state, records the substeps through a
    /// [`Recorder`], reads the final per-env state back into `datas`, and logs
    /// a warning via `log::warn!` if any environment saturated its contact
    /// buffer on the final substep.
    ///
    /// For programmatic overflow detection, use [`Self::step_with_stats`] or
    /// [`Self::step_checked`].
    ///
    /// # Panics
    ///
    /// Panics if `datas.len()` does not equal the pipeline's `n_env`.
    pub fn step(&self, cpu_model: &MjModel, datas: &mut [MjData], num_substeps: u32) {
        let stats = self.step_with_stats(cpu_model, datas, num_substeps);
        if stats.any_saturated() {
            log::warn!(
                "GPU contact buffer saturated in {} env(s) (capacity {}): {:?}",
                stats.saturated_envs.len(),
                stats.max_contacts_capacity,
                stats.saturated_envs,
            );
        }
    }

    /// Run `num_substeps` substeps and fail with
    /// [`GpuPipelineError::ContactBufferSaturated`] if any environment overflowed
    /// its per-env contact capacity on the final substep.
    ///
    /// Note that `datas` is still updated with the stepped state before
    /// returning the error.
    ///
    /// # Errors
    ///
    /// Returns [`GpuPipelineError::ContactBufferSaturated`] for the first
    /// environment whose final substep exceeded [`Self::max_contacts`].
    ///
    /// # Panics
    ///
    /// Panics if `datas.len()` does not equal the pipeline's `n_env`.
    pub fn step_checked(
        &self,
        cpu_model: &MjModel,
        datas: &mut [MjData],
        num_substeps: u32,
    ) -> Result<GpuStepStats, GpuPipelineError> {
        let stats = self.step_with_stats(cpu_model, datas, num_substeps);
        if let Some(&(env, produced)) = stats.saturated_envs.first() {
            return Err(GpuPipelineError::ContactBufferSaturated {
                env,
                produced,
                capacity: stats.max_contacts_capacity,
            });
        }
        Ok(stats)
    }

    /// Run `num_substeps` substeps on GPU for every environment in lockstep and
    /// return [`GpuStepStats`] reporting per-env contact counts and saturation.
    ///
    /// # Panics
    ///
    /// Panics if `datas.len()` does not equal the pipeline's `n_env`.
    pub fn step_with_stats(
        &self,
        cpu_model: &MjModel,
        datas: &mut [MjData],
        num_substeps: u32,
    ) -> GpuStepStats {
        assert_eq!(
            datas.len(),
            self.n_env as usize,
            "step: got {} envs but pipeline was built for n_env = {}",
            datas.len(),
            self.n_env,
        );

        // 1. Upload per-frame inputs (CPU → GPU), env-strided across all envs.
        let refs: Vec<&MjData> = datas.iter().collect();
        self.state_bufs.upload_qpos(&self.ctx, &refs);
        self.state_bufs.upload_qvel(&self.ctx, &refs);

        // 2. Write all uniform params (constant across substeps)
        self.fk
            .write_params(&self.ctx, &self.model_bufs, &self.state_bufs);
        self.crba
            .write_params(&self.ctx, &self.model_bufs, &self.state_bufs);
        self.velocity_fk
            .write_params(&self.ctx, &self.model_bufs, &self.state_bufs);
        self.rne
            .write_params(&self.ctx, &self.model_bufs, &self.state_bufs, cpu_model);
        self.smooth
            .write_params(&self.ctx, &self.model_bufs, &self.state_bufs, cpu_model);
        self.integrate
            .write_params(&self.ctx, &self.model_bufs, &self.state_bufs, cpu_model);
        if self.has_damping {
            self.eulerdamp
                .write_params(&self.ctx, &self.model_bufs, cpu_model);
        }

        // The uploads and writes above bypass the recorder, which is safe only
        // because it is created below, after them: they land at its first submit,
        // before any substep, and the last `step()` ended in a read.
        //
        // 3. Record the substeps, one recorder step each. The recorder submits
        //    within its pass cap; state lives in `state_bufs` across its ordered
        //    submits, so the trajectory does not depend on where they fall (T38).
        let mut rec = Recorder::new(&self.ctx);
        for _ in 0..num_substeps {
            rec.begin_step(&());
            self.encode_substep(&mut rec);
            rec.end_step();
        }

        // 4. Read the final state + contact counts of every env back in one submit.
        let qpos_bytes = u64::from(self.n_env * self.nq) * 4;
        let qvel_bytes = u64::from(self.n_env * self.nv) * 4;
        let count_bytes = u64::from(self.n_env) * 4;
        let read = rec.read_many(&[
            (&self.state_bufs.qpos, qpos_bytes),
            (&self.state_bufs.qvel, qvel_bytes),
            (&self.state_bufs.contact_count, count_bytes),
        ]);
        let qpos_f32: Vec<f32> = crate::submit::values(&read[0]);
        let qvel_f32: Vec<f32> = crate::submit::values(&read[1]);
        let contact_counts: Vec<u32> = if num_substeps == 0 {
            vec![0; self.n_env as usize]
        } else {
            crate::submit::values(&read[2])
        };

        // 5. f32 → f64 widening, write each env's slice back to its MjData.
        let nq = self.nq as usize;
        let nv = self.nv as usize;
        let dt = cpu_model.opt.timestep * f64::from(num_substeps);
        for (k, data) in datas.iter_mut().enumerate() {
            for (i, &v) in qpos_f32[k * nq..(k + 1) * nq].iter().enumerate() {
                data.qpos[i] = f64::from(v);
            }
            for (i, &v) in qvel_f32[k * nv..(k + 1) * nv].iter().enumerate() {
                data.qvel[i] = f64::from(v);
            }
            data.time += dt;
        }

        let capacity = self.state_bufs.max_contacts;
        let saturated_envs = contact_counts
            .iter()
            .enumerate()
            .filter_map(|(env, &count)| (count > capacity).then_some((env, count)))
            .collect();

        GpuStepStats {
            max_contacts_capacity: capacity,
            contact_counts,
            saturated_envs,
        }
    }

    /// Record one full substep.
    ///
    /// Clears per-substep buffers, then encodes the pipeline stages (eulerdamp
    /// between constraint and integration only when the model has damping).
    fn encode_substep(&self, rec: &mut Recorder) {
        // ── Zero per-substep state buffers ────────────────────────
        rec.commands()
            .clear_buffer(&self.state_bufs.body_cfrc, 0, None);
        rec.commands()
            .clear_buffer(&self.state_bufs.qfrc_bias, 0, None);
        if self.nv > 0 {
            let nv_sq_bytes = u64::from(self.n_env) * u64::from(self.nv) * u64::from(self.nv) * 4;
            rec.commands()
                .clear_buffer(&self.state_bufs.qm, 0, Some(nv_sq_bytes));
            rec.commands()
                .clear_buffer(&self.state_bufs.qfrc_applied, 0, None);
            rec.commands()
                .clear_buffer(&self.state_bufs.qfrc_actuator, 0, None);
            rec.commands()
                .clear_buffer(&self.state_bufs.qfrc_passive, 0, None);
        }

        // ── pipeline stages ──────────────────────────────────────
        self.fk.encode(rec);
        self.crba.encode(rec);
        self.velocity_fk.encode(rec);
        self.rne.encode(rec);
        self.smooth.encode(rec);
        self.collision.encode(rec, &self.state_bufs);
        self.constraint.encode(rec, &self.state_bufs);
        // Implicit joint damping (MuJoCo eulerdamp): re-solve qacc with the damped
        // matrix and the contact-coupled RHS, between the constraint stage (which
        // writes qfrc_constraint) and integration (`has_damping`).
        if self.has_damping {
            self.eulerdamp.encode(rec);
        }
        self.integrate.encode(rec);
    }
}
