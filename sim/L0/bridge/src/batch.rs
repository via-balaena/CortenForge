//! Batched multi-environment simulation (`BatchSim`, `PerEnvStack`) and checked
//! stepping/refresh helpers over [`mujoco::MjModel`] and [`mujoco::MjData`].

use std::fmt;
use std::sync::Arc;

use mujoco::{EnableFlags, MJ_MAXVAL, MjData, MjModel, ModelLayoutError, WarningType};
use thiserror::Error;

use crate::views::dim;

/// Typed error returned by checked stepping and forward dynamics helpers.
#[derive(Debug, Clone, PartialEq, Error)]
#[non_exhaustive]
pub enum StepError {
    /// Model timestep is non-finite or non-positive.
    #[error("invalid timestep: {0} (must be finite and positive)")]
    InvalidTimestep(f64),
    /// `MjData` array length did not match `MjModel` dimensions.
    #[error("data.{field} has length {actual}, expected {expected}")]
    DataShapeMismatch {
        /// Field name (`"qpos"`, `"qvel"`, `"act"`, `"ctrl"`).
        field: &'static str,
        /// Expected length from `model`.
        expected: usize,
        /// Actual length on `data`.
        actual: usize,
    },
}

/// Return `true` if `value` is non-finite or exceeds `MJ_MAXVAL` (`1e10`).
#[inline]
#[must_use]
pub fn is_bad(value: f64) -> bool {
    !value.is_finite() || value.abs() > MJ_MAXVAL
}

/// Return `true` if any divergence warning (`BadQpos`, `BadQvel`, `BadQacc`)
/// has fired on `data` or if `qpos`/`qvel` contain non-finite values.
#[must_use]
pub fn data_diverged(data: &MjData) -> bool {
    let warn_bad = data.warning[WarningType::BadQpos as usize].number > 0
        || data.warning[WarningType::BadQvel as usize].number > 0
        || data.warning[WarningType::BadQacc as usize].number > 0;
    warn_bad
        || data.qpos.iter().any(|&v| !v.is_finite())
        || data.qvel.iter().any(|&v| !v.is_finite())
}

/// Verify that `data`'s core state vectors match `model`'s dimensions.
///
/// # Errors
/// Returns [`StepError::DataShapeMismatch`] if `qpos`, `qvel`, `act`, or `ctrl`
/// do not match `model`.
pub fn check_data_shape(model: &MjModel, data: &MjData) -> Result<(), StepError> {
    let checks = [
        ("qpos", dim(model.nq), data.qpos.len()),
        ("qvel", dim(model.nv), data.qvel.len()),
        ("act", dim(model.na), data.act.len()),
        ("ctrl", dim(model.nu), data.ctrl.len()),
    ];
    for (field, expected, actual) in checks {
        if actual != expected {
            return Err(StepError::DataShapeMismatch {
                field,
                expected,
                actual,
            });
        }
    }
    Ok(())
}

fn check_model_and_data(model: &MjModel, data: &MjData) -> Result<(), StepError> {
    if !model.opt.timestep.is_finite() || model.opt.timestep <= 0.0 {
        return Err(StepError::InvalidTimestep(model.opt.timestep));
    }
    check_data_shape(model, data)
}

/// Validate `model.opt.timestep` and state buffer shapes, then run `mujoco::step`.
///
/// # Errors
/// Returns [`StepError`] if `model.opt.timestep` is non-positive/non-finite or
/// `data` does not match `model`'s dimensions.
pub fn step_checked(model: &MjModel, data: &mut MjData) -> Result<(), StepError> {
    check_model_and_data(model, data)?;
    mujoco::step(model, data);
    Ok(())
}

/// Validate `model.opt.timestep` and state buffer shapes, then run `mujoco::forward`.
///
/// # Errors
/// Returns [`StepError`] if `model.opt.timestep` is non-positive/non-finite or
/// `data` does not match `model`'s dimensions.
pub fn forward_checked(model: &MjModel, data: &mut MjData) -> Result<(), StepError> {
    check_model_and_data(model, data)?;
    mujoco::forward(model, data);
    Ok(())
}

/// Refresh kinematics, sensors, and energies **without** running `mj_passive`.
///
/// Recomputes forward kinematics, spatial `CoM` velocities, position/velocity
/// sensors, and (when [`EnableFlags::ENERGY`] is active) potential/kinetic
/// energies while skipping passive force callbacks.
///
/// Used after stepping or resetting stochastic environments (such as Langevin
/// thermostats) so observation refresh never draws an extra RNG sample.
///
/// # Errors
/// Returns [`StepError`] if `model.opt.timestep` or `data` dimensions are invalid.
pub fn refresh_kinematics_and_sensors(model: &MjModel, data: &mut MjData) -> Result<(), StepError> {
    check_model_and_data(model, data)?;
    mujoco::fwd_kinematics(model, data);
    mujoco::com_vel(model, data);
    mujoco::sensor_pos(model, data);
    mujoco::sensor_vel(model, data);
    // EnableFlags bitmask fits in i32 (9 defined flags).
    #[allow(clippy::cast_possible_wrap)]
    let energy_bit = EnableFlags::ENERGY.bits() as i32;
    if (model.opt.enableflags & energy_bit) != 0 {
        mujoco::crb(model, data);
        mujoco::make_m(model, data);
        mujoco::energy_pos(model, data);
        mujoco::energy_vel(model, data);
    }
    Ok(())
}

/// A stack of callbacks [`BatchSim::try_new_per_env`] installs on each env's
/// own [`MjModel`].
pub trait PerEnvStack: Send + Sync + 'static {
    /// Why [`install_on`](Self::install_on) refuses a model.
    type Error: std::error::Error + Send + Sync + 'static;

    /// Install this stack's callbacks on `model`.
    ///
    /// # Errors
    /// Returns the stack's refusal error while leaving `model` unchanged.
    fn install_on(self: &Arc<Self>, model: &mut MjModel) -> Result<(), Self::Error>;
}

/// Why [`BatchSim::try_new_per_env`] or [`BatchSim::try_from_models`] cannot build a batch.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum PerEnvError<E> {
    /// A per-env batch was asked for zero envs.
    NoEnvs,
    /// The factory returned, for `env`, the stack it returned for `earlier`.
    SharedStack {
        /// The env given another env's stack.
        env: usize,
        /// The env the stack was given first.
        earlier: usize,
    },
    /// `env`'s stack refused its model.
    Install {
        /// The env whose model was refused.
        env: usize,
        /// The stack's refusal.
        source: E,
    },
    /// `env`'s model cannot make an [`MjData`].
    MakeData {
        /// The env whose model was refused.
        env: usize,
        /// Underlying layout error.
        source: ModelLayoutError,
    },
    /// `env`'s [`MjData`] has another length than env 0's model needs.
    ShapeMismatch {
        /// The env whose model differs.
        env: usize,
        /// Field name (`"qpos"`, `"qvel"`, `"act"`, `"ctrl"`).
        field: &'static str,
        /// Length env 0's model needs.
        expected: usize,
        /// Length env `env`'s model gives it.
        actual: usize,
    },
}

impl<E: fmt::Display> fmt::Display for PerEnvError<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoEnvs => f.write_str("a per-env batch needs at least one env"),
            Self::SharedStack { env, earlier } => write!(
                f,
                "env {env} got the stack of env {earlier}; each env needs its own"
            ),
            Self::Install { env, source } => write!(f, "env {env}: {source}"),
            Self::MakeData { env, source } => write!(f, "env {env}: {source}"),
            Self::ShapeMismatch {
                env,
                field,
                expected,
                actual,
            } => write!(
                f,
                "env {env}: data.{field} has length {actual}, but env 0's model needs {expected}"
            ),
        }
    }
}

impl<E: std::error::Error + 'static> std::error::Error for PerEnvError<E> {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Install { source, .. } => Some(source),
            Self::MakeData { source, .. } => Some(source),
            Self::NoEnvs | Self::SharedStack { .. } | Self::ShapeMismatch { .. } => None,
        }
    }
}

/// Batched simulation of `N` independent environments sharing one [`MjModel`]
/// or holding one [`MjModel`] per environment.
///
/// Stepping runs sequentially by default, or across CPU threads via safe
/// `std::thread::scope` when the `parallel` feature is enabled (automatically
/// single-threaded on `wasm32`).
pub struct BatchSim {
    shared_model: Option<Arc<MjModel>>,
    per_env_models: Vec<Arc<MjModel>>,
    envs: Vec<MjData>,
}

impl BatchSim {
    /// Create a batch of `n` environments sharing one [`Arc<MjModel>`].
    #[must_use]
    pub fn new(model: Arc<MjModel>, n: usize) -> Self {
        let envs = (0..n).map(|_| mujoco::make_data(&model)).collect();
        Self {
            shared_model: Some(model),
            per_env_models: Vec::new(),
            envs,
        }
    }

    /// Fallibly create a batch of `n` environments sharing one [`Arc<MjModel>`].
    ///
    /// # Errors
    /// Returns [`ModelLayoutError`] if `model` cannot allocate an [`MjData`].
    pub fn try_new(model: Arc<MjModel>, n: usize) -> Result<Self, ModelLayoutError> {
        let envs = (0..n)
            .map(|_| mujoco::try_make_data(&model))
            .collect::<Result<_, _>>()?;
        Ok(Self {
            shared_model: Some(model),
            per_env_models: Vec::new(),
            envs,
        })
    }

    /// Create a per-env batch from pre-built models (one [`Arc<MjModel>`] per env).
    ///
    /// # Errors
    /// Returns [`PerEnvError`] if `models` is empty, any model fails `try_make_data`,
    /// or any env's core state dimensions differ from env 0.
    pub fn try_from_models(
        models: Vec<Arc<MjModel>>,
    ) -> Result<Self, PerEnvError<std::convert::Infallible>> {
        if models.is_empty() {
            return Err(PerEnvError::NoEnvs);
        }
        let mut envs = Vec::with_capacity(models.len());
        let first = &models[0];
        for (env, model) in models.iter().enumerate() {
            let data = mujoco::try_make_data(model)
                .map_err(|source| PerEnvError::MakeData { env, source })?;
            if let Err(StepError::DataShapeMismatch {
                field,
                expected,
                actual,
            }) = check_data_shape(first, &data)
            {
                return Err(PerEnvError::ShapeMismatch {
                    env,
                    field,
                    expected,
                    actual,
                });
            }
            envs.push(data);
        }
        Ok(Self {
            shared_model: None,
            per_env_models: models,
            envs,
        })
    }

    /// Create a batch of `n` environments, each with its own [`MjModel`] and
    /// [`PerEnvStack`], refusing shared stack `Arc`s across environments.
    ///
    /// # Errors
    /// Returns [`PerEnvError`] on zero envs, shared stack reuse, install refusal,
    /// allocation failure, or cross-env state dimension mismatch.
    pub fn try_new_per_env<S, F>(n: usize, mut factory: F) -> Result<Self, PerEnvError<S::Error>>
    where
        S: PerEnvStack,
        F: FnMut(usize) -> (MjModel, Arc<S>),
    {
        if n == 0 {
            return Err(PerEnvError::NoEnvs);
        }
        let mut models: Vec<Arc<MjModel>> = Vec::with_capacity(n);
        let mut stacks: Vec<Arc<S>> = Vec::with_capacity(n);
        let mut envs = Vec::with_capacity(n);
        for env in 0..n {
            let (mut model, stack) = factory(env);
            if let Some(earlier) = stacks.iter().position(|s| Arc::ptr_eq(s, &stack)) {
                return Err(PerEnvError::SharedStack { env, earlier });
            }
            stack
                .install_on(&mut model)
                .map_err(|source| PerEnvError::Install { env, source })?;
            let data = mujoco::try_make_data(&model)
                .map_err(|source| PerEnvError::MakeData { env, source })?;
            if let Err(StepError::DataShapeMismatch {
                field,
                expected,
                actual,
            }) = check_data_shape(models.first().map_or(&model, AsRef::as_ref), &data)
            {
                return Err(PerEnvError::ShapeMismatch {
                    env,
                    field,
                    expected,
                    actual,
                });
            }
            models.push(Arc::new(model));
            stacks.push(stack);
            envs.push(data);
        }
        Ok(Self {
            shared_model: None,
            per_env_models: models,
            envs,
        })
    }

    /// Create a per-env batch via [`Self::try_new_per_env`], panicking on error.
    ///
    /// # Panics
    /// Panics if [`Self::try_new_per_env`] returns `Err`.
    #[must_use]
    // Documented panicking wrapper around fallible `try_new_per_env`.
    #[allow(clippy::panic)]
    pub fn new_per_env<S, F>(n: usize, factory: F) -> Self
    where
        S: PerEnvStack,
        F: FnMut(usize) -> (MjModel, Arc<S>),
    {
        Self::try_new_per_env(n, factory).unwrap_or_else(|e| panic!("BatchSim::new_per_env: {e}"))
    }

    /// `true` if each environment holds its own [`MjModel`].
    #[must_use]
    pub const fn is_per_env(&self) -> bool {
        self.shared_model.is_none()
    }

    /// Number of environments in the batch.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.envs.len()
    }

    /// Whether the batch contains zero environments.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.envs.is_empty()
    }

    /// Representative [`MjModel`] (the shared model, or env 0's model in per-env mode).
    #[must_use]
    pub fn model(&self) -> &MjModel {
        self.shared_model
            .as_deref()
            .unwrap_or_else(|| &self.per_env_models[0])
    }

    /// Shared `Arc<MjModel>` handle for env `i`, or `None` if `i >= len()`.
    #[must_use]
    pub fn model_arc_of(&self, i: usize) -> Option<&Arc<MjModel>> {
        if i >= self.envs.len() {
            return None;
        }
        self.shared_model
            .as_ref()
            .or_else(|| self.per_env_models.get(i))
    }

    /// The [`MjModel`] environment `i` steps with, or `None` if `i >= len()`.
    #[must_use]
    pub fn model_of(&self, i: usize) -> Option<&MjModel> {
        self.model_arc_of(i).map(AsRef::as_ref)
    }

    /// Immutable access to environment `i`.
    #[must_use]
    pub fn env(&self, i: usize) -> Option<&MjData> {
        self.envs.get(i)
    }

    /// Mutable access to environment `i`.
    pub fn env_mut(&mut self, i: usize) -> Option<&mut MjData> {
        self.envs.get_mut(i)
    }

    /// Immutable iterator over all environment [`MjData`] instances.
    #[must_use]
    pub fn envs(&self) -> impl ExactSizeIterator<Item = &MjData> {
        self.envs.iter()
    }

    /// Mutable iterator over all environment [`MjData`] instances.
    pub fn envs_mut(&mut self) -> impl ExactSizeIterator<Item = &mut MjData> {
        self.envs.iter_mut()
    }

    /// Step all environments by one timestep.
    pub fn step_all(&mut self) -> Vec<Option<StepError>> {
        self.map_envs(|data, model| step_checked(model, data).err())
    }

    /// Step all environments across `nthread` threads (`0` = available CPU cores;
    /// always single-threaded on `wasm32`).
    pub fn step_all_parallel(&mut self, nthread: usize) -> Vec<Option<StepError>> {
        self.map_envs_threaded(nthread, |data, model| step_checked(model, data).err())
    }

    /// Run `forward_checked` on every environment.
    pub fn forward_all(&mut self) -> Vec<Option<StepError>> {
        self.map_envs(|data, model| forward_checked(model, data).err())
    }

    fn map_envs<G>(&mut self, f: G) -> Vec<Option<StepError>>
    where
        G: Fn(&mut MjData, &MjModel) -> Option<StepError> + Sync + Send,
    {
        #[cfg(all(feature = "parallel", not(target_arch = "wasm32")))]
        {
            self.map_envs_threaded(0, f)
        }
        #[cfg(any(not(feature = "parallel"), target_arch = "wasm32"))]
        {
            self.map_envs_sequential(f)
        }
    }

    fn map_envs_sequential<G>(&mut self, f: G) -> Vec<Option<StepError>>
    where
        G: Fn(&mut MjData, &MjModel) -> Option<StepError>,
    {
        let shared = self.shared_model.as_deref();
        let per_env = &self.per_env_models;
        self.envs
            .iter_mut()
            .enumerate()
            .map(|(i, data)| f(data, env_model(shared, per_env, i)))
            .collect()
    }

    fn map_envs_threaded<G>(&mut self, nthread: usize, f: G) -> Vec<Option<StepError>>
    where
        G: Fn(&mut MjData, &MjModel) -> Option<StepError> + Sync + Send,
    {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = nthread;
            self.map_envs_sequential(f)
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let total = self.envs.len();
            if total <= 1 {
                return self.map_envs_sequential(f);
            }
            let workers = if nthread == 0 {
                std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get)
            } else {
                nthread
            }
            .min(total);
            if workers <= 1 {
                return self.map_envs_sequential(f);
            }

            let shared = self.shared_model.as_deref();
            let per_env = &self.per_env_models;
            let chunk_size = total.div_ceil(workers);
            let mut results: Vec<Option<StepError>> = vec![None; total];
            let f_ref = &f;

            std::thread::scope(|scope| {
                let mut offset = 0;
                for (data_chunk, res_chunk) in self
                    .envs
                    .chunks_mut(chunk_size)
                    .zip(results.chunks_mut(chunk_size))
                {
                    let start = offset;
                    offset += data_chunk.len();
                    scope.spawn(move || {
                        for (local_idx, (data, slot)) in
                            data_chunk.iter_mut().zip(res_chunk.iter_mut()).enumerate()
                        {
                            let env_idx = start + local_idx;
                            *slot = f_ref(data, env_model(shared, per_env, env_idx));
                        }
                    });
                }
            });
            results
        }
    }

    /// Reset environment `i` to initial state (`qpos0`, zero velocities/forces).
    pub fn reset(&mut self, i: usize) -> Option<()> {
        let Self {
            shared_model,
            per_env_models,
            envs,
        } = self;
        let data = envs.get_mut(i)?;
        let model: &MjModel = shared_model
            .as_deref()
            .or_else(|| per_env_models.get(i).map(AsRef::as_ref))?;
        mujoco::reset_data(model, data);
        Some(())
    }

    /// Reset all environments where `mask[i]` is `true`.
    pub fn reset_where(&mut self, mask: &[bool]) {
        let Self {
            shared_model,
            per_env_models,
            envs,
        } = self;
        for (i, data) in envs.iter_mut().enumerate() {
            if mask.get(i).copied().unwrap_or(false) {
                let model = env_model(shared_model.as_deref(), per_env_models, i);
                mujoco::reset_data(model, data);
            }
        }
    }

    /// Reset all environments to initial state.
    pub fn reset_all(&mut self) {
        let Self {
            shared_model,
            per_env_models,
            envs,
        } = self;
        for (i, data) in envs.iter_mut().enumerate() {
            let model = env_model(shared_model.as_deref(), per_env_models, i);
            mujoco::reset_data(model, data);
        }
    }
}

fn env_model<'a>(
    shared: Option<&'a MjModel>,
    per_env: &'a [Arc<MjModel>],
    i: usize,
) -> &'a MjModel {
    shared.unwrap_or_else(|| &per_env[i])
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct CountStack {
        calls: Arc<AtomicUsize>,
        bias: f64,
    }

    impl PerEnvStack for CountStack {
        type Error = std::io::Error;

        fn install_on(self: &Arc<Self>, model: &mut MjModel) -> Result<(), Self::Error> {
            let calls = Arc::clone(&self.calls);
            let bias = self.bias;
            model.callbacks.passive = Some(Arc::new(move |_m, _d, qfrc| {
                calls.fetch_add(1, Ordering::Relaxed);
                if let Some(slot) = qfrc.first_mut() {
                    *slot += bias;
                }
            }));
            Ok(())
        }
    }

    #[test]
    fn shared_and_per_env_batch_sim_work() {
        let model = Arc::new(crate::fixtures::pendulum_basic());
        let mut batch = BatchSim::try_new(Arc::clone(&model), 4).expect("try_new");
        assert!(!batch.is_per_env());
        assert_eq!(batch.len(), 4);
        assert!(!batch.is_empty());
        assert_eq!(batch.model().nq, 1);
        assert!(batch.model_of(3).is_some());
        assert!(batch.model_of(4).is_none());

        for (i, env) in batch.envs_mut().enumerate() {
            #[allow(clippy::cast_precision_loss)]
            {
                env.ctrl[0] = i as f64;
            }
        }
        let errs = batch.step_all_parallel(2);
        assert!(errs.iter().all(Option::is_none));
        assert!(batch.forward_all().iter().all(Option::is_none));
        assert!(!data_diverged(batch.env(0).expect("env 0")));
        assert!(batch.reset(0).is_some());
        assert!(batch.reset(99).is_none());
        batch.reset_where(&[false, true, false, true]);
        batch.reset_all();
        assert_eq!(batch.envs().count(), 4);

        // Per-env batch gives each env independent callbacks and rejects shared stack Arcs.
        let shared = Arc::new(CountStack {
            calls: Arc::new(AtomicUsize::new(0)),
            bias: 1.0,
        });
        let dup_err =
            BatchSim::try_new_per_env(2, |_| (crate::fixtures::sho_1d(), Arc::clone(&shared)));
        assert!(matches!(
            dup_err,
            Err(PerEnvError::SharedStack { env: 1, earlier: 0 })
        ));
        assert!(matches!(
            BatchSim::try_new_per_env(0, |_| (crate::fixtures::sho_1d(), Arc::clone(&shared))),
            Err(PerEnvError::NoEnvs)
        ));

        let counts: Vec<Arc<AtomicUsize>> = (0..3).map(|_| Arc::new(AtomicUsize::new(0))).collect();
        let mut per_env = BatchSim::new_per_env(3, |i| {
            #[allow(clippy::cast_precision_loss)]
            let stack = Arc::new(CountStack {
                calls: Arc::clone(&counts[i]),
                bias: (i + 1) as f64,
            });
            (crate::fixtures::sho_1d(), stack)
        });
        assert!(per_env.is_per_env());
        assert!(per_env.step_all().iter().all(Option::is_none));
        for c in &counts {
            assert_eq!(c.load(Ordering::Relaxed), 1);
        }
        assert!(per_env.env(2).expect("env 2").qvel[0] > per_env.env(0).expect("env 0").qvel[0]);
    }

    #[test]
    fn refresh_kinematics_skips_passive_callbacks() {
        let mut model = crate::fixtures::sho_1d();
        let calls = Arc::new(AtomicUsize::new(0));
        let calls_cb = Arc::clone(&calls);
        model.callbacks.passive = Some(Arc::new(move |_m, _d, _qfrc| {
            calls_cb.fetch_add(1, Ordering::Relaxed);
        }));
        let mut data = mujoco::make_data(&model);
        data.qpos[0] = 0.5;
        refresh_kinematics_and_sensors(&model, &mut data).expect("refresh");
        assert_eq!(calls.load(Ordering::Relaxed), 0);
        forward_checked(&model, &mut data).expect("forward");
        assert_eq!(calls.load(Ordering::Relaxed), 1);
        assert!(is_bad(f64::NAN));
        assert!(!is_bad(1.0));
    }

    #[test]
    fn try_from_models_and_error_paths() {
        let m1 = Arc::new(crate::fixtures::sho_1d());
        let m2 = Arc::new(crate::fixtures::ising_pair());
        assert!(matches!(
            BatchSim::try_from_models(Vec::new()),
            Err(PerEnvError::NoEnvs)
        ));
        assert!(matches!(
            BatchSim::try_from_models(vec![Arc::clone(&m1), m2]),
            Err(PerEnvError::ShapeMismatch { env: 1, .. })
        ));
        let mut ok = BatchSim::try_from_models(vec![Arc::clone(&m1), m1]).expect("ok");
        assert!(ok.step_all().iter().all(Option::is_none));

        // Invalid timestep error
        let mut bad_m = crate::fixtures::sho_1d();
        bad_m.opt.timestep = 0.0;
        let mut bad_d = mujoco::make_data(&bad_m);
        assert!(matches!(
            step_checked(&bad_m, &mut bad_d),
            Err(StepError::InvalidTimestep(_))
        ));
    }
}
