//! Batched simulation: N independent environments.
//!
//! They share one [`Model`] ([`BatchSim::new`], [`BatchSim::try_new`]) or each
//! have their own ([`BatchSim::new_per_env`], [`BatchSim::try_new_per_env`]),
//! and each has its own state (a separate [`Data`]). Stepping is parallelized
//! across CPU cores via rayon when the `parallel` feature is enabled;
//! sequential fallback when disabled.
//!
//! This is a **pure physics batching** API — it knows nothing about rewards,
//! episodes, or RL semantics. Higher-level wrappers (Gymnasium, etc.) are
//! built on top by consumers, not inside sim-core.
//!
//! # Examples
//!
//! ```ignore
//! use sim_core::batch::BatchSim;
//! use sim_core::Model;
//! use std::sync::Arc;
//!
//! let model = Arc::new(Model::n_link_pendulum(3, 1.0, 0.1));
//! let mut batch = BatchSim::new(model, 64);
//!
//! // Set controls for each environment
//! for env in batch.envs_mut() {
//!     env.ctrl.fill(0.1);
//! }
//!
//! // Step all environments (parallel when `parallel` feature is enabled)
//! let errors = batch.step_all();
//!
//! // Read results
//! for (i, env) in batch.envs().enumerate() {
//!     println!("env {i}: qpos[0] = {}", env.qpos[0]);
//! }
//!
//! // Reset failed environments
//! let failed: Vec<bool> = errors.iter().map(|e| e.is_some()).collect();
//! batch.reset_where(&failed);
//! ```

use std::fmt;
use std::sync::Arc;

use crate::forward::check::check_data_shape;
use crate::types::{Data, MakeDataError, Model, StepError};

/// Batched simulation: N independent environments.
///
/// `BatchSim` has two construction paths:
///
/// 1. **Shared-model** via [`BatchSim::try_new`] or [`BatchSim::new`] — all
///    environments share the same [`Arc<Model>`] (same `nq`, `nv`, body
///    tree, geom set). This is the right choice for deterministic-physics
///    batches (contacts, control sweeps, non-stochastic rollouts).
///
/// 2. **Per-env** via [`BatchSim::try_new_per_env`] or
///    [`BatchSim::new_per_env`] — each environment gets its own [`Model`]
///    from a factory closure, with the stack the factory pairs it with
///    installed by [`PerEnvStack::install_on`]. This is the right choice
///    for batches whose stochastic components (e.g. `LangevinThermostat` in
///    `sim-thermostat`) need per-env state to avoid cross-env noise
///    aliasing.
///
/// Each environment owns a full [`Data`] instance with its own heap
/// allocations (scratch buffers, `qacc_warmstart`, the contact and constraint
/// vectors).
/// Cross-environment parallelism comes from rayon task-level parallelism,
/// applied across independent per-environment [`Data`] instances.
///
/// # Which path was used?
///
/// [`BatchSim::model`] and [`BatchSim::step_all`] handle both paths
/// transparently. Under the shared-model path, `model()` returns the one
/// shared [`Model`]; under the per-env path, `model()` returns env 0's model
/// (its parameters and callbacks), and [`BatchSim::model_of`] returns each
/// env's. A per-env batch refuses an env whose model makes a [`Data`] of
/// other lengths than env 0's model does. For callers that need to
/// distinguish, use [`BatchSim::is_per_env`].
pub struct BatchSim {
    /// Shared-model path: populated by [`BatchSim::new`] and
    /// [`BatchSim::try_new`]; `None` on the per-env path.
    shared_model: Option<Arc<Model>>,
    /// Per-env path: one [`Model`] per env with its stack installed, by
    /// [`BatchSim::new_per_env`] and [`BatchSim::try_new_per_env`]. Empty on
    /// the shared path.
    per_env_models: Vec<Model>,
    /// One [`Data`] per env. Always populated, regardless of which
    /// construction path was used.
    envs: Vec<Data>,
}

impl BatchSim {
    /// Create a batch of `n` environments sharing the same [`Arc<Model>`]:
    /// [`Self::try_new`], panicking on its error.
    ///
    /// Use this constructor for deterministic-physics batches. For
    /// batches whose per-env stochastic components need fresh state (e.g.
    /// `LangevinThermostat` under the C-3 chassis), prefer
    /// [`BatchSim::new_per_env`].
    ///
    /// # Panics
    ///
    /// Panics where [`Model::make_data`] does, with the [`MakeDataError`]'s
    /// message, if `n > 0` and the model cannot make a [`Data`].
    #[must_use]
    pub fn new(model: Arc<Model>, n: usize) -> Self {
        let envs = (0..n).map(|_| model.make_data()).collect();
        Self {
            shared_model: Some(model),
            per_env_models: Vec::new(),
            envs,
        }
    }

    /// Create a batch of `n` environments sharing the same [`Arc<Model>`].
    /// Each env is initialized via [`Model::try_make_data()`] (qpos = qpos0,
    /// qvel = 0, time = 0).
    ///
    /// An empty batch (`n == 0`) makes no [`Data`], so it checks nothing.
    ///
    /// # Errors
    ///
    /// The first env's [`MakeDataError`] when the model cannot make a
    /// [`Data`].
    pub fn try_new(model: Arc<Model>, n: usize) -> Result<Self, MakeDataError> {
        let envs = (0..n)
            .map(|_| model.try_make_data())
            .collect::<Result<_, _>>()?;
        Ok(Self {
            shared_model: Some(model),
            per_env_models: Vec::new(),
            envs,
        })
    }

    /// Create a batch of `n` environments, each with its own [`Model`]:
    /// [`Self::try_new_per_env`], panicking on its error.
    ///
    /// # Panics
    ///
    /// On any [`PerEnvError`], with the message
    /// `"BatchSim::new_per_env: {error}"`.
    #[must_use]
    // The documented panic: `try_new_per_env` is the non-panicking form.
    #[allow(clippy::panic)]
    pub fn new_per_env<S, F>(n: usize, factory: F) -> Self
    where
        S: PerEnvStack,
        F: FnMut(usize) -> (Model, Arc<S>),
    {
        Self::try_new_per_env(n, factory).unwrap_or_else(|e| panic!("BatchSim::new_per_env: {e}"))
    }

    /// Create a batch of `n` environments, each with its own [`Model`].
    ///
    /// For each env `i` in order, `factory(i)` returns the env's model and
    /// the stack to install on it; the batch installs it with
    /// [`PerEnvStack::install_on`] and makes the env's [`Data`] with
    /// [`Model::try_make_data`]. The batch holds the models, not the
    /// stacks: a caller that needs a stack later (e.g. to call
    /// `disable_stochastic` on one env) keeps its own `Arc` from inside the
    /// factory.
    ///
    /// Use this constructor when the batch needs per-env stochastic
    /// components (e.g. `LangevinThermostat` under C-3). For
    /// deterministic-physics batches or any case where all envs share
    /// the same callback-free `Model`, prefer [`BatchSim::new`].
    ///
    /// # Errors
    ///
    /// The first refusal, checked env by env in this order:
    /// - [`PerEnvError::NoEnvs`] if `n == 0`;
    /// - [`PerEnvError::SharedStack`] if `factory` returns, for env `i`, the
    ///   stack (the same `Arc`) it returned for an earlier env;
    /// - [`PerEnvError::Install`] if the stack refuses its model;
    /// - [`PerEnvError::MakeData`] if the model cannot make a [`Data`];
    /// - [`PerEnvError::ShapeMismatch`] if the env's [`Data`] has another
    ///   length than env 0's model needs in an array [`Data::step`] checks
    ///   before stepping.
    pub fn try_new_per_env<S, F>(n: usize, mut factory: F) -> Result<Self, PerEnvError<S::Error>>
    where
        S: PerEnvStack,
        F: FnMut(usize) -> (Model, Arc<S>),
    {
        if n == 0 {
            return Err(PerEnvError::NoEnvs);
        }
        let mut models: Vec<Model> = Vec::with_capacity(n);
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
            let data = model
                .try_make_data()
                .map_err(|source| PerEnvError::MakeData { env, source })?;
            if let Err(StepError::DataShapeMismatch {
                field,
                expected,
                actual,
            }) = check_data_shape(models.first().unwrap_or(&model), &data)
            {
                return Err(PerEnvError::ShapeMismatch {
                    env,
                    field,
                    expected,
                    actual,
                });
            }
            models.push(model);
            stacks.push(stack);
            envs.push(data);
        }
        Ok(Self {
            shared_model: None,
            per_env_models: models,
            envs,
        })
    }

    /// `true` if this batch was constructed via [`BatchSim::try_new_per_env`]
    /// or [`BatchSim::new_per_env`]; `false` if via [`BatchSim::try_new`] or
    /// [`BatchSim::new`].
    #[must_use]
    pub fn is_per_env(&self) -> bool {
        self.shared_model.is_none()
    }

    /// Number of environments.
    #[must_use]
    pub fn len(&self) -> usize {
        self.envs.len()
    }

    /// Whether the batch is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.envs.is_empty()
    }

    /// Reference to a representative [`Model`] for this batch.
    ///
    /// Under the shared-model path ([`BatchSim::new`],
    /// [`BatchSim::try_new`]), this returns the one shared [`Model`]. Under
    /// the per-env path ([`BatchSim::new_per_env`],
    /// [`BatchSim::try_new_per_env`]), this returns env 0's
    /// model: its parameters and callbacks are env 0's, and the batch
    /// checked that every env's [`Data`] has the lengths it needs.
    /// [`BatchSim::model_of`] returns each env's own.
    #[must_use]
    pub fn model(&self) -> &Model {
        match &self.shared_model {
            Some(m) => m,
            None => &self.per_env_models[0],
        }
    }

    /// The [`Model`] environment `i` steps with: the shared model, or env
    /// `i`'s own on the per-env path.
    ///
    /// Returns `None` if `i >= len()`.
    #[must_use]
    pub fn model_of(&self, i: usize) -> Option<&Model> {
        if i >= self.envs.len() {
            return None;
        }
        Some(env_model(
            self.shared_model.as_deref(),
            &self.per_env_models,
            i,
        ))
    }

    // ==================== Environment Access ====================

    /// Immutable access to environment `i`.
    ///
    /// Returns `None` if `i >= len()`.
    #[must_use]
    pub fn env(&self, i: usize) -> Option<&Data> {
        self.envs.get(i)
    }

    /// Mutable access to environment `i`.
    ///
    /// Use this to set `ctrl`, `qfrc_applied`, `xfrc_applied`, or
    /// any other input field before calling [`step_all()`](Self::step_all).
    ///
    /// Returns `None` if `i >= len()`.
    pub fn env_mut(&mut self, i: usize) -> Option<&mut Data> {
        self.envs.get_mut(i)
    }

    /// Iterator over all environments (immutable).
    #[must_use]
    pub fn envs(&self) -> impl ExactSizeIterator<Item = &Data> {
        self.envs.iter()
    }

    /// Iterator over all environments (mutable).
    ///
    /// Primary mechanism for setting per-env controls before
    /// [`step_all()`](Self::step_all).
    pub fn envs_mut(&mut self) -> impl ExactSizeIterator<Item = &mut Data> {
        self.envs.iter_mut()
    }

    // ==================== Stepping ====================

    /// Step all environments by one timestep.
    ///
    /// Returns per-environment errors. `None` = success, `Some(e)` = that
    /// environment's step failed. NaN/divergence triggers auto-reset (§41 S8)
    /// — use `data.divergence_detected()` to check. Only the errors
    /// [`Data::step`] returns (`CholeskyFailed`, `LuSingular`,
    /// `InvalidTimestep`, `DataShapeMismatch`, `TendonEqualityWithSleep`,
    /// `FlexEqualityWithSleep`, `UnsupportedInverseDiscrete`, `InvalidCondim`,
    /// `UndefinedContactFrame`, `ConstraintWithoutTree`,
    /// `SleepingTreeInIsland`) return `Some`.
    ///
    /// When the `parallel` feature is enabled, environments are stepped in
    /// parallel via rayon `par_iter_mut`. When disabled, environments are
    /// stepped sequentially (identical results, useful for debugging).
    ///
    /// # Determinism
    ///
    /// Output is independent of thread count and scheduling order while each
    /// environment's step is a function of its own [`Data`] and its model.
    /// Callbacks that share mutable state across environments break that: a
    /// thermostat stack on a shared model draws its noise from one step
    /// counter, so which environment draws which step follows the order of
    /// the calls (sim-thermostat's `langevin.rs` module docs); give each
    /// environment its own stack ([`BatchSim::new_per_env`]).
    pub fn step_all(&mut self) -> Vec<Option<StepError>> {
        self.map_envs(|data, model| data.step(model).err())
    }

    /// Run [`Data::forward`] on every environment.
    ///
    /// Returns per-environment errors, as [`step_all()`](Self::step_all)
    /// does, and runs the environments the same way: in parallel under the
    /// `parallel` feature, sequentially without it.
    ///
    /// # Determinism
    ///
    /// As [`step_all()`](Self::step_all).
    pub fn forward_all(&mut self) -> Vec<Option<StepError>> {
        self.map_envs(|data, model| data.forward(model).err())
    }

    /// Run `f` on every environment with its model, in parallel under the
    /// `parallel` feature, and collect what it returns.
    fn map_envs<G>(&mut self, f: G) -> Vec<Option<StepError>>
    where
        G: Fn(&mut Data, &Model) -> Option<StepError> + Sync + Send,
    {
        // Disjoint field borrows: the models are read while `envs` is
        // borrowed mutably, and each env pairs with its own model.
        let shared = self.shared_model.as_deref();
        let per_env = &self.per_env_models;
        #[cfg(feature = "parallel")]
        {
            use rayon::iter::{
                IndexedParallelIterator, IntoParallelRefMutIterator, ParallelIterator,
            };
            self.envs
                .par_iter_mut()
                .enumerate()
                .map(|(i, data)| f(data, env_model(shared, per_env, i)))
                .collect()
        }

        #[cfg(not(feature = "parallel"))]
        {
            self.envs
                .iter_mut()
                .enumerate()
                .map(|(i, data)| f(data, env_model(shared, per_env, i)))
                .collect()
        }
    }

    // ==================== Reset ====================

    /// Reset environment `i` to initial state via [`Data::reset()`], which
    /// also zeroes `qfrc_applied` and `xfrc_applied`.
    ///
    /// Returns `None` if `i >= len()`.
    ///
    /// # Panics
    ///
    /// Where [`Data::reset`] does, on the [`ResetError`](crate::ResetError) [`Data::try_reset`]
    /// returns: the model's history buffers cannot be initialised, or a tree
    /// that starts asleep cannot sleep.
    pub fn reset(&mut self, i: usize) -> Option<()> {
        // Destructure into disjoint field borrows so the model
        // reference (from `shared_model` or `per_env_models`) and the
        // `&mut Data` (from `envs`) can coexist.
        let Self {
            shared_model,
            per_env_models,
            envs,
        } = self;
        let data = envs.get_mut(i)?;
        let model: &Model = match shared_model {
            Some(m) => m,
            None => per_env_models.get(i)?,
        };
        data.reset(model);
        Some(())
    }

    /// Reset all environments where `mask[i]` is true.
    ///
    /// Environments where `mask[i]` is false are untouched.
    /// If `mask.len() < len()`, unaddressed environments are untouched.
    /// If `mask.len() > len()`, excess entries are ignored.
    ///
    /// # Panics
    ///
    /// Where [`Data::reset`] does, on the [`ResetError`](crate::ResetError) [`Data::try_reset`]
    /// returns: the model's history buffers cannot be initialised, or a tree
    /// that starts asleep cannot sleep.
    pub fn reset_where(&mut self, mask: &[bool]) {
        let Self {
            shared_model,
            per_env_models,
            envs,
        } = self;
        for (i, data) in envs.iter_mut().enumerate() {
            if !mask.get(i).copied().unwrap_or(false) {
                continue;
            }
            let model: &Model = match shared_model {
                Some(m) => m,
                None => &per_env_models[i],
            };
            data.reset(model);
        }
    }

    /// Reset all environments to initial state.
    ///
    /// # Panics
    ///
    /// Where [`Data::reset`] does, on the [`ResetError`](crate::ResetError) [`Data::try_reset`]
    /// returns: the model's history buffers cannot be initialised, or a tree
    /// that starts asleep cannot sleep.
    pub fn reset_all(&mut self) {
        let Self {
            shared_model,
            per_env_models,
            envs,
        } = self;
        for (i, data) in envs.iter_mut().enumerate() {
            let model: &Model = match shared_model {
                Some(m) => m,
                None => &per_env_models[i],
            };
            data.reset(model);
        }
    }
}

/// The model env `i` steps with: the shared model if there is one, else
/// env `i`'s own.
fn env_model<'a>(shared: Option<&'a Model>, per_env: &'a [Model], i: usize) -> &'a Model {
    match shared {
        Some(model) => model,
        None => &per_env[i],
    }
}

/// A stack of callbacks [`BatchSim::try_new_per_env`] installs on each env's
/// own [`Model`].
///
/// The trait lives in `sim-core::batch` (rather than in the thermostat
/// crate) so that `sim-core` owns the contract without taking a reverse
/// dependency on `sim-thermostat`. Implementors live in downstream
/// crates — today, `sim-thermostat` implements it for `PassiveStack`.
pub trait PerEnvStack: Send + Sync + 'static {
    /// Why [`install_on`](Self::install_on) refuses a model.
    type Error: std::error::Error + Send + Sync + 'static;

    /// Install this stack's callbacks on `model`.
    ///
    /// # Errors
    ///
    /// The stack's refusal of `model`, which then must be left unchanged.
    fn install_on(self: &Arc<Self>, model: &mut Model) -> Result<(), Self::Error>;
}

/// Why [`BatchSim::try_new_per_env`] cannot build a batch. `E` is the
/// stack's [`PerEnvStack::Error`].
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum PerEnvError<E> {
    /// A per-env batch was asked for zero envs.
    NoEnvs,
    /// The factory returned, for `env`, the stack it returned for `earlier`;
    /// each env needs its own.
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
    /// `env`'s model cannot make a [`Data`] ([`Model::try_make_data`]).
    MakeData {
        /// The env whose model was refused.
        env: usize,
        /// Why.
        source: MakeDataError,
    },
    /// `env`'s [`Data`] has another length than env 0's model needs in an
    /// array [`Data::step`] checks.
    ShapeMismatch {
        /// The env whose model differs.
        env: usize,
        /// The `Data` field (`"qpos"`).
        field: &'static str,
        /// The length env 0's model needs.
        expected: usize,
        /// The length env `env`'s model gives it.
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
            _ => None,
        }
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::similar_names,
    clippy::cast_precision_loss,
    clippy::needless_range_loop
)]
mod tests {
    use super::*;
    use crate::types::enums::ENABLE_ENERGY;
    use nalgebra::DVector;

    fn pendulum_model() -> Model {
        let mut model = Model::n_link_pendulum(2, 1.0, 0.1);
        model.enableflags |= ENABLE_ENERGY;
        model
    }

    // ==================== Construction ====================

    #[test]
    fn new_creates_n_environments() {
        let model = Arc::new(pendulum_model());
        let batch = BatchSim::new(Arc::clone(&model), 8);
        assert_eq!(batch.len(), 8);
        assert!(!batch.is_empty());
    }

    #[test]
    fn new_zero_environments() {
        let model = Arc::new(pendulum_model());
        let batch = BatchSim::new(model, 0);
        assert_eq!(batch.len(), 0);
        assert!(batch.is_empty());
    }

    #[test]
    fn envs_initialized_from_make_data() {
        let model = Arc::new(pendulum_model());
        let batch = BatchSim::new(Arc::clone(&model), 4);
        let fresh = model.make_data();
        for env in batch.envs() {
            assert_eq!(env.qpos, fresh.qpos);
            assert_eq!(env.qvel, fresh.qvel);
            assert_eq!(env.time, 0.0);
        }
    }

    // ==================== Environment Access ====================

    #[test]
    fn env_returns_none_out_of_bounds() {
        let model = Arc::new(pendulum_model());
        let batch = BatchSim::new(model, 3);
        assert!(batch.env(0).is_some());
        assert!(batch.env(2).is_some());
        assert!(batch.env(3).is_none());
        assert!(batch.env(usize::MAX).is_none());
    }

    #[test]
    fn env_mut_returns_none_out_of_bounds() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(model, 3);
        assert!(batch.env_mut(0).is_some());
        assert!(batch.env_mut(2).is_some());
        assert!(batch.env_mut(3).is_none());
    }

    #[test]
    fn envs_iterator_exact_size() {
        let model = Arc::new(pendulum_model());
        let batch = BatchSim::new(model, 5);
        let iter = batch.envs();
        assert_eq!(iter.len(), 5);
        assert_eq!(iter.count(), 5);
    }

    #[test]
    fn envs_mut_can_set_ctrl() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 4);
        for (i, env) in batch.envs_mut().enumerate() {
            if model.nu > 0 {
                env.ctrl[0] = i as f64;
            }
        }
        // No actuators on n_link_pendulum, but the iteration works
        assert_eq!(batch.len(), 4);
    }

    #[test]
    fn model_accessor() {
        let model = Arc::new(pendulum_model());
        let batch = BatchSim::new(Arc::clone(&model), 2);
        assert_eq!(batch.model().nq, model.nq);
        assert_eq!(batch.model().nv, model.nv);
    }

    // ==================== Stepping ====================

    /// Acceptance criterion 1: Bit-exact determinism.
    /// Batched stepping produces identical results to sequential stepping.
    #[test]
    fn step_all_matches_sequential() {
        let model = Arc::new(pendulum_model());
        let n = 4;

        // Set up distinct initial states
        let mut batch = BatchSim::new(Arc::clone(&model), n);
        let mut sequential: Vec<Data> = (0..n).map(|_| model.make_data()).collect();

        for i in 0..n {
            let angle = (i as f64 + 1.0) * 0.3;
            batch.env_mut(i).unwrap().qpos[0] = angle;
            sequential[i].qpos[0] = angle;
        }

        // Step both 10 times
        for _ in 0..10 {
            let _errors = batch.step_all();
            for data in &mut sequential {
                data.step(&model).unwrap();
            }
        }

        // Compare all fields
        for i in 0..n {
            let batch_env = batch.env(i).unwrap();
            let seq_env = &sequential[i];
            assert_eq!(batch_env.qpos, seq_env.qpos, "env {i} qpos mismatch");
            assert_eq!(batch_env.qvel, seq_env.qvel, "env {i} qvel mismatch");
            assert_eq!(batch_env.qacc, seq_env.qacc, "env {i} qacc mismatch");
            assert_eq!(batch_env.time, seq_env.time, "env {i} time mismatch");
            assert_eq!(
                batch_env.sensordata, seq_env.sensordata,
                "env {i} sensordata mismatch"
            );
            assert_eq!(
                batch_env.energy_kinetic, seq_env.energy_kinetic,
                "env {i} energy_kinetic mismatch"
            );
            assert_eq!(
                batch_env.energy_potential, seq_env.energy_potential,
                "env {i} energy_potential mismatch"
            );
        }
    }

    /// Acceptance criterion 2: Error isolation.
    /// A StepError in one env does not affect others.
    #[test]
    fn nan_auto_reset_isolation() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 4);

        // Give env 0 a valid initial state, env 1 a NaN
        batch.env_mut(0).unwrap().qpos[0] = 0.5;
        batch.env_mut(1).unwrap().qpos[0] = f64::NAN;
        batch.env_mut(2).unwrap().qpos[0] = 0.7;
        batch.env_mut(3).unwrap().qpos[0] = 0.9;

        let errors = batch.step_all();

        // All envs succeed — NaN env auto-resets (§41 S8).
        for (i, e) in errors.iter().enumerate() {
            assert!(e.is_none(), "env {i} should succeed (got {e:?})");
        }

        // Env 1 should have detected divergence (auto-reset happened).
        assert!(
            batch.env(1).unwrap().divergence_detected(),
            "env 1 should auto-reset on NaN"
        );

        // Healthy envs should have advanced
        assert!(batch.env(0).unwrap().time > 0.0);
        assert!(batch.env(2).unwrap().time > 0.0);
        assert!(batch.env(3).unwrap().time > 0.0);
    }

    /// Acceptance criterion 3: Auto-reset on NaN.
    /// After §41 S8, NaN triggers auto-reset — second step succeeds from reset state.
    #[test]
    fn auto_reset_on_nan() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 2);

        // Inject NaN into env 0
        batch.env_mut(0).unwrap().qpos[0] = f64::NAN;
        batch.env_mut(1).unwrap().qpos[0] = 0.5;

        // First step — auto-resets env 0
        let errors1 = batch.step_all();
        assert!(errors1[0].is_none(), "env 0 should auto-reset, not error");
        assert!(errors1[1].is_none());
        assert!(
            batch.env(0).unwrap().divergence_detected(),
            "env 0 should have divergence flag set"
        );

        // Second step — env 0 runs from reset state, succeeds
        let errors2 = batch.step_all();
        assert!(
            errors2[0].is_none(),
            "env 0 should succeed from reset state"
        );
        assert!(errors2[1].is_none(), "env 1 should still succeed");
    }

    // ==================== Reset ====================

    /// Acceptance criterion 4: Reset correctness.
    #[test]
    fn reset_single_env() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 3);

        // Step all envs forward
        for env in batch.envs_mut() {
            env.qpos[0] = 1.0;
        }
        let _errors = batch.step_all();

        // All envs should have advanced
        assert!(batch.env(0).unwrap().time > 0.0);
        assert!(batch.env(1).unwrap().time > 0.0);
        assert!(batch.env(2).unwrap().time > 0.0);

        // Reset only env 1
        assert!(batch.reset(1).is_some());
        assert_eq!(batch.env(1).unwrap().time, 0.0);
        assert_eq!(batch.env(1).unwrap().qpos, model.qpos0);

        // Envs 0 and 2 should be untouched
        assert!(batch.env(0).unwrap().time > 0.0);
        assert!(batch.env(2).unwrap().time > 0.0);
    }

    #[test]
    fn reset_out_of_bounds_returns_none() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(model, 2);
        assert!(batch.reset(2).is_none());
        assert!(batch.reset(usize::MAX).is_none());
    }

    #[test]
    fn reset_where_selective() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 4);

        // Advance all envs
        for env in batch.envs_mut() {
            env.qpos[0] = 1.0;
        }
        let _errors = batch.step_all();

        // Reset envs 0 and 2 only
        batch.reset_where(&[true, false, true, false]);

        assert_eq!(batch.env(0).unwrap().time, 0.0, "env 0 should be reset");
        assert!(
            batch.env(1).unwrap().time > 0.0,
            "env 1 should NOT be reset"
        );
        assert_eq!(batch.env(2).unwrap().time, 0.0, "env 2 should be reset");
        assert!(
            batch.env(3).unwrap().time > 0.0,
            "env 3 should NOT be reset"
        );
    }

    #[test]
    fn reset_where_short_mask() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 4);

        for env in batch.envs_mut() {
            env.qpos[0] = 1.0;
        }
        let _errors = batch.step_all();

        // Mask shorter than env count — unaddressed envs untouched
        batch.reset_where(&[true]);

        assert_eq!(batch.env(0).unwrap().time, 0.0);
        assert!(batch.env(1).unwrap().time > 0.0);
        assert!(batch.env(2).unwrap().time > 0.0);
        assert!(batch.env(3).unwrap().time > 0.0);
    }

    #[test]
    fn reset_where_long_mask() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 2);

        for env in batch.envs_mut() {
            env.qpos[0] = 1.0;
        }
        let _errors = batch.step_all();

        // Mask longer than env count — excess entries ignored
        batch.reset_where(&[false, true, true, true, true]);

        assert!(batch.env(0).unwrap().time > 0.0);
        assert_eq!(batch.env(1).unwrap().time, 0.0);
    }

    #[test]
    fn reset_all_resets_everything() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 4);

        for env in batch.envs_mut() {
            env.qpos[0] = 1.0;
        }
        let _errors = batch.step_all();

        batch.reset_all();

        for (i, env) in batch.envs().enumerate() {
            assert_eq!(env.time, 0.0, "env {i} should be reset");
            assert_eq!(env.qpos, model.qpos0, "env {i} qpos should match qpos0");
        }
    }

    // ==================== Edge Cases ====================

    #[test]
    fn step_all_empty_batch() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(model, 0);
        let errors = batch.step_all();
        assert!(errors.is_empty());
    }

    #[test]
    fn step_all_single_env() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 1);
        batch.env_mut(0).unwrap().qpos[0] = 0.5;

        let errors = batch.step_all();
        assert_eq!(errors.len(), 1);
        assert!(errors[0].is_none());
        assert!(batch.env(0).unwrap().time > 0.0);
    }

    #[test]
    fn reset_where_empty_mask() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(Arc::clone(&model), 3);

        for env in batch.envs_mut() {
            env.qpos[0] = 1.0;
        }
        let _errors = batch.step_all();

        // Empty mask — nothing is reset
        batch.reset_where(&[]);

        for env in batch.envs() {
            assert!(env.time > 0.0, "no env should be reset");
        }
    }

    #[test]
    fn reset_all_empty_batch() {
        let model = Arc::new(pendulum_model());
        let mut batch = BatchSim::new(model, 0);
        batch.reset_all(); // Should not panic
    }

    /// `reset` zeroes the applied forces, as [`Data::reset`] does.
    #[test]
    fn batch_reset_zeroes_applied_forces() {
        let mut batch = BatchSim::new(Arc::new(pendulum_model()), 2);
        for env in batch.envs_mut() {
            env.qfrc_applied.fill(1.5);
            env.xfrc_applied[1] = crate::BodyWrench::new(
                nalgebra::Vector3::new(1.0, 2.0, 3.0),
                nalgebra::Vector3::new(4.0, 5.0, 6.0),
            );
        }
        batch.step_all();
        batch.reset(0).unwrap();
        let env = batch.env(0).unwrap();
        assert!(env.qfrc_applied.iter().all(|&x| x == 0.0));
        assert!(
            env.xfrc_applied
                .iter()
                .all(|w| *w == crate::BodyWrench::default())
        );
        let untouched = batch.env(1).unwrap();
        assert_eq!(untouched.qfrc_applied[0], 1.5, "env 1 was not reset");
    }

    // ==================== Per-env ====================

    /// A stack that installs a passive callback, or refuses a model whose
    /// `nv` is not `nv`, leaving it unchanged.
    struct TestStack {
        nv: Option<usize>,
    }

    fn stack(nv: Option<usize>) -> Arc<TestStack> {
        Arc::new(TestStack { nv })
    }

    #[derive(Debug, Clone, PartialEq)]
    struct Refused(usize);

    impl fmt::Display for Refused {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(f, "nv {} refused", self.0)
        }
    }

    impl std::error::Error for Refused {}

    impl PerEnvStack for TestStack {
        type Error = Refused;

        fn install_on(self: &Arc<Self>, model: &mut Model) -> Result<(), Refused> {
            if self.nv.is_some_and(|nv| nv != model.nv) {
                return Err(Refused(model.nv));
            }
            model.set_passive_callback(|_, _| {});
            Ok(())
        }
    }

    /// A pendulum of `links` links, with link length `length`.
    fn chain(links: usize, length: f64) -> Model {
        Model::n_link_pendulum(links, length, 0.1)
    }

    #[test]
    fn per_env_batch_refuses_models_of_different_shapes() {
        assert_eq!(
            BatchSim::try_new_per_env(0, |_| (chain(2, 1.0), stack(None))).err(),
            Some(PerEnvError::NoEnvs)
        );
        let err = BatchSim::try_new_per_env(3, |i| (chain(2 + i / 2, 1.0), stack(None)));
        assert_eq!(
            err.err(),
            Some(PerEnvError::ShapeMismatch {
                env: 2,
                field: "qpos",
                expected: 2,
                actual: 3,
            })
        );
        let batch = BatchSim::try_new_per_env(3, |_| (chain(2, 1.0), stack(None))).unwrap();
        assert_eq!(batch.len(), 3);
        assert!(batch.is_per_env());
        assert!((0..3).all(|i| batch.model_of(i).unwrap().cb_passive.is_some()));
    }

    #[test]
    fn per_env_batch_refuses_a_shared_stack_and_an_install_refusal() {
        let shared = stack(None);
        let err = BatchSim::try_new_per_env(3, |_| (chain(2, 1.0), Arc::clone(&shared)));
        assert_eq!(
            err.err(),
            Some(PerEnvError::SharedStack { env: 1, earlier: 0 })
        );
        let err = BatchSim::try_new_per_env(2, |i| (chain(2 + i, 1.0), stack(Some(2))));
        assert_eq!(
            err.err(),
            Some(PerEnvError::Install {
                env: 1,
                source: Refused(3)
            })
        );
    }

    #[test]
    fn per_env_batch_returns_the_make_data_refusal() {
        let err = BatchSim::try_new_per_env(2, |i| {
            let mut model = chain(2, 1.0);
            if i == 1 {
                model.jnt_limited[0] = true;
                model.jnt_range[0] = (1.0, -1.0);
            }
            (model, stack(None))
        });
        assert!(
            matches!(
                err,
                Err(PerEnvError::MakeData {
                    env: 1,
                    source: MakeDataError::Range(_)
                })
            ),
            "{:?}",
            err.err()
        );
    }

    #[test]
    #[should_panic(expected = "BatchSim::new_per_env: env 1: nv 3 refused")]
    fn new_per_env_panics_on_a_refused_model() {
        let _batch = BatchSim::new_per_env(2, |i| (chain(2 + i, 1.0), stack(Some(2))));
    }

    #[test]
    fn try_new_returns_the_make_data_refusal() {
        let mut model = chain(2, 1.0);
        model.jnt_limited[0] = true;
        model.jnt_range[0] = (1.0, -1.0);
        let model = Arc::new(model);
        assert!(matches!(
            BatchSim::try_new(Arc::clone(&model), 2),
            Err(MakeDataError::Range(_))
        ));
        assert_eq!(BatchSim::try_new(model, 0).unwrap().len(), 0);
        assert_eq!(
            BatchSim::try_new(Arc::new(chain(2, 1.0)), 3).unwrap().len(),
            3
        );
    }

    #[test]
    #[should_panic(expected = "jnt_range[0] is not a valid range")]
    fn new_panics_with_the_make_data_refusal() {
        let mut model = chain(2, 1.0);
        model.jnt_limited[0] = true;
        model.jnt_range[0] = (1.0, -1.0);
        let _batch = BatchSim::new(Arc::new(model), 1);
    }

    #[test]
    fn model_of_returns_each_envs_model_and_forward_all_runs() {
        let lengths = [0.5, 1.0, 1.5];
        let mut batch =
            BatchSim::try_new_per_env(3, |i| (chain(2, lengths[i]), stack(None))).unwrap();
        for (i, env) in batch.envs_mut().enumerate() {
            env.qpos[0] = 0.1 * (i as f64 + 1.0);
        }
        assert!(batch.forward_all().iter().all(Option::is_none));
        for (i, &length) in lengths.iter().enumerate() {
            let model = batch.model_of(i).unwrap();
            assert_eq!(model.body_pos[2].z, -length, "env {i}'s own model");
            let mut alone = model.make_data();
            alone.qpos[0] = 0.1 * (i as f64 + 1.0);
            alone.forward(model).unwrap();
            let env = batch.env(i).unwrap();
            assert_eq!(env.qacc, alone.qacc, "env {i}: forward_all = forward");
            assert_eq!(env.time, 0.0, "forward_all does not step");
        }
        assert!(batch.model_of(3).is_none());
        assert!(std::ptr::eq(batch.model(), batch.model_of(0).unwrap()));

        let shared = Arc::new(chain(2, 1.0));
        let batch = BatchSim::new(Arc::clone(&shared), 2);
        assert!(std::ptr::eq(batch.model_of(1).unwrap(), shared.as_ref()));
        assert!(batch.model_of(2).is_none());
    }

    /// `forward_all` and `step_all` return each environment's error and run
    /// the others: env 1, its `qpos` resized, refuses with
    /// `DataShapeMismatch` and is left as it was.
    #[test]
    fn forward_all_and_step_all_return_each_envs_error() {
        let mut batch = BatchSim::new(Arc::new(chain(2, 1.0)), 3);
        let nq = batch.model().nq;
        batch.env_mut(1).unwrap().qpos = DVector::zeros(nq + 1);
        let refused = StepError::DataShapeMismatch {
            field: "qpos",
            expected: nq,
            actual: nq + 1,
        };
        assert_eq!(batch.forward_all(), vec![None, Some(refused), None]);
        assert_eq!(batch.step_all(), vec![None, Some(refused), None]);
        let dt = batch.model().timestep;
        for (i, time) in [dt, 0.0, dt].into_iter().enumerate() {
            assert_eq!(batch.env(i).unwrap().time, time, "env {i}");
        }
    }
}
