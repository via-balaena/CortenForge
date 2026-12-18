//! Built-in default [`DesignOptimizer`] implementations:
//!
//! - [`AdamDesignOptimizer`] — gradient-based Adam descent with box clamping
//!   and feasibility backtracking (for differentiable [`CoDesignProblem`](super::CoDesignProblem)s and
//!   [`FiniteDiffProblem`](super::FiniteDiffProblem)).
//! - [`FdGradientDescent`] — derivative-free batched central finite-difference
//!   descent (`needs_gradient() == false`), proposing the full `1 + 2d` stencil
//!   in one [`DesignOptimizer::ask`] batch so callers can evaluate perturbations
//!   in parallel, with automatic one-sided boundary stencils and 1-point
//!   feasibility backtracking.

use std::fmt;

use serde::{Deserialize, Serialize};

use crate::optimizer::{Adam, Optimizer, deserialize_grad_norm, serialize_grad_norm};

use super::{CandidateEvaluation, DesignOptimizer, OptConfig, OptError, ProblemSpec};

fn validate_adam_hyperparams(
    lr: f64,
    beta1: f64,
    beta2: f64,
    eps: f64,
    max_grad_norm: f64,
) -> Result<(), OptError> {
    if !lr.is_finite() || lr <= 0.0 {
        return Err(OptError::InvalidConfig {
            message: format!("lr must be finite and > 0, got {lr}"),
        });
    }
    if !beta1.is_finite() || !(0.0..1.0).contains(&beta1) {
        return Err(OptError::InvalidConfig {
            message: format!("beta1 must be finite in [0, 1), got {beta1}"),
        });
    }
    if !beta2.is_finite() || !(0.0..1.0).contains(&beta2) {
        return Err(OptError::InvalidConfig {
            message: format!("beta2 must be finite in [0, 1), got {beta2}"),
        });
    }
    if !eps.is_finite() || eps <= 0.0 {
        return Err(OptError::InvalidConfig {
            message: format!("eps must be finite and > 0, got {eps}"),
        });
    }
    if max_grad_norm.is_nan() || max_grad_norm <= 0.0 {
        return Err(OptError::InvalidConfig {
            message: format!("max_grad_norm must be > 0 (or +inf), got {max_grad_norm}"),
        });
    }
    Ok(())
}

// =============================================================================
// Built-in 1: AdamDesignOptimizer (gradient-based)
// =============================================================================

/// Hyperparameters for [`AdamDesignOptimizer`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
#[non_exhaustive]
pub struct AdamConfig {
    /// Adam learning rate (default `1e-2`).
    pub lr: f64,
    /// First-moment exponential decay rate (default `0.9`).
    pub beta1: f64,
    /// Second-moment exponential decay rate (default `0.999`).
    pub beta2: f64,
    /// Numerical stability constant `ε` (default `1e-8`).
    pub eps: f64,
    /// Maximum L2 gradient norm before clipping (`f64::INFINITY` disables clipping).
    #[serde(
        serialize_with = "serialize_grad_norm",
        deserialize_with = "deserialize_grad_norm"
    )]
    pub max_grad_norm: f64,
    /// When `true` (default), backtrack toward the last feasible iterate if a
    /// proposed step returns `Err(InfeasibleDesign)`.
    pub reject_infeasible: bool,
    /// Maximum step-halving retries before terminating when backtracking out of
    /// an infeasible region (default `16`).
    pub max_backtrack_halvings: usize,
}

impl Default for AdamConfig {
    fn default() -> Self {
        Self {
            lr: 1.0e-2,
            beta1: 0.9,
            beta2: 0.999,
            eps: 1.0e-8,
            max_grad_norm: f64::INFINITY,
            reject_infeasible: true,
            max_backtrack_halvings: 16,
        }
    }
}

impl AdamConfig {
    /// Set [`Self::lr`].
    #[must_use]
    pub const fn with_lr(mut self, lr: f64) -> Self {
        self.lr = lr;
        self
    }

    /// Set [`Self::beta1`] and [`Self::beta2`].
    #[must_use]
    pub const fn with_betas(mut self, beta1: f64, beta2: f64) -> Self {
        self.beta1 = beta1;
        self.beta2 = beta2;
        self
    }

    /// Set [`Self::eps`].
    #[must_use]
    pub const fn with_eps(mut self, eps: f64) -> Self {
        self.eps = eps;
        self
    }

    /// Set [`Self::max_grad_norm`].
    #[must_use]
    pub const fn with_max_grad_norm(mut self, max_grad_norm: f64) -> Self {
        self.max_grad_norm = max_grad_norm;
        self
    }

    /// Set [`Self::reject_infeasible`].
    #[must_use]
    pub const fn with_reject_infeasible(mut self, reject_infeasible: bool) -> Self {
        self.reject_infeasible = reject_infeasible;
        self
    }

    /// Set [`Self::max_backtrack_halvings`].
    #[must_use]
    pub const fn with_max_backtrack_halvings(mut self, max_backtrack_halvings: usize) -> Self {
        self.max_backtrack_halvings = max_backtrack_halvings;
        self
    }

    /// Validate all Adam hyperparameters.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] if any hyperparameter is out of range.
    pub fn validate(&self) -> Result<(), OptError> {
        validate_adam_hyperparams(
            self.lr,
            self.beta1,
            self.beta2,
            self.eps,
            self.max_grad_norm,
        )
    }
}

impl From<OptConfig> for AdamConfig {
    fn from(cfg: OptConfig) -> Self {
        Self {
            lr: cfg.lr,
            eps: cfg.eps,
            reject_infeasible: cfg.reject_infeasible,
            ..Self::default()
        }
    }
}

struct AdamState {
    spec: ProblemSpec,
    opt: Adam,
    next_candidate: Option<Vec<f64>>,
    pending: bool,
    last_feasible: Option<Vec<f64>>,
    full_step_target: Option<Vec<f64>>,
    backtrack_count: usize,
    backtrack_alpha: f64,
}

/// Built-in gradient-based Adam optimizer implementing [`DesignOptimizer`].
///
/// Wraps [`crate::OptimizerConfig::Adam`] with box clamping and ask–tell feasibility
/// backtracking so fail-closed forward models never crash the optimization loop.
pub struct AdamDesignOptimizer {
    config: AdamConfig,
    state: Option<AdamState>,
}

impl fmt::Debug for AdamDesignOptimizer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("AdamDesignOptimizer")
            .field("config", &self.config)
            .field("initialized", &self.state.is_some())
            .finish()
    }
}

impl AdamDesignOptimizer {
    /// Construct an [`AdamDesignOptimizer`] from `config`.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] if any hyperparameter in `config` is
    /// invalid.
    pub fn new(config: AdamConfig) -> Result<Self, OptError> {
        config.validate()?;
        Ok(Self {
            config,
            state: None,
        })
    }

    /// Convenience constructor using default Adam hyperparameters and learning rate `lr`.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] unless `lr` is finite and `> 0`.
    pub fn with_lr(lr: f64) -> Result<Self, OptError> {
        Self::new(AdamConfig::default().with_lr(lr))
    }

    /// Inspect the configured hyperparameters.
    #[must_use]
    pub const fn config(&self) -> &AdamConfig {
        &self.config
    }
}

impl DesignOptimizer for AdamDesignOptimizer {
    fn name(&self) -> &'static str {
        "adam"
    }

    fn needs_gradient(&self) -> bool {
        true
    }

    fn init(&mut self, spec: &ProblemSpec) -> Result<(), OptError> {
        self.config.validate()?;
        spec.validate()?;

        let mut start = spec.initial_params.clone();
        spec.clamp(&mut start);

        let opt = Adam::new(
            spec.n_params,
            self.config.lr,
            self.config.beta1,
            self.config.beta2,
            self.config.eps,
            self.config.max_grad_norm,
        );

        self.state = Some(AdamState {
            spec: spec.clone(),
            opt,
            next_candidate: Some(start),
            pending: false,
            last_feasible: None,
            full_step_target: None,
            backtrack_count: 0,
            backtrack_alpha: 1.0,
        });
        Ok(())
    }

    fn ask(&mut self) -> Vec<Vec<f64>> {
        let Some(state) = self.state.as_mut() else {
            return Vec::new();
        };
        let Some(cand) = state.next_candidate.clone() else {
            state.pending = false;
            return Vec::new();
        };
        state.pending = true;
        vec![cand]
    }

    fn tell(&mut self, evaluations: &[CandidateEvaluation]) -> Result<(), OptError> {
        let Some(state) = self.state.as_mut() else {
            return Err(OptError::NotInitialized);
        };
        if !state.pending {
            return Err(OptError::OptimizerError {
                optimizer: "adam".to_owned(),
                message: "tell() called without a preceding ask()".to_owned(),
            });
        }

        let (eval_params, maybe_grad) = validate_adam_evaluation(evaluations, state.spec.n_params)?;
        if let Some(grad) = maybe_grad {
            let prev_opt = state.opt.clone();
            let mut next = eval_params.to_vec();
            state.opt.step_in_place(&mut next, grad, false);
            state.spec.clamp(&mut next);
            if next.iter().any(|v| !v.is_finite()) || !state.opt.moments_finite() {
                state.opt = prev_opt;
                return Err(OptError::OptimizerError {
                    optimizer: "adam".to_owned(),
                    message: "Adam step produced non-finite parameters or moments".to_owned(),
                });
            }
            state.pending = false;
            state.last_feasible = Some(eval_params.to_vec());
            state.full_step_target = Some(next.clone());
            state.backtrack_count = 0;
            state.backtrack_alpha = 1.0;
            state.next_candidate = Some(next);
        } else {
            state.pending = false;
            advance_adam_backtrack(state, &self.config);
        }
        Ok(())
    }
}

fn validate_adam_evaluation(
    evaluations: &[CandidateEvaluation],
    n_params: usize,
) -> Result<(&[f64], Option<&[f64]>), OptError> {
    if evaluations.len() != 1 {
        return Err(OptError::EvaluationCountMismatch {
            expected: 1,
            actual: evaluations.len(),
        });
    }
    let eval = &evaluations[0];
    if eval.params.len() != n_params {
        return Err(OptError::DimensionMismatch {
            context: "evaluation params",
            expected: n_params,
            actual: eval.params.len(),
        });
    }
    if let Some(idx) = eval.params.iter().position(|v| !v.is_finite()) {
        return Err(OptError::NonFiniteInput {
            context: "evaluation params",
            index: idx,
        });
    }
    if let Ok(pt) = &eval.outcome {
        if !pt.loss.is_finite() {
            return Err(OptError::NonFiniteInput {
                context: "evaluation loss",
                index: 0,
            });
        }
        let Some(ref grad) = pt.gradient else {
            return Err(OptError::GradientRequired {
                optimizer: "adam".to_owned(),
            });
        };
        if grad.len() != n_params {
            return Err(OptError::DimensionMismatch {
                context: "gradient",
                expected: n_params,
                actual: grad.len(),
            });
        }
        if let Some(idx) = grad.iter().position(|v| !v.is_finite()) {
            return Err(OptError::NonFiniteInput {
                context: "gradient",
                index: idx,
            });
        }
        Ok((&eval.params, Some(grad.as_slice())))
    } else {
        Ok((&eval.params, None))
    }
}

fn advance_adam_backtrack(state: &mut AdamState, config: &AdamConfig) {
    if !config.reject_infeasible {
        state.next_candidate = None;
        return;
    }
    let (Some(prev), Some(target)) = (&state.last_feasible, &state.full_step_target) else {
        // Initial guess itself was infeasible — stop cleanly.
        state.next_candidate = None;
        return;
    };
    state.backtrack_count += 1;
    state.backtrack_alpha *= 0.5;
    if state.backtrack_count > config.max_backtrack_halvings || state.backtrack_alpha == 0.0 {
        state.next_candidate = None;
        return;
    }
    let alpha = state.backtrack_alpha;
    let mut trial: Vec<f64> = prev
        .iter()
        .zip(target)
        .map(|(&p, &t)| super::lerp_finite(p, t, alpha))
        .collect();
    state.spec.clamp(&mut trial);
    if trial == *prev {
        state.next_candidate = None;
    } else {
        state.next_candidate = Some(trial);
    }
}

// =============================================================================
// Built-in 2: FdGradientDescent (derivative-free batched FD)
// =============================================================================

/// Hyperparameters for [`FdGradientDescent`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
#[non_exhaustive]
pub struct FdConfig {
    /// Step size / learning rate (default `0.05`).
    pub lr: f64,
    /// Finite-difference perturbation scale (default `1e-5`).
    pub fd_step: f64,
    /// Scale perturbation per coordinate by `|x_i|.max(1.0)` (default `true`).
    pub relative_step: bool,
    /// Use Adam adaptive scaling on the estimated FD gradient when `true`
    /// (default), or plain steepest descent `x -= lr * g` when `false`.
    pub use_adam: bool,
    /// Adam first-moment decay when `use_adam == true` (default `0.9`).
    pub beta1: f64,
    /// Adam second-moment decay when `use_adam == true` (default `0.999`).
    pub beta2: f64,
    /// Adam stability constant when `use_adam == true` (default `1e-8`).
    pub eps: f64,
    /// Maximum L2 gradient norm before clipping (`f64::INFINITY` disables clipping).
    #[serde(
        serialize_with = "serialize_grad_norm",
        deserialize_with = "deserialize_grad_norm"
    )]
    pub max_grad_norm: f64,
    /// Maximum halving retries when backtracking out of an infeasible step or
    /// shrinking an infeasible stencil (default `16`).
    pub max_backtrack_halvings: usize,
}

impl Default for FdConfig {
    fn default() -> Self {
        Self {
            lr: 0.05,
            fd_step: 1.0e-5,
            relative_step: true,
            use_adam: true,
            beta1: 0.9,
            beta2: 0.999,
            eps: 1.0e-8,
            max_grad_norm: f64::INFINITY,
            max_backtrack_halvings: 16,
        }
    }
}

impl FdConfig {
    /// Set [`Self::lr`].
    #[must_use]
    pub const fn with_lr(mut self, lr: f64) -> Self {
        self.lr = lr;
        self
    }

    /// Set [`Self::fd_step`].
    #[must_use]
    pub const fn with_fd_step(mut self, fd_step: f64) -> Self {
        self.fd_step = fd_step;
        self
    }

    /// Set [`Self::relative_step`].
    #[must_use]
    pub const fn with_relative_step(mut self, relative_step: bool) -> Self {
        self.relative_step = relative_step;
        self
    }

    /// Set [`Self::use_adam`].
    #[must_use]
    pub const fn with_use_adam(mut self, use_adam: bool) -> Self {
        self.use_adam = use_adam;
        self
    }

    /// Set [`Self::beta1`] and [`Self::beta2`] (used when `use_adam == true`).
    #[must_use]
    pub const fn with_betas(mut self, beta1: f64, beta2: f64) -> Self {
        self.beta1 = beta1;
        self.beta2 = beta2;
        self
    }

    /// Set [`Self::eps`] (used when `use_adam == true`).
    #[must_use]
    pub const fn with_eps(mut self, eps: f64) -> Self {
        self.eps = eps;
        self
    }

    /// Set [`Self::max_grad_norm`].
    #[must_use]
    pub const fn with_max_grad_norm(mut self, max_grad_norm: f64) -> Self {
        self.max_grad_norm = max_grad_norm;
        self
    }

    /// Set [`Self::max_backtrack_halvings`].
    #[must_use]
    pub const fn with_max_backtrack_halvings(mut self, max_backtrack_halvings: usize) -> Self {
        self.max_backtrack_halvings = max_backtrack_halvings;
        self
    }

    /// Validate all FD-GD hyperparameters.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] if any hyperparameter is invalid.
    pub fn validate(&self) -> Result<(), OptError> {
        validate_adam_hyperparams(
            self.lr,
            self.beta1,
            self.beta2,
            self.eps,
            self.max_grad_norm,
        )?;
        if !self.fd_step.is_finite() || self.fd_step <= 0.0 {
            return Err(OptError::InvalidConfig {
                message: format!("fd_step must be finite and > 0, got {}", self.fd_step),
            });
        }
        Ok(())
    }
}

enum FdPendingBatch {
    /// Full central-FD stencil: index 0 is center; `slots[i]` holds `(plus_idx, minus_idx)`.
    Stencil {
        expected_len: usize,
        slots: Vec<(Option<usize>, Option<usize>)>,
        pinned: Vec<bool>,
    },
    /// Cheap 1-point feasibility probe while backtracking toward `last_feasible`.
    BacktrackProbe,
}

struct FdState {
    spec: ProblemSpec,
    opt: Option<Adam>,
    current: Vec<f64>,
    last_feasible: Option<Vec<f64>>,
    full_step_target: Option<Vec<f64>>,
    backtrack_count: usize,
    backtrack_alpha: f64,
    stencil_scale: f64,
    stencil_shrinks: usize,
    pending: Option<FdPendingBatch>,
    done: bool,
}

/// Built-in derivative-free batched finite-difference descent optimizer
/// implementing [`DesignOptimizer`] (`needs_gradient() == false`).
///
/// On each normal iteration, [`Self::ask`] emits `[x, x + h_0 e_0, x - h_0 e_0, ...]`
/// as a single batch so callers using [`super::optimize_with_batch_evaluator`]
/// can evaluate the entire stencil in parallel. Automatically uses one-sided
/// differences at box boundaries and cheap 1-point probes when backtracking out
/// of an infeasible region.
pub struct FdGradientDescent {
    config: FdConfig,
    state: Option<FdState>,
}

impl fmt::Debug for FdGradientDescent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FdGradientDescent")
            .field("config", &self.config)
            .field("initialized", &self.state.is_some())
            .finish()
    }
}

impl FdGradientDescent {
    /// Construct an [`FdGradientDescent`] optimizer from `config`.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] if any hyperparameter in `config` is
    /// invalid.
    pub fn new(config: FdConfig) -> Result<Self, OptError> {
        config.validate()?;
        Ok(Self {
            config,
            state: None,
        })
    }

    /// Convenience constructor with learning rate `lr` and FD step `fd_step`.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] unless `lr` and `fd_step` are finite
    /// and strictly positive.
    pub fn with_lr_and_step(lr: f64, fd_step: f64) -> Result<Self, OptError> {
        Self::new(FdConfig::default().with_lr(lr).with_fd_step(fd_step))
    }

    /// Inspect the configured hyperparameters.
    #[must_use]
    pub const fn config(&self) -> &FdConfig {
        &self.config
    }
}

impl DesignOptimizer for FdGradientDescent {
    fn name(&self) -> &'static str {
        "fd-gd"
    }

    fn needs_gradient(&self) -> bool {
        false
    }

    fn init(&mut self, spec: &ProblemSpec) -> Result<(), OptError> {
        self.config.validate()?;
        spec.validate()?;

        let mut start = spec.initial_params.clone();
        spec.clamp(&mut start);

        let opt = self.config.use_adam.then(|| {
            Adam::new(
                spec.n_params,
                self.config.lr,
                self.config.beta1,
                self.config.beta2,
                self.config.eps,
                self.config.max_grad_norm,
            )
        });

        self.state = Some(FdState {
            spec: spec.clone(),
            opt,
            current: start,
            last_feasible: None,
            full_step_target: None,
            backtrack_count: 0,
            backtrack_alpha: 1.0,
            stencil_scale: 1.0,
            stencil_shrinks: 0,
            pending: None,
            done: false,
        });
        Ok(())
    }

    fn ask(&mut self) -> Vec<Vec<f64>> {
        let Some(state) = self.state.as_mut() else {
            return Vec::new();
        };
        if state.done {
            state.pending = None;
            return Vec::new();
        }
        if state.backtrack_count > 0 {
            state.pending = Some(FdPendingBatch::BacktrackProbe);
            return vec![state.current.clone()];
        }

        let n = state.spec.n_params;
        let mut batch = Vec::with_capacity(1 + 2 * n);
        batch.push(state.current.clone());
        let mut slots = Vec::with_capacity(n);
        let mut pinned = Vec::with_capacity(n);

        for i in 0..n {
            let x_i = state.current[i];
            let lb_i = state
                .spec
                .lower_bounds
                .as_ref()
                .map_or(f64::NEG_INFINITY, |v| v[i]);
            let ub_i = state
                .spec
                .upper_bounds
                .as_ref()
                .map_or(f64::INFINITY, |v| v[i]);

            if (ub_i - lb_i) == 0.0 {
                slots.push((None, None));
                pinned.push(true);
                continue;
            }
            pinned.push(false);

            let h = if self.config.relative_step {
                let scale = x_i.abs().max(1.0);
                let base_h = self.config.fd_step * scale;
                if base_h.is_finite() {
                    base_h * state.stencil_scale
                } else {
                    (self.config.fd_step * state.stencil_scale) * scale
                }
            } else {
                self.config.fd_step * state.stencil_scale
            };
            if !h.is_finite() || h <= 0.0 {
                slots.push((None, None));
                continue;
            }

            let x_plus = (x_i + h).min(ub_i);
            let x_minus = (x_i - h).max(lb_i);

            let plus_idx = if x_plus > x_i && x_plus.is_finite() {
                let mut cand = state.current.clone();
                cand[i] = x_plus;
                let idx = batch.len();
                batch.push(cand);
                Some(idx)
            } else {
                None
            };

            let minus_idx = if x_minus < x_i && x_minus.is_finite() {
                let mut cand = state.current.clone();
                cand[i] = x_minus;
                let idx = batch.len();
                batch.push(cand);
                Some(idx)
            } else {
                None
            };

            slots.push((plus_idx, minus_idx));
        }

        let expected_len = batch.len();
        state.pending = Some(FdPendingBatch::Stencil {
            expected_len,
            slots,
            pinned,
        });
        batch
    }

    fn tell(&mut self, evaluations: &[CandidateEvaluation]) -> Result<(), OptError> {
        let Some(state) = self.state.as_mut() else {
            return Err(OptError::NotInitialized);
        };
        let expected_len = match state.pending.as_ref() {
            None => {
                return Err(OptError::OptimizerError {
                    optimizer: "fd-gd".to_owned(),
                    message: "tell() called without a preceding ask()".to_owned(),
                });
            }
            Some(FdPendingBatch::BacktrackProbe) => 1,
            Some(FdPendingBatch::Stencil { expected_len, .. }) => *expected_len,
        };

        validate_fd_evaluations(evaluations, expected_len, state.spec.n_params)?;

        let Some(pending) = state.pending.take() else {
            return Err(OptError::OptimizerError {
                optimizer: "fd-gd".to_owned(),
                message: "tell() called without a preceding ask()".to_owned(),
            });
        };

        match pending {
            FdPendingBatch::BacktrackProbe => {
                if evaluations[0].outcome.is_ok() {
                    // Backtrack succeeded: resume full stencil from this feasible point.
                    state.current.clone_from(&evaluations[0].params);
                    state.last_feasible = Some(state.current.clone());
                    state.backtrack_count = 0;
                    state.backtrack_alpha = 1.0;
                    state.stencil_scale = 1.0;
                    state.stencil_shrinks = 0;
                } else {
                    advance_fd_backtrack(state, self.config.max_backtrack_halvings);
                }
                Ok(())
            }
            FdPendingBatch::Stencil {
                expected_len,
                slots,
                pinned,
            } => {
                if let Err(err) = step_fd_stencil(state, &self.config, evaluations, &slots, &pinned)
                {
                    state.pending = Some(FdPendingBatch::Stencil {
                        expected_len,
                        slots,
                        pinned,
                    });
                    return Err(err);
                }
                Ok(())
            }
        }
    }
}

fn validate_fd_evaluations(
    evaluations: &[CandidateEvaluation],
    expected_len: usize,
    n_params: usize,
) -> Result<(), OptError> {
    if evaluations.len() != expected_len {
        return Err(OptError::EvaluationCountMismatch {
            expected: expected_len,
            actual: evaluations.len(),
        });
    }
    for (i, eval) in evaluations.iter().enumerate() {
        if eval.params.len() != n_params {
            return Err(OptError::DimensionMismatch {
                context: "evaluation params",
                expected: n_params,
                actual: eval.params.len(),
            });
        }
        if let Some(j) = eval.params.iter().position(|v| !v.is_finite()) {
            return Err(OptError::NonFiniteInput {
                context: "evaluation params",
                index: j,
            });
        }
        if let Ok(ref pt) = eval.outcome
            && !pt.loss.is_finite()
        {
            return Err(OptError::NonFiniteInput {
                context: "evaluation loss",
                index: i,
            });
        }
    }
    Ok(())
}

fn step_fd_stencil(
    state: &mut FdState,
    config: &FdConfig,
    evaluations: &[CandidateEvaluation],
    slots: &[(Option<usize>, Option<usize>)],
    pinned: &[bool],
) -> Result<(), OptError> {
    let Ok(ref center_pt) = evaluations[0].outcome else {
        advance_fd_backtrack(state, config.max_backtrack_halvings);
        return Ok(());
    };

    let center_x = &evaluations[0].params;
    let f0 = center_pt.loss;

    let n = state.spec.n_params;
    let mut grad = vec![0.0; n];
    let mut unpinned_count = 0usize;
    let mut usable_unpinned = 0usize;

    for i in 0..n {
        if pinned[i] {
            continue;
        }
        unpinned_count += 1;
        let (plus_idx, minus_idx) = slots[i];
        let plus_eval = plus_idx.and_then(|idx| {
            evaluations[idx]
                .outcome
                .as_ref()
                .ok()
                .map(|pt| (evaluations[idx].params[i], pt.loss))
        });
        let minus_eval = minus_idx.and_then(|idx| {
            evaluations[idx]
                .outcome
                .as_ref()
                .ok()
                .map(|pt| (evaluations[idx].params[i], pt.loss))
        });

        if let Some(g) = super::fd_derivative(center_x[i], f0, plus_eval, minus_eval) {
            grad[i] = g;
            usable_unpinned += 1;
        }
    }

    if unpinned_count == 0 {
        state.last_feasible = Some(center_x.clone());
        state.done = true;
        return Ok(());
    }
    if usable_unpinned == 0 {
        state.last_feasible = Some(center_x.clone());
        state.stencil_shrinks += 1;
        state.stencil_scale *= 0.5;
        if state.stencil_shrinks > config.max_backtrack_halvings || state.stencil_scale == 0.0 {
            state.done = true;
        }
        return Ok(());
    }

    let mut next = center_x.clone();
    let prev_opt = state.opt.clone();
    if let Some(ref mut opt) = state.opt {
        opt.step_in_place(&mut next, &grad, false);
    } else {
        let scale = crate::optimizer::clip_scale_l2(&grad, config.max_grad_norm);
        for (p, &g) in next.iter_mut().zip(&grad) {
            *p -= config.lr * (g * scale);
        }
    }
    state.spec.clamp(&mut next);
    let moments_ok = state.opt.as_ref().is_none_or(Adam::moments_finite);
    if next.iter().any(|v| !v.is_finite()) || !moments_ok {
        state.opt = prev_opt;
        return Err(OptError::OptimizerError {
            optimizer: "fd-gd".to_owned(),
            message: "FD-GD step produced non-finite parameters or moments".to_owned(),
        });
    }

    state.last_feasible = Some(center_x.clone());
    state.stencil_scale = 1.0;
    state.stencil_shrinks = 0;
    state.full_step_target = Some(next.clone());
    state.current = next;
    state.backtrack_count = 0;
    state.backtrack_alpha = 1.0;
    Ok(())
}

fn advance_fd_backtrack(state: &mut FdState, max_halvings: usize) {
    let (Some(prev), Some(target)) = (&state.last_feasible, &state.full_step_target) else {
        state.done = true;
        return;
    };
    state.backtrack_count += 1;
    state.backtrack_alpha *= 0.5;
    if state.backtrack_count > max_halvings || state.backtrack_alpha == 0.0 {
        state.done = true;
        return;
    }
    let alpha = state.backtrack_alpha;
    let mut trial: Vec<f64> = prev
        .iter()
        .zip(target)
        .map(|(&p, &t)| super::lerp_finite(p, t, alpha))
        .collect();
    state.spec.clamp(&mut trial);
    if trial == *prev {
        state.done = true;
    } else {
        state.current = trial;
    }
}

// =============================================================================
// Unit tests
// =============================================================================

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::panic
)]
mod tests {
    use super::super::*;
    use super::*;

    struct Quadratic2D {
        target: [f64; 2],
        lower: Option<Vec<f64>>,
        upper: Option<Vec<f64>>,
        feasible_max_x: f64,
    }

    impl CoDesignProblem for Quadratic2D {
        fn n_params(&self) -> usize {
            2
        }

        fn evaluate(&self, p: &[f64]) -> (f64, Vec<f64>) {
            self.try_evaluate(p).unwrap_or_else(|e| panic!("{e}"))
        }

        fn try_evaluate(&self, p: &[f64]) -> Result<(f64, Vec<f64>), InfeasibleDesign> {
            if p[0] > self.feasible_max_x {
                return Err(InfeasibleDesign::new(format!(
                    "x0={} exceeds feasible ceiling {}",
                    p[0], self.feasible_max_x
                )));
            }
            let r0 = p[0] - self.target[0];
            let r1 = p[1] - self.target[1];
            Ok((0.5 * (r0 * r0 + r1 * r1), vec![r0, r1]))
        }

        fn lower_bounds(&self) -> Option<Vec<f64>> {
            self.lower.clone()
        }

        fn upper_bounds(&self) -> Option<Vec<f64>> {
            self.upper.clone()
        }

        fn loss_lower_bound(&self) -> Option<f64> {
            Some(0.0)
        }
    }

    struct BlackBoxQuadratic {
        target: [f64; 2],
        lower: Option<Vec<f64>>,
        upper: Option<Vec<f64>>,
        feasible_max_x: f64,
    }

    impl ScalarObjective for BlackBoxQuadratic {
        fn n_params(&self) -> usize {
            2
        }

        fn try_evaluate_loss(&self, p: &[f64]) -> Result<f64, InfeasibleDesign> {
            if p[0] > self.feasible_max_x {
                return Err(InfeasibleDesign::new("outside feasible half-space"));
            }
            let r0 = p[0] - self.target[0];
            let r1 = p[1] - self.target[1];
            Ok(0.5 * (r0 * r0 + r1 * r1))
        }

        fn lower_bounds(&self) -> Option<Vec<f64>> {
            self.lower.clone()
        }

        fn upper_bounds(&self) -> Option<Vec<f64>> {
            self.upper.clone()
        }

        fn loss_lower_bound(&self) -> Option<f64> {
            Some(0.0)
        }
    }

    #[test]
    fn adam_design_optimizer_converges_and_respects_box_bounds() {
        let prob = Quadratic2D {
            target: [3.0, -4.0],
            lower: Some(vec![-10.0, -2.0]),
            upper: Some(vec![2.0, 10.0]),
            feasible_max_x: f64::INFINITY,
        };
        let mut opt = AdamDesignOptimizer::with_lr(0.1).unwrap();
        let cfg = RunConfig::default()
            .with_max_iters(300)
            .with_loss_tol(1e-12);
        let res = optimize_with(&prob, &[0.0, 0.0], &mut opt, &cfg).unwrap();

        assert!(
            (res.params[0] - 2.0).abs() < 1e-6,
            "clamped at upper bound 2.0, got {}",
            res.params[0]
        );
        assert!(
            (res.params[1] - (-2.0)).abs() < 1e-6,
            "clamped at lower bound -2.0, got {}",
            res.params[1]
        );
        assert_eq!(res.evals, res.iters);
        assert_eq!(res.stop_reason, StopReason::MaxIters);
    }

    #[test]
    fn adam_design_optimizer_backtracks_out_of_infeasible_region() {
        let prob = Quadratic2D {
            target: [3.0, 1.0],
            lower: None,
            upper: None,
            feasible_max_x: 2.0,
        };
        let mut opt = AdamDesignOptimizer::new(AdamConfig::default().with_lr(0.02)).unwrap();
        let cfg = RunConfig::default()
            .with_max_iters(500)
            .with_loss_tol(1e-12);
        let res = optimize_with(&prob, &[0.0, 0.5], &mut opt, &cfg).unwrap();

        assert!(
            res.params[0] <= 2.0 + 1e-12 && res.params[0] > 1.9,
            "expected feasible boundary near 2.0, got {}",
            res.params[0]
        );
        assert!(
            (res.params[1] - 1.0).abs() < 1e-2,
            "expected y near 1.0, got {}",
            res.params[1]
        );
        assert!(res.loss.is_finite());
        assert!(
            res.evals > res.history.len(),
            "expected infeasible backtrack trials (evals={} > feasible history={})",
            res.evals,
            res.history.len()
        );

        // Infeasible starting point stops cleanly with StopReason::Infeasible.
        let mut opt2 = AdamDesignOptimizer::with_lr(0.1).unwrap();
        let bad_start = optimize_with(&prob, &[5.0, 0.0], &mut opt2, &cfg).unwrap();
        assert_eq!(bad_start.stop_reason, StopReason::Infeasible);
        assert!(bad_start.loss.is_nan());
    }

    #[test]
    fn fd_gradient_descent_optimizes_scalar_objective_directly_and_in_batches() {
        let obj = BlackBoxQuadratic {
            target: [1.5, -2.5],
            lower: Some(vec![0.0, -5.0]),
            upper: Some(vec![5.0, 5.0]),
            feasible_max_x: f64::INFINITY,
        };

        // Direct scalar optimization with Adam-scaled batched FD-GD:
        let mut fd_adam = FdGradientDescent::with_lr_and_step(0.15, 1e-5).unwrap();
        let cfg = RunConfig::default()
            .with_max_iters(200)
            .with_loss_tol(1e-10);
        let res = optimize_scalar_with(&obj, &[0.0, 0.0], &mut fd_adam, &cfg).unwrap();
        assert_eq!(res.stop_reason, StopReason::LossTol);
        assert!((res.params[0] - 1.5).abs() < 1e-4);
        assert!((res.params[1] - (-2.5)).abs() < 1e-4);
        // Each full 2D central-FD stencil evaluates 1 + 2*2 = 5 candidates (at boundary x0=0: 4).
        assert!(res.evals >= res.iters * 4);
        assert!(res.final_grad_inf.is_nan());

        // Plain steepest-descent FD-GD (use_adam = false) also converges:
        let mut fd_sd = FdGradientDescent::new(
            FdConfig::default()
                .with_lr(0.3)
                .with_fd_step(1e-5)
                .with_use_adam(false),
        )
        .unwrap();
        let res_sd = optimize_scalar_with(&obj, &[0.5, 0.5], &mut fd_sd, &cfg).unwrap();
        assert_eq!(res_sd.stop_reason, StopReason::LossTol);
        assert!((res_sd.params[0] - 1.5).abs() < 1e-4);
    }

    #[test]
    fn fd_gradient_descent_survives_infeasible_region_and_pinned_coords() {
        let obj = BlackBoxQuadratic {
            target: [3.0, 1.0],
            lower: Some(vec![0.0, 1.0]),
            upper: Some(vec![5.0, 1.0]), // coordinate 1 pinned at 1.0
            feasible_max_x: 2.0,
        };
        let mut opt = FdGradientDescent::with_lr_and_step(0.25, 1e-4).unwrap();
        let cfg = RunConfig::default()
            .with_max_iters(150)
            .with_loss_tol(1e-12);
        let res = optimize_scalar_with(&obj, &[0.5, 1.0], &mut opt, &cfg).unwrap();

        assert!(res.params[0] <= 2.0 + 1e-12 && res.params[0] > 1.9);
        assert_eq!(res.params[1], 1.0);
    }

    #[test]
    fn finite_diff_problem_lifts_scalar_objective_for_adam_and_handles_boundaries() {
        let obj = BlackBoxQuadratic {
            target: [2.0, -1.0],
            lower: Some(vec![0.0, -2.0]),
            upper: Some(vec![3.0, 2.0]),
            feasible_max_x: 2.5,
        };
        let fd_prob = FiniteDiffProblem::new(&obj, 1e-5)
            .unwrap()
            .with_relative_step(true);
        assert_eq!(fd_prob.step(), 1e-5);

        // At lower boundary x0 = 0.0, forward one-sided FD computes exact derivative -2.0.
        let (loss0, grad0) = fd_prob.try_evaluate(&[0.0, 0.0]).unwrap();
        assert!((loss0 - 2.5).abs() < 1e-12);
        assert!((grad0[0] - (-2.0)).abs() < 1e-4);
        assert!((grad0[1] - 1.0).abs() < 1e-4);

        // Drives built-in AdamDesignOptimizer to exact optimum:
        let mut adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        let cfg = RunConfig::default()
            .with_max_iters(400)
            .with_loss_tol(1e-10);
        let res = optimize_with(&fd_prob, &[0.0, 0.0], &mut adam, &cfg).unwrap();
        assert_eq!(res.stop_reason, StopReason::LossTol);
        assert!((res.params[0] - 2.0).abs() < 1e-4);
        assert!((res.params[1] - (-1.0)).abs() < 1e-4);
    }

    #[test]
    fn custom_external_batch_optimizer_plugs_in_via_trait_and_parallel_hook() {
        /// Minimal deterministic coordinate pattern-search batch optimizer —
        /// demonstrates a third-party derivative-free batch optimizer plugging
        /// into `DesignOptimizer` with zero gradients and self-termination.
        struct PatternSearchOptimizer {
            radius: f64,
            min_radius: f64,
            center: Vec<f64>,
            best_loss: f64,
            spec: Option<ProblemSpec>,
            done: bool,
        }

        impl DesignOptimizer for PatternSearchOptimizer {
            fn name(&self) -> &'static str {
                "pattern-search"
            }

            fn needs_gradient(&self) -> bool {
                false
            }

            fn init(&mut self, spec: &ProblemSpec) -> Result<(), OptError> {
                self.center = spec.initial_params.clone();
                self.best_loss = f64::INFINITY;
                self.spec = Some(spec.clone());
                self.done = false;
                Ok(())
            }

            fn ask(&mut self) -> Vec<Vec<f64>> {
                if self.done || self.radius < self.min_radius {
                    return Vec::new();
                }
                let Some(ref spec) = self.spec else {
                    return Vec::new();
                };
                let mut batch = vec![self.center.clone()];
                for i in 0..spec.n_params {
                    let mut plus = self.center.clone();
                    plus[i] += self.radius;
                    batch.push(plus);
                    let mut minus = self.center.clone();
                    minus[i] -= self.radius;
                    batch.push(minus);
                }
                batch
            }

            fn tell(&mut self, evaluations: &[CandidateEvaluation]) -> Result<(), OptError> {
                let mut improved = false;
                for eval in evaluations {
                    if let Ok(ref pt) = eval.outcome
                        && pt.loss < self.best_loss
                    {
                        self.best_loss = pt.loss;
                        self.center = eval.params.clone();
                        improved = true;
                    }
                }
                if !improved {
                    self.radius *= 0.5;
                    if self.radius < self.min_radius {
                        self.done = true;
                    }
                }
                Ok(())
            }
        }

        let obj = BlackBoxQuadratic {
            target: [1.25, -0.75],
            lower: Some(vec![-5.0, -5.0]),
            upper: Some(vec![5.0, 5.0]),
            feasible_max_x: f64::INFINITY,
        };
        let spec = ProblemSpec::from_scalar_objective(&obj, &[0.0, 0.0]).unwrap();
        let mut search = PatternSearchOptimizer {
            radius: 0.5,
            min_radius: 1e-4,
            center: Vec::new(),
            best_loss: f64::INFINITY,
            spec: None,
            done: false,
        };

        let mut max_batch_seen = 0usize;
        let cfg = RunConfig::default().with_max_iters(200).with_loss_tol(0.0);
        let res = optimize_with_batch_evaluator(&spec, &mut search, &cfg, |batch, needs_grad| {
            assert!(!needs_grad);
            max_batch_seen = max_batch_seen.max(batch.len());
            batch
                .iter()
                .map(|p| CandidateEvaluation {
                    params: p.clone(),
                    outcome: obj.try_evaluate_loss(p).map(EvaluatedPoint::loss_only),
                })
                .collect()
        })
        .unwrap();

        assert_eq!(max_batch_seen, 5);
        assert_eq!(res.stop_reason, StopReason::OptimizerStopped);
        assert!((res.params[0] - 1.25).abs() < 1e-3);
        assert!((res.params[1] - (-0.75)).abs() < 1e-3);
    }

    #[test]
    fn normalized_optimize_with_works_with_pluggable_optimizers_and_validates_inputs() {
        let prob = Quadratic2D {
            target: [10_000.0, 20_000.0],
            lower: Some(vec![1.0, 1.0]),
            upper: Some(vec![100_000.0, 100_000.0]),
            feasible_max_x: f64::INFINITY,
        };
        let norm = Normalized::with_residual_scale(&prob, 10_000.0, true);
        let mut adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        let cfg = RunConfig::default()
            .with_max_iters(300)
            .with_loss_tol(1e-12);
        let res = norm
            .optimize_with(&[1_000.0, 1_000.0], &mut adam, &cfg)
            .unwrap();

        assert_eq!(res.stop_reason, StopReason::LossTol);
        assert!((res.params[0] - 10_000.0).abs() < 1.0);
        assert!((res.params[1] - 20_000.0).abs() < 1.0);

        // Non-positive x0 in log_space fails closed with OptError::InvalidConfig (no panic).
        let err = norm
            .optimize_with(&[0.0, 1_000.0], &mut adam, &cfg)
            .unwrap_err();
        assert!(matches!(err, OptError::InvalidConfig { .. }));

        // Derivative-free optimizer also works through Normalized::try_evaluate_loss!
        let mut fd = FdGradientDescent::with_lr_and_step(0.1, 1e-5).unwrap();
        let res_fd = norm
            .optimize_with(&[5_000.0, 5_000.0], &mut fd, &cfg)
            .unwrap();
        assert_eq!(res_fd.stop_reason, StopReason::LossTol);
        assert!((res_fd.params[0] - 10_000.0).abs() < 1.0);
    }

    #[test]
    fn driver_enforces_max_evals_gradient_required_and_validation_errors() {
        let obj = BlackBoxQuadratic {
            target: [1.0, 1.0],
            lower: None,
            upper: None,
            feasible_max_x: f64::INFINITY,
        };

        // Gradient-requiring optimizer rejected on optimize_scalar_with.
        let mut adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        let err =
            optimize_scalar_with(&obj, &[0.0, 0.0], &mut adam, &RunConfig::default()).unwrap_err();
        assert!(matches!(err, OptError::GradientRequired { ref optimizer } if optimizer == "adam"));

        // Atomic batch max_evals budget: 5-point stencil with max_evals=12 runs 2 rounds (10 evals).
        let mut fd = FdGradientDescent::with_lr_and_step(0.1, 1e-4).unwrap();
        let capped = optimize_scalar_with(
            &obj,
            &[0.0, 0.0],
            &mut fd,
            &RunConfig::default().with_max_iters(100).with_max_evals(12),
        )
        .unwrap();
        assert_eq!(capped.stop_reason, StopReason::MaxEvals);
        assert_eq!(capped.evals, 10);
        assert_eq!(capped.iters, 2);

        // ProblemSpec validation rejects zero params, NaN, and inverted bounds.
        assert_eq!(
            ProblemSpec::new(vec![], None, None, None).unwrap_err(),
            OptError::ZeroParams
        );
        assert!(matches!(
            ProblemSpec::new(vec![f64::NAN], None, None, None).unwrap_err(),
            OptError::NonFiniteInput {
                context: "initial_params",
                index: 0
            }
        ));
        assert!(matches!(
            ProblemSpec::new(vec![0.0], Some(vec![2.0]), Some(vec![1.0]), None).unwrap_err(),
            OptError::InvalidBounds { index: 0, .. }
        ));

        // Bad configs rejected cleanly.
        assert!(AdamDesignOptimizer::with_lr(0.0).is_err());
        assert!(AdamDesignOptimizer::with_lr(f64::NAN).is_err());
        assert!(FdGradientDescent::with_lr_and_step(0.1, -1e-4).is_err());
        assert!(FiniteDiffProblem::new(&obj, 0.0).is_err());
        assert!(RunConfig::default().with_grad_tol(-1.0).validate().is_err());
        assert!(
            RunConfig::default()
                .with_loss_tol(f64::NAN)
                .validate()
                .is_err()
        );

        // Uninitialized tell returns NotInitialized.
        let mut fresh_adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        assert_eq!(fresh_adam.tell(&[]).unwrap_err(), OptError::NotInitialized);
        let mut fresh_fd = FdGradientDescent::with_lr_and_step(0.1, 1e-4).unwrap();
        assert_eq!(fresh_fd.tell(&[]).unwrap_err(), OptError::NotInitialized);
    }

    #[test]
    fn classic_optimize_and_normalized_cover_bounds_stopping_and_backtracking() {
        let prob = Quadratic2D {
            target: [3.0, -4.0],
            lower: Some(vec![-5.0, -2.0]),
            upper: Some(vec![2.0, 5.0]),
            feasible_max_x: 1.5,
        };

        // Classic `optimize` with reject_infeasible = true backtracks at x = 1.5.
        let cfg = OptConfig {
            lr: 0.1,
            max_iters: 120,
            grad_tol: 0.0,
            loss_tol: 1e-12,
            eps: 1e-8,
            reject_infeasible: true,
        };
        let res = optimize(&prob, &[0.0, -1.5], &cfg);
        assert!(res.params[0] <= 1.5 + 1e-12 && res.params[0] > 1.4);
        assert!((res.params[1] - (-2.0)).abs() < 1e-3);
        assert_eq!(res.stop_reason, StopReason::MaxIters);

        // Infeasible start on classic `optimize` reports StopReason::Infeasible.
        let bad = optimize(&prob, &[2.0, 0.0], &cfg);
        assert_eq!(bad.stop_reason, StopReason::Infeasible);
        assert!(bad.loss.is_nan());

        // GradTol + LossTol + default mode on smooth quadratic.
        let smooth = Quadratic2D {
            target: [1.0, 1.0],
            lower: Some(vec![0.0, 0.0]),
            upper: Some(vec![5.0, 5.0]),
            feasible_max_x: f64::INFINITY,
        };
        let by_grad = optimize(
            &smooth,
            &[0.5, 0.5],
            &OptConfig {
                lr: 0.1,
                max_iters: 50,
                grad_tol: 10.0,
                loss_tol: 1e-12,
                ..OptConfig::default()
            },
        );
        assert_eq!(by_grad.stop_reason, StopReason::GradTol);

        let by_loss = optimize(
            &smooth,
            &[0.5, 0.5],
            &OptConfig {
                lr: 0.1,
                max_iters: 300,
                loss_tol: 1e-8,
                ..OptConfig::default()
            },
        );
        assert_eq!(by_loss.stop_reason, StopReason::LossTol);

        // Normalized::optimize + recommended_config + bounds in both linear and log space.
        let norm_lin = Normalized::new(&smooth, 2.0, false);
        assert_eq!(norm_lin.recommended_config().lr, OptConfig::default().lr);
        assert_eq!(norm_lin.lower_bounds(), Some(vec![0.0, 0.0]));
        assert_eq!(norm_lin.upper_bounds(), Some(vec![5.0, 5.0]));
        let res_lin = norm_lin.optimize(
            &[0.5, 0.5],
            &OptConfig {
                lr: 0.1,
                max_iters: 200,
                loss_tol: 1e-8,
                ..OptConfig::default()
            },
        );
        assert_eq!(res_lin.stop_reason, StopReason::LossTol);

        let norm_log = Normalized::with_residual_scale(&smooth, 1.0, true);
        assert!((norm_log.recommended_config().lr - 0.05).abs() < 1e-12);
        let lb_log = norm_log.lower_bounds().unwrap();
        assert_eq!(lb_log[0], f64::NEG_INFINITY);
        let ub_log = norm_log.upper_bounds().unwrap();
        assert!((ub_log[0] - 5.0_f64.ln()).abs() < 1e-12);
        let res_log = norm_log.optimize(&[0.5, 0.5], &norm_log.recommended_config());
        assert_eq!(res_log.stop_reason, StopReason::LossTol);
    }

    #[test]
    fn problem_spec_rejects_malformed_bounds_and_inputs() {
        // ProblemSpec invalid shapes & bounds.
        assert!(matches!(
            ProblemSpec::new(vec![0.0], Some(vec![0.0, 1.0]), None, None).unwrap_err(),
            OptError::DimensionMismatch {
                context: "lower_bounds",
                ..
            }
        ));
        assert!(matches!(
            ProblemSpec::new(vec![0.0], None, Some(vec![0.0, 1.0]), None).unwrap_err(),
            OptError::DimensionMismatch {
                context: "upper_bounds",
                ..
            }
        ));
        assert!(matches!(
            ProblemSpec::new(vec![0.0], Some(vec![f64::NAN]), None, None).unwrap_err(),
            OptError::NonFiniteInput {
                context: "lower_bounds",
                index: 0
            }
        ));
        assert!(matches!(
            ProblemSpec::new(vec![0.0], Some(vec![f64::INFINITY]), None, None).unwrap_err(),
            OptError::InvalidBounds { index: 0, .. }
        ));
        assert!(matches!(
            ProblemSpec::new(vec![0.0], None, Some(vec![f64::NAN]), None).unwrap_err(),
            OptError::NonFiniteInput {
                context: "upper_bounds",
                index: 0
            }
        ));
        assert!(matches!(
            ProblemSpec::new(vec![0.0], None, Some(vec![f64::NEG_INFINITY]), None).unwrap_err(),
            OptError::InvalidBounds { index: 0, .. }
        ));
        assert!(matches!(
            ProblemSpec::new(vec![0.0], None, None, Some(f64::NAN)).unwrap_err(),
            OptError::InvalidConfig { .. }
        ));
    }

    #[test]
    fn batch_driver_rejects_malformed_evaluations_and_handles_zero_budgets() {
        // Zero budgets return immediately without calling eval_batch.
        let spec = ProblemSpec::new(vec![1.0], None, None, Some(0.0)).unwrap();
        let mut adam = AdamDesignOptimizer::from_opt_config_smoke();
        let r0 = optimize_with_batch_evaluator(
            &spec,
            &mut adam,
            &RunConfig::default().with_max_iters(0),
            |_, _| panic!("must not evaluate when max_iters == 0"),
        )
        .unwrap();
        assert_eq!(r0.stop_reason, StopReason::MaxIters);

        let r_ev0 = optimize_with_batch_evaluator(
            &spec,
            &mut adam,
            &RunConfig::default().with_max_evals(0),
            |_, _| panic!("must not evaluate when max_evals == Some(0)"),
        )
        .unwrap();
        assert_eq!(r_ev0.stop_reason, StopReason::MaxEvals);

        // GradTol firing + validation rejections on evaluator return values.
        let r_grad = optimize_with_batch_evaluator(
            &spec,
            &mut adam,
            &RunConfig::default()
                .with_grad_tol(1.0)
                .with_clamp_to_bounds(false),
            |batch, needs_grad| {
                assert!(needs_grad);
                vec![CandidateEvaluation::feasible(
                    batch[0].clone(),
                    EvaluatedPoint::with_gradient(10.0, vec![0.01]),
                )]
            },
        )
        .unwrap();
        assert_eq!(r_grad.stop_reason, StopReason::GradTol);

        // Wrong evaluation count / NaN loss / missing grad / wrong grad len / NaN grad.
        assert!(matches!(
            optimize_with_batch_evaluator(&spec, &mut adam, &RunConfig::default(), |_, _| vec![])
                .unwrap_err(),
            OptError::EvaluationCountMismatch {
                expected: 1,
                actual: 0
            }
        ));
        assert!(matches!(
            optimize_with_batch_evaluator(&spec, &mut adam, &RunConfig::default(), |b, _| {
                vec![CandidateEvaluation::feasible(
                    b[0].clone(),
                    EvaluatedPoint::with_gradient(f64::NAN, vec![0.0]),
                )]
            })
            .unwrap_err(),
            OptError::NonFiniteInput {
                context: "evaluation loss",
                index: 0
            }
        ));
        assert!(matches!(
            optimize_with_batch_evaluator(&spec, &mut adam, &RunConfig::default(), |b, _| {
                vec![CandidateEvaluation::feasible(
                    b[0].clone(),
                    EvaluatedPoint::loss_only(1.0),
                )]
            })
            .unwrap_err(),
            OptError::GradientRequired { .. }
        ));
        assert!(matches!(
            optimize_with_batch_evaluator(&spec, &mut adam, &RunConfig::default(), |b, _| {
                vec![CandidateEvaluation::feasible(
                    b[0].clone(),
                    EvaluatedPoint::with_gradient(1.0, vec![0.0, 0.0]),
                )]
            })
            .unwrap_err(),
            OptError::DimensionMismatch {
                context: "gradient",
                ..
            }
        ));
        assert!(matches!(
            optimize_with_batch_evaluator(&spec, &mut adam, &RunConfig::default(), |b, _| {
                vec![CandidateEvaluation::feasible(
                    b[0].clone(),
                    EvaluatedPoint::with_gradient(1.0, vec![f64::INFINITY]),
                )]
            })
            .unwrap_err(),
            OptError::NonFiniteInput {
                context: "gradient",
                index: 0
            }
        ));
    }

    impl AdamDesignOptimizer {
        fn from_opt_config_smoke() -> Self {
            let cfg = AdamConfig::from(OptConfig::default())
                .with_lr(0.1)
                .with_betas(0.9, 0.999)
                .with_eps(1e-8)
                .with_max_grad_norm(10.0)
                .with_reject_infeasible(true)
                .with_max_backtrack_halvings(8);
            let opt = Self::new(cfg).unwrap();
            assert_eq!(opt.config(), &cfg);
            opt
        }
    }

    #[test]
    fn finite_diff_problem_and_fd_config_edge_cases() {
        let obj = BlackBoxQuadratic {
            target: [1.0, 1.0],
            lower: Some(vec![0.0, 1.0]),
            upper: Some(vec![2.0, 1.0]), // coord 1 pinned
            feasible_max_x: 0.0, // only x0 <= 0 is feasible -> x0 = 0 has both sides blocked!
        };
        let fd = FiniteDiffProblem::new(&obj, 1e-4).unwrap();
        assert!(fd.try_evaluate(&[0.0]).is_err());
        assert!(fd.try_evaluate(&[f64::NAN, 1.0]).is_err());
        assert!(fd.try_evaluate(&[0.0, 1.0]).is_err());

        // FdConfig builders and invalid hyperparameters.
        let good = FdConfig::default()
            .with_lr(0.05)
            .with_fd_step(1e-4)
            .with_relative_step(false)
            .with_use_adam(false)
            .with_max_grad_norm(1.0)
            .with_max_backtrack_halvings(4);
        let opt = FdGradientDescent::new(good).unwrap();
        assert_eq!(opt.config(), &good);

        assert!(
            AdamConfig::default()
                .with_betas(1.0, 0.999)
                .validate()
                .is_err()
        );
        assert!(
            AdamConfig::default()
                .with_betas(0.9, -0.1)
                .validate()
                .is_err()
        );
        assert!(AdamConfig::default().with_eps(0.0).validate().is_err());
        assert!(
            AdamConfig::default()
                .with_max_grad_norm(0.0)
                .validate()
                .is_err()
        );
    }

    #[test]
    fn adam_direct_tell_validation_and_rollback() {
        let spec = ProblemSpec::new(vec![1.0, 2.0], None, None, Some(0.0)).unwrap();
        let mut adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        adam.init(&spec).unwrap();

        // Unpaired tell() before ask() fails closed.
        assert!(matches!(
            adam.tell(&[CandidateEvaluation::feasible(
                vec![1.0, 2.0],
                EvaluatedPoint::with_gradient(1.0, vec![0.1, 0.2]),
            )])
            .unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "adam"
        ));

        let batch = adam.ask();
        assert_eq!(batch.len(), 1);

        // Wrong count, wrong params len, non-finite params, non-finite loss, non-finite grad
        // all fail without clearing `pending`.
        assert!(matches!(
            adam.tell(&[]).unwrap_err(),
            OptError::EvaluationCountMismatch {
                expected: 1,
                actual: 0
            }
        ));
        assert!(matches!(
            adam.tell(&[CandidateEvaluation::feasible(
                vec![1.0],
                EvaluatedPoint::with_gradient(1.0, vec![0.1, 0.2]),
            )])
            .unwrap_err(),
            OptError::DimensionMismatch {
                context: "evaluation params",
                ..
            }
        ));
        assert!(matches!(
            adam.tell(&[CandidateEvaluation::feasible(
                vec![f64::NAN, 2.0],
                EvaluatedPoint::with_gradient(1.0, vec![0.1, 0.2]),
            )])
            .unwrap_err(),
            OptError::NonFiniteInput {
                context: "evaluation params",
                index: 0
            }
        ));
        assert!(matches!(
            adam.tell(&[CandidateEvaluation::feasible(
                vec![1.0, 2.0],
                EvaluatedPoint::with_gradient(f64::INFINITY, vec![0.1, 0.2]),
            )])
            .unwrap_err(),
            OptError::NonFiniteInput {
                context: "evaluation loss",
                index: 0
            }
        ));
        assert!(matches!(
            adam.tell(&[CandidateEvaluation::feasible(
                vec![1.0, 2.0],
                EvaluatedPoint::with_gradient(1.0, vec![0.1, f64::NAN]),
            )])
            .unwrap_err(),
            OptError::NonFiniteInput {
                context: "gradient",
                index: 1
            }
        ));

        // Valid retry succeeds after all rejected tell() calls, then double tell() is rejected.
        adam.tell(&[CandidateEvaluation::feasible(
            batch[0].clone(),
            EvaluatedPoint::with_gradient(1.0, vec![0.1, 0.2]),
        )])
        .unwrap();
        assert!(matches!(
            adam.tell(&[CandidateEvaluation::feasible(
                batch[0].clone(),
                EvaluatedPoint::with_gradient(1.0, vec![0.1, 0.2]),
            )])
            .unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "adam"
        ));
    }

    #[test]
    fn adam_direct_tell_overflow_rollback_and_post_termination() {
        let spec = ProblemSpec::new(vec![1.0, 2.0], None, None, Some(0.0)).unwrap();

        // Non-finite step overflow restores internal Adam state and keeps `pending == true`.
        let mut overflow_adam = AdamDesignOptimizer::with_lr(1e308).unwrap();
        overflow_adam.init(&spec).unwrap();
        let _ = overflow_adam.ask();
        assert!(matches!(
            overflow_adam
                .tell(&[CandidateEvaluation::feasible(
                    vec![1e308, 0.0],
                    EvaluatedPoint::with_gradient(1.0, vec![-1.0, 0.0]),
                )])
                .unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "adam"
        ));
        overflow_adam
            .tell(&[CandidateEvaluation::feasible(
                vec![0.0, 0.0],
                EvaluatedPoint::with_gradient(1.0, vec![0.0, 0.0]),
            )])
            .unwrap();

        // Post-termination tell() is also rejected cleanly.
        let mut done_adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        done_adam.init(&spec).unwrap();
        let b0 = done_adam.ask();
        done_adam
            .tell(&[CandidateEvaluation::infeasible(
                b0[0].clone(),
                InfeasibleDesign::new("bad start"),
            )])
            .unwrap();
        assert!(done_adam.ask().is_empty());
        assert!(matches!(
            done_adam
                .tell(&[CandidateEvaluation::infeasible(
                    b0[0].clone(),
                    InfeasibleDesign::new("late"),
                )])
                .unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "adam"
        ));
    }

    #[test]
    fn fd_direct_tell_validation_and_rollback() {
        let spec = ProblemSpec::new(vec![1.0, 2.0], None, None, Some(0.0)).unwrap();
        let mut fd = FdGradientDescent::with_lr_and_step(0.1, 1e-4).unwrap();
        fd.init(&spec).unwrap();
        assert!(matches!(
            fd.tell(&[]).unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "fd-gd"
        ));

        let fd_batch = fd.ask();
        assert_eq!(fd_batch.len(), 5);

        // Wrong count / wrong params len / non-finite params / non-finite loss preserve `pending`.
        assert!(matches!(
            fd.tell(&[]).unwrap_err(),
            OptError::EvaluationCountMismatch {
                expected: 5,
                actual: 0
            }
        ));
        let mut bad_len_evals: Vec<CandidateEvaluation> = fd_batch
            .iter()
            .map(|p| CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(1.0)))
            .collect();
        bad_len_evals[2].params = vec![0.0];
        assert!(matches!(
            fd.tell(&bad_len_evals).unwrap_err(),
            OptError::DimensionMismatch {
                context: "evaluation params",
                ..
            }
        ));
        let mut bad_param_evals: Vec<CandidateEvaluation> = fd_batch
            .iter()
            .map(|p| CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(1.0)))
            .collect();
        bad_param_evals[1].params[1] = f64::NEG_INFINITY;
        assert!(matches!(
            fd.tell(&bad_param_evals).unwrap_err(),
            OptError::NonFiniteInput {
                context: "evaluation params",
                index: 1
            }
        ));
        let mut bad_loss_evals: Vec<CandidateEvaluation> = fd_batch
            .iter()
            .map(|p| CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(1.0)))
            .collect();
        bad_loss_evals[3].outcome = Ok(EvaluatedPoint::loss_only(f64::NAN));
        assert!(matches!(
            fd.tell(&bad_loss_evals).unwrap_err(),
            OptError::NonFiniteInput {
                context: "evaluation loss",
                index: 3
            }
        ));

        // Valid retry succeeds because `pending` was preserved across all errors above!
        let good_evals: Vec<CandidateEvaluation> = fd_batch
            .iter()
            .map(|p| {
                let loss = p[0] * p[0] + p[1] * p[1];
                CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(loss))
            })
            .collect();
        fd.tell(&good_evals).unwrap();

        // Non-finite FD-GD step restores `pending` and Adam snapshot cleanly.
        let mut overflow_fd = FdGradientDescent::with_lr_and_step(1e308, 1.0).unwrap();
        let spec1 = ProblemSpec::new(vec![1e308], None, None, None).unwrap();
        overflow_fd.init(&spec1).unwrap();
        let ob = overflow_fd.ask();
        let bad_step_evals: Vec<CandidateEvaluation> = ob
            .iter()
            .map(|p| {
                let loss = if p[0] < 1e308 { 1e308 } else { 0.0 };
                CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(loss))
            })
            .collect();
        assert!(matches!(
            overflow_fd.tell(&bad_step_evals).unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "fd-gd"
        ));
        // Retry with safe zero-slope evaluations succeeds because `pending` was restored.
        let retry_evals: Vec<CandidateEvaluation> = ob
            .iter()
            .map(|p| CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(0.0)))
            .collect();
        overflow_fd.tell(&retry_evals).unwrap();
    }

    struct HugeStepOptimizer {
        step: usize,
    }

    impl DesignOptimizer for HugeStepOptimizer {
        fn name(&self) -> &'static str {
            "huge-step"
        }
        fn needs_gradient(&self) -> bool {
            false
        }
        fn init(&mut self, _spec: &ProblemSpec) -> Result<(), OptError> {
            self.step = 0;
            Ok(())
        }
        fn ask(&mut self) -> Vec<Vec<f64>> {
            match self.step {
                0 => vec![vec![0.0, 0.0], vec![800.0, 0.0]],
                _ => Vec::new(),
            }
        }
        fn tell(&mut self, evals: &[CandidateEvaluation]) -> Result<(), OptError> {
            assert!(evals[0].outcome.is_ok());
            assert!(evals[1].outcome.is_err());
            self.step += 1;
            Ok(())
        }
    }

    #[test]
    fn normalized_log_space_overflow_and_grad_len_fail_closed() {
        struct StrictFiniteProblem {
            wrong_grad_len: bool,
        }

        impl CoDesignProblem for StrictFiniteProblem {
            fn n_params(&self) -> usize {
                2
            }

            fn evaluate(&self, p: &[f64]) -> (f64, Vec<f64>) {
                self.try_evaluate(p).unwrap_or_else(|e| panic!("{e}"))
            }

            fn try_evaluate(&self, p: &[f64]) -> Result<(f64, Vec<f64>), InfeasibleDesign> {
                assert!(
                    p.iter().all(|v| v.is_finite()),
                    "Normalized must never forward non-finite physical params: {p:?}"
                );
                let grad = if self.wrong_grad_len {
                    vec![1.0]
                } else {
                    vec![2.0 * (p[0] - 1.0), 2.0 * (p[1] - 1.0)]
                };
                Ok(((p[0] - 1.0).powi(2) + (p[1] - 1.0).powi(2), grad))
            }

            fn try_evaluate_loss(&self, p: &[f64]) -> Result<f64, InfeasibleDesign> {
                assert!(
                    p.iter().all(|v| v.is_finite()),
                    "Normalized must never forward non-finite physical params: {p:?}"
                );
                Ok((p[0] - 1.0).powi(2) + (p[1] - 1.0).powi(2))
            }

            fn loss_lower_bound(&self) -> Option<f64> {
                Some(0.0)
            }
        }

        let prob = StrictFiniteProblem {
            wrong_grad_len: false,
        };
        let norm = Normalized::new(&prob, 1.0, true);
        // exp(800.0) overflows to +inf -> fail-closed InfeasibleDesign without panicking or calling inner.
        assert!(norm.try_evaluate(&[800.0, 0.0]).is_err());
        assert!(norm.try_evaluate_loss(&[800.0, 0.0]).is_err());

        // Inner returning wrong gradient length returns Err(InfeasibleDesign) cleanly.
        let bad_grad_prob = StrictFiniteProblem {
            wrong_grad_len: true,
        };
        let norm_bad = Normalized::new(&bad_grad_prob, 1.0, false);
        assert!(norm_bad.try_evaluate(&[1.0, 1.0]).is_err());

        // Normalized::optimize_with survives an external optimizer proposing `[800.0, 0.0]`.
        let mut huge = HugeStepOptimizer { step: 0 };
        let res = norm
            .optimize_with(&[1.0, 1.0], &mut huge, &RunConfig::default())
            .unwrap();
        assert_eq!(res.stop_reason, StopReason::LossTol);
        assert!(res.params.iter().all(|v| v.is_finite()));
    }

    struct LinearSlope {
        lower: Option<Vec<f64>>,
        upper: Option<Vec<f64>>,
    }

    impl ScalarObjective for LinearSlope {
        fn n_params(&self) -> usize {
            1
        }
        fn try_evaluate_loss(&self, p: &[f64]) -> Result<f64, InfeasibleDesign> {
            Ok(0.5 * p[0])
        }
        fn lower_bounds(&self) -> Option<Vec<f64>> {
            self.lower.clone()
        }
        fn upper_bounds(&self) -> Option<Vec<f64>> {
            self.upper.clone()
        }
        fn loss_lower_bound(&self) -> Option<f64> {
            None
        }
    }

    #[test]
    fn fd_denominator_overflow_relative_shrink_and_invalid_bounds() {
        // step = 1e308 at x = 0: x_plus = 1e308, x_minus = -1e308 -> x_plus - x_minus == +inf,
        // while f(±1e308) = ±5e307 are finite. Must fall back to one-sided difference and recover
        // exact slope 0.5 (not 0.0!).
        let lin = LinearSlope {
            lower: None,
            upper: None,
        };
        let fd_prob = FiniteDiffProblem::new(&lin, 1e308).unwrap();
        let (_loss, grad) = fd_prob.try_evaluate(&[0.0]).unwrap();
        assert!(
            (grad[0] - 0.5).abs() < 1e-12,
            "expected exact fallback slope 0.5, got {}",
            grad[0]
        );

        // Same overflow-safe fallback in FdGradientDescent.
        let mut fd_opt = FdGradientDescent::new(
            FdConfig::default()
                .with_lr(1.0)
                .with_fd_step(1e308)
                .with_relative_step(false)
                .with_use_adam(false),
        )
        .unwrap();
        let spec = ProblemSpec::new(vec![0.0], None, None, None).unwrap();
        fd_opt.init(&spec).unwrap();
        let batch = fd_opt.ask();
        let evals: Vec<CandidateEvaluation> = batch
            .iter()
            .map(|p| {
                CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(0.5 * p[0]))
            })
            .collect();
        fd_opt.tell(&evals).unwrap();
        let next = fd_opt.ask();
        assert!(
            (next[0][0] - (-0.5)).abs() < 1e-12,
            "expected descent to -0.5, got {}",
            next[0][0]
        );

        // FiniteDiffProblem rejects lb == +inf and ub == -inf cleanly.
        let invalid_lower = LinearSlope {
            lower: Some(vec![f64::INFINITY]),
            upper: None,
        };
        assert!(
            FiniteDiffProblem::new(&invalid_lower, 1e-4)
                .unwrap()
                .try_evaluate(&[0.0])
                .is_err()
        );
        let invalid_upper = LinearSlope {
            lower: None,
            upper: Some(vec![f64::NEG_INFINITY]),
        };
        assert!(
            FiniteDiffProblem::new(&invalid_upper, 1e-4)
                .unwrap()
                .try_evaluate(&[0.0])
                .is_err()
        );

        // Relative step overflow (fd_step = 10.0, x = 1e308) shrinks to finite h instead of sticking at +inf.
        let mut shrink_fd = FdGradientDescent::new(
            FdConfig::default()
                .with_lr(1.0)
                .with_fd_step(10.0)
                .with_relative_step(true)
                .with_use_adam(false),
        )
        .unwrap();
        shrink_fd
            .init(&ProblemSpec::new(vec![1e308], None, None, None).unwrap())
            .unwrap();
        let mut got_perturbation = false;
        for _ in 0..8 {
            let b = shrink_fd.ask();
            if b.len() > 1 {
                got_perturbation = true;
                break;
            }
            let evs: Vec<CandidateEvaluation> = b
                .iter()
                .map(|p| CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(0.0)))
                .collect();
            shrink_fd.tell(&evs).unwrap();
        }
        assert!(
            got_perturbation,
            "expected stencil shrink to recover finite relative perturbation"
        );
    }

    struct ImmediateStop;

    impl DesignOptimizer for ImmediateStop {
        fn name(&self) -> &'static str {
            "immediate-stop"
        }
        fn needs_gradient(&self) -> bool {
            false
        }
        fn init(&mut self, _spec: &ProblemSpec) -> Result<(), OptError> {
            Ok(())
        }
        fn ask(&mut self) -> Vec<Vec<f64>> {
            Vec::new()
        }
        fn tell(&mut self, _evaluations: &[CandidateEvaluation]) -> Result<(), OptError> {
            Ok(())
        }
    }

    #[test]
    fn overflow_safe_grad_clipping_lerp_and_round0_optimizer_stopped() {
        use crate::optimizer::clip_scale_l2;

        // Overflow-safe clip_scale_l2 for huge finite gradients.
        let s1 = clip_scale_l2(&[1e200], 1.0);
        assert!((1e200 * s1 - 1.0).abs() < 1e-12);
        assert_eq!(clip_scale_l2(&[1e200], 1e250), 1.0);
        let s_huge = clip_scale_l2(&[1e308, 1e308], 1e308);
        assert!(s_huge.is_finite() && s_huge > 0.0 && s_huge < 1.0);
        assert!((s_huge - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-12);

        // FdGradientDescent (use_adam = false) with lr = 1e200, grad = [1e110], max_grad_norm = 1.0
        // multiplies lr * (g * scale) without overflowing (lr * g).
        let mut fd = FdGradientDescent::new(
            FdConfig::default()
                .with_lr(1e200)
                .with_fd_step(1.0)
                .with_relative_step(false)
                .with_use_adam(false)
                .with_max_grad_norm(1.0),
        )
        .unwrap();
        fd.init(&ProblemSpec::new(vec![0.0], None, None, None).unwrap())
            .unwrap();
        let batch = fd.ask();
        let evals: Vec<CandidateEvaluation> = batch
            .iter()
            .map(|p| {
                CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(1e110 * p[0]))
            })
            .collect();
        fd.tell(&evals).unwrap();
        let next = fd.ask();
        assert!(next[0][0].is_finite());
        assert!((next[0][0] - (-1e200)).abs() / 1e200 < 1e-12);

        // Overflow-safe midpoint interpolation between -1e308 and +1e308.
        let mid = super::super::lerp_finite(-1e308, 1e308, 0.5);
        assert!(mid.is_finite() && mid == 0.0);

        // Round-0 empty ask() reports StopReason::OptimizerStopped (not Infeasible).
        let spec = ProblemSpec::new(vec![1.0], None, None, None).unwrap();
        let res = optimize_with_batch_evaluator(
            &spec,
            &mut ImmediateStop,
            &RunConfig::default(),
            |_, _| panic!("must not evaluate when ask() returns empty on round 0"),
        )
        .unwrap();
        assert_eq!(res.stop_reason, StopReason::OptimizerStopped);
        assert_eq!(res.evals, 0);
        assert_eq!(res.iters, 0);
    }

    #[derive(Debug, PartialEq)]
    enum Wire {
        None,
        F64(f64),
        Str(String),
    }

    struct WireSer;

    impl serde::Serializer for WireSer {
        type Ok = Wire;
        type Error = serde::de::value::Error;
        type SerializeSeq = serde::ser::Impossible<Wire, Self::Error>;
        type SerializeTuple = serde::ser::Impossible<Wire, Self::Error>;
        type SerializeTupleStruct = serde::ser::Impossible<Wire, Self::Error>;
        type SerializeTupleVariant = serde::ser::Impossible<Wire, Self::Error>;
        type SerializeMap = serde::ser::Impossible<Wire, Self::Error>;
        type SerializeStruct = serde::ser::Impossible<Wire, Self::Error>;
        type SerializeStructVariant = serde::ser::Impossible<Wire, Self::Error>;

        fn serialize_f64(self, v: f64) -> Result<Wire, Self::Error> {
            Ok(Wire::F64(v))
        }
        fn serialize_str(self, v: &str) -> Result<Wire, Self::Error> {
            Ok(Wire::Str(v.to_owned()))
        }
        fn serialize_none(self) -> Result<Wire, Self::Error> {
            Ok(Wire::None)
        }
        fn serialize_some<T: ?Sized + Serialize>(self, value: &T) -> Result<Wire, Self::Error> {
            value.serialize(self)
        }
        fn serialize_bool(self, _: bool) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_i8(self, _: i8) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_i16(self, _: i16) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_i32(self, _: i32) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_i64(self, _: i64) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_u8(self, _: u8) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_u16(self, _: u16) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_u32(self, _: u32) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_u64(self, _: u64) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_f32(self, _: f32) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_char(self, _: char) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_bytes(self, _: &[u8]) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_unit(self) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_unit_struct(self, _: &'static str) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_unit_variant(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
        ) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_newtype_struct<T: ?Sized + Serialize>(
            self,
            _: &'static str,
            _: &T,
        ) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_newtype_variant<T: ?Sized + Serialize>(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
            _: &T,
        ) -> Result<Wire, Self::Error> {
            unreachable!()
        }
        fn serialize_seq(self, _: Option<usize>) -> Result<Self::SerializeSeq, Self::Error> {
            unreachable!()
        }
        fn serialize_tuple(self, _: usize) -> Result<Self::SerializeTuple, Self::Error> {
            unreachable!()
        }
        fn serialize_tuple_struct(
            self,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeTupleStruct, Self::Error> {
            unreachable!()
        }
        fn serialize_tuple_variant(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeTupleVariant, Self::Error> {
            unreachable!()
        }
        fn serialize_map(self, _: Option<usize>) -> Result<Self::SerializeMap, Self::Error> {
            unreachable!()
        }
        fn serialize_struct(
            self,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeStruct, Self::Error> {
            unreachable!()
        }
        fn serialize_struct_variant(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeStructVariant, Self::Error> {
            unreachable!()
        }
    }

    struct WireDe(Wire);

    impl<'de> serde::Deserializer<'de> for WireDe {
        type Error = serde::de::value::Error;

        fn deserialize_any<V: serde::de::Visitor<'de>>(
            self,
            visitor: V,
        ) -> Result<V::Value, Self::Error> {
            match self.0 {
                Wire::None => visitor.visit_none(),
                Wire::F64(v) => visitor.visit_f64(v),
                Wire::Str(s) => visitor.visit_string(s),
            }
        }

        fn deserialize_option<V: serde::de::Visitor<'de>>(
            self,
            visitor: V,
        ) -> Result<V::Value, Self::Error> {
            match self.0 {
                Wire::None => visitor.visit_none(),
                other => visitor.visit_some(Self(other)),
            }
        }

        serde::forward_to_deserialize_any! {
            bool i8 i16 i32 i64 u8 u16 u32 u64 f32 f64 char str string bytes
            byte_buf unit unit_struct newtype_struct seq tuple tuple_struct
            map struct enum identifier ignored_any
        }
    }

    struct ZeroParamProb;

    impl CoDesignProblem for ZeroParamProb {
        fn n_params(&self) -> usize {
            0
        }
        fn evaluate(&self, _: &[f64]) -> (f64, Vec<f64>) {
            (0.0, Vec::new())
        }
        fn loss_lower_bound(&self) -> Option<f64> {
            None
        }
    }

    #[test]
    fn debug_impls_and_serde_defaults_and_sentinels() {
        let obj = BlackBoxQuadratic {
            target: [1.0, 2.0],
            lower: None,
            upper: None,
            feasible_max_x: f64::INFINITY,
        };
        let fd_prob = FiniteDiffProblem::new(&obj, 1e-4).unwrap();
        let norm = Normalized::new(&fd_prob, 2.0, true);
        let adam = AdamDesignOptimizer::with_lr(0.05).unwrap();
        let fd = FdGradientDescent::with_lr_and_step(0.05, 1e-4).unwrap();

        assert!(format!("{fd_prob:?}").contains("FiniteDiffProblem"));
        assert!(format!("{norm:?}").contains("Normalized"));
        assert!(format!("{adam:?}").contains("AdamDesignOptimizer"));
        assert!(format!("{fd:?}").contains("FdGradientDescent"));

        // `#[serde(default)]` deserializes empty maps to exact Default values.
        let empty_map = || {
            serde::de::value::MapDeserializer::<
                std::iter::Empty<(&str, ())>,
                serde::de::value::Error,
            >::new(std::iter::empty())
        };
        assert_eq!(
            RunConfig::deserialize(empty_map()).unwrap(),
            RunConfig::default()
        );
        assert_eq!(
            AdamConfig::deserialize(empty_map()).unwrap(),
            AdamConfig::default()
        );
        assert_eq!(
            FdConfig::deserialize(empty_map()).unwrap(),
            FdConfig::default()
        );

        // Non-finite sentinel serde round-trip preserves NaN, +inf, -inf, and finite values.
        let round_trip = |val: f64| {
            let wire = super::super::serialize_non_finite_f64(&val, WireSer).unwrap();
            super::super::deserialize_non_finite_f64(WireDe(wire)).unwrap()
        };
        assert_eq!(round_trip(3.25), 3.25);
        assert_eq!(round_trip(f64::INFINITY), f64::INFINITY);
        assert_eq!(round_trip(f64::NEG_INFINITY), f64::NEG_INFINITY);
        assert!(round_trip(f64::NAN).is_nan());
        assert!(
            super::super::deserialize_non_finite_f64(WireDe(Wire::Str("NaN".to_owned())))
                .unwrap()
                .is_nan()
        );
        assert!(
            super::super::deserialize_non_finite_f64(WireDe(Wire::Str("Bogus".to_owned())))
                .is_err()
        );

        // `serialize_grad_norm` only maps +inf to None and rejects NaN / -inf.
        assert_eq!(
            serialize_grad_norm(&f64::INFINITY, WireSer).unwrap(),
            Wire::None
        );
        assert_eq!(serialize_grad_norm(&1.5, WireSer).unwrap(), Wire::F64(1.5));
        assert!(serialize_grad_norm(&f64::NAN, WireSer).is_err());
        assert!(serialize_grad_norm(&f64::NEG_INFINITY, WireSer).is_err());

        // `Normalized::optimize_with` checks ZeroParams before DimensionMismatch.
        let zp = ZeroParamProb;
        let zp_norm = Normalized::new(&zp, 1.0, false);
        let mut adam2 = AdamDesignOptimizer::with_lr(0.1).unwrap();
        assert_eq!(
            zp_norm
                .optimize_with(&[1.0], &mut adam2, &RunConfig::default())
                .unwrap_err(),
            OptError::ZeroParams
        );
    }

    struct BinaryF64Ser;

    impl serde::Serializer for BinaryF64Ser {
        type Ok = f64;
        type Error = serde::de::value::Error;
        type SerializeSeq = serde::ser::Impossible<f64, Self::Error>;
        type SerializeTuple = serde::ser::Impossible<f64, Self::Error>;
        type SerializeTupleStruct = serde::ser::Impossible<f64, Self::Error>;
        type SerializeTupleVariant = serde::ser::Impossible<f64, Self::Error>;
        type SerializeMap = serde::ser::Impossible<f64, Self::Error>;
        type SerializeStruct = serde::ser::Impossible<f64, Self::Error>;
        type SerializeStructVariant = serde::ser::Impossible<f64, Self::Error>;

        fn is_human_readable(&self) -> bool {
            false
        }
        fn serialize_f64(self, v: f64) -> Result<f64, Self::Error> {
            Ok(v)
        }
        fn serialize_bool(self, _: bool) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_i8(self, _: i8) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_i16(self, _: i16) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_i32(self, _: i32) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_i64(self, _: i64) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_u8(self, _: u8) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_u16(self, _: u16) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_u32(self, _: u32) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_u64(self, _: u64) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_f32(self, _: f32) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_char(self, _: char) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_str(self, _: &str) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_bytes(self, _: &[u8]) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_none(self) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_some<T: ?Sized + Serialize>(self, _: &T) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_unit(self) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_unit_struct(self, _: &'static str) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_unit_variant(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
        ) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_newtype_struct<T: ?Sized + Serialize>(
            self,
            _: &'static str,
            _: &T,
        ) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_newtype_variant<T: ?Sized + Serialize>(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
            _: &T,
        ) -> Result<f64, Self::Error> {
            unreachable!()
        }
        fn serialize_seq(self, _: Option<usize>) -> Result<Self::SerializeSeq, Self::Error> {
            unreachable!()
        }
        fn serialize_tuple(self, _: usize) -> Result<Self::SerializeTuple, Self::Error> {
            unreachable!()
        }
        fn serialize_tuple_struct(
            self,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeTupleStruct, Self::Error> {
            unreachable!()
        }
        fn serialize_tuple_variant(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeTupleVariant, Self::Error> {
            unreachable!()
        }
        fn serialize_map(self, _: Option<usize>) -> Result<Self::SerializeMap, Self::Error> {
            unreachable!()
        }
        fn serialize_struct(
            self,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeStruct, Self::Error> {
            unreachable!()
        }
        fn serialize_struct_variant(
            self,
            _: &'static str,
            _: u32,
            _: &'static str,
            _: usize,
        ) -> Result<Self::SerializeStructVariant, Self::Error> {
            unreachable!()
        }
    }

    struct BinaryF64De(f64);

    impl<'de> serde::Deserializer<'de> for BinaryF64De {
        type Error = serde::de::value::Error;

        fn is_human_readable(&self) -> bool {
            false
        }

        fn deserialize_any<V: serde::de::Visitor<'de>>(
            self,
            _: V,
        ) -> Result<V::Value, Self::Error> {
            Err(serde::de::Error::custom(
                "AnyNotSupported in non-human-readable binary format",
            ))
        }

        fn deserialize_f64<V: serde::de::Visitor<'de>>(
            self,
            visitor: V,
        ) -> Result<V::Value, Self::Error> {
            visitor.visit_f64(self.0)
        }

        serde::forward_to_deserialize_any! {
            bool i8 i16 i32 i64 u8 u16 u32 u64 f32 char str string bytes
            byte_buf option unit unit_struct newtype_struct seq tuple tuple_struct
            map struct enum identifier ignored_any
        }
    }

    struct ConstGradProb {
        loss: f64,
        grad: f64,
        lower_bound: Option<f64>,
    }

    impl CoDesignProblem for ConstGradProb {
        fn n_params(&self) -> usize {
            1
        }
        fn evaluate(&self, _: &[f64]) -> (f64, Vec<f64>) {
            (self.loss, vec![self.grad])
        }
        fn loss_lower_bound(&self) -> Option<f64> {
            self.lower_bound
        }
    }

    #[test]
    fn adam_and_fd_reject_moment_overflow_and_avoid_intermediate_overflow() {
        let spec = ProblemSpec::new(vec![1.0], None, None, None).unwrap();

        // AdamDesignOptimizer rejects g = 1e160 (v[0] = +inf) and rolls back cleanly so
        // subsequent normal gradients still advance (no permanent freeze at zero step).
        let mut adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        adam.init(&spec).unwrap();
        let b0 = adam.ask();
        assert!(matches!(
            adam.tell(&[CandidateEvaluation::feasible(
                b0[0].clone(),
                EvaluatedPoint::with_gradient(1.0, vec![1e160]),
            )])
            .unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "adam"
        ));
        adam.tell(&[CandidateEvaluation::feasible(
            b0[0].clone(),
            EvaluatedPoint::with_gradient(1.0, vec![1.0]),
        )])
        .unwrap();
        let b1 = adam.ask();
        assert!(
            b1[0][0] < 0.95,
            "Adam must still advance after rolled-back v overflow, got {}",
            b1[0][0]
        );

        // Large lr * m_hat does not overflow when m_hat / (sqrt(v_hat) + eps) is O(1).
        let mut big_lr = AdamDesignOptimizer::with_lr(1e200).unwrap();
        big_lr
            .init(&ProblemSpec::new(vec![0.0], None, None, None).unwrap())
            .unwrap();
        let bl0 = big_lr.ask();
        big_lr
            .tell(&[CandidateEvaluation::feasible(
                bl0[0].clone(),
                EvaluatedPoint::with_gradient(1.0, vec![1e150]),
            )])
            .unwrap();
        let bl1 = big_lr.ask();
        assert!(bl1[0][0].is_finite() && (bl1[0][0] - (-1e200)).abs() / 1e200 < 1e-12);

        // Finite v[0] = 1e307 whose v[0]/bc2 overflows still takes a clean step via sqrt(v)/sqrt(bc2).
        let mut vhat_adam = AdamDesignOptimizer::with_lr(0.1).unwrap();
        vhat_adam.init(&spec).unwrap();
        let vh0 = vhat_adam.ask();
        vhat_adam
            .tell(&[CandidateEvaluation::feasible(
                vh0[0].clone(),
                EvaluatedPoint::with_gradient(1.0, vec![1e155]),
            )])
            .unwrap();
        let vh1 = vhat_adam.ask();
        assert!(
            (vh1[0][0] - 0.9).abs() < 1e-12,
            "expected clean Adam step to 0.9, got {}",
            vh1[0][0]
        );

        // FdGradientDescent (use_adam = true) rejects v[0] = +inf and preserves pending batch.
        let mut fd = FdGradientDescent::with_lr_and_step(0.1, 1.0).unwrap();
        fd.init(&ProblemSpec::new(vec![0.0], None, None, None).unwrap())
            .unwrap();
        let fdb = fd.ask();
        let huge_evals: Vec<CandidateEvaluation> = fdb
            .iter()
            .map(|p| {
                CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(1e160 * p[0]))
            })
            .collect();
        assert!(matches!(
            fd.tell(&huge_evals).unwrap_err(),
            OptError::OptimizerError { ref optimizer, .. } if optimizer == "fd-gd"
        ));
        let ok_evals: Vec<CandidateEvaluation> = fdb
            .iter()
            .map(|p| CandidateEvaluation::feasible(p.clone(), EvaluatedPoint::loss_only(p[0])))
            .collect();
        fd.tell(&ok_evals).unwrap();
    }

    #[test]
    fn non_human_readable_binary_serde_and_loss_tol_zero() {
        // Non-human-readable formats (bincode / postcard) round-trip raw IEEE-754 f64
        // without ever invoking `deserialize_any`.
        for val in [3.25_f64, f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
            let encoded = super::super::serialize_non_finite_f64(&val, BinaryF64Ser).unwrap();
            let decoded = super::super::deserialize_non_finite_f64(BinaryF64De(encoded)).unwrap();
            if val.is_nan() {
                assert!(decoded.is_nan());
            } else {
                assert_eq!(decoded, val);
            }
        }

        // `loss_tol == 0.0` disables `StopReason::LossTol` even when `loss < loss_lower_bound`
        // by floating-point rounding (both in `optimize_with_batch_evaluator` and classic `optimize`).
        let spec = ProblemSpec::new(vec![0.0], None, None, Some(1.0)).unwrap();
        let mut adam = AdamDesignOptimizer::with_lr(0.01).unwrap();
        let res = optimize_with_batch_evaluator(
            &spec,
            &mut adam,
            &RunConfig::default().with_max_iters(2).with_loss_tol(0.0),
            |batch, _| {
                vec![CandidateEvaluation::feasible(
                    batch[0].clone(),
                    EvaluatedPoint::with_gradient(1.0 - 1e-15, vec![1.0]),
                )]
            },
        )
        .unwrap();
        assert_eq!(res.stop_reason, StopReason::MaxIters);

        let prob = ConstGradProb {
            loss: 1.0 - 1e-15,
            grad: 1.0,
            lower_bound: Some(1.0),
        };
        let classic = optimize(
            &prob,
            &[0.0],
            &OptConfig {
                max_iters: 2,
                loss_tol: 0.0,
                grad_tol: 0.0,
                ..OptConfig::default()
            },
        );
        assert_eq!(classic.stop_reason, StopReason::MaxIters);
    }

    #[test]
    fn normalized_underflow_scaling_overflow_fd_numerator_and_fd_builders() {
        let prob = Quadratic2D {
            target: [1.0, 1.0],
            lower: None,
            upper: None,
            feasible_max_x: f64::INFINITY,
        };
        let norm_log = Normalized::new(&prob, 1.0, true);
        // exp(-800.0) underflows to 0.0 -> rejected as InfeasibleDesign in both paths.
        let err_eval = norm_log.try_evaluate(&[-800.0, 0.0]).unwrap_err();
        assert!(err_eval.reason.contains("log_space"));
        assert!(norm_log.try_evaluate_loss(&[-800.0, 0.0]).is_err());

        // Linear-space non-finite error message does not falsely mention `log_space`.
        let norm_lin = Normalized::new(&prob, 1.0, false);
        let err_lin = norm_lin.try_evaluate(&[f64::NAN, 0.0]).unwrap_err();
        assert!(!err_lin.reason.contains("log_space"));
        let err_lin_loss = norm_lin.try_evaluate_loss(&[f64::NAN, 0.0]).unwrap_err();
        assert!(!err_lin_loss.reason.contains("log_space"));

        // Intermediate `loss_scale * x` overflow avoided when `x * g` is finite,
        // and intermediate `x * g` underflow avoided when `loss_scale * x` is finite.
        let tiny_grad = ConstGradProb {
            loss: 0.0,
            grad: 1e-300,
            lower_bound: Some(0.0),
        };
        let norm_scale = Normalized::new(&tiny_grad, 1e200, true); // loss_scale = 1e200
        let (_, grad) = norm_scale.try_evaluate(&[1e200_f64.ln()]).unwrap();
        assert!(grad[0].is_finite() && (grad[0] - 1e100).abs() / 1e100 < 1e-12);

        let subnormal_grad = ConstGradProb {
            loss: 0.0,
            grad: 1e-163,
            lower_bound: Some(0.0),
        };
        let norm_underflow = Normalized::new(&subnormal_grad, 1e308, true);
        let (_, grad_u) = norm_underflow.try_evaluate(&[1e-163_f64.ln()]).unwrap();
        assert!(grad_u[0].is_finite() && (grad_u[0] - 1e-18).abs() / 1e-18 < 1e-12);

        // `fd_derivative` handles numerator overflow `fp - fm == +inf` when `dx > 1.0`.
        let g = super::super::fd_derivative(0.0, 0.0, Some((10.0, 1e308)), Some((-10.0, -1e308)));
        assert!((g.unwrap() - 1e307).abs() / 1e307 < 1e-12);

        // `FdConfig::with_betas` and `with_eps` builders.
        let cfg = FdConfig::default().with_betas(0.8, 0.99).with_eps(1e-6);
        assert_eq!(cfg.beta1, 0.8);
        assert_eq!(cfg.beta2, 0.99);
        assert_eq!(cfg.eps, 1e-6);
        assert!(cfg.validate().is_ok());
    }
}
