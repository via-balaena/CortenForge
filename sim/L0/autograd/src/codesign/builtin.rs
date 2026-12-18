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

use serde::{Deserialize, Serialize};

use crate::optimizer::{Optimizer, OptimizerConfig, deserialize_grad_norm, serialize_grad_norm};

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
    opt: Box<dyn Optimizer>,
    next_candidate: Option<Vec<f64>>,
    last_feasible: Option<Vec<f64>>,
    full_step_target: Option<Vec<f64>>,
    backtrack_count: usize,
    backtrack_alpha: f64,
}

/// Built-in gradient-based Adam optimizer implementing [`DesignOptimizer`].
///
/// Wraps [`OptimizerConfig::Adam`] with box clamping and ask–tell feasibility
/// backtracking so fail-closed forward models never crash the optimization loop.
pub struct AdamDesignOptimizer {
    config: AdamConfig,
    state: Option<AdamState>,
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

        let opt = OptimizerConfig::Adam {
            lr: self.config.lr,
            beta1: self.config.beta1,
            beta2: self.config.beta2,
            eps: self.config.eps,
            max_grad_norm: self.config.max_grad_norm,
        }
        .build(spec.n_params);

        self.state = Some(AdamState {
            spec: spec.clone(),
            opt,
            next_candidate: Some(start),
            last_feasible: None,
            full_step_target: None,
            backtrack_count: 0,
            backtrack_alpha: 1.0,
        });
        Ok(())
    }

    fn ask(&mut self) -> Vec<Vec<f64>> {
        self.state
            .as_ref()
            .and_then(|s| s.next_candidate.clone())
            .map_or_else(Vec::new, |cand| vec![cand])
    }

    fn tell(&mut self, evaluations: &[CandidateEvaluation]) -> Result<(), OptError> {
        let Some(state) = self.state.as_mut() else {
            return Err(OptError::NotInitialized);
        };
        if evaluations.len() != 1 {
            return Err(OptError::EvaluationCountMismatch {
                expected: 1,
                actual: evaluations.len(),
            });
        }

        let eval = &evaluations[0];
        if let Ok(pt) = &eval.outcome {
            let Some(ref grad) = pt.gradient else {
                return Err(OptError::GradientRequired {
                    optimizer: "adam".to_owned(),
                });
            };
            if grad.len() != state.spec.n_params {
                return Err(OptError::DimensionMismatch {
                    context: "gradient",
                    expected: state.spec.n_params,
                    actual: grad.len(),
                });
            }

            let mut next = eval.params.clone();
            state.last_feasible = Some(eval.params.clone());
            state.opt.step_in_place(&mut next, grad, false);
            state.spec.clamp(&mut next);
            if next.iter().any(|v| !v.is_finite()) {
                return Err(OptError::OptimizerError {
                    optimizer: "adam".to_owned(),
                    message: "Adam step produced non-finite parameters".to_owned(),
                });
            }
            state.full_step_target = Some(next.clone());
            state.backtrack_count = 0;
            state.backtrack_alpha = 1.0;
            state.next_candidate = Some(next);
        } else {
            if !self.config.reject_infeasible {
                state.next_candidate = None;
                return Ok(());
            }
            let (Some(prev), Some(target)) = (&state.last_feasible, &state.full_step_target) else {
                // Initial guess itself was infeasible — stop cleanly.
                state.next_candidate = None;
                return Ok(());
            };
            state.backtrack_count += 1;
            state.backtrack_alpha *= 0.5;
            if state.backtrack_count > self.config.max_backtrack_halvings
                || state.backtrack_alpha == 0.0
            {
                state.next_candidate = None;
                return Ok(());
            }
            let alpha = state.backtrack_alpha;
            let mut trial: Vec<f64> = prev
                .iter()
                .zip(target)
                .map(|(&p, &t)| alpha.mul_add(t - p, p))
                .collect();
            state.spec.clamp(&mut trial);
            if trial == *prev {
                state.next_candidate = None;
            } else {
                state.next_candidate = Some(trial);
            }
        }
        Ok(())
    }
}

// =============================================================================
// Built-in 2: FdGradientDescent (derivative-free batched FD)
// =============================================================================

/// Hyperparameters for [`FdGradientDescent`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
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
    opt: Option<Box<dyn Optimizer>>,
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
            OptimizerConfig::Adam {
                lr: self.config.lr,
                beta1: self.config.beta1,
                beta2: self.config.beta2,
                eps: self.config.eps,
                max_grad_norm: self.config.max_grad_norm,
            }
            .build(spec.n_params)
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

            let base_h = if self.config.relative_step {
                self.config.fd_step * x_i.abs().max(1.0)
            } else {
                self.config.fd_step
            };
            let h = base_h * state.stencil_scale;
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
        let Some(pending) = state.pending.take() else {
            return Err(OptError::OptimizerError {
                optimizer: "fd-gd".to_owned(),
                message: "tell() called without a preceding ask()".to_owned(),
            });
        };

        match pending {
            FdPendingBatch::BacktrackProbe => {
                if evaluations.len() != 1 {
                    return Err(OptError::EvaluationCountMismatch {
                        expected: 1,
                        actual: evaluations.len(),
                    });
                }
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
            } => step_fd_stencil(
                state,
                &self.config,
                evaluations,
                expected_len,
                &slots,
                &pinned,
            ),
        }
    }
}

fn step_fd_stencil(
    state: &mut FdState,
    config: &FdConfig,
    evaluations: &[CandidateEvaluation],
    expected_len: usize,
    slots: &[(Option<usize>, Option<usize>)],
    pinned: &[bool],
) -> Result<(), OptError> {
    if evaluations.len() != expected_len {
        return Err(OptError::EvaluationCountMismatch {
            expected: expected_len,
            actual: evaluations.len(),
        });
    }
    let Ok(ref center_pt) = evaluations[0].outcome else {
        advance_fd_backtrack(state, config.max_backtrack_halvings);
        return Ok(());
    };

    let center_x = &evaluations[0].params;
    let f0 = center_pt.loss;
    state.last_feasible = Some(center_x.clone());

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

        let g_i = match (plus_eval, minus_eval) {
            (Some((xp, fp)), Some((xm, fm))) if (xp - xm) > 0.0 => Some((fp - fm) / (xp - xm)),
            (Some((xp, fp)), _) if (xp - center_x[i]) > 0.0 => Some((fp - f0) / (xp - center_x[i])),
            (_, Some((xm, fm))) if (center_x[i] - xm) > 0.0 => Some((f0 - fm) / (center_x[i] - xm)),
            _ => None,
        };

        if let Some(g) = g_i
            && g.is_finite()
        {
            grad[i] = g;
            usable_unpinned += 1;
        }
    }

    if unpinned_count == 0 {
        state.done = true;
        return Ok(());
    }
    if usable_unpinned == 0 {
        state.stencil_shrinks += 1;
        state.stencil_scale *= 0.5;
        if state.stencil_shrinks > config.max_backtrack_halvings || state.stencil_scale == 0.0 {
            state.done = true;
        }
        return Ok(());
    }

    state.stencil_scale = 1.0;
    state.stencil_shrinks = 0;

    let mut next = center_x.clone();
    if let Some(ref mut opt) = state.opt {
        opt.step_in_place(&mut next, &grad, false);
    } else {
        let g_norm = grad.iter().map(|g| g * g).sum::<f64>().sqrt();
        let scale = if g_norm > config.max_grad_norm {
            config.max_grad_norm / g_norm
        } else {
            1.0
        };
        for (p, &g) in next.iter_mut().zip(&grad) {
            *p -= config.lr * g * scale;
        }
    }
    state.spec.clamp(&mut next);
    if next.iter().any(|v| !v.is_finite()) {
        return Err(OptError::OptimizerError {
            optimizer: "fd-gd".to_owned(),
            message: "FD-GD step produced non-finite parameters".to_owned(),
        });
    }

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
        .map(|(&p, &t)| alpha.mul_add(t - p, p))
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
        /// Minimal deterministic coordinate-pattern "pocket" batch search —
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
                "pattern-pocket"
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
        let mut pocket = PatternSearchOptimizer {
            radius: 0.5,
            min_radius: 1e-4,
            center: Vec::new(),
            best_loss: f64::INFINITY,
            spec: None,
            done: false,
        };

        let mut max_batch_seen = 0usize;
        let cfg = RunConfig::default().with_max_iters(200).with_loss_tol(0.0);
        let res = optimize_with_batch_evaluator(&spec, &mut pocket, &cfg, |batch, needs_grad| {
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
}
