//! Engine-agnostic co-design problem traits and pluggable ask–tell optimizer seam.
//!
//! This module lives in Layer 0 (`sim-autograd`) so both CortenForge's own
//! differentiable physics targets (`cf-codesign`, `sim-coupling`, `sim-soft`)
//! and external / third-party optimizers (gradient-based, derivative-free,
//! Bayesian, evolutionary, or parallel batch optimizers) can compose through
//! one stable, zero-Bevy, WASM-clean contract.
//!
//! # Two sides of the seam
//!
//! - **Problems**:
//!   - [`CoDesignProblem`] — differentiable design objective mapping a parameter
//!     vector to `(loss, gradient)`, with fallible [`CoDesignProblem::try_evaluate`]
//!     and loss-only [`CoDesignProblem::try_evaluate_loss`] paths, optional box
//!     bounds (`lower_bounds` / `upper_bounds`), and an explicit
//!     [`CoDesignProblem::loss_lower_bound`] for sound stopping.
//!   - [`ScalarObjective`] — minimal trait for black-box or non-differentiable
//!     objectives that compute scalar loss only. Drives derivative-free
//!     optimizers directly via [`optimize_scalar_with`], or adapts to
//!     [`CoDesignProblem`] via [`FiniteDiffProblem`].
//!   - [`Normalized`] — problem combinator adding dimensionless residual scaling
//!     and optional log-space relative parameter steps.
//! - **Optimizers**:
//!   - [`DesignOptimizer`] — stateful ask–tell, batch-capable optimizer trait.
//!     Implement this trait in any downstream crate to plug a custom optimizer
//!     into CortenForge problems via [`optimize_with`], [`optimize_scalar_with`],
//!     or [`optimize_with_batch_evaluator`] (for parallel batch evaluation).
//!   - Built-in defaults in [`builtin`]: [`AdamDesignOptimizer`] (gradient-based,
//!     feasibility-backtracking) and [`FdGradientDescent`] (derivative-free
//!     batched central finite-difference descent).

use std::fmt;

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::OptimizerConfig;

pub mod builtin;
pub use builtin::{AdamConfig, AdamDesignOptimizer, FdConfig, FdGradientDescent};

// =============================================================================
// Serde helpers for non-finite sentinel values (JSON-safe round-trips)
// =============================================================================

#[derive(Serialize, Deserialize)]
#[serde(untagged)]
enum FloatWire {
    Finite(f64),
    Tag(String),
}

#[allow(clippy::trivially_copy_pass_by_ref)] // serde requires &f64
fn serialize_non_finite_f64<S: serde::Serializer>(val: &f64, s: S) -> Result<S::Ok, S::Error> {
    if !s.is_human_readable() {
        return s.serialize_f64(*val);
    }
    if val.is_nan() {
        s.serialize_none()
    } else if *val == f64::INFINITY {
        s.serialize_some("Infinity")
    } else if *val == f64::NEG_INFINITY {
        s.serialize_some("-Infinity")
    } else {
        s.serialize_some(val)
    }
}

fn deserialize_non_finite_f64<'de, D: serde::Deserializer<'de>>(d: D) -> Result<f64, D::Error> {
    if !d.is_human_readable() {
        return f64::deserialize(d);
    }
    let opt: Option<FloatWire> = Option::deserialize(d)?;
    match opt {
        None => Ok(f64::NAN),
        Some(FloatWire::Finite(v)) => Ok(v),
        Some(FloatWire::Tag(tag)) => match tag.as_str() {
            "Infinity" => Ok(f64::INFINITY),
            "-Infinity" => Ok(f64::NEG_INFINITY),
            "NaN" => Ok(f64::NAN),
            other => Err(serde::de::Error::custom(format!(
                "invalid non-finite float sentinel: {other}"
            ))),
        },
    }
}

#[allow(clippy::ref_option)] // serde field helper signature matches &Option<Vec<f64>>
fn serialize_lower_bounds<S: serde::Serializer>(
    val: &Option<Vec<f64>>,
    s: S,
) -> Result<S::Ok, S::Error> {
    match val {
        None => s.serialize_none(),
        Some(bounds) => {
            let mut encoded = Vec::with_capacity(bounds.len());
            for &b in bounds {
                if b == f64::NEG_INFINITY {
                    encoded.push(None);
                } else if b.is_finite() {
                    encoded.push(Some(b));
                } else {
                    return Err(serde::ser::Error::custom(format!(
                        "invalid lower bound value: {b}"
                    )));
                }
            }
            s.serialize_some(&encoded)
        }
    }
}

fn deserialize_lower_bounds<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<Option<Vec<f64>>, D::Error> {
    let opt: Option<Vec<Option<f64>>> = Option::deserialize(d)?;
    Ok(opt.map(|v| {
        v.into_iter()
            .map(|b| b.unwrap_or(f64::NEG_INFINITY))
            .collect()
    }))
}

#[allow(clippy::ref_option)] // serde field helper signature matches &Option<Vec<f64>>
fn serialize_upper_bounds<S: serde::Serializer>(
    val: &Option<Vec<f64>>,
    s: S,
) -> Result<S::Ok, S::Error> {
    match val {
        None => s.serialize_none(),
        Some(bounds) => {
            let mut encoded = Vec::with_capacity(bounds.len());
            for &b in bounds {
                if b == f64::INFINITY {
                    encoded.push(None);
                } else if b.is_finite() {
                    encoded.push(Some(b));
                } else {
                    return Err(serde::ser::Error::custom(format!(
                        "invalid upper bound value: {b}"
                    )));
                }
            }
            s.serialize_some(&encoded)
        }
    }
}

fn deserialize_upper_bounds<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<Option<Vec<f64>>, D::Error> {
    let opt: Option<Vec<Option<f64>>> = Option::deserialize(d)?;
    Ok(opt.map(|v| v.into_iter().map(|b| b.unwrap_or(f64::INFINITY)).collect()))
}

/// Overflow-safe interpolation between two finite points with `alpha in (0, 1]`.
pub(crate) fn lerp_finite(prev: f64, target: f64, alpha: f64) -> f64 {
    let diff = target - prev;
    if diff.is_finite() {
        alpha.mul_add(diff, prev)
    } else {
        (1.0 - alpha).mul_add(prev, alpha * target)
    }
}

fn finite_pos_diff(a: f64, b: f64) -> Option<f64> {
    let d = a - b;
    (d.is_finite() && d > 0.0).then_some(d)
}

fn fd_quotient(a: f64, b: f64, dx: f64) -> Option<f64> {
    let diff = a - b;
    let q = if diff.is_finite() {
        diff / dx
    } else {
        a / dx - b / dx
    };
    q.is_finite().then_some(q)
}

/// Compute an overflow-safe finite-difference derivative using central difference
/// when both sides have a finite positive span and finite quotient, falling back
/// cleanly to forward or backward one-sided differences.
pub(crate) fn fd_derivative(
    x_i: f64,
    f0: f64,
    plus: Option<(f64, f64)>,
    minus: Option<(f64, f64)>,
) -> Option<f64> {
    if let (Some((xp, fp)), Some((xm, fm))) = (plus, minus)
        && let Some(dx) = finite_pos_diff(xp, xm)
        && let Some(g) = fd_quotient(fp, fm, dx)
    {
        return Some(g);
    }
    if let Some((xp, fp)) = plus
        && let Some(dx) = finite_pos_diff(xp, x_i)
        && let Some(g) = fd_quotient(fp, f0, dx)
    {
        return Some(g);
    }
    if let Some((xm, fm)) = minus
        && let Some(dx) = finite_pos_diff(x_i, xm)
        && let Some(g) = fd_quotient(f0, fm, dx)
    {
        return Some(g);
    }
    None
}

// =============================================================================
// Error & Feasibility Types
// =============================================================================

/// The co-design objective could not be evaluated at a parameter point because the
/// underlying forward model **fail-closed** there — a *genuinely infeasible* design,
/// not a bug.
///
/// Carries a human-readable `reason`; the [`CoDesignProblem`] and [`ScalarObjective`]
/// traits stay decoupled from any specific forward-model error type, so physics
/// solvers, CAD kernels, and mock fixtures can all report infeasibility uniformly.
///
/// `#[non_exhaustive]`: construct via [`InfeasibleDesign::new`] (or [`From`]) so
/// structured cause fields can be added later without breaking callers.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub struct InfeasibleDesign {
    /// Human-readable description of why the design is infeasible.
    pub reason: String,
}

impl InfeasibleDesign {
    /// Construct from any reason string.
    #[must_use]
    pub fn new(reason: impl Into<String>) -> Self {
        Self {
            reason: reason.into(),
        }
    }
}

impl fmt::Display for InfeasibleDesign {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "infeasible design: {}", self.reason)
    }
}

impl std::error::Error for InfeasibleDesign {}

/// Error returned when setting up or running a [`DesignOptimizer`].
#[derive(Debug, Clone, PartialEq, Error)]
#[non_exhaustive]
pub enum OptError {
    /// The problem reported zero design parameters (`n_params() == 0`).
    #[error("optimization problem must have at least one parameter (n_params == 0)")]
    ZeroParams,

    /// A parameter, bound, candidate, or gradient vector had an unexpected length.
    #[error("{context} length mismatch: expected {expected}, got {actual}")]
    DimensionMismatch {
        /// Which vector had the wrong length.
        context: &'static str,
        /// Required length (`n_params`).
        expected: usize,
        /// Observed length.
        actual: usize,
    },

    /// A parameter, bound, candidate, loss, or gradient contained `NaN` or `±inf`.
    #[error("{context} contains non-finite value at index {index}")]
    NonFiniteInput {
        /// Which value was non-finite.
        context: &'static str,
        /// Zero-based index of the offending component (or candidate).
        index: usize,
    },

    /// Box bounds at `index` are inverted or impossible to satisfy (`lower > upper`,
    /// `lower == +inf`, or `upper == -inf`).
    #[error("invalid bounds at parameter {index}: lower={lower}, upper={upper}")]
    InvalidBounds {
        /// Parameter index.
        index: usize,
        /// Lower bound value.
        lower: f64,
        /// Upper bound value.
        upper: f64,
    },

    /// An optimizer or run configuration parameter is invalid.
    #[error("invalid optimizer configuration: {message}")]
    InvalidConfig {
        /// Description of the invalid configuration value.
        message: String,
    },

    /// A gradient-requiring optimizer was passed to a loss-only entry point (or
    /// received an evaluation without a gradient).
    #[error(
        "optimizer `{optimizer}` requires gradients; wrap the ScalarObjective in \
         FiniteDiffProblem or use a derivative-free DesignOptimizer"
    )]
    GradientRequired {
        /// Name of the optimizer that required gradients.
        optimizer: String,
    },

    /// The number of [`CandidateEvaluation`] items did not match the preceding
    /// [`DesignOptimizer::ask`] batch size.
    #[error("evaluation batch length mismatch: expected {expected}, got {actual}")]
    EvaluationCountMismatch {
        /// Number of candidates proposed by `ask()`.
        expected: usize,
        /// Number of evaluations supplied to `tell()`.
        actual: usize,
    },

    /// [`DesignOptimizer::tell`] (or [`DesignOptimizer::ask`]) was invoked before
    /// [`DesignOptimizer::init`].
    #[error("optimizer was used before init() was called")]
    NotInitialized,

    /// An external [`DesignOptimizer`] returned an optimizer-specific failure.
    #[error("optimizer `{optimizer}` failed: {message}")]
    OptimizerError {
        /// Name of the failing optimizer.
        optimizer: String,
        /// Failure detail.
        message: String,
    },
}

// =============================================================================
// Problem Traits
// =============================================================================

/// A differentiable design objective driven by [`optimize`] or [`optimize_with`]:
/// maps a parameter vector to a scalar loss and its gradient.
///
/// Object-safe so optimizers can hold `&dyn CoDesignProblem`. Every design
/// objective — material, geometry, structural, control policy, joint, system-ID —
/// implements this and plugs into the same optimization loop.
pub trait CoDesignProblem {
    /// Number of design parameters.
    fn n_params(&self) -> usize;

    /// `(loss, gradient)` at `params`. `gradient.len()` must equal
    /// [`n_params`](Self::n_params).
    fn evaluate(&self, params: &[f64]) -> (f64, Vec<f64>);

    /// Fallible form of [`evaluate`](Self::evaluate): `Ok((loss, gradient))`, or
    /// `Err` carrying [`InfeasibleDesign`] if the forward model fail-closes at `params` (a
    /// genuinely infeasible design, not a bug).
    ///
    /// Default: `Ok(self.evaluate(params))` — for smooth objectives that never
    /// fail-close. Fail-close-prone problems override this to return `Err` rather
    /// than panicking, and route their own `evaluate` through it.
    ///
    /// # Errors
    /// Returns [`InfeasibleDesign`] when evaluation is infeasible at `params`.
    fn try_evaluate(&self, params: &[f64]) -> Result<(f64, Vec<f64>), InfeasibleDesign> {
        Ok(self.evaluate(params))
    }

    /// Scalar-loss-only fallible evaluation for derivative-free optimizers and
    /// line searches.
    ///
    /// Default: calls [`Self::try_evaluate`] and discards the gradient. Problems
    /// with an expensive backward/adjoint pass should override this to run only
    /// the forward evaluation when driven by a derivative-free [`DesignOptimizer`].
    ///
    /// # Errors
    /// Returns [`InfeasibleDesign`] when evaluation is infeasible at `params`.
    fn try_evaluate_loss(&self, params: &[f64]) -> Result<f64, InfeasibleDesign> {
        self.try_evaluate(params).map(|(loss, _)| loss)
    }

    /// Optional per-parameter lower bounds, clamped after each optimizer step
    /// (e.g. a positive-stiffness floor `μ > 0`). Individual unbounded coordinates
    /// may use `f64::NEG_INFINITY`. Default: unconstrained.
    fn lower_bounds(&self) -> Option<Vec<f64>> {
        None
    }

    /// Optional per-parameter upper bounds, clamped after each optimizer step
    /// (e.g. an actuator saturation or geometric envelope limit). Individual
    /// unbounded coordinates may use `f64::INFINITY`. Default: unconstrained.
    fn upper_bounds(&self) -> Option<Vec<f64>> {
        None
    }

    /// A lower bound on this problem's loss — **not necessarily tight** — or `None`
    /// if no bound is known.
    ///
    /// This is what makes [`OptConfig::loss_tol`] / [`RunConfig::loss_tol`] sound:
    /// the optimizer stops when `loss − bound < loss_tol`, guaranteeing
    /// `loss < optimum + loss_tol` for any `bound ≤ optimum`. Returning `None`
    /// disables the loss-tolerance criterion entirely.
    ///
    /// There is deliberately **no default**: every implementor must state either a
    /// valid lower bound or `None`.
    fn loss_lower_bound(&self) -> Option<f64>;
}

/// Minimal object-safe objective trait for black-box or non-differentiable
/// simulations that compute only a scalar loss (no analytic gradient).
///
/// Drive directly with any derivative-free [`DesignOptimizer`] via
/// [`optimize_scalar_with`], or wrap in [`FiniteDiffProblem`] to lift into a
/// full [`CoDesignProblem`] compatible with gradient-based optimizers.
pub trait ScalarObjective {
    /// Number of design parameters.
    fn n_params(&self) -> usize;

    /// Evaluate the scalar objective loss at `params`, returning an `Err`
    /// carrying [`InfeasibleDesign`] if the forward model fail-closes there.
    ///
    /// # Errors
    /// Returns [`InfeasibleDesign`] when evaluation is infeasible at `params`.
    fn try_evaluate_loss(&self, params: &[f64]) -> Result<f64, InfeasibleDesign>;

    /// Optional per-parameter lower bounds (`f64::NEG_INFINITY` for unbounded
    /// coordinates). Default: unconstrained.
    fn lower_bounds(&self) -> Option<Vec<f64>> {
        None
    }

    /// Optional per-parameter upper bounds (`f64::INFINITY` for unbounded
    /// coordinates). Default: unconstrained.
    fn upper_bounds(&self) -> Option<Vec<f64>> {
        None
    }

    /// Known lower bound on the objective loss for sound `loss_tol` stopping,
    /// or `None` if unbounded / unknown.
    fn loss_lower_bound(&self) -> Option<f64>;
}

/// Adapts any [`ScalarObjective`] into a [`CoDesignProblem`] using bounds-aware
/// central finite differences (with automatic one-sided fallback at box
/// boundaries or infeasible neighbors).
///
/// When driven by a derivative-free [`DesignOptimizer`] (`needs_gradient() == false`),
/// [`CoDesignProblem::try_evaluate_loss`] forwards directly to the inner
/// [`ScalarObjective`] with zero finite-difference overhead.
pub struct FiniteDiffProblem<'a> {
    inner: &'a dyn ScalarObjective,
    step: f64,
    relative_step: bool,
}

impl fmt::Debug for FiniteDiffProblem<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FiniteDiffProblem")
            .field("n_params", &self.inner.n_params())
            .field("step", &self.step)
            .field("relative_step", &self.relative_step)
            .finish()
    }
}

impl<'a> FiniteDiffProblem<'a> {
    /// Create a finite-difference wrapper with absolute perturbation step `step`.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] unless `step` is finite and strictly
    /// positive.
    pub fn new(inner: &'a dyn ScalarObjective, step: f64) -> Result<Self, OptError> {
        if !step.is_finite() || step <= 0.0 {
            return Err(OptError::InvalidConfig {
                message: format!("finite-difference step must be finite and > 0, got {step}"),
            });
        }
        Ok(Self {
            inner,
            step,
            relative_step: false,
        })
    }

    /// Enable or disable relative step scaling: `h_i = step * |x_i|.max(1.0)`.
    #[must_use]
    pub const fn with_relative_step(mut self, relative: bool) -> Self {
        self.relative_step = relative;
        self
    }

    /// Configured finite-difference step size.
    #[must_use]
    pub const fn step(&self) -> f64 {
        self.step
    }
}

impl CoDesignProblem for FiniteDiffProblem<'_> {
    fn n_params(&self) -> usize {
        self.inner.n_params()
    }

    // Fail-loud contract of `CoDesignProblem::evaluate`: callers wanting a
    // value on infeasibility use `try_evaluate`.
    #[allow(clippy::panic)]
    fn evaluate(&self, params: &[f64]) -> (f64, Vec<f64>) {
        self.try_evaluate(params).unwrap_or_else(|e| panic!("{e}"))
    }

    fn try_evaluate_loss(&self, params: &[f64]) -> Result<f64, InfeasibleDesign> {
        self.inner.try_evaluate_loss(params)
    }

    fn try_evaluate(&self, params: &[f64]) -> Result<(f64, Vec<f64>), InfeasibleDesign> {
        let n = self.inner.n_params();
        if params.len() != n {
            return Err(InfeasibleDesign::new(format!(
                "parameter length mismatch: expected {n}, got {}",
                params.len()
            )));
        }
        if let Some(idx) = params.iter().position(|x| !x.is_finite()) {
            return Err(InfeasibleDesign::new(format!(
                "non-finite parameter at index {idx}"
            )));
        }

        let f0 = self.inner.try_evaluate_loss(params)?;
        if !f0.is_finite() {
            return Err(InfeasibleDesign::new(format!(
                "objective returned non-finite loss ({f0})"
            )));
        }

        let lower = self.inner.lower_bounds();
        let upper = self.inner.upper_bounds();
        if let Some(ref lb) = lower
            && lb.len() != n
        {
            return Err(InfeasibleDesign::new(format!(
                "lower_bounds length mismatch: expected {n}, got {}",
                lb.len()
            )));
        }
        if let Some(ref ub) = upper
            && ub.len() != n
        {
            return Err(InfeasibleDesign::new(format!(
                "upper_bounds length mismatch: expected {n}, got {}",
                ub.len()
            )));
        }

        let mut trial = params.to_vec();
        let mut grad = vec![0.0; n];

        for i in 0..n {
            let x_i = params[i];
            let lb_i = lower.as_ref().map_or(f64::NEG_INFINITY, |v| v[i]);
            let ub_i = upper.as_ref().map_or(f64::INFINITY, |v| v[i]);
            if lb_i.is_nan()
                || ub_i.is_nan()
                || lb_i == f64::INFINITY
                || ub_i == f64::NEG_INFINITY
                || lb_i > ub_i
            {
                return Err(InfeasibleDesign::new(format!(
                    "invalid bounds at parameter {i}: lower={lb_i}, upper={ub_i}"
                )));
            }
            if (ub_i - lb_i) == 0.0 {
                grad[i] = 0.0;
                continue;
            }

            let h = if self.relative_step {
                self.step * x_i.abs().max(1.0)
            } else {
                self.step
            };
            if !h.is_finite() || h <= 0.0 {
                return Err(InfeasibleDesign::new(format!(
                    "non-finite finite-difference step at parameter {i}"
                )));
            }

            let x_plus = (x_i + h).min(ub_i);
            let x_minus = (x_i - h).max(lb_i);

            let f_plus = if x_plus > x_i && x_plus.is_finite() {
                trial[i] = x_plus;
                self.inner
                    .try_evaluate_loss(&trial)
                    .ok()
                    .filter(|v| v.is_finite())
                    .map(|fp| (x_plus, fp))
            } else {
                None
            };

            let f_minus = if x_minus < x_i && x_minus.is_finite() {
                trial[i] = x_minus;
                self.inner
                    .try_evaluate_loss(&trial)
                    .ok()
                    .filter(|v| v.is_finite())
                    .map(|fm| (x_minus, fm))
            } else {
                None
            };

            trial[i] = x_i;

            let Some(g_i) = fd_derivative(x_i, f0, f_plus, f_minus) else {
                return Err(InfeasibleDesign::new(format!(
                    "finite-difference perturbation infeasible or non-finite on parameter {i}"
                )));
            };
            grad[i] = g_i;
        }

        Ok((f0, grad))
    }

    fn lower_bounds(&self) -> Option<Vec<f64>> {
        self.inner.lower_bounds()
    }

    fn upper_bounds(&self) -> Option<Vec<f64>> {
        self.inner.upper_bounds()
    }

    fn loss_lower_bound(&self) -> Option<f64> {
        self.inner.loss_lower_bound()
    }
}

// =============================================================================
// Ask–Tell Pluggable Optimizer Seam
// =============================================================================

/// Description of the optimization search space passed to
/// [`DesignOptimizer::init`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub struct ProblemSpec {
    /// Number of design parameters.
    pub n_params: usize,
    /// Initial design point (`len == n_params`).
    pub initial_params: Vec<f64>,
    /// Optional per-parameter lower bounds (`f64::NEG_INFINITY` for unbounded entries).
    #[serde(
        default,
        serialize_with = "serialize_lower_bounds",
        deserialize_with = "deserialize_lower_bounds"
    )]
    pub lower_bounds: Option<Vec<f64>>,
    /// Optional per-parameter upper bounds (`f64::INFINITY` for unbounded entries).
    #[serde(
        default,
        serialize_with = "serialize_upper_bounds",
        deserialize_with = "deserialize_upper_bounds"
    )]
    pub upper_bounds: Option<Vec<f64>>,
    /// Optional known lower bound on the objective loss.
    #[serde(default)]
    pub loss_lower_bound: Option<f64>,
}

impl ProblemSpec {
    /// Construct a [`ProblemSpec`] from explicit components and validate it.
    ///
    /// # Errors
    /// Returns [`OptError`] if `initial_params` is empty or non-finite, or if
    /// bounds or `loss_lower_bound` are invalid.
    pub fn new(
        initial_params: Vec<f64>,
        lower_bounds: Option<Vec<f64>>,
        upper_bounds: Option<Vec<f64>>,
        loss_lower_bound: Option<f64>,
    ) -> Result<Self, OptError> {
        let spec = Self {
            n_params: initial_params.len(),
            initial_params,
            lower_bounds,
            upper_bounds,
            loss_lower_bound,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Build and validate a [`ProblemSpec`] from a [`CoDesignProblem`] and starting point `x0`.
    ///
    /// # Errors
    /// Returns [`OptError`] if dimensions, finiteness, or bounds are invalid.
    pub fn from_problem(problem: &dyn CoDesignProblem, x0: &[f64]) -> Result<Self, OptError> {
        let n_params = problem.n_params();
        let spec = Self {
            n_params,
            initial_params: x0.to_vec(),
            lower_bounds: problem.lower_bounds(),
            upper_bounds: problem.upper_bounds(),
            loss_lower_bound: problem.loss_lower_bound(),
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Build and validate a [`ProblemSpec`] from a [`ScalarObjective`] and starting point `x0`.
    ///
    /// # Errors
    /// Returns [`OptError`] if dimensions, finiteness, or bounds are invalid.
    pub fn from_scalar_objective(
        objective: &dyn ScalarObjective,
        x0: &[f64],
    ) -> Result<Self, OptError> {
        let n_params = objective.n_params();
        let spec = Self {
            n_params,
            initial_params: x0.to_vec(),
            lower_bounds: objective.lower_bounds(),
            upper_bounds: objective.upper_bounds(),
            loss_lower_bound: objective.loss_lower_bound(),
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate dimensions, finiteness, and box-bound consistency.
    ///
    /// # Errors
    /// Returns [`OptError`] on zero parameters, mismatched lengths, non-finite
    /// values, or inverted/impossible bounds.
    pub fn validate(&self) -> Result<(), OptError> {
        if self.n_params == 0 {
            return Err(OptError::ZeroParams);
        }
        if self.initial_params.len() != self.n_params {
            return Err(OptError::DimensionMismatch {
                context: "initial_params",
                expected: self.n_params,
                actual: self.initial_params.len(),
            });
        }
        if let Some(index) = self.initial_params.iter().position(|x| !x.is_finite()) {
            return Err(OptError::NonFiniteInput {
                context: "initial_params",
                index,
            });
        }
        if let Some(ref lb) = self.lower_bounds {
            if lb.len() != self.n_params {
                return Err(OptError::DimensionMismatch {
                    context: "lower_bounds",
                    expected: self.n_params,
                    actual: lb.len(),
                });
            }
            for (index, &b) in lb.iter().enumerate() {
                if b.is_nan() {
                    return Err(OptError::NonFiniteInput {
                        context: "lower_bounds",
                        index,
                    });
                }
                if b == f64::INFINITY {
                    return Err(OptError::InvalidBounds {
                        index,
                        lower: b,
                        upper: self
                            .upper_bounds
                            .as_ref()
                            .and_then(|u| u.get(index).copied())
                            .unwrap_or(f64::INFINITY),
                    });
                }
            }
        }
        if let Some(ref ub) = self.upper_bounds {
            if ub.len() != self.n_params {
                return Err(OptError::DimensionMismatch {
                    context: "upper_bounds",
                    expected: self.n_params,
                    actual: ub.len(),
                });
            }
            for (index, &b) in ub.iter().enumerate() {
                if b.is_nan() {
                    return Err(OptError::NonFiniteInput {
                        context: "upper_bounds",
                        index,
                    });
                }
                if b == f64::NEG_INFINITY {
                    return Err(OptError::InvalidBounds {
                        index,
                        lower: self
                            .lower_bounds
                            .as_ref()
                            .and_then(|l| l.get(index).copied())
                            .unwrap_or(f64::NEG_INFINITY),
                        upper: b,
                    });
                }
            }
        }
        if let (Some(lb), Some(ub)) = (&self.lower_bounds, &self.upper_bounds) {
            for (index, (&l, &u)) in lb.iter().zip(ub).enumerate() {
                if l > u {
                    return Err(OptError::InvalidBounds {
                        index,
                        lower: l,
                        upper: u,
                    });
                }
            }
        }
        if let Some(bound) = self.loss_lower_bound
            && !bound.is_finite()
        {
            return Err(OptError::InvalidConfig {
                message: format!("loss_lower_bound must be finite, got {bound}"),
            });
        }
        Ok(())
    }

    /// Clamp a parameter vector in-place to `[lower_bounds, upper_bounds]`.
    pub fn clamp(&self, params: &mut [f64]) {
        if let Some(ref lb) = self.lower_bounds {
            for (p, &b) in params.iter_mut().zip(lb) {
                if *p < b {
                    *p = b;
                }
            }
        }
        if let Some(ref ub) = self.upper_bounds {
            for (p, &b) in params.iter_mut().zip(ub) {
                if *p > b {
                    *p = b;
                }
            }
        }
    }
}

/// Feasible evaluation result at one candidate design point.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub struct EvaluatedPoint {
    /// Scalar objective loss (finite `f64`).
    pub loss: f64,
    /// Optional gradient `∇loss(params)` (`Some` when requested/available).
    pub gradient: Option<Vec<f64>>,
}

impl EvaluatedPoint {
    /// Construct a scalar-only evaluation result.
    #[must_use]
    pub const fn loss_only(loss: f64) -> Self {
        Self {
            loss,
            gradient: None,
        }
    }

    /// Construct a loss + gradient evaluation result.
    #[must_use]
    pub const fn with_gradient(loss: f64, gradient: Vec<f64>) -> Self {
        Self {
            loss,
            gradient: Some(gradient),
        }
    }
}

/// Outcome of evaluating one candidate returned by [`DesignOptimizer::ask`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub struct CandidateEvaluation {
    /// Parameter vector that was evaluated (post-clamping when clamping is enabled).
    pub params: Vec<f64>,
    /// Evaluation outcome: `Ok(EvaluatedPoint)` or `Err(InfeasibleDesign)`.
    pub outcome: Result<EvaluatedPoint, InfeasibleDesign>,
}

impl CandidateEvaluation {
    /// Construct an evaluation record from `params` and a fallible `outcome`.
    #[must_use]
    pub const fn new(params: Vec<f64>, outcome: Result<EvaluatedPoint, InfeasibleDesign>) -> Self {
        Self { params, outcome }
    }

    /// Construct a feasible evaluation record.
    #[must_use]
    pub const fn feasible(params: Vec<f64>, point: EvaluatedPoint) -> Self {
        Self {
            params,
            outcome: Ok(point),
        }
    }

    /// Construct an infeasible evaluation record.
    #[must_use]
    pub const fn infeasible(params: Vec<f64>, reason: InfeasibleDesign) -> Self {
        Self {
            params,
            outcome: Err(reason),
        }
    }
}

/// Pluggable ask–tell optimizer seam for design, trajectory, and control
/// optimization.
///
/// Supports sequential gradient optimizers (Adam, L-BFGS), derivative-free
/// single-point optimizers (Nelder-Mead, Powell, trust-region / pattern search),
/// and parallel population / batch optimizers (CMA-ES, Bayesian q-EI,
/// evolutionary strategies, batched FD) behind one object-safe trait.
///
/// # Protocol
///
/// 1. The driver validates the [`ProblemSpec`] and calls [`Self::init`].
/// 2. On each round, the driver calls [`Self::ask`], which returns one or more
///    candidate parameter vectors (or an empty `Vec` to signal internal
///    convergence / termination).
/// 3. The driver evaluates every candidate (sequentially or in parallel) and
///    reports the results in identical order to [`Self::tell`].
pub trait DesignOptimizer: Send {
    /// Human-readable optimizer identifier (e.g. `"adam"`, `"fd-gd"`, `"cma-es"`).
    fn name(&self) -> &str;

    /// Whether this optimizer requires gradients (`try_evaluate`) rather than
    /// scalar loss only (`try_evaluate_loss`).
    fn needs_gradient(&self) -> bool;

    /// Initialize (or reset) optimizer state for a new optimization run.
    ///
    /// # Errors
    /// Returns [`OptError`] if the problem spec or optimizer configuration is
    /// invalid or incompatible.
    fn init(&mut self, spec: &ProblemSpec) -> Result<(), OptError>;

    /// Propose the next batch of candidate parameter vectors to evaluate.
    ///
    /// Returning an empty `Vec` signals that the optimizer has internally
    /// converged or exhausted its search strategy ([`StopReason::OptimizerStopped`]).
    fn ask(&mut self) -> Vec<Vec<f64>>;

    /// Report evaluation outcomes for the candidates returned by the preceding
    /// [`Self::ask`] call, in identical order.
    ///
    /// # Errors
    /// Returns [`OptError`] if the optimizer has not been initialized, the
    /// evaluation count does not match the last batch, or an optimizer-specific
    /// error occurs.
    fn tell(&mut self, evaluations: &[CandidateEvaluation]) -> Result<(), OptError>;
}

/// Driver stopping and evaluation controls for [`optimize_with`],
/// [`optimize_scalar_with`], and [`optimize_with_batch_evaluator`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
#[non_exhaustive]
pub struct RunConfig {
    /// Maximum number of ask–tell rounds. Default: `300`.
    pub max_iters: usize,
    /// Optional cap on total candidate evaluations across all batches.
    ///
    /// Enforced atomically per batch: if the next `ask()` batch would push
    /// total evaluations above `max_evals`, the run stops cleanly with
    /// [`StopReason::MaxEvals`] without evaluating a truncated batch.
    pub max_evals: Option<usize>,
    /// Stop when a feasible gradient satisfies `‖gradient‖∞ < grad_tol`.
    /// `0.0` disables the gradient criterion (default).
    pub grad_tol: f64,
    /// Stop when a feasible candidate satisfies `loss − loss_lower_bound < loss_tol`.
    /// Ignored when the problem reports `loss_lower_bound() == None`.
    /// `0.0` disables the loss criterion. Default: `1e-10`.
    pub loss_tol: f64,
    /// Driver-side clamping of `initial_params` and every candidate returned by
    /// `ask()` to `[lower_bounds, upper_bounds]` before evaluation. Default: `true`.
    ///
    /// Note: this controls only **driver-side** clamping (letting external
    /// penalty/barrier optimizers evaluate slightly outside box bounds when set
    /// to `false`). Box-aware optimizers — including the built-in
    /// [`AdamDesignOptimizer`] and [`FdGradientDescent`] — still project their
    /// own iterates onto `ProblemSpec`'s bounds; omit bounds on the problem to
    /// run completely unconstrained.
    pub clamp_to_bounds: bool,
}

impl Default for RunConfig {
    fn default() -> Self {
        Self {
            max_iters: 300,
            max_evals: None,
            grad_tol: 0.0,
            loss_tol: 1.0e-10,
            clamp_to_bounds: true,
        }
    }
}

impl RunConfig {
    /// Set [`Self::max_iters`].
    #[must_use]
    pub const fn with_max_iters(mut self, max_iters: usize) -> Self {
        self.max_iters = max_iters;
        self
    }

    /// Set [`Self::max_evals`].
    #[must_use]
    pub const fn with_max_evals(mut self, max_evals: usize) -> Self {
        self.max_evals = Some(max_evals);
        self
    }

    /// Set [`Self::grad_tol`].
    #[must_use]
    pub const fn with_grad_tol(mut self, grad_tol: f64) -> Self {
        self.grad_tol = grad_tol;
        self
    }

    /// Set [`Self::loss_tol`].
    #[must_use]
    pub const fn with_loss_tol(mut self, loss_tol: f64) -> Self {
        self.loss_tol = loss_tol;
        self
    }

    /// Set [`Self::clamp_to_bounds`].
    #[must_use]
    pub const fn with_clamp_to_bounds(mut self, clamp_to_bounds: bool) -> Self {
        self.clamp_to_bounds = clamp_to_bounds;
        self
    }

    /// Validate tolerances are finite and non-negative.
    ///
    /// # Errors
    /// Returns [`OptError::InvalidConfig`] if `grad_tol` or `loss_tol` is
    /// non-finite or negative.
    pub fn validate(&self) -> Result<(), OptError> {
        if !self.grad_tol.is_finite() || self.grad_tol < 0.0 {
            return Err(OptError::InvalidConfig {
                message: format!("grad_tol must be finite and >= 0, got {}", self.grad_tol),
            });
        }
        if !self.loss_tol.is_finite() || self.loss_tol < 0.0 {
            return Err(OptError::InvalidConfig {
                message: format!("loss_tol must be finite and >= 0, got {}", self.loss_tol),
            });
        }
        Ok(())
    }
}

// =============================================================================
// Classic Adam `OptConfig`, `IterRecord`, `StopReason`, `OptResult`, `optimize`
// =============================================================================

/// Optimization hyperparameters for [`optimize`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct OptConfig {
    /// Adam learning rate (the per-iteration parameter step magnitude, since
    /// Adam normalizes the gradient by its running RMS).
    pub lr: f64,
    /// Maximum iterations.
    pub max_iters: usize,
    /// Stop when `‖gradient‖∞` falls below this. **`0.0` disables the
    /// gradient criterion** (the test is strict `<`, and `‖·‖∞ ≥ 0`), leaving
    /// `loss_tol` / `max_iters` as the active stops — the [`Default`].
    pub grad_tol: f64,
    /// Stop when the loss comes within this of
    /// [`CoDesignProblem::loss_lower_bound`] — i.e. when `loss − bound < loss_tol`,
    /// a **sound** optimality certificate. **Ignored entirely when the problem
    /// reports no bound.**
    pub loss_tol: f64,
    /// Adam's numerical-stability constant `ε` (default `1e-8`).
    pub eps: f64,
    /// Opt-in **feasibility-aware** stepping for fail-closed forward models.
    ///
    /// When `true`, scores candidates via [`CoDesignProblem::try_evaluate`],
    /// backtracks infeasible steps toward the last feasible iterate, and
    /// returns the best feasible iterate seen. Default `false` evaluates
    /// directly via [`CoDesignProblem::evaluate`].
    pub reject_infeasible: bool,
}

impl Default for OptConfig {
    /// `lr = 2e3`, `max_iters = 300`, `loss_tol = 1e-10`, `grad_tol = 0.0`,
    /// `eps = 1e-8`, `reject_infeasible = false`.
    fn default() -> Self {
        Self {
            lr: 2.0e3,
            max_iters: 300,
            grad_tol: 0.0,
            loss_tol: 1.0e-10,
            eps: 1.0e-8,
            reject_infeasible: false,
        }
    }
}

/// One iteration's record, for inspecting the descent trajectory.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct IterRecord {
    /// Parameters at this iteration.
    pub params: Vec<f64>,
    /// Loss at `params`.
    #[serde(
        serialize_with = "serialize_non_finite_f64",
        deserialize_with = "deserialize_non_finite_f64"
    )]
    pub loss: f64,
    /// `‖gradient‖∞` at `params`, or `NaN` when no gradient was evaluated
    /// (e.g. a derivative-free [`DesignOptimizer`]).
    #[serde(
        serialize_with = "serialize_non_finite_f64",
        deserialize_with = "deserialize_non_finite_f64"
    )]
    pub grad_inf: f64,
}

/// Why an optimization run stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum StopReason {
    /// `‖gradient‖∞` fell below `grad_tol`.
    GradTol,
    /// The loss came within `loss_tol` of the problem's
    /// [`loss_lower_bound`](CoDesignProblem::loss_lower_bound).
    LossTol,
    /// The iteration cap (`max_iters`) was reached without either criterion firing.
    MaxIters,
    /// No feasible iterate could be evaluated (or feasibility-aware stepping
    /// stopped on an infeasible iterate).
    Infeasible,
    /// The total evaluation cap ([`RunConfig::max_evals`]) was reached.
    MaxEvals,
    /// The plugged-in [`DesignOptimizer`] terminated internally by returning an
    /// empty batch from [`DesignOptimizer::ask`].
    OptimizerStopped,
}

/// Result of an [`optimize`] or [`optimize_with`] run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub struct OptResult {
    /// Final (or best feasible) design parameters.
    pub params: Vec<f64>,
    /// Loss at [`Self::params`] (`NaN` if no feasible point was scored).
    #[serde(
        serialize_with = "serialize_non_finite_f64",
        deserialize_with = "deserialize_non_finite_f64"
    )]
    pub loss: f64,
    /// Optimization rounds / iterations performed.
    pub iters: usize,
    /// Total candidate objective evaluations performed across all iterations.
    pub evals: usize,
    /// Which stopping criterion ended the run.
    pub stop_reason: StopReason,
    /// `‖gradient‖∞` at the last scored iterate (`NaN` when no gradient was
    /// evaluated or when a gradient contained `NaN`).
    #[serde(
        serialize_with = "serialize_non_finite_f64",
        deserialize_with = "deserialize_non_finite_f64"
    )]
    pub final_grad_inf: f64,
    /// Per-iteration `(params, loss, ‖grad‖∞)` history.
    pub history: Vec<IterRecord>,
}

const fn max_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

fn clamp_bounds(params: &mut [f64], lower: Option<&[f64]>, upper: Option<&[f64]>) {
    if let Some(lb) = lower {
        for (p, &b) in params.iter_mut().zip(lb) {
            if *p < b {
                *p = b;
            }
        }
    }
    if let Some(ub) = upper {
        for (p, &b) in params.iter_mut().zip(ub) {
            if *p > b {
                *p = b;
            }
        }
    }
}

/// Backtrack a just-taken Adam step toward `prev` until `try_evaluate` succeeds.
fn backtrack_to_feasible(
    problem: &dyn CoDesignProblem,
    prev: &[f64],
    params: &mut [f64],
    lower: Option<&[f64]>,
    upper: Option<&[f64]>,
    evals: &mut usize,
) {
    *evals += 1;
    if problem.try_evaluate(params).is_ok() {
        return;
    }
    let stepped = params.to_vec();
    let mut alpha = 0.5;
    loop {
        for (i, p) in params.iter_mut().enumerate() {
            *p = lerp_finite(prev[i], stepped[i], alpha);
        }
        clamp_bounds(params, lower, upper);
        *evals += 1;
        if problem.try_evaluate(params).is_ok() {
            return;
        }
        alpha *= 0.5;
        if alpha < 1.0e-4 {
            params.copy_from_slice(prev);
            return;
        }
    }
}

/// Minimize `problem`'s loss from `x0` with Adam, to convergence.
///
/// Each iteration evaluates `(loss, gradient)` at the current parameters,
/// records them, checks the stopping criteria, then takes one Adam descent step
/// (`ascent = false`) and clamps to `lower_bounds` / `upper_bounds`.
///
/// For pluggable external optimizers, black-box objectives, or parallel batch
/// evaluation, see [`optimize_with`], [`optimize_scalar_with`], and
/// [`optimize_with_batch_evaluator`].
///
/// # Panics
/// Panics if `x0.len() != problem.n_params()`.
#[must_use]
pub fn optimize(problem: &dyn CoDesignProblem, x0: &[f64], cfg: &OptConfig) -> OptResult {
    assert_eq!(
        x0.len(),
        problem.n_params(),
        "x0 length {} != problem n_params {}",
        x0.len(),
        problem.n_params(),
    );
    let mut opt = OptimizerConfig::Adam {
        lr: cfg.lr,
        beta1: 0.9,
        beta2: 0.999,
        eps: cfg.eps,
        max_grad_norm: f64::INFINITY,
    }
    .build(x0.len());
    let mut params = x0.to_vec();
    let lower = problem.lower_bounds();
    let upper = problem.upper_bounds();
    let loss_bound = problem.loss_lower_bound();
    let mut history = Vec::with_capacity(cfg.max_iters);
    let mut best: Option<(f64, Vec<f64>)> = None;
    let mut broke_infeasible = false;
    let mut evals = 0usize;

    for it in 0..cfg.max_iters {
        evals += 1;
        let (loss, grad) = if cfg.reject_infeasible {
            if let Ok(v) = problem.try_evaluate(&params) {
                v
            } else {
                broke_infeasible = true;
                break;
            }
        } else {
            problem.evaluate(&params)
        };
        let grad_inf = grad.iter().fold(0.0_f64, |m, &g| max_or_nan(m, g.abs()));
        if cfg.reject_infeasible && best.as_ref().is_none_or(|(bl, _)| loss < *bl) {
            best = Some((loss, params.clone()));
        }
        history.push(IterRecord {
            params: params.clone(),
            loss,
            grad_inf,
        });
        let grad_hit = cfg.grad_tol > 0.0 && grad_inf < cfg.grad_tol;
        let loss_hit = cfg.loss_tol > 0.0 && loss_bound.is_some_and(|b| loss - b < cfg.loss_tol);
        if grad_hit || loss_hit {
            return OptResult {
                params,
                loss,
                iters: it,
                evals,
                stop_reason: if grad_hit {
                    StopReason::GradTol
                } else {
                    StopReason::LossTol
                },
                final_grad_inf: grad_inf,
                history,
            };
        }
        let prev = cfg.reject_infeasible.then(|| params.clone());
        opt.step_in_place(&mut params, &grad, false);
        clamp_bounds(&mut params, lower.as_deref(), upper.as_deref());
        if let Some(prev) = prev {
            let (lb, ub) = (lower.as_deref(), upper.as_deref());
            backtrack_to_feasible(problem, &prev, &mut params, lb, ub, &mut evals);
        }
    }

    let (params, loss) = if cfg.reject_infeasible {
        match best {
            Some((bl, bp)) => (bp, bl),
            None => (params, f64::NAN),
        }
    } else {
        evals += 1;
        let (loss, _) = problem.evaluate(&params);
        (params, loss)
    };
    OptResult {
        params,
        loss,
        iters: if broke_infeasible {
            history.len()
        } else {
            cfg.max_iters
        },
        evals,
        stop_reason: if broke_infeasible {
            StopReason::Infeasible
        } else {
            StopReason::MaxIters
        },
        final_grad_inf: history.last().map_or(f64::NAN, |r| r.grad_inf),
        history,
    }
}

// =============================================================================
// Pluggable Ask–Tell Drivers
// =============================================================================

/// Minimize a [`CoDesignProblem`] using any pluggable [`DesignOptimizer`].
///
/// Automatically routes gradient-requiring optimizers through
/// [`CoDesignProblem::try_evaluate`] and derivative-free optimizers through
/// [`CoDesignProblem::try_evaluate_loss`] so black-box optimizers never pay
/// for unneeded backward passes.
///
/// # Errors
/// Returns [`OptError`] if `x0`, bounds, `cfg`, or any candidate / evaluation
/// violates dimensions or finiteness, or if `optimizer.init` / `optimizer.tell`
/// fails.
pub fn optimize_with(
    problem: &dyn CoDesignProblem,
    x0: &[f64],
    optimizer: &mut dyn DesignOptimizer,
    cfg: &RunConfig,
) -> Result<OptResult, OptError> {
    let spec = ProblemSpec::from_problem(problem, x0)?;
    optimize_with_batch_evaluator(&spec, optimizer, cfg, |batch, needs_grad| {
        batch
            .iter()
            .map(|cand| {
                let outcome = if needs_grad {
                    problem
                        .try_evaluate(cand)
                        .map(|(loss, grad)| EvaluatedPoint::with_gradient(loss, grad))
                } else {
                    problem
                        .try_evaluate_loss(cand)
                        .map(EvaluatedPoint::loss_only)
                };
                CandidateEvaluation {
                    params: cand.clone(),
                    outcome,
                }
            })
            .collect()
    })
}

/// Minimize a gradient-free [`ScalarObjective`] using any derivative-free
/// [`DesignOptimizer`].
///
/// To optimize a [`ScalarObjective`] with a gradient-requiring optimizer (such
/// as [`AdamDesignOptimizer`]), wrap it in [`FiniteDiffProblem`] and call
/// [`optimize_with`].
///
/// # Errors
/// Returns [`OptError::GradientRequired`] if `optimizer.needs_gradient()` is
/// `true`, or [`OptError`] on invalid inputs / optimizer failure.
pub fn optimize_scalar_with(
    objective: &dyn ScalarObjective,
    x0: &[f64],
    optimizer: &mut dyn DesignOptimizer,
    cfg: &RunConfig,
) -> Result<OptResult, OptError> {
    if optimizer.needs_gradient() {
        return Err(OptError::GradientRequired {
            optimizer: optimizer.name().to_owned(),
        });
    }
    let spec = ProblemSpec::from_scalar_objective(objective, x0)?;
    optimize_with_batch_evaluator(&spec, optimizer, cfg, |batch, _needs_grad| {
        batch
            .iter()
            .map(|cand| CandidateEvaluation {
                params: cand.clone(),
                outcome: objective
                    .try_evaluate_loss(cand)
                    .map(EvaluatedPoint::loss_only),
            })
            .collect()
    })
}

fn validate_batch_evaluations(
    evaluations: &[CandidateEvaluation],
    expected_len: usize,
    n_params: usize,
    needs_grad: bool,
    optimizer_name: &str,
) -> Result<(), OptError> {
    if evaluations.len() != expected_len {
        return Err(OptError::EvaluationCountMismatch {
            expected: expected_len,
            actual: evaluations.len(),
        });
    }
    for (cand_idx, eval) in evaluations.iter().enumerate() {
        if eval.params.len() != n_params {
            return Err(OptError::DimensionMismatch {
                context: "evaluation params",
                expected: n_params,
                actual: eval.params.len(),
            });
        }
        if let Some(p_idx) = eval.params.iter().position(|x| !x.is_finite()) {
            return Err(OptError::NonFiniteInput {
                context: "evaluation params",
                index: p_idx,
            });
        }
        if let Ok(ref pt) = eval.outcome {
            if !pt.loss.is_finite() {
                return Err(OptError::NonFiniteInput {
                    context: "evaluation loss",
                    index: cand_idx,
                });
            }
            if needs_grad && pt.gradient.is_none() {
                return Err(OptError::GradientRequired {
                    optimizer: optimizer_name.to_owned(),
                });
            }
            if let Some(ref g) = pt.gradient {
                if g.len() != n_params {
                    return Err(OptError::DimensionMismatch {
                        context: "gradient",
                        expected: n_params,
                        actual: g.len(),
                    });
                }
                if let Some(g_idx) = g.iter().position(|x| !x.is_finite()) {
                    return Err(OptError::NonFiniteInput {
                        context: "gradient",
                        index: g_idx,
                    });
                }
            }
        }
    }
    Ok(())
}

fn validate_and_clamp_batch(
    batch: &mut [Vec<f64>],
    spec: &ProblemSpec,
    clamp_to_bounds: bool,
) -> Result<(), OptError> {
    for cand in batch {
        if cand.len() != spec.n_params {
            return Err(OptError::DimensionMismatch {
                context: "candidate",
                expected: spec.n_params,
                actual: cand.len(),
            });
        }
        if let Some(idx) = cand.iter().position(|x| !x.is_finite()) {
            return Err(OptError::NonFiniteInput {
                context: "candidate",
                index: idx,
            });
        }
        if clamp_to_bounds {
            spec.clamp(cand);
        }
    }
    Ok(())
}

fn score_batch<'a>(
    evaluations: &'a [CandidateEvaluation],
    best: &mut Option<(f64, Vec<f64>)>,
) -> Option<(f64, &'a [f64], f64)> {
    let mut round_best: Option<(f64, &'a [f64], f64)> = None;
    for eval in evaluations {
        if let Ok(ref pt) = eval.outcome {
            let grad_inf = pt.gradient.as_ref().map_or(f64::NAN, |g| {
                g.iter().fold(0.0_f64, |m, &v| max_or_nan(m, v.abs()))
            });
            if round_best.as_ref().is_none_or(|(bl, _, _)| pt.loss < *bl) {
                round_best = Some((pt.loss, eval.params.as_slice(), grad_inf));
            }
            if best.as_ref().is_none_or(|(bl, _)| pt.loss < *bl) {
                *best = Some((pt.loss, eval.params.clone()));
            }
        }
    }
    round_best
}

const fn empty_budget_result(params: Vec<f64>, stop_reason: StopReason) -> OptResult {
    OptResult {
        params,
        loss: f64::NAN,
        iters: 0,
        evals: 0,
        stop_reason,
        final_grad_inf: f64::NAN,
        history: Vec::new(),
    }
}

fn finalize_batch_result(
    best: Option<(f64, Vec<f64>)>,
    fallback_params: Vec<f64>,
    rounds_completed: usize,
    total_evals: usize,
    stop_reason: StopReason,
    last_grad_inf: f64,
    history: Vec<IterRecord>,
) -> OptResult {
    match best {
        Some((best_loss, best_params)) => OptResult {
            params: best_params,
            loss: best_loss,
            iters: rounds_completed,
            evals: total_evals,
            stop_reason,
            final_grad_inf: last_grad_inf,
            history,
        },
        None => OptResult {
            params: fallback_params,
            loss: f64::NAN,
            iters: rounds_completed,
            evals: total_evals,
            stop_reason: if total_evals == 0 {
                stop_reason
            } else {
                StopReason::Infeasible
            },
            final_grad_inf: f64::NAN,
            history,
        },
    }
}

/// Drive any [`DesignOptimizer`] with a caller-supplied batch evaluator closure.
///
/// This is the parallel-execution escape hatch: callers with a `Sync` problem,
/// `rayon`, `MjBatch`, GPU batching, or remote workers can evaluate the entire
/// `&[Vec<f64>]` slice returned by [`DesignOptimizer::ask`] concurrently and
/// return the matching `Vec<CandidateEvaluation>` in identical order.
///
/// The second argument passed to `eval_batch` is `optimizer.needs_gradient()`.
///
/// # Errors
/// Returns [`OptError`] if `spec` or `cfg` is invalid, if `optimizer` proposes
/// malformed / non-finite candidates or returns an error from `init` / `tell`,
/// or if `eval_batch` returns a mismatched length or non-finite values.
pub fn optimize_with_batch_evaluator<F>(
    spec: &ProblemSpec,
    optimizer: &mut dyn DesignOptimizer,
    cfg: &RunConfig,
    mut eval_batch: F,
) -> Result<OptResult, OptError>
where
    F: FnMut(&[Vec<f64>], bool) -> Vec<CandidateEvaluation>,
{
    spec.validate()?;
    cfg.validate()?;

    let mut active_spec = spec.clone();
    if cfg.clamp_to_bounds {
        clamp_bounds(
            &mut active_spec.initial_params,
            active_spec.lower_bounds.as_deref(),
            active_spec.upper_bounds.as_deref(),
        );
    }

    optimizer.init(&active_spec)?;
    let needs_grad = optimizer.needs_gradient();

    if cfg.max_iters == 0 {
        return Ok(empty_budget_result(
            active_spec.initial_params,
            StopReason::MaxIters,
        ));
    }
    if cfg.max_evals == Some(0) {
        return Ok(empty_budget_result(
            active_spec.initial_params,
            StopReason::MaxEvals,
        ));
    }

    let mut history = Vec::new();
    let mut best: Option<(f64, Vec<f64>)> = None;
    let mut last_grad_inf = f64::NAN;
    let mut total_evals = 0usize;
    let mut rounds_completed = 0usize;
    let mut stop_reason = StopReason::MaxIters;

    for _ in 0..cfg.max_iters {
        let mut batch = optimizer.ask();
        if batch.is_empty() {
            stop_reason = if best.is_some() || total_evals == 0 {
                StopReason::OptimizerStopped
            } else {
                StopReason::Infeasible
            };
            break;
        }
        if let Some(limit) = cfg.max_evals
            && total_evals.saturating_add(batch.len()) > limit
        {
            stop_reason = StopReason::MaxEvals;
            break;
        }

        validate_and_clamp_batch(&mut batch, &active_spec, cfg.clamp_to_bounds)?;
        let evaluations = eval_batch(&batch, needs_grad);
        validate_batch_evaluations(
            &evaluations,
            batch.len(),
            active_spec.n_params,
            needs_grad,
            optimizer.name(),
        )?;

        total_evals += evaluations.len();
        rounds_completed += 1;

        let round_best = score_batch(&evaluations, &mut best);
        optimizer.tell(&evaluations)?;

        if let Some((r_loss, r_params, r_grad_inf)) = round_best {
            last_grad_inf = r_grad_inf;
            history.push(IterRecord {
                params: r_params.to_vec(),
                loss: r_loss,
                grad_inf: r_grad_inf,
            });

            if let Some((reason, loss, params)) = check_round_stop(
                cfg,
                active_spec.loss_lower_bound,
                r_loss,
                r_params,
                r_grad_inf,
                &mut best,
            ) {
                return Ok(OptResult {
                    params,
                    loss,
                    iters: rounds_completed,
                    evals: total_evals,
                    stop_reason: reason,
                    final_grad_inf: r_grad_inf,
                    history,
                });
            }
        }
    }

    Ok(finalize_batch_result(
        best,
        active_spec.initial_params,
        rounds_completed,
        total_evals,
        stop_reason,
        last_grad_inf,
        history,
    ))
}

fn check_round_stop(
    cfg: &RunConfig,
    loss_lower_bound: Option<f64>,
    r_loss: f64,
    r_params: &[f64],
    r_grad_inf: f64,
    best: &mut Option<(f64, Vec<f64>)>,
) -> Option<(StopReason, f64, Vec<f64>)> {
    if cfg.grad_tol > 0.0 && r_grad_inf < cfg.grad_tol {
        Some((StopReason::GradTol, r_loss, r_params.to_vec()))
    } else if cfg.loss_tol > 0.0 && loss_lower_bound.is_some_and(|b| r_loss - b < cfg.loss_tol) {
        let (best_loss, best_params) = best.take().unwrap_or_else(|| (r_loss, r_params.to_vec()));
        Some((StopReason::LossTol, best_loss, best_params))
    } else {
        None
    }
}

// =============================================================================
// Normalized Problem Combinator
// =============================================================================

/// A [`CoDesignProblem`] decorator that conditions an objective for optimization.
///
/// Rescales the loss and gradient by `loss_scale` and optionally reparametrizes
/// positive design variables into log-space (`p = ln(param)`) so relative steps
/// stay well-conditioned across orders of magnitude.
pub struct Normalized<'a> {
    inner: &'a dyn CoDesignProblem,
    loss_scale: f64,
    log_space: bool,
}

impl fmt::Debug for Normalized<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Normalized")
            .field("n_params", &self.inner.n_params())
            .field("loss_scale", &self.loss_scale)
            .field("log_space", &self.log_space)
            .finish()
    }
}

impl<'a> Normalized<'a> {
    /// Wrap `inner` with an explicit `loss_scale` and `log_space` flag.
    ///
    /// # Panics
    /// Panics unless `loss_scale` is finite and strictly positive.
    #[must_use]
    pub fn new(inner: &'a dyn CoDesignProblem, loss_scale: f64, log_space: bool) -> Self {
        assert!(
            loss_scale.is_finite() && loss_scale > 0.0,
            "loss_scale must be finite and > 0, got {loss_scale}",
        );
        Self {
            inner,
            loss_scale,
            log_space,
        }
    }

    /// Wrap a **residual** objective `½(y − y*)²` so its residual is measured in
    /// units of `residual_scale` (`L`): sets `loss_scale = 1/L²`.
    ///
    /// # Panics
    /// Panics unless `residual_scale` is finite, strictly positive, and
    /// `residual_scale.powi(-2)` is finite and strictly positive.
    #[must_use]
    pub fn with_residual_scale(
        inner: &'a dyn CoDesignProblem,
        residual_scale: f64,
        log_space: bool,
    ) -> Self {
        assert!(
            residual_scale.is_finite() && residual_scale > 0.0,
            "residual_scale must be finite and > 0, got {residual_scale}",
        );
        Self::new(inner, residual_scale.powi(-2), log_space)
    }

    /// Map physical design parameters to optimizer space (`ln` when `log_space`,
    /// else identity).
    ///
    /// # Panics
    /// In `log_space`, panics if any parameter is not strictly positive.
    #[must_use]
    pub fn to_normalized(&self, physical: &[f64]) -> Vec<f64> {
        if self.log_space {
            physical
                .iter()
                .map(|&x| {
                    assert!(x > 0.0, "log_space requires positive params, got {x}");
                    x.ln()
                })
                .collect()
        } else {
            physical.to_vec()
        }
    }

    /// Map optimizer-space parameters back to physical units (`exp` when
    /// `log_space`, else identity).
    #[must_use]
    pub fn to_physical(&self, normalized: &[f64]) -> Vec<f64> {
        if self.log_space {
            normalized.iter().map(|&p| p.exp()).collect()
        } else {
            normalized.to_vec()
        }
    }

    /// Starting-point [`OptConfig`] for the normalized space on standard
    /// `eps = 1e-8` (`lr = 0.05` in `log_space`, `loss_tol = 1e-15`,
    /// `max_iters = 400`).
    #[must_use]
    pub fn recommended_config(&self) -> OptConfig {
        OptConfig {
            lr: if self.log_space {
                0.05
            } else {
                OptConfig::default().lr
            },
            loss_tol: 1.0e-15,
            max_iters: 400,
            ..OptConfig::default()
        }
    }

    /// Run [`optimize`] with the physical↔normalized mapping bracketed so `x0`
    /// and all returned `params` stay in physical units.
    ///
    /// # Panics
    /// Panics if `x0_physical.len() != n_params()`, or (in `log_space`) if any
    /// `x0_physical` is not strictly positive.
    #[must_use]
    pub fn optimize(&self, x0_physical: &[f64], cfg: &OptConfig) -> OptResult {
        let mut result = optimize(self, &self.to_normalized(x0_physical), cfg);
        result.params = self.to_physical(&result.params);
        for rec in &mut result.history {
            rec.params = self.to_physical(&rec.params);
        }
        result
    }

    /// Run [`optimize_with`] using any pluggable [`DesignOptimizer`] with the
    /// physical↔normalized mapping bracketed so `x0_physical` and all returned
    /// `params` (and `history[*].params`) stay in physical units.
    ///
    /// Note that returned `loss` and `final_grad_inf` remain in the normalized
    /// space the optimizer worked in.
    ///
    /// # Errors
    /// Returns [`OptError`] if `n_params() == 0`, `x0_physical` has the wrong
    /// length, contains non-finite values, or (in `log_space`) contains a
    /// non-positive value, or if the underlying [`optimize_with`] call fails.
    pub fn optimize_with(
        &self,
        x0_physical: &[f64],
        optimizer: &mut dyn DesignOptimizer,
        cfg: &RunConfig,
    ) -> Result<OptResult, OptError> {
        let n = self.n_params();
        if n == 0 {
            return Err(OptError::ZeroParams);
        }
        if x0_physical.len() != n {
            return Err(OptError::DimensionMismatch {
                context: "initial_params",
                expected: n,
                actual: x0_physical.len(),
            });
        }
        if let Some(index) = x0_physical.iter().position(|x| !x.is_finite()) {
            return Err(OptError::NonFiniteInput {
                context: "initial_params",
                index,
            });
        }
        if self.log_space
            && let Some((index, &x)) = x0_physical.iter().enumerate().find(|(_, x)| **x <= 0.0)
        {
            return Err(OptError::InvalidConfig {
                message: format!(
                    "log_space requires strictly positive initial_params, got {x} at index {index}"
                ),
            });
        }

        let x0_norm = self.to_normalized(x0_physical);
        let mut result = optimize_with(self, &x0_norm, optimizer, cfg)?;
        result.params = self.to_physical(&result.params);
        for rec in &mut result.history {
            rec.params = self.to_physical(&rec.params);
        }
        Ok(result)
    }
}

impl CoDesignProblem for Normalized<'_> {
    fn n_params(&self) -> usize {
        self.inner.n_params()
    }

    // Fail-loud contract of `CoDesignProblem::evaluate`: callers wanting a
    // value on infeasibility use `try_evaluate`.
    #[allow(clippy::panic)]
    fn evaluate(&self, params: &[f64]) -> (f64, Vec<f64>) {
        self.try_evaluate(params).unwrap_or_else(|e| panic!("{e}"))
    }

    fn try_evaluate(&self, params: &[f64]) -> Result<(f64, Vec<f64>), InfeasibleDesign> {
        let physical = self.to_physical(params);
        if physical
            .iter()
            .any(|x| !x.is_finite() || (self.log_space && *x <= 0.0))
        {
            return Err(InfeasibleDesign::new(if self.log_space {
                format!(
                    "Normalized log_space parameter overflowed or underflowed outside (0, +inf): \
                     physical params {physical:?}"
                )
            } else {
                format!("Normalized received non-finite physical params {physical:?}")
            }));
        }
        let (loss, grad) = self.inner.try_evaluate(&physical)?;
        if grad.len() != physical.len() {
            return Err(InfeasibleDesign::new(format!(
                "inner CoDesignProblem returned gradient length {}, expected {}",
                grad.len(),
                physical.len(),
            )));
        }
        let scaled: Vec<f64> = grad
            .iter()
            .zip(&physical)
            .map(|(&g, &x)| {
                let dx_dp = if self.log_space { x } else { 1.0 };
                let dg = dx_dp * g;
                if dg.is_finite() && (dg.abs() >= f64::MIN_POSITIVE || g == 0.0) {
                    self.loss_scale * dg
                } else {
                    let s_dx = self.loss_scale * dx_dp;
                    if s_dx.is_finite() {
                        s_dx * g
                    } else {
                        self.loss_scale * dg
                    }
                }
            })
            .collect();
        let scaled_loss = loss * self.loss_scale;
        if !(scaled_loss.is_finite() && scaled.iter().all(|g| g.is_finite())) {
            return Err(InfeasibleDesign::new(format!(
                "Normalized produced a non-finite loss/gradient at params {physical:?} \
                 (loss {scaled_loss})"
            )));
        }
        Ok((scaled_loss, scaled))
    }

    fn try_evaluate_loss(&self, params: &[f64]) -> Result<f64, InfeasibleDesign> {
        let physical = self.to_physical(params);
        if physical
            .iter()
            .any(|x| !x.is_finite() || (self.log_space && *x <= 0.0))
        {
            return Err(InfeasibleDesign::new(if self.log_space {
                format!(
                    "Normalized log_space parameter overflowed or underflowed outside (0, +inf): \
                     physical params {physical:?}"
                )
            } else {
                format!("Normalized received non-finite physical params {physical:?}")
            }));
        }
        let loss = self.inner.try_evaluate_loss(&physical)?;
        let scaled_loss = loss * self.loss_scale;
        if !scaled_loss.is_finite() {
            return Err(InfeasibleDesign::new(format!(
                "Normalized produced a non-finite loss at params {physical:?} \
                 (loss {scaled_loss})"
            )));
        }
        Ok(scaled_loss)
    }

    fn lower_bounds(&self) -> Option<Vec<f64>> {
        self.inner.lower_bounds().map(|lb| {
            if self.log_space {
                lb.iter()
                    .map(|&b| {
                        if b.is_nan() {
                            f64::NAN
                        } else if b > 0.0 {
                            b.ln()
                        } else {
                            f64::NEG_INFINITY
                        }
                    })
                    .collect()
            } else {
                lb
            }
        })
    }

    fn upper_bounds(&self) -> Option<Vec<f64>> {
        self.inner.upper_bounds().map(|ub| {
            if self.log_space {
                ub.iter()
                    .map(|&b| {
                        if b.is_nan() {
                            f64::NAN
                        } else if b > 0.0 {
                            b.ln()
                        } else {
                            f64::NEG_INFINITY
                        }
                    })
                    .collect()
            } else {
                ub
            }
        })
    }

    fn loss_lower_bound(&self) -> Option<f64> {
        self.inner.loss_lower_bound().map(|b| b * self.loss_scale)
    }
}
