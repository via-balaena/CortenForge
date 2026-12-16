//! Finite-difference state-transition and rigid-parameter Jacobians over
//! [`mujoco::MjModel`] and [`mujoco::MjData`] for system-identification and
//! co-design calibration (`cf-codesign`).

use mujoco::{DerivativeFdError, MjData, MjModel};
use nalgebra::{DMatrix, DVector};
use thiserror::Error;

use crate::views::dim;

/// Configuration for finite-difference transition and parameter Jacobians.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DerivativeConfig {
    /// Perturbation step size `eps` (must be finite and strictly positive).
    pub eps: f64,
    /// Use central differences `(f(p + eps) - f(p - eps)) / (2 * eps)` where the
    /// perturbed parameter stays in its valid domain, falling back to forward
    /// differences near non-negative lower bounds.
    pub centered: bool,
}

impl Default for DerivativeConfig {
    fn default() -> Self {
        Self {
            eps: 1e-6,
            centered: true,
        }
    }
}

/// Errors returned by transition and rigid-parameter Jacobian routines.
#[derive(Debug, Error)]
pub enum ParamJacobianError {
    /// Finite-difference step size `eps` was non-finite or non-positive.
    #[error("finite-difference eps must be finite and positive, got {0}")]
    InvalidEps(f64),
    /// Rollout step count was zero.
    #[error("n_steps must be at least 1")]
    ZeroSteps,
    /// Waypoint schedule was empty.
    #[error("waypoints must be non-empty")]
    EmptyWaypoints,
    /// Waypoint step index fell outside `1..=n_steps`.
    #[error("waypoint step {step} out of bounds for n_steps={n_steps}")]
    InvalidWaypoint {
        /// Out-of-bounds waypoint step index.
        step: usize,
        /// Total rollout steps.
        n_steps: usize,
    },
    /// Waypoint indices were not strictly increasing.
    #[error("waypoints must be strictly increasing")]
    NonMonotonicWaypoints,
    /// Forced rollout input vector length did not match `n_steps`.
    #[error("forced input length {actual} does not match n_steps={expected}")]
    InputLengthMismatch {
        /// Expected number of per-step force vectors (`n_steps`).
        expected: usize,
        /// Actual length provided.
        actual: usize,
    },
    /// A per-step forcing vector did not have length `model.nv`.
    #[error("forced input at step {step} has length {actual}, expected nv={expected}")]
    ForceDimMismatch {
        /// Zero-based step index.
        step: usize,
        /// Expected generalized velocity dimension `nv`.
        expected: usize,
        /// Actual vector length.
        actual: usize,
    },
    /// Underlying simulation step diverged (non-finite state).
    #[error(transparent)]
    Step(#[from] crate::batch::StepError),
    /// Underlying MuJoCo finite-difference error.
    #[error(transparent)]
    MuJoCoFd(#[from] DerivativeFdError),
}

/// Linearized one-step transition Jacobians `d(x+) = A dx + B du` in
/// tangent-state coordinates `[dq (nv); qvel (nv); act (na)]`.
#[derive(Clone, Debug, PartialEq)]
pub struct TransitionJacobians {
    /// State Jacobian `A = ∂x⁺/∂x`, shape `(2*nv + na) × (2*nv + na)`.
    pub a: DMatrix<f64>,
    /// Control Jacobian `B = ∂x⁺/∂u`, shape `(2*nv + na) × nu`.
    pub b: DMatrix<f64>,
}

/// Full one-step transition and optional sensor derivatives (`A, B, C, D`)
/// computed via `mujoco::transition_fd`.
#[derive(Clone, Debug, PartialEq)]
pub struct TransitionDerivatives {
    /// State Jacobian `A = ∂x⁺/∂x`, shape `(2*nv + na) × (2*nv + na)`.
    pub a: DMatrix<f64>,
    /// Control Jacobian `B = ∂x⁺/∂u`, shape `(2*nv + na) × nu`.
    pub b: DMatrix<f64>,
    /// Optional sensor-state Jacobian `C = ∂s/∂x`, shape `nsensordata × (2*nv + na)`.
    pub c: Option<DMatrix<f64>>,
    /// Optional sensor-control Jacobian `D = ∂s/∂u`, shape `nsensordata × nu`.
    pub d: Option<DMatrix<f64>>,
}

/// Finite-difference inverse-dynamics Jacobians (`∂qfrc_inverse / ∂(q, v, a)`)
/// and optional sensor Jacobians computed via `mujoco::inverse_fd`.
#[derive(Clone, Debug, PartialEq)]
pub struct InverseDerivatives {
    /// `∂qfrc_inverse / ∂qpos`, shape `nv × nv`.
    pub df_dq: DMatrix<f64>,
    /// `∂qfrc_inverse / ∂qvel`, shape `nv × nv`.
    pub df_dv: DMatrix<f64>,
    /// `∂qfrc_inverse / ∂qacc`, shape `nv × nv`.
    pub df_da: DMatrix<f64>,
    /// Optional `∂sensordata / ∂qpos`, shape `nsensordata × nv`.
    pub ds_dq: Option<DMatrix<f64>>,
    /// Optional `∂sensordata / ∂qvel`, shape `nsensordata × nv`.
    pub ds_dv: Option<DMatrix<f64>>,
    /// Optional `∂sensordata / ∂qacc`, shape `nsensordata × nv`.
    pub ds_da: Option<DMatrix<f64>>,
}

/// Trajectory sensitivity of a rollout with respect to per-DOF joint damping.
#[derive(Clone, Debug, PartialEq)]
pub struct DampingTrajectoryJacobian {
    /// Stacked tangent states at requested waypoints (or terminal state).
    pub terminal_state: DVector<f64>,
    /// Jacobian `∂x/∂D`, shape `(W * (2*nv + na)) × nv`.
    pub dterminal_dd: DMatrix<f64>,
}

/// Trajectory sensitivity of a rollout with respect to per-body mass.
#[derive(Clone, Debug, PartialEq)]
pub struct MassTrajectoryJacobian {
    /// Stacked tangent states at requested waypoints (or terminal state).
    pub terminal_state: DVector<f64>,
    /// Jacobian `∂x/∂m`, shape `(W * (2*nv + na)) × nbody`.
    pub dterminal_dm: DMatrix<f64>,
}

/// Trajectory sensitivity of a rollout with respect to per-body principal inertia.
#[derive(Clone, Debug, PartialEq)]
pub struct InertiaTrajectoryJacobian {
    /// Stacked tangent states at requested waypoints (or terminal state).
    pub terminal_state: DVector<f64>,
    /// Jacobian `∂x/∂I`, shape `(W * (2*nv + na)) × (3 * nbody)` (column `3*body + axis`).
    pub dterminal_di: DMatrix<f64>,
}

/// Trajectory sensitivity of a rollout with respect to per-DOF dry friction loss.
#[derive(Clone, Debug, PartialEq)]
pub struct FrictionTrajectoryJacobian {
    /// Stacked tangent states at requested waypoints.
    pub states: DVector<f64>,
    /// Jacobian `∂x/∂μ`, shape `(W * (2*nv + na)) × nv`.
    pub dstates_dmu: DMatrix<f64>,
}

/// Extract manifold tangent state `[dq (nv); qvel (nv); act (na)]` relative to
/// reference configuration `qpos0` via `mujoco::support::differentiate_pos`.
#[must_use]
pub fn state_tangent(model: &MjModel, data: &MjData, qpos0: &[f64]) -> DVector<f64> {
    let nv = dim(model.nv);
    let na = dim(model.na);
    let mut x = DVector::zeros(2 * nv + na);
    if nv > 0 {
        let mut dq = vec![0.0; nv];
        mujoco::support::differentiate_pos(model, &mut dq, 1.0, qpos0, &data.qpos);
        for i in 0..nv {
            x[i] = dq[i];
            x[nv + i] = data.qvel[i];
        }
    }
    for i in 0..na {
        x[2 * nv + i] = data.act[i];
    }
    x
}

/// Compute linearized transition matrices `(A, B)` at `(model, data)` using
/// `mujoco::transition_fd`.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` is invalid or `mujoco::transition_fd`
/// rejects the model configuration (e.g. RK4, delays, or sleep enabled).
pub fn transition_jacobians(
    model: &MjModel,
    data: &MjData,
    cfg: &DerivativeConfig,
) -> Result<TransitionJacobians, ParamJacobianError> {
    validate_eps(cfg.eps)?;
    let nv = dim(model.nv);
    let na = dim(model.na);
    let nu = dim(model.nu);
    let nx = 2 * nv + na;

    let mut scratch = data.clone();
    let mut a_flat = vec![0.0; nx * nx];
    let mut b_flat = vec![0.0; nx * nu];

    mujoco::transition_fd(
        model,
        &mut scratch,
        cfg.eps,
        cfg.centered,
        Some(&mut a_flat),
        Some(&mut b_flat),
        None,
        None,
    )?;

    Ok(TransitionJacobians {
        a: DMatrix::from_row_slice(nx, nx, &a_flat),
        b: DMatrix::from_row_slice(nx, nu, &b_flat),
    })
}

/// Compute linearized transition matrices `(A, B)` and optional sensor
/// Jacobians `(C, D)` at `(model, data)` using `mujoco::transition_fd`.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` is invalid or `mujoco::transition_fd`
/// rejects the model configuration.
pub fn transition_derivatives_fd(
    model: &MjModel,
    data: &MjData,
    cfg: &DerivativeConfig,
    compute_sensors: bool,
) -> Result<TransitionDerivatives, ParamJacobianError> {
    validate_eps(cfg.eps)?;
    let nv = dim(model.nv);
    let na = dim(model.na);
    let nu = dim(model.nu);
    let ns = dim(model.nsensordata);
    let nx = 2 * nv + na;

    let mut scratch = data.clone();
    let mut a_flat = vec![0.0; nx * nx];
    let mut b_flat = vec![0.0; nx * nu];
    let want_sensors = compute_sensors && ns > 0;
    let mut c_flat = if want_sensors {
        vec![0.0; ns * nx]
    } else {
        Vec::new()
    };
    let mut d_flat = if want_sensors {
        vec![0.0; ns * nu]
    } else {
        Vec::new()
    };

    mujoco::transition_fd(
        model,
        &mut scratch,
        cfg.eps,
        cfg.centered,
        Some(&mut a_flat),
        Some(&mut b_flat),
        if want_sensors {
            Some(&mut c_flat)
        } else {
            None
        },
        if want_sensors {
            Some(&mut d_flat)
        } else {
            None
        },
    )?;

    Ok(TransitionDerivatives {
        a: DMatrix::from_row_slice(nx, nx, &a_flat),
        b: DMatrix::from_row_slice(nx, nu, &b_flat),
        c: want_sensors.then(|| DMatrix::from_row_slice(ns, nx, &c_flat)),
        d: want_sensors.then(|| DMatrix::from_row_slice(ns, nu, &d_flat)),
    })
}

/// Compute inverse-dynamics Jacobians (`df_dq`, `df_dv`, `df_da`) and optional
/// sensor derivatives at `(model, data)` using `mujoco::inverse_fd`.
///
/// Note: `mujoco::inverse_fd` writes outputs in transposed `(input_dim × output_dim)`
/// row-major layout; this helper transposes them into standard `(output_dim × input_dim)`
/// Jacobian orientation (`nv × nv` and `nsensordata × nv`).
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` is invalid or `mujoco::inverse_fd`
/// rejects the model configuration.
// Jacobian block names (`df_dq`, `df_dv`, `df_da`, `ds_dq`, `ds_dv`, `ds_da`) mirror MuJoCo's `mjd_inverseFD`.
#[allow(clippy::similar_names)]
pub fn inverse_derivatives_fd(
    model: &MjModel,
    data: &MjData,
    cfg: &DerivativeConfig,
    compute_sensors: bool,
) -> Result<InverseDerivatives, ParamJacobianError> {
    validate_eps(cfg.eps)?;
    let nv = dim(model.nv);
    let ns = dim(model.nsensordata);
    let want_sensors = compute_sensors && ns > 0;

    let mut scratch = data.clone();
    let mut df_dq_t = vec![0.0; nv * nv];
    let mut df_dv_t = vec![0.0; nv * nv];
    let mut df_da_t = vec![0.0; nv * nv];
    let mut ds_dq_t = if want_sensors {
        vec![0.0; nv * ns]
    } else {
        Vec::new()
    };
    let mut ds_dv_t = if want_sensors {
        vec![0.0; nv * ns]
    } else {
        Vec::new()
    };
    let mut ds_da_t = if want_sensors {
        vec![0.0; nv * ns]
    } else {
        Vec::new()
    };

    mujoco::inverse_fd(
        model,
        &mut scratch,
        cfg.eps,
        cfg.centered,
        mujoco::InverseFdOut {
            df_dq: Some(&mut df_dq_t),
            df_dv: Some(&mut df_dv_t),
            df_da: Some(&mut df_da_t),
            ds_dq: if want_sensors {
                Some(&mut ds_dq_t)
            } else {
                None
            },
            ds_dv: if want_sensors {
                Some(&mut ds_dv_t)
            } else {
                None
            },
            ds_da: if want_sensors {
                Some(&mut ds_da_t)
            } else {
                None
            },
            dm_dq: None,
        },
    )?;

    Ok(InverseDerivatives {
        df_dq: DMatrix::from_row_slice(nv, nv, &df_dq_t).transpose(),
        df_dv: DMatrix::from_row_slice(nv, nv, &df_dv_t).transpose(),
        df_da: DMatrix::from_row_slice(nv, nv, &df_da_t).transpose(),
        ds_dq: want_sensors.then(|| DMatrix::from_row_slice(nv, ns, &ds_dq_t).transpose()),
        ds_dv: want_sensors.then(|| DMatrix::from_row_slice(nv, ns, &ds_dv_t).transpose()),
        ds_da: want_sensors.then(|| DMatrix::from_row_slice(nv, ns, &ds_da_t).transpose()),
    })
}

/// Check whether centered finite-difference transition Jacobian `A` is converged
/// at perturbation step `eps` by comparing `eps` against `eps / 2.0`.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `eps` is invalid or `mujoco::transition_fd` fails.
pub fn fd_convergence_check(
    model: &MjModel,
    data: &MjData,
    eps: f64,
    tol: f64,
) -> Result<bool, ParamJacobianError> {
    let d1 = transition_jacobians(
        model,
        data,
        &DerivativeConfig {
            eps,
            centered: true,
        },
    )?;
    let d2 = transition_jacobians(
        model,
        data,
        &DerivativeConfig {
            eps: eps * 0.5,
            centered: true,
        },
    )?;
    let (err, _) = crate::validation::max_relative_error(&d1.a, &d2.a, 1e-10);
    Ok(err.is_finite() && err < tol)
}

fn unpack_qderiv_dense(model: &MjModel, data: &MjData) -> DMatrix<f64> {
    let nv = dim(model.nv);
    let mut out = DMatrix::zeros(nv, nv);
    for row in 0..nv {
        let start = usize::try_from(model.D_rowadr[row]).unwrap_or(0);
        let nnz = usize::try_from(model.D_rownnz[row]).unwrap_or(0);
        for adr in start..start + nnz {
            if let (Some(&col_raw), Some(&val)) = (model.D_colind.get(adr), data.qDeriv.get(adr))
                && let Ok(col) = usize::try_from(col_raw)
                && col < nv
            {
                out[(row, col)] = val;
            }
        }
    }
    out
}

/// Evaluate analytical velocity derivative `∂(qfrc_actuator + qfrc_passive - qfrc_bias)/∂qvel`
/// via `mujoco::smooth_vel` and unpack the sparse `qDeriv` matrix into a dense `nv × nv` matrix.
#[must_use]
pub fn smooth_vel_dense(model: &MjModel, data: &MjData) -> DMatrix<f64> {
    let mut scratch = data.clone();
    mujoco::smooth_vel(model, &mut scratch, true);
    unpack_qderiv_dense(model, &scratch)
}

/// Evaluate finite-difference velocity derivative `∂(qfrc_actuator + qfrc_passive - qfrc_bias)/∂qvel`
/// via `mujoco::smooth_vel_fd` and unpack the sparse `qDeriv` matrix into a dense `nv × nv` matrix.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `eps` is invalid or `mujoco::smooth_vel_fd` fails.
pub fn smooth_vel_fd_dense(
    model: &MjModel,
    data: &MjData,
    eps: f64,
) -> Result<DMatrix<f64>, ParamJacobianError> {
    validate_eps(eps)?;
    let mut scratch = data.clone();
    mujoco::smooth_vel_fd(model, &mut scratch, eps)?;
    Ok(unpack_qderiv_dense(model, &scratch))
}

fn validate_eps(eps: f64) -> Result<(), ParamJacobianError> {
    if !eps.is_finite() || eps <= 0.0 {
        return Err(ParamJacobianError::InvalidEps(eps));
    }
    Ok(())
}

fn validate_schedule(
    nv: usize,
    n_steps: usize,
    waypoints: &[usize],
    input: &[DVector<f64>],
) -> Result<(), ParamJacobianError> {
    if n_steps == 0 {
        return Err(ParamJacobianError::ZeroSteps);
    }
    if waypoints.is_empty() {
        return Err(ParamJacobianError::EmptyWaypoints);
    }
    for (idx, &step) in waypoints.iter().enumerate() {
        if step == 0 || step > n_steps {
            return Err(ParamJacobianError::InvalidWaypoint { step, n_steps });
        }
        if idx > 0 && step <= waypoints[idx - 1] {
            return Err(ParamJacobianError::NonMonotonicWaypoints);
        }
    }
    if !input.is_empty() {
        if input.len() != n_steps {
            return Err(ParamJacobianError::InputLengthMismatch {
                expected: n_steps,
                actual: input.len(),
            });
        }
        for (step, force) in input.iter().enumerate() {
            if force.len() != nv {
                return Err(ParamJacobianError::ForceDimMismatch {
                    step,
                    expected: nv,
                    actual: force.len(),
                });
            }
        }
    }
    Ok(())
}

fn rollout_waypoints(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    waypoints: &[usize],
    input: &[DVector<f64>],
) -> Result<DVector<f64>, ParamJacobianError> {
    let nv = dim(model.nv);
    let na = dim(model.na);
    let nx = 2 * nv + na;
    let qpos0 = &data0.qpos;
    let mut data = data0.clone();
    let mut out = DVector::zeros(waypoints.len() * nx);
    let mut wp_cursor = 0;

    for step in 1..=n_steps {
        if !input.is_empty() {
            let f = &input[step - 1];
            for i in 0..nv {
                data.qfrc_applied[i] = f[i];
            }
        }
        crate::batch::step_checked(model, &mut data)?;
        if wp_cursor < waypoints.len() && waypoints[wp_cursor] == step {
            let xt = state_tangent(model, &data, qpos0);
            out.rows_mut(wp_cursor * nx, nx).copy_from(&xt);
            wp_cursor += 1;
        }
    }

    Ok(out)
}

/// Generic finite-difference parameter waypoint Jacobian evaluator.
///
/// For each parameter column `j in 0..n_params`:
/// - `can_minus(model, j, eps)` indicates whether a `-eps` perturbation remains
///   physically valid (for example, non-negative mass, damping, or friction).
/// - `apply_delta(model, j, delta)` writes the perturbation and refreshes any
///   derived model constants.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps`, `n_steps`, `waypoints`, or
/// `input` are invalid.
// Generic FD rollout evaluator takes model, initial state, schedule, forcing, config, and closures.
#[allow(clippy::too_many_arguments)]
pub fn param_waypoint_jacobian<C, P>(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    waypoints: &[usize],
    input: &[DVector<f64>],
    n_params: usize,
    cfg: &DerivativeConfig,
    can_minus: C,
    apply_delta: P,
) -> Result<(DVector<f64>, DMatrix<f64>), ParamJacobianError>
where
    C: Fn(&MjModel, usize, f64) -> bool,
    P: Fn(&mut MjModel, usize, f64),
{
    validate_eps(cfg.eps)?;
    let nv = dim(model.nv);
    validate_schedule(nv, n_steps, waypoints, input)?;

    let base = rollout_waypoints(model, data0, n_steps, waypoints, input)?;
    let mut jac = DMatrix::zeros(base.len(), n_params);
    let eps = cfg.eps;

    for col in 0..n_params {
        let mut m_plus = model.clone();
        apply_delta(&mut m_plus, col, eps);
        let x_plus = rollout_waypoints(&m_plus, data0, n_steps, waypoints, input)?;

        if cfg.centered && can_minus(model, col, eps) {
            let mut m_minus = model.clone();
            apply_delta(&mut m_minus, col, -eps);
            let x_minus = rollout_waypoints(&m_minus, data0, n_steps, waypoints, input)?;
            let deriv = (&x_plus - &x_minus) / (2.0 * eps);
            jac.column_mut(col).copy_from(&deriv);
        } else {
            let deriv = (&x_plus - &base) / eps;
            jac.column_mut(col).copy_from(&deriv);
        }
    }

    Ok((base, jac))
}

fn refresh_model_const(model: &mut MjModel) {
    let mut scratch = mujoco::make_data(model);
    mujoco::set_const(model, &mut scratch);
}

/// Finite-difference trajectory Jacobian of an `n_steps` rollout with respect to
/// per-DOF joint damping (`model.dof_damping`).
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` or `n_steps` is invalid.
pub fn damping_trajectory_jacobian(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    cfg: &DerivativeConfig,
) -> Result<DampingTrajectoryJacobian, ParamJacobianError> {
    let nv = dim(model.nv);
    let (terminal_state, dterminal_dd) = param_waypoint_jacobian(
        model,
        data0,
        n_steps,
        &[n_steps],
        &[],
        nv,
        cfg,
        |m, dof, eps| m.dof_damping[dof] >= eps,
        |m, dof, delta| {
            m.dof_damping[dof] += delta;
        },
    )?;
    Ok(DampingTrajectoryJacobian {
        terminal_state,
        dterminal_dd,
    })
}

/// Single-step Jacobian `∂x⁺/∂D` with respect to per-DOF joint damping.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` is invalid.
pub fn damping_jacobian(
    model: &MjModel,
    data0: &MjData,
    cfg: &DerivativeConfig,
) -> Result<DMatrix<f64>, ParamJacobianError> {
    Ok(damping_trajectory_jacobian(model, data0, 1, cfg)?.dterminal_dd)
}

/// Finite-difference trajectory Jacobian of an `n_steps` rollout with respect to
/// per-body mass (`model.body_mass`), refreshing derived inertial constants via
/// `mujoco::set_const`.
///
/// Column `0` (the world body) is always identically zero.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` or `n_steps` is invalid.
pub fn mass_trajectory_jacobian(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    cfg: &DerivativeConfig,
) -> Result<MassTrajectoryJacobian, ParamJacobianError> {
    let nbody = dim(model.nbody);
    let (terminal_state, mut dterminal_dm) = param_waypoint_jacobian(
        model,
        data0,
        n_steps,
        &[n_steps],
        &[],
        nbody,
        cfg,
        |m, body, eps| body > 0 && m.body_mass[body] > 2.0 * eps,
        |m, body, delta| {
            if body > 0 {
                m.body_mass[body] += delta;
                refresh_model_const(m);
            }
        },
    )?;
    if nbody > 0 {
        dterminal_dm.column_mut(0).fill(0.0);
    }
    Ok(MassTrajectoryJacobian {
        terminal_state,
        dterminal_dm,
    })
}

/// Single-step Jacobian `∂x⁺/∂m` with respect to per-body mass.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` is invalid.
pub fn mass_jacobian(
    model: &MjModel,
    data0: &MjData,
    cfg: &DerivativeConfig,
) -> Result<DMatrix<f64>, ParamJacobianError> {
    Ok(mass_trajectory_jacobian(model, data0, 1, cfg)?.dterminal_dm)
}

/// Finite-difference trajectory Jacobian of an `n_steps` rollout with respect to
/// per-body principal inertia (`model.body_inertia`, column `3 * body + axis`).
///
/// Columns `0..3` (the world body) are always identically zero.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` or `n_steps` is invalid.
pub fn inertia_trajectory_jacobian(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    cfg: &DerivativeConfig,
) -> Result<InertiaTrajectoryJacobian, ParamJacobianError> {
    let nbody = dim(model.nbody);
    let (terminal_state, mut dterminal_di) = param_waypoint_jacobian(
        model,
        data0,
        n_steps,
        &[n_steps],
        &[],
        3 * nbody,
        cfg,
        |m, col, eps| col >= 3 && m.body_inertia[col] > 2.0 * eps,
        |m, col, delta| {
            if col >= 3 {
                m.body_inertia[col] += delta;
                refresh_model_const(m);
            }
        },
    )?;
    for col in 0..3.min(3 * nbody) {
        dterminal_di.column_mut(col).fill(0.0);
    }
    Ok(InertiaTrajectoryJacobian {
        terminal_state,
        dterminal_di,
    })
}

/// Single-step Jacobian `∂x⁺/∂I` with respect to per-body principal inertia.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` is invalid.
pub fn inertia_jacobian(
    model: &MjModel,
    data0: &MjData,
    cfg: &DerivativeConfig,
) -> Result<DMatrix<f64>, ParamJacobianError> {
    Ok(inertia_trajectory_jacobian(model, data0, 1, cfg)?.dterminal_di)
}

/// Finite-difference multi-waypoint Jacobian (optionally forced via per-step
/// `qfrc_applied` vectors) with respect to per-DOF dry friction loss
/// (`model.dof_frictionloss`).
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps`, `n_steps`, `waypoints`, or
/// `input` are invalid.
pub fn friction_waypoint_jacobian(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    waypoints: &[usize],
    input: &[DVector<f64>],
    cfg: &DerivativeConfig,
) -> Result<FrictionTrajectoryJacobian, ParamJacobianError> {
    let nv = dim(model.nv);
    let (states, dstates_dmu) = param_waypoint_jacobian(
        model,
        data0,
        n_steps,
        waypoints,
        input,
        nv,
        cfg,
        |m, dof, eps| m.dof_frictionloss[dof] >= eps,
        |m, dof, delta| {
            m.dof_frictionloss[dof] += delta;
        },
    )?;
    Ok(FrictionTrajectoryJacobian {
        states,
        dstates_dmu,
    })
}

/// Finite-difference multi-waypoint Jacobian (optionally forced) with respect to
/// per-DOF joint damping (`model.dof_damping`).
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps`, `n_steps`, `waypoints`, or
/// `input` are invalid, or if a rollout step diverges.
pub fn damping_waypoint_jacobian(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    waypoints: &[usize],
    input: &[DVector<f64>],
    cfg: &DerivativeConfig,
) -> Result<DampingTrajectoryJacobian, ParamJacobianError> {
    let nv = dim(model.nv);
    let (terminal_state, dterminal_dd) = param_waypoint_jacobian(
        model,
        data0,
        n_steps,
        waypoints,
        input,
        nv,
        cfg,
        |m, dof, eps| m.dof_damping[dof] >= eps,
        |m, dof, delta| {
            m.dof_damping[dof] += delta;
        },
    )?;
    Ok(DampingTrajectoryJacobian {
        terminal_state,
        dterminal_dd,
    })
}

/// Finite-difference multi-waypoint Jacobian (optionally forced) with respect to
/// per-body mass (`model.body_mass`), refreshing derived constants via `set_const`.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps`, `n_steps`, `waypoints`, or
/// `input` are invalid, or if a rollout step diverges.
pub fn mass_waypoint_jacobian(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    waypoints: &[usize],
    input: &[DVector<f64>],
    cfg: &DerivativeConfig,
) -> Result<MassTrajectoryJacobian, ParamJacobianError> {
    let nbody = dim(model.nbody);
    let (terminal_state, mut dterminal_dm) = param_waypoint_jacobian(
        model,
        data0,
        n_steps,
        waypoints,
        input,
        nbody,
        cfg,
        |m, body, eps| body > 0 && m.body_mass[body] > 2.0 * eps,
        |m, body, delta| {
            if body > 0 {
                m.body_mass[body] += delta;
                refresh_model_const(m);
            }
        },
    )?;
    if nbody > 0 {
        dterminal_dm.column_mut(0).fill(0.0);
    }
    Ok(MassTrajectoryJacobian {
        terminal_state,
        dterminal_dm,
    })
}

/// Finite-difference multi-waypoint Jacobian (optionally forced) with respect to
/// per-body principal inertia (`model.body_inertia`, column `3 * body + axis`).
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps`, `n_steps`, `waypoints`, or
/// `input` are invalid, or if a rollout step diverges.
pub fn inertia_waypoint_jacobian(
    model: &MjModel,
    data0: &MjData,
    n_steps: usize,
    waypoints: &[usize],
    input: &[DVector<f64>],
    cfg: &DerivativeConfig,
) -> Result<InertiaTrajectoryJacobian, ParamJacobianError> {
    let nbody = dim(model.nbody);
    let (terminal_state, mut dterminal_di) = param_waypoint_jacobian(
        model,
        data0,
        n_steps,
        waypoints,
        input,
        3 * nbody,
        cfg,
        |m, col, eps| col >= 3 && m.body_inertia[col] > 2.0 * eps,
        |m, col, delta| {
            if col >= 3 {
                m.body_inertia[col] += delta;
                refresh_model_const(m);
            }
        },
    )?;
    for col in 0..3.min(3 * nbody) {
        dterminal_di.column_mut(col).fill(0.0);
    }
    Ok(InertiaTrajectoryJacobian {
        terminal_state,
        dterminal_di,
    })
}

/// Directional derivative `∂(M(q) · accel) / ∂q` (`nv × nv`) at the configuration
/// in `data`, evaluated by central finite differences of CRBA `M(q) · accel` along
/// each tangent coordinate `k in 0..nv`.
///
/// Returns an `nv × nv` zero matrix if `accel.len() != nv` or `nv == 0`.
#[must_use]
pub fn mass_directional_derivative(
    model: &MjModel,
    data: &MjData,
    accel: &DVector<f64>,
) -> DMatrix<f64> {
    let nv = dim(model.nv);
    let mut out = DMatrix::zeros(nv, nv);
    if nv == 0 || accel.len() != nv {
        return out;
    }
    let eps = 1e-6;
    let q0 = data.qpos.clone();
    let mut scratch = data.clone();
    let mut tang = vec![0.0; nv];
    let mut mu_plus = vec![0.0; nv];
    let mut mu_minus = vec![0.0; nv];
    let a = accel.as_slice();

    for col in 0..nv {
        scratch.qpos.copy_from_slice(&q0);
        tang[col] = eps;
        mujoco::support::integrate_pos(model, &mut scratch.qpos, &tang, 1.0);
        mujoco::kinematics(model, &mut scratch);
        mujoco::com_pos(model, &mut scratch);
        mujoco::crb(model, &mut scratch);
        mujoco::support::mul_m(model, &scratch, &mut mu_plus, a);

        scratch.qpos.copy_from_slice(&q0);
        tang[col] = -eps;
        mujoco::support::integrate_pos(model, &mut scratch.qpos, &tang, 1.0);
        mujoco::kinematics(model, &mut scratch);
        mujoco::com_pos(model, &mut scratch);
        mujoco::crb(model, &mut scratch);
        mujoco::support::mul_m(model, &scratch, &mut mu_minus, a);

        tang[col] = 0.0;
        for row in 0..nv {
            out[(row, col)] = (mu_plus[row] - mu_minus[row]) / (2.0 * eps);
        }
    }
    out
}

/// Single-step Jacobian `∂x⁺/∂μ` with respect to per-DOF dry friction loss.
///
/// # Errors
/// Returns [`ParamJacobianError`] if `cfg.eps` is invalid.
pub fn friction_jacobian(
    model: &MjModel,
    data0: &MjData,
    cfg: &DerivativeConfig,
) -> Result<DMatrix<f64>, ParamJacobianError> {
    Ok(friction_waypoint_jacobian(model, data0, 1, &[1], &[], cfg)?.dstates_dmu)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    const PENDULUM_XML: &str = r#"
<mujoco model="param_fd_pendulum">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body name="link" pos="0 0 1">
      <joint name="h" type="hinge" axis="0 1 0" damping="0.2" frictionloss="0.05"/>
      <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.01"/>
      <geom type="capsule" fromto="0 0 0 0 0 -1.0" size="0.03" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="m" joint="h" gear="1"/>
  </actuator>
</mujoco>
"#;

    #[test]
    fn transition_and_param_jacobians_match_finite_differences() {
        let model = mujoco::load_model_xml_str(PENDULUM_XML, None).expect("compile");
        let mut data0 = mujoco::make_data(&model);
        data0.qpos[0] = 0.6;
        data0.qvel[0] = 1.2;
        mujoco::forward(&model, &mut data0);

        let cfg = DerivativeConfig::default();

        // 1. State transition Jacobians (A, B)
        let trans = transition_jacobians(&model, &data0, &cfg).expect("transition");
        assert_eq!(trans.a.nrows(), 2);
        assert_eq!(trans.a.ncols(), 2);
        assert_eq!(trans.b.nrows(), 2);
        assert_eq!(trans.b.ncols(), 1);
        // dq+/dv ≈ h = 0.01
        assert_relative_eq!(trans.a[(0, 1)], 0.01, epsilon = 1e-3);
        assert!(trans.b[(1, 0)] > 0.0);

        // 2. Damping Jacobian: increasing damping reduces positive velocity.
        let jd = damping_jacobian(&model, &data0, &cfg).expect("damping jac");
        assert!(jd[(1, 0)] < 0.0, "∂v⁺/∂D should be negative for v > 0");
        let td = damping_trajectory_jacobian(&model, &data0, 5, &cfg).expect("damping traj");
        assert_eq!(td.terminal_state.len(), 2);
        assert!(td.dterminal_dd[(1, 0)] < 0.0);

        // 3. Mass Jacobian: column 0 (world) is zero, column 1 is non-zero.
        let jm = mass_jacobian(&model, &data0, &cfg).expect("mass jac");
        assert_eq!(jm[(0, 0)], 0.0);
        assert_eq!(jm[(1, 0)], 0.0);
        assert!(jm[(1, 1)].abs() > 1e-5);

        // 4. Inertia Jacobian: world columns 0..3 are zero, body 1 axis y (col 4) is non-zero.
        let ji = inertia_jacobian(&model, &data0, &cfg).expect("inertia jac");
        for col in 0..3 {
            assert_eq!(ji[(1, col)], 0.0);
        }
        assert!(ji[(1, 4)].abs() > 1e-5);

        // 5. Friction Jacobian (single-step + forced multi-waypoint).
        let jf = friction_jacobian(&model, &data0, &cfg).expect("friction jac");
        assert!(jf[(1, 0)] < 0.0, "sliding friction opposes v > 0");
        let forces = vec![DVector::from_element(1, 0.5); 4];
        let wf = friction_waypoint_jacobian(&model, &data0, 4, &[2, 4], &forces, &cfg)
            .expect("forced waypoint friction");
        assert_eq!(wf.states.len(), 4);
        assert_eq!(wf.dstates_dmu.nrows(), 4);
        assert_eq!(wf.dstates_dmu.ncols(), 1);
    }

    #[test]
    fn validation_errors_are_typed_not_panics() {
        let model = mujoco::load_model_xml_str(PENDULUM_XML, None).expect("compile");
        let data0 = mujoco::make_data(&model);
        let bad_eps = DerivativeConfig {
            eps: 0.0,
            centered: true,
        };
        assert!(matches!(
            transition_jacobians(&model, &data0, &bad_eps),
            Err(ParamJacobianError::InvalidEps(_))
        ));
        let ok = DerivativeConfig::default();
        assert!(matches!(
            friction_waypoint_jacobian(&model, &data0, 0, &[1], &[], &ok),
            Err(ParamJacobianError::ZeroSteps)
        ));
        assert!(matches!(
            friction_waypoint_jacobian(&model, &data0, 2, &[], &[], &ok),
            Err(ParamJacobianError::EmptyWaypoints)
        ));
        assert!(matches!(
            friction_waypoint_jacobian(&model, &data0, 2, &[3], &[], &ok),
            Err(ParamJacobianError::InvalidWaypoint {
                step: 3,
                n_steps: 2
            })
        ));
        assert!(matches!(
            friction_waypoint_jacobian(&model, &data0, 3, &[2, 2], &[], &ok),
            Err(ParamJacobianError::NonMonotonicWaypoints)
        ));
        assert!(matches!(
            friction_waypoint_jacobian(&model, &data0, 2, &[2], &[DVector::zeros(1)], &ok),
            Err(ParamJacobianError::InputLengthMismatch {
                expected: 2,
                actual: 1
            })
        ));
        assert!(matches!(
            friction_waypoint_jacobian(
                &model,
                &data0,
                2,
                &[2],
                &[DVector::zeros(2), DVector::zeros(1)],
                &ok
            ),
            Err(ParamJacobianError::ForceDimMismatch {
                step: 0,
                expected: 1,
                actual: 2
            })
        ));
    }

    #[test]
    fn forward_diff_fallback_handles_zero_damping() {
        let xml = r#"
<mujoco model="zero_damp">
  <option timestep="0.01" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <joint name="h" type="hinge" axis="0 1 0" damping="0"/>
      <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.01"/>
    </body>
  </worldbody>
</mujoco>
"#;
        let model = mujoco::load_model_xml_str(xml, None).expect("compile");
        let mut data = mujoco::make_data(&model);
        data.qvel[0] = 1.0;
        mujoco::forward(&model, &mut data);
        let j = damping_jacobian(&model, &data, &DerivativeConfig::default()).expect("ok");
        assert!(j[(1, 0)] < 0.0);
    }

    #[test]
    fn transition_inverse_and_smooth_vel_helpers_match_fd() {
        let xml = r#"
<mujoco model="deriv_helpers">
  <compiler angle="radian"/>
  <option timestep="0.005" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body name="link" pos="0 0 0">
      <joint name="h" type="hinge" axis="0 1 0" damping="1.5" stiffness="4.0"/>
      <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.01"/>
      <site name="tip" pos="0 0 -1.0"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="m" joint="h" gear="1"/>
  </actuator>
  <sensor>
    <jointpos name="s_pos" joint="h"/>
    <jointvel name="s_vel" joint="h"/>
  </sensor>
</mujoco>
"#;
        let model = mujoco::load_model_xml_str(xml, None).expect("compile");
        let mut data = mujoco::make_data(&model);
        data.qpos[0] = 0.4;
        data.qvel[0] = 0.7;
        data.ctrl[0] = 0.2;
        mujoco::forward(&model, &mut data);

        let cfg = DerivativeConfig::default();
        let td = transition_derivatives_fd(&model, &data, &cfg, true).expect("td");
        assert_eq!(td.a.nrows(), 2);
        assert_eq!(td.b.ncols(), 1);
        assert_eq!(td.c.as_ref().expect("C").nrows(), 2);
        assert_eq!(td.d.as_ref().expect("D").nrows(), 2);
        assert!(fd_convergence_check(&model, &data, 1e-6, 1e-2).expect("conv"));

        let inv = inverse_derivatives_fd(&model, &data, &cfg, true).expect("inv");
        assert!((inv.df_dv[(0, 0)] - 1.5).abs() < 1e-4);
        assert!(inv.ds_dq.is_some());

        let sv = smooth_vel_dense(&model, &data);
        let sv_fd = smooth_vel_fd_dense(&model, &data, 1e-6).expect("sv_fd");
        assert!((sv[(0, 0)] - sv_fd[(0, 0)]).abs() < 1e-5);
        assert!((sv[(0, 0)] + 1.5).abs() < 1e-5);

        let (jp, jr) = crate::views::jac_site(&model, &data, 0);
        assert_eq!(jp.nrows(), 3);
        assert_eq!(jr.nrows(), 3);
        assert!(jp.norm() > 0.5);
    }
}
