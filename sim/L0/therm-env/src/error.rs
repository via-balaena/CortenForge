//! Error types for `sim-therm-env`.

use sim_ml_chassis::{EnvError, SpaceError};

/// Errors from [`ThermCircuitEnvBuilder::build`](crate::ThermCircuitEnvBuilder::build)
/// and [`ThermCircuitEnvBuilder::build_vec`](crate::ThermCircuitEnvBuilder::build_vec).
#[non_exhaustive]
#[derive(Debug, thiserror::Error)]
pub enum ThermCircuitError {
    /// A required builder field was not set.
    #[error("missing required field: {field}")]
    MissingField {
        /// Name of the missing field.
        field: &'static str,
    },

    /// `n_particles` was zero.
    #[error("n_particles must be >= 1")]
    ZeroParticles,

    /// `n_envs` was zero in [`ThermCircuitEnvBuilder::build_vec`](crate::ThermCircuitEnvBuilder::build_vec).
    #[error("n_envs must be >= 1")]
    ZeroEnvs,

    /// `n_particles` was above the thermostat's limit,
    /// [`LangevinThermostat::MAX_DOFS`](sim_thermostat::LangevinThermostat::MAX_DOFS).
    #[error("n_particles must be at most {max}, got {n_particles}")]
    TooManyParticles {
        /// The particle count that was supplied.
        n_particles: usize,
        /// The most the thermostat supports.
        max: usize,
    },

    /// A builder f64 parameter was `NaN` or infinite.
    #[error("non-finite parameter `{field}`: {value}")]
    NonFiniteParameter {
        /// Name of the offending field.
        field: &'static str,
        /// The non-finite value that was supplied.
        value: f64,
    },

    /// The thermostat refused its parameters (see `LangevinThermostat::try_new`), or a passive
    /// component refused the model (see `PassiveStack::try_install`).
    #[error(transparent)]
    Thermostat(#[from] sim_thermostat::ThermostatError),

    /// Propagated from `SimEnv::builder().build()` or `VecEnv::builder_from_batch().build()`.
    #[error(transparent)]
    Env(#[from] EnvError),

    /// Propagated from observation/action space construction.
    #[error(transparent)]
    Space(#[from] SpaceError),

    /// Propagated from `mujoco::load_model_xml_str`.
    #[error(transparent)]
    Spec(#[from] mujoco::SpecError),

    /// Unexpected per-environment batch construction failure.
    #[error(transparent)]
    PerEnv(sim_bridge::PerEnvError<sim_thermostat::ThermostatError>),
}
