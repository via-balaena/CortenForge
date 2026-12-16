//! # sim-thermostat — Langevin thermostat + passive-component framework
//!
//! `sim-thermostat` is the bolt-on layer that turns a deterministic CortenForge
//! simulation into a stochastic thermal one. It provides a small framework for
//! composing passive forces (`PassiveComponent` + `PassiveStack`) plus a
//! production `LangevinThermostat` implementation that ships the
//! fluctuation–dissipation pair `(−γ·v, σ·z)` into `data.qfrc_passive` via the
//! `model.callbacks.passive` user-callback hook.
//!
//! ## Architecture
//!
//! The crate has three layers:
//!
//! 1. **Component contracts** ([`PassiveComponent`], [`Stochastic`],
//!    [`Diagnose`]) — small traits that anything bolting onto an `MjModel` via
//!    `model.callbacks.passive` must implement. The `apply` signature
//!    `(&self, &MjModel, &MjData, &mut [f64])` enforces that a passive
//!    component reads `MjData` immutably and writes only to the per-DOF
//!    `qfrc_passive` accumulator slice. Mutable access to `MjData` is
//!    **uncompilable**, not just discouraged.
//! 2. **Composition** ([`PassiveStack`], [`PassiveStackBuilder`],
//!    [`StochasticGuard`], plus `sim_bridge::PerEnvStack`) — a
//!    builder-style stack that installs (`try_install`) as a single
//!    `model.callbacks.passive` callback.
//! 3. **Production components** (e.g. [`LangevinThermostat`],
//!    [`DoubleWellPotential`], [`PairwiseCoupling`], [`ExternalField`],
//!    [`OscillatingField`], [`RatchetPotential`], [`ColoredDriveSim`],
//!    [`GibbsSampler`], [`IsingLearner`]) — the building blocks for
//!    thermodynamic computing simulations. [`IsingProblem`] puts an Ising
//!    problem or a QUBO onto a coupled array of double wells, and
//!    [`SpinLatch`] keeps the lowest-energy configuration a run reads.
//!
//! `mujoco` does **not** depend on any `rand` crate — that property is the
//! load-bearing reason this crate exists as a sibling crate rather than inside
//! the physics engine. Stochasticity is opt-in by depending on this crate.
//!
//! ## Quick start
//!
//! ```
//! use nalgebra::DVector;
//! use sim_thermostat::{LangevinThermostat, PassiveStack};
//!
//! // Bring your own MjModel; see "The model" below.
//! let mut model = sim_bridge::fixtures::bistable_chain(1);
//! let mut data = mujoco::make_data(&model);
//!
//! PassiveStack::builder()
//!     .with(LangevinThermostat::new(
//!         DVector::from_element(sim_bridge::dim(model.nv), 0.1),
//!         1.0,
//!         42,
//!         0,
//!     ))
//!     .build()
//!     .try_install(&mut model)?;
//!
//! for _ in 0..1_000 {
//!     sim_bridge::step_checked(&model, &mut data)?;
//! }
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! ## The model
//!
//! The components act on DOFs by index (entry `i` on DOF `i`) and read
//! positions through each DOF's joint, so the usual model is one slide joint
//! per element, with no gravity or contacts, under the Euler integrator.
//! `sim_therm_env::generate_mjcf` writes such a model as MJCF for
//! `mujoco::load_model_xml_str`; both are reachable through the `sim` crate, whose
//! docs run an annealing example end to end. The examples here use
//! `sim_bridge::fixtures::bistable_chain`, which needs `sim-bridge`'s
//! `test-fixtures` feature.

mod baoab;
mod colored_drive;
mod component;
mod diagnose;
mod double_well;
mod error;
mod external_field;
mod gibbs;
pub mod ising;
mod ising_learner;
mod ising_problem;
mod langevin;
mod oscillating_field;
mod pairwise_coupling;
mod params;
pub mod prf;
mod ratchet;
mod reference_integrator;
mod stack;
mod well_state;

#[doc(hidden)]
pub mod test_utils;

pub use baoab::Baoab1D;
pub use colored_drive::ColoredDriveSim;
pub use component::{PassiveComponent, Stochastic};
pub use diagnose::Diagnose;
pub use double_well::DoubleWellPotential;
pub use error::ThermostatError;
pub use external_field::ExternalField;
pub use gibbs::GibbsSampler;
pub use ising_learner::{IsingLearner, IsingTarget, LearnerConfig, LearningRecord};
pub use ising_problem::{IsingProblem, SpinLatch};
pub use langevin::LangevinThermostat;
pub use oscillating_field::OscillatingField;
pub use pairwise_coupling::PairwiseCoupling;
pub use ratchet::RatchetPotential;
pub use stack::{PassiveStack, PassiveStackBuilder, StochasticGuard};
pub use well_state::WellState;
