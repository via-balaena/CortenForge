//! Passive-component trait contracts.
//!
//! This module defines the two traits that any passive force injector
//! installed onto an `MjModel` via `model.callbacks.passive` must implement:
//!
//! - [`PassiveComponent`] gives a component immutable access to
//!   `MjModel`/`MjData` and a single `&mut [f64]` accumulator slice to write
//!   its per-DOF contribution into. Mutable access to `MjData` is
//!   **uncompilable** at this layer, not just discouraged; the engine handles
//!   the split-borrow of `data.qfrc_passive` before invoking the callback.
//!
//! - [`Stochastic`] is the opt-in for gating noise off. A component
//!   that injects random forces (`LangevinThermostat`) implements
//!   `Stochastic` and reports its current active flag via
//!   [`PassiveComponent::as_stochastic`]. Finite-difference and autograd
//!   contexts call [`PassiveStack::disable_stochastic`](crate::PassiveStack::disable_stochastic)
//!   to wrap the stochastic contribution off via an RAII guard, so no
//!   noise enters the FD difference even though the component would
//!   normally be writing FDT noise into `qfrc_passive`.
//!
//! Both traits are `Send + Sync` because the resulting `passive` callback is
//! stored in an `Arc<dyn Fn + Send + Sync>` on `MjModel`, and `MjModel` is
//! itself `Clone + Send + Sync` for `BatchSim` parallel environments.

use mujoco::{JointType, MjData, MjModel};
use sim_bridge::{dim, is_bad};

use crate::diagnose::Diagnose;
use crate::error::ThermostatError;

/// A passive force injector that writes into a per-DOF accumulator slice.
///
/// Implementors are bolted onto an `MjModel` indirectly via
/// [`PassiveStack::try_install`](crate::PassiveStack::try_install). The engine
/// hands `model.callbacks.passive` `(&MjModel, &MjData, &mut [f64])`, so an
/// implementor never observes a mutable `MjData` borrow.
///
/// # The accumulator contract
///
/// `apply` reads `model` and `data` immutably and accumulates its
/// per-DOF contribution **with `+=`**, never `=`, into `qfrc_out`.
/// `qfrc_out` is `data.qfrc_passive` at runtime — the engine temporarily takes
/// ownership of it across the callback and restores it on return or unwind.
/// Components must not assume `qfrc_out` is zero on entry; earlier components
/// in the same stack may have already written, and `mj_passive` itself
/// populates the buffer with aggregated spring/damper/fluid/gravcomp
/// contributions before `callbacks.passive` fires.
///
/// # Object safety and trait bounds
///
/// `Send + Sync + 'static` are required because the component is
/// erased into `Arc<dyn PassiveComponent>` inside the stack and that
/// `Arc` is then captured by the `callbacks.passive` closure, which
/// is itself stored in `ModelCallbacks::passive`. The full chain is verified
/// by the unit tests in this file.
///
/// # Example: a component of your own
///
/// A linear spring pulling one DOF toward zero. The crate's own helpers that
/// find a DOF's position through its joint are private, so this one reads
/// `qpos[dof]`, which is that DOF's position in a model of slide joints.
///
/// ```
/// use mujoco::{MjData, MjModel};
/// use sim_thermostat::{PassiveComponent, PassiveStack, ThermostatError};
///
/// struct Spring {
///     stiffness: f64,
///     dof: usize,
/// }
///
/// impl PassiveComponent for Spring {
///     fn apply(&self, _model: &MjModel, data: &MjData, qfrc_out: &mut [f64]) {
///         qfrc_out[self.dof] += -self.stiffness * data.qpos[self.dof];
///     }
///
///     fn validate(&self, model: &MjModel) -> Result<(), ThermostatError> {
///         let nv = sim_bridge::dim(model.nv);
///         if self.dof < nv {
///             Ok(())
///         } else {
///             Err(ThermostatError::DofOutOfRange { component: "Spring", dof: self.dof, nv })
///         }
///     }
/// }
///
/// let mut model = sim_bridge::fixtures::bistable_chain(1);
/// PassiveStack::builder()
///     .with(Spring { stiffness: 2.0, dof: 0 })
///     .build()
///     .try_install(&mut model)?;
/// let mut data = mujoco::make_data(&model);
/// data.qpos[0] = 0.5;
/// sim_bridge::forward_checked(&model, &mut data)?;
/// assert_eq!(data.qfrc_passive[0], -1.0);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub trait PassiveComponent: Send + Sync + 'static {
    /// Read `model`/`data` and accumulate the component's per-DOF
    /// contribution into `qfrc_out` with `+=`.
    fn apply(&self, model: &MjModel, data: &MjData, qfrc_out: &mut [f64]);

    /// Optional conservative potential energy contribution `V(q)` at `data`'s
    /// current state, for replica-exchange / parallel-tempering acceptance
    /// ratios and energy accounting.
    ///
    /// Returns `None` for non-conservative or velocity-dependent components
    /// (such as [`LangevinThermostat`](crate::LangevinThermostat)) or when the
    /// component's addressed DOFs/controls do not have a defined potential on
    /// `model`.
    fn potential_energy(&self, _model: &MjModel, _data: &MjData) -> Option<f64> {
        None
    }

    /// Optional introspection hook for the [`Stochastic`] gating
    /// trait. Components that inject randomness override this to
    /// return `Some(self)`; deterministic components leave the default
    /// `None`. The stack uses this to implement
    /// [`PassiveStack::disable_stochastic`](crate::PassiveStack::disable_stochastic)
    /// without requiring `dyn` downcasting.
    fn as_stochastic(&self) -> Option<&dyn Stochastic> {
        None
    }

    /// Check that `model` has everything this component addresses: its DOFs, its control
    /// channels, and a position coordinate of its own for every DOF whose position it reads
    /// (a slide or hinge DOF, or a free joint's translation DOF).
    /// [`PassiveStack::try_install`](crate::PassiveStack::try_install) calls it on every component
    /// before installing.
    ///
    /// The default accepts any model. A component that wraps another must forward this
    /// call, or the inner component's checks never run.
    ///
    /// # Errors
    ///
    /// Returns the first [`ThermostatError`] the model fails.
    fn validate(&self, model: &MjModel) -> Result<(), ThermostatError> {
        let _ = model;
        Ok(())
    }

    /// The component's [`Diagnose`] view, so a caller holding the stack's
    /// `Arc<dyn PassiveComponent>`s can read each one's summary. The
    /// default is `None`; every component in this crate returns `Some`.
    fn as_diagnose(&self) -> Option<&dyn Diagnose> {
        None
    }
}

/// Check that DOF `dof` exists in `model`.
pub fn check_dof(
    model: &MjModel,
    dof: usize,
    component: &'static str,
) -> Result<(), ThermostatError> {
    let nv = dim(model.nv);
    if dof < nv {
        Ok(())
    } else {
        Err(ThermostatError::DofOutOfRange { component, dof, nv })
    }
}

/// The `qpos` index of DOF `dof`'s own position coordinate, or `None` if it has none.
///
/// A slide or hinge DOF's coordinate is its joint's; a free joint's three translation DOFs
/// each have one (`qpos[adr + k]` for DOF `k < 3` of the joint). A ball joint's DOFs and a
/// free joint's rotation DOFs move a quaternion, so they have no coordinate of their own.
/// `qpos` and `qvel` share indices only until the first ball or free joint, so the index is
/// found through the joint.
pub fn position_index(model: &MjModel, dof: usize) -> Option<usize> {
    let joint = usize::try_from(*model.dof_jntid.get(dof)?).ok()?;
    let adr = usize::try_from(*model.jnt_qposadr.get(joint)?).ok()?;
    let dof_adr = usize::try_from(*model.jnt_dofadr.get(joint)?).ok()?;
    let k = dof.checked_sub(dof_adr)?;
    match JointType::try_from(*model.jnt_type.get(joint)?).ok()? {
        JointType::Slide | JointType::Hinge => Some(adr),
        JointType::Free if k < 3 => Some(adr + k),
        JointType::Free | JointType::Ball => None,
    }
}

/// Check that DOF `dof` exists in `model` and has its own position coordinate,
/// `qpos[qpos_index(model, dof)]` (see [`position_index`]).
pub fn check_position_dof(
    model: &MjModel,
    dof: usize,
    component: &'static str,
) -> Result<(), ThermostatError> {
    check_dof(model, dof, component)?;
    match position_index(model, dof) {
        Some(_) => Ok(()),
        None => Err(ThermostatError::NoPositionCoordinate { component, dof }),
    }
}

/// The `qpos` index of DOF `dof`'s position coordinate. The caller has checked the DOF with
/// [`check_position_dof`]; for a DOF without one it returns its joint's first coordinate.
pub fn qpos_index(model: &MjModel, dof: usize) -> usize {
    position_index(model, dof).unwrap_or_else(|| {
        let joint = usize::try_from(model.dof_jntid[dof]).unwrap_or(0);
        usize::try_from(model.jnt_qposadr[joint]).unwrap_or(0)
    })
}

/// Check that control channel `ctrl` exists in `model`.
pub fn check_ctrl(
    model: &MjModel,
    ctrl: usize,
    component: &'static str,
) -> Result<(), ThermostatError> {
    let nu = dim(model.nu);
    if ctrl < nu {
        Ok(())
    } else {
        Err(ThermostatError::CtrlOutOfRange {
            component,
            ctrl,
            nu,
        })
    }
}

/// A control value clamped to `[0, max]`. A bad value (`NaN`, infinite, or beyond ±1e10:
/// [`sim_bridge::is_bad`]) reads as 0.
pub fn clamped_ctrl(value: f64, max: f64) -> f64 {
    if is_bad(value) {
        0.0
    } else {
        value.clamp(0.0, max)
    }
}

/// The opt-in that lets a stack switch a stochastic component's noise off.
///
/// A component that writes random forces into `qfrc_out` implements
/// `Stochastic` and exposes a flag the stack can flip on or off
/// via interior mutability. When inactive, the component's `apply`
/// must produce only its **deterministic** contribution (e.g. just
/// `−γ·v` for a Langevin thermostat — the FDT noise term drops to
/// zero).
///
/// The flag is per-component, not per-step, so a single
/// [`PassiveStack::disable_stochastic`](crate::PassiveStack::disable_stochastic) call can wrap an
/// arbitrary block of code (an FD perturbation loop, an autograd
/// rollout, a derivative test) where every stochastic component in
/// the stack must produce exactly its deterministic forces. When the
/// last live guard returned by `disable_stochastic` drops, the flags
/// from before the first are restored, even if the guarded block
/// panicked.
///
/// # Why `&self` and not `&mut self`
///
/// The stack hands components out as `Arc<dyn PassiveComponent>` —
/// shared, immutable references — so any mutable state on the
/// component must use interior mutability. `LangevinThermostat` uses
/// an `AtomicBool` for the active flag and an `AtomicU64` step counter
/// feeding a stateless PRF (it holds no RNG); both are compatible with
/// `&self`-only access.
pub trait Stochastic: Send + Sync {
    /// Set the active flag. `true` re-enables the stochastic part of
    /// `apply`; `false` disables it (deterministic-only forces).
    fn set_stochastic_active(&self, active: bool);

    /// Read the current active flag.
    fn is_stochastic_active(&self) -> bool;

    /// Restart the noise sequence from its first step, so a reset
    /// simulation draws the same noise again.
    fn reset_stochastic(&self);
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    use super::*;

    /// A no-op deterministic component for trait-shape testing.
    struct DummyDeterministic {
        call_count: AtomicUsize,
    }

    impl PassiveComponent for DummyDeterministic {
        fn apply(&self, _model: &MjModel, _data: &MjData, _qfrc_out: &mut [f64]) {
            self.call_count.fetch_add(1, Ordering::SeqCst);
        }
        // as_stochastic uses the default — returns None.
    }

    /// A no-op stochastic component that toggles its active flag via
    /// an `AtomicBool`, mirroring the `LangevinThermostat` pattern.
    struct DummyStochastic {
        active: AtomicBool,
    }

    impl PassiveComponent for DummyStochastic {
        fn apply(&self, _model: &MjModel, _data: &MjData, _qfrc_out: &mut [f64]) {}
        fn as_stochastic(&self) -> Option<&dyn Stochastic> {
            Some(self)
        }
    }

    impl Stochastic for DummyStochastic {
        fn set_stochastic_active(&self, active: bool) {
            self.active.store(active, Ordering::SeqCst);
        }
        fn is_stochastic_active(&self) -> bool {
            self.active.load(Ordering::SeqCst)
        }
        fn reset_stochastic(&self) {}
    }

    #[test]
    fn deterministic_default_as_stochastic_is_none() {
        let comp = DummyDeterministic {
            call_count: AtomicUsize::new(0),
        };
        assert!(
            comp.as_stochastic().is_none(),
            "deterministic components should leave as_stochastic default = None",
        );
    }

    #[test]
    fn stochastic_override_returns_self() {
        let comp = DummyStochastic {
            active: AtomicBool::new(true),
        };
        let stochastic_view = comp.as_stochastic().unwrap();
        assert!(stochastic_view.is_stochastic_active());
        stochastic_view.set_stochastic_active(false);
        assert!(!stochastic_view.is_stochastic_active());
        stochastic_view.set_stochastic_active(true);
        assert!(stochastic_view.is_stochastic_active());
    }

    #[test]
    fn passive_component_is_object_safe() {
        // Compile-time test: PassiveComponent and Stochastic must be
        // dyn-compatible. If either grew a `Self`-typed parameter or
        // a generic method, this would fail to compile.
        let _det: Box<dyn PassiveComponent> = Box::new(DummyDeterministic {
            call_count: AtomicUsize::new(0),
        });
        let stoch_box: Box<dyn PassiveComponent> = Box::new(DummyStochastic {
            active: AtomicBool::new(true),
        });
        let _stoch_view: &dyn Stochastic = stoch_box.as_stochastic().unwrap();
    }

    #[test]
    fn send_sync_static_bounds_hold() {
        // Compile-time test: PassiveComponent must be Send + Sync +
        // 'static so it can be Arc'd into a passive callback.
        fn assert_send_sync_static<T: Send + Sync + 'static + ?Sized>() {}
        assert_send_sync_static::<dyn PassiveComponent>();
        assert_send_sync_static::<DummyDeterministic>();
        assert_send_sync_static::<DummyStochastic>();
    }
}
