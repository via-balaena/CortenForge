//! Biomechanical muscle [`mujoco::ActuatorPlugin`] implementations.
//!
//! Hosts CortenForge's two biomechanical muscle models outside the core
//! physics engine:
//! - [`hill`]: Gaussian active force-length, Hill hyperbolic force-velocity,
//!   and exponential passive force-length muscle plugin ([`HillMusclePlugin`]).
//! - [`millard`]: OpenSim `Millard2012EquilibriumMuscle` C2 quintic-Bézier
//!   spline curves and plugin ([`MillardMusclePlugin`]).

pub mod hill;
pub mod millard;

pub use hill::{
    HillMuscleParams, HillMusclePlugin, hill_active_fl, hill_force_velocity, hill_passive_fl,
};
pub use millard::{
    MillardCurves, MillardMuscleParams, MillardMusclePlugin, SmoothSegmentedFunction,
    default_millard_curves, millard_active_gain, millard_isometric_path_force,
    millard_passive_bias, millard_path_force,
};

use std::sync::Arc;

use mujoco::types::{MJ_NDYN, MJ_NGAIN};
use mujoco::{MJ_MINVAL, MjModel, Real};

/// Default Millard et al. (2013) activation dynamics parameters:
/// `[tau_act, tau_deact, smoothing_width]`.
pub const DEFAULT_MUSCLE_DYNPRM: [Real; 3] = [0.01, 0.04, 0.0];

/// Resolve peak isometric force `f0`: when `f0 < 0.0`, fall back to
/// `scale / acc0.max(MJ_MINVAL)`.
#[inline]
#[must_use]
pub(crate) fn resolve_peak_force(f0: Real, scale: Real, acc0: Real) -> Real {
    if f0 < 0.0 {
        scale / acc0.max(MJ_MINVAL)
    } else {
        f0
    }
}

/// Resolve activation dynamics parameters `[tau_act, tau_deact, tausmooth]`:
/// prefer explicit `override_dynprm` if provided, else the model's
/// `actuator_dynprm[actuator_id]` when non-zero, else [`DEFAULT_MUSCLE_DYNPRM`].
#[inline]
#[must_use]
pub(crate) fn resolve_dynprm(
    override_dynprm: Option<[Real; 3]>,
    model: &MjModel,
    actuator_id: usize,
) -> [Real; 3] {
    if let Some(p) = override_dynprm {
        return p;
    }
    let base = MJ_NDYN * actuator_id;
    if let Some(slice) = model.actuator_dynprm.get(base..base + 3)
        && (slice[0] > 0.0 || slice[1] > 0.0)
    {
        return [slice[0], slice[1], slice[2]];
    }
    DEFAULT_MUSCLE_DYNPRM
}

/// Attach a [`HillMusclePlugin`] to `actuator_id` on `model`.
#[must_use]
pub fn attach_hill_muscle(
    model: &mut MjModel,
    actuator_id: usize,
    plugin: HillMusclePlugin,
) -> Option<usize> {
    model.attach_actuator_plugin(actuator_id, Arc::new(plugin))
}

/// Attach a [`MillardMusclePlugin`] to `actuator_id` on `model`.
#[must_use]
pub fn attach_millard_muscle(
    model: &mut MjModel,
    actuator_id: usize,
    plugin: MillardMusclePlugin,
) -> Option<usize> {
    model.attach_actuator_plugin(actuator_id, Arc::new(plugin))
}

/// Extract `[_, _, f0, _, l0, lts, vmax, penn0, _]` from `model.actuator_gainprm`
/// for `actuator_id` and attach a [`MillardMusclePlugin`] to that actuator.
///
/// Matches the `gainprm` parameter layout emitted by `cf-mjcf-emit`.
#[must_use]
pub fn attach_millard_muscle_from_gainprm(
    model: &mut MjModel,
    actuator_id: usize,
) -> Option<usize> {
    let base = MJ_NGAIN * actuator_id;
    let gp = model.actuator_gainprm.get(base..base + 8)?;
    let params = MillardMuscleParams {
        f0: gp[2],
        l0: gp[4],
        lts: gp[5],
        vmax: gp[6],
        penn0: gp[7],
    };
    attach_millard_muscle(model, actuator_id, MillardMusclePlugin::new(params))
}

/// Attach a [`MillardMusclePlugin`] to every named actuator in `names`, reading
/// each actuator's `[_, _, f0, _, l0, lts, vmax, penn0, _]` parameters from
/// `model.actuator_gainprm`.
///
/// Returns the number of actuators successfully attached.
pub fn attach_millard_muscles_from_gainprm<S: AsRef<str>>(
    model: &mut MjModel,
    names: &[S],
) -> usize {
    let mut attached = 0;
    for name in names {
        if let Some(aid) = crate::views::actuator_id(model, name.as_ref())
            && attach_millard_muscle_from_gainprm(model, aid).is_some()
        {
            attached += 1;
        }
    }
    attached
}

/// Borrow the [`MillardMusclePlugin`] attached to `actuator_id`, if any.
#[must_use]
pub fn millard_muscle_plugin(model: &MjModel, actuator_id: usize) -> Option<&MillardMusclePlugin> {
    model
        .actuator_plugin_for(actuator_id)?
        .downcast_ref::<MillardMusclePlugin>()
}
