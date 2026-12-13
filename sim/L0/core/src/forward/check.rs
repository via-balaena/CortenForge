//! State validation checks for forward dynamics pipeline.
//!
//! Validates qpos, qvel, and qacc for NaN/Inf/divergence before and after
//! pipeline stages. On detection, fires a warning and auto-resets to qpos0
//! (unless `DISABLE_AUTORESET` is set).
//!
//! Corresponds to MuJoCo's `mj_checkPos`, `mj_checkVel`, `mj_checkAcc`.
//!
//! Before any of them, every `Result` entry point runs [`check_step_inputs`],
//! which refuses a timestep and a `Data` that MuJoCo does not check.

use crate::types::flags::{disabled, enabled};
use crate::types::validation::is_bad;
use crate::types::warning::{Warning, mj_warning};
use crate::types::{
    DISABLE_AUTORESET, DISABLE_CONSTRAINT, DISABLE_CONTACT, Data, ENABLE_INVDISCRETE, ENABLE_SLEEP,
    EqualityType, Integrator, Model, SleepState, StepError,
};

/// The check every `Result` entry point (`step`, `step1`, `step2`, `forward`,
/// `forward_skip`, `integrate`, `inverse`, `inverse_skip`) runs before any
/// work: the timestep, then the shape of `data`.
///
/// # Errors
///
/// [`StepError::InvalidTimestep`] if `model.timestep` is not positive and
/// finite; [`check_data_shape`]'s error.
pub fn check_step_inputs(model: &Model, data: &Data) -> Result<(), StepError> {
    if model.timestep <= 0.0 || !model.timestep.is_finite() {
        return Err(StepError::InvalidTimestep);
    }
    check_data_shape(model, data)
}

/// The integrators the discrete inverse dynamics refuse
/// ([`StepError::UnsupportedInverseDiscrete`]): with `ENABLE_INVDISCRETE`,
/// RK4 (MuJoCo's `mj_discreteAcc`, `engine_inverse.c:85-88`) and
/// ImplicitSpringDamper, which MuJoCo does not have.
///
/// # Errors
///
/// [`StepError::UnsupportedInverseDiscrete`].
pub fn check_inverse_discrete(model: &Model) -> Result<(), StepError> {
    if enabled(model, ENABLE_INVDISCRETE)
        && matches!(
            model.integrator,
            Integrator::RungeKutta4 | Integrator::ImplicitSpringDamper
        )
    {
        return Err(StepError::UnsupportedInverseDiscrete {
            integrator: model.integrator,
        });
    }
    Ok(())
}

/// MuJoCo's check in its constraint counting (`mj_nc`,
/// `engine_core_constraint.c:1915-1956`), which its inverse dynamics' position
/// stage reaches, running no contact wake: with sleep enabled and a tree
/// asleep, constraints and contacts not disabled, a contact between two geoms
/// that is not excluded (`dist ≥ includemargin`, MuJoCo's `exclude`) and
/// involves a sleeping body (its weld's) is refused.
///
/// # Errors
///
/// [`StepError::ContactWithSleepingGeom`] naming the first such contact and
/// its sleeping geom (the first one's where both sleep).
pub fn check_contacts_awake(model: &Model, data: &Data) -> Result<(), StepError> {
    if !enabled(model, ENABLE_SLEEP)
        || data.ntree_awake >= model.ntree
        || disabled(model, DISABLE_CONSTRAINT)
        || disabled(model, DISABLE_CONTACT)
    {
        return Ok(());
    }
    let asleep = |geom: usize| {
        data.body_sleep_state[model.body_weldid[model.geom_body[geom]]] == SleepState::Asleep
    };
    for (i, contact) in data.contacts[..data.ncon].iter().enumerate() {
        // MuJoCo checks a contact between two geoms only.
        if contact.geoms().is_none() || contact.is_excluded() {
            continue;
        }
        if let Some(geom) = contact.geom.into_iter().flatten().find(|&g| asleep(g)) {
            return Err(StepError::ContactWithSleepingGeom { contact: i, geom });
        }
    }
    Ok(())
}

/// The checks the position stage makes after each collision: a contact's
/// `dim` outside `1..=6` (from a direct `Data::contacts` mutation; collision
/// checks the signed `condim` first), and a contact normal shorter than 0.5,
/// where MuJoCo 3.5.0's `mju_makeFrame` stops ("xaxis of contact frame
/// undefined", `engine_util_spatial.c:511-513`, from `mj_setContact`), which
/// [`make_frame`](crate::types::make_frame) keeps as written.
///
/// # Errors
///
/// [`StepError::InvalidCondim`] or [`StepError::UndefinedContactFrame`] naming
/// the first offending contact.
pub fn check_contact_frames(data: &Data) -> Result<(), StepError> {
    if let Some((contact, c)) = data.contacts[..data.ncon]
        .iter()
        .enumerate()
        .find(|(_, c)| !(1..=6).contains(&c.dim))
    {
        return Err(StepError::InvalidCondim {
            contact,
            condim: i32::try_from(c.dim).unwrap_or(i32::MAX),
        });
    }
    match data.contacts[..data.ncon]
        .iter()
        .position(|c| c.normal.norm() < 0.5)
    {
        Some(contact) => Err(StepError::UndefinedContactFrame { contact }),
        None => Ok(()),
    }
}

/// The check the calls that run the position stage make before any work
/// (`step`, `step1`, `forward`, `forward_skip` from `MjStage::None`, the
/// transition finite differences, the init-sleep reset): MuJoCo 3.5.0's
/// position stage raises an error on the first active tendon or flex
/// equality, in index order, with sleep enabled (`mj_wakeEquality`,
/// `engine_sleep.c:398-403`). `step2`, `integrate`, `forward_skip` past the
/// position stage, `inverse` (whose position stage runs no equality wake)
/// and the inverse finite differences run, as MuJoCo's `mj_step2`,
/// `mj_Euler`, `mj_forwardSkip`, `mj_inverse` (`mj_invPosition`) and
/// `mjd_inverseFD` do.
///
/// # Errors
///
/// [`StepError::TendonEqualityWithSleep`] or
/// [`StepError::FlexEqualityWithSleep`] naming the first such equality.
pub fn check_equality_sleep(model: &Model) -> Result<(), StepError> {
    if model.enableflags & ENABLE_SLEEP == 0 {
        return Ok(());
    }
    for eq in (0..model.neq).filter(|&eq| model.eq_active[eq]) {
        match model.eq_type[eq] {
            EqualityType::Tendon => return Err(StepError::TendonEqualityWithSleep { eq }),
            EqualityType::Flex => return Err(StepError::FlexEqualityWithSleep { eq }),
            EqualityType::Connect
            | EqualityType::Weld
            | EqualityType::Joint
            | EqualityType::Distance => {}
        }
    }
    Ok(())
}

/// Refuses a `data` made by a model of other dimensions, or one whose caller
/// resized one of the arrays below.
///
/// Compares the inputs (`qpos`, `qvel`, `act`, `ctrl`, `qfrc_applied`,
/// `xfrc_applied`, `mocap_pos`, `mocap_quat`), then derived arrays that cover
/// every dimension [`Model::make_data`] sizes from. A resized array outside
/// that list (`cvel` or `qacc_warmstart`, say) is not caught.
///
/// # Errors
///
/// [`StepError::DataShapeMismatch`] naming the first array, in that order,
/// whose length differs.
pub fn check_data_shape(model: &Model, data: &Data) -> Result<(), StepError> {
    let lengths = [
        ("qpos", data.qpos.len(), model.nq),
        ("qvel", data.qvel.len(), model.nv),
        ("act", data.act.len(), model.na),
        ("ctrl", data.ctrl.len(), model.nu),
        ("qfrc_applied", data.qfrc_applied.len(), model.nv),
        ("xfrc_applied", data.xfrc_applied.len(), model.nbody),
        ("mocap_pos", data.mocap_pos.len(), model.nmocap),
        ("mocap_quat", data.mocap_quat.len(), model.nmocap),
        ("xpos", data.xpos.len(), model.nbody),
        ("xanchor", data.xanchor.len(), model.njnt),
        ("geom_xpos", data.geom_xpos.len(), model.ngeom),
        ("site_xpos", data.site_xpos.len(), model.nsite),
        ("ten_length", data.ten_length.len(), model.ntendon),
        (
            "ten_J_colind",
            data.ten_J_colind.len(),
            model.ntendon * model.nv,
        ),
        ("wrap_xpos", data.wrap_xpos.len(), 2 * model.nwrap),
        ("eq_violation", data.eq_violation.len(), 6 * model.neq),
        ("flexvert_xpos", data.flexvert_xpos.len(), model.nflexvert),
        ("flexelem_aabb", data.flexelem_aabb.len(), model.nflexelem),
        ("bvh_aabb_dyn", data.bvh_aabb_dyn.len(), model.nbvhdynamic),
        (
            "flexedge_length",
            data.flexedge_length.len(),
            model.nflexedge,
        ),
        (
            "flexedge_J",
            data.flexedge_J.len(),
            model.flexedge_J_colind.len(),
        ),
        ("qLD_data", data.qLD_data.len(), model.M_colind.len()),
        ("qH", data.qH.len(), model.M_colind.len()),
        ("qLU", data.qLU.len(), model.D_colind.len()),
        ("sensordata", data.sensordata.len(), model.nsensordata),
        ("history", data.history.len(), model.nhistory),
        ("tree_asleep", data.tree_asleep.len(), model.ntree),
        ("plugin_state", data.plugin_state.len(), model.npluginstate),
        ("plugin_data", data.plugin_data.len(), model.nplugin),
    ];
    lengths
        .into_iter()
        .find(|&(_, actual, expected)| actual != expected)
        .map_or(Ok(()), |(field, actual, expected)| {
            Err(StepError::DataShapeMismatch {
                field,
                expected,
                actual,
            })
        })
}

/// Validate position coordinates (NOT sleep-aware — scans all nq elements).
///
/// On bad value: fires `Warning::BadQpos`, auto-resets unless `DISABLE_AUTORESET`.
/// Position validation scans ALL `nq` elements because: (1) externally-set bad
/// qpos can appear on sleeping bodies, (2) sleep indexing is per-DOF (nv), not
/// per-position-element (nq).
// `nq`/`nv` model dimensions are i32 in MuJoCo's spec but always non-negative and bounded by realistic model sizes.
#[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
pub fn mj_check_pos(model: &Model, data: &mut Data) {
    for i in 0..model.nq {
        if is_bad(data.qpos[i]) {
            mj_warning(data, Warning::BadQpos, i as i32);
            if !disabled(model, DISABLE_AUTORESET) {
                data.reset(model);
            }
            // Re-set warning after reset (reset zeroes all warnings).
            data.warnings[Warning::BadQpos as usize].count += 1;
            data.warnings[Warning::BadQpos as usize].last_info = i as i32;
            return;
        }
    }
}

/// Validate velocity coordinates (sleep-aware — only checks awake DOFs).
///
/// On bad value: fires `Warning::BadQvel`, auto-resets unless `DISABLE_AUTORESET`.
// `nq`/`nv` model dimensions are i32 in MuJoCo's spec but always non-negative and bounded by realistic model sizes.
#[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
pub fn mj_check_vel(model: &Model, data: &mut Data) {
    let sleep_filter = enabled(model, ENABLE_SLEEP) && data.nv_awake < model.nv;
    let nv = if sleep_filter {
        data.nv_awake
    } else {
        model.nv
    };

    for j in 0..nv {
        let i = if sleep_filter {
            data.dof_awake_ind[j]
        } else {
            j
        };
        if is_bad(data.qvel[i]) {
            mj_warning(data, Warning::BadQvel, i as i32);
            if !disabled(model, DISABLE_AUTORESET) {
                data.reset(model);
            }
            data.warnings[Warning::BadQvel as usize].count += 1;
            data.warnings[Warning::BadQvel as usize].last_info = i as i32;
            return;
        }
    }
}

/// Validate acceleration (sleep-aware, re-runs forward after reset).
///
/// On bad value: fires `Warning::BadQacc`, auto-resets unless `DISABLE_AUTORESET`.
/// Unlike check_pos/check_vel, this re-runs `forward()` after reset because it
/// executes AFTER the forward pass — derived quantities need recomputation.
// `nq`/`nv` model dimensions are i32 in MuJoCo's spec but always non-negative and bounded by realistic model sizes.
#[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
pub fn mj_check_acc(model: &Model, data: &mut Data) {
    let sleep_filter = enabled(model, ENABLE_SLEEP) && data.nv_awake < model.nv;
    let nv = if sleep_filter {
        data.nv_awake
    } else {
        model.nv
    };

    for j in 0..nv {
        let i = if sleep_filter {
            data.dof_awake_ind[j]
        } else {
            j
        };
        if is_bad(data.qacc[i]) {
            mj_warning(data, Warning::BadQacc, i as i32);
            if !disabled(model, DISABLE_AUTORESET) {
                data.reset(model);
            }
            data.warnings[Warning::BadQacc as usize].count += 1;
            data.warnings[Warning::BadQacc as usize].last_info = i as i32;
            // Unlike check_pos/check_vel, re-run forward after reset to
            // recompute derived quantities from the reset state.
            if !disabled(model, DISABLE_AUTORESET)
                && let Err(e) = data.forward(model)
            {
                log::error!(
                    "mj_forward() failed after auto-reset (model's \
                         qpos0 produces non-recoverable error): {e:?}"
                );
            }
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::check_contact_frames;
    use crate::types::{Contact, Model, StepError};

    #[test]
    fn check_contact_frames_refuses_dim_outside_1_to_6_before_short_normal() {
        let model = Model::empty();
        let mut data = model.make_data();
        for (condim, expected) in [(0, 0), (-3, 0), (7, 7)] {
            let c = Contact::with_condim(
                Vector3::zeros(),
                Vector3::new(0.0, 0.0, 0.1), // also < 0.5: dim check comes first
                0.01,
                0,
                1,
                0.5,
                0.1,
                0.01,
                condim,
                [0.02, 1.0],
                [0.9, 0.95, 0.001, 0.5, 2.0],
            );
            data.contacts = vec![c];
            data.ncon = 1;
            assert_eq!(
                check_contact_frames(&data),
                Err(StepError::InvalidCondim {
                    contact: 0,
                    condim: expected,
                })
            );
        }

        let valid = Contact::with_condim(
            Vector3::zeros(),
            Vector3::z(),
            0.01,
            0,
            1,
            0.5,
            0.1,
            0.01,
            3,
            [0.02, 1.0],
            [0.9, 0.95, 0.001, 0.5, 2.0],
        );
        let invalid = Contact::with_condim(
            Vector3::zeros(),
            Vector3::z(),
            0.01,
            0,
            1,
            0.5,
            0.1,
            0.01,
            7,
            [0.02, 1.0],
            [0.9, 0.95, 0.001, 0.5, 2.0],
        );
        data.contacts = vec![valid, invalid];
        data.ncon = 2;
        assert_eq!(
            check_contact_frames(&data),
            Err(StepError::InvalidCondim {
                contact: 1,
                condim: 7,
            })
        );
    }
}
