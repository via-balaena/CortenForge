//! Transmission and actuation pipeline.
//!
//! Computes actuator transmissions (site, body), actuator lengths/velocities,
//! activation dynamics, and actuator forces. Corresponds to MuJoCo's
//! actuation portion of `engine_forward.c`.

use super::muscle::muscle_activation_dynamics;
use crate::constraint::jacobian::compute_contact_normal_row;
use crate::jacobian::{mj_jac_point_axis, mj_jac_site};
use crate::linalg::dot_sparse_entries;
use crate::quat::{mul_quat, neg_quat, qpos_quat, quat_array, quat_to_vel, rot_vec_quat, sub_quat};
use crate::types::{
    ActuatorDynamics, ActuatorTransmission, BiasType, ConstraintType, Contact, Data, ENABLE_SLEEP,
    GainType, MjJointType, Model,
};
use nalgebra::{DVector, Vector3};

use crate::types::flags::{actuator_disabled, disabled};
use crate::types::validation::{MIN_VAL, is_bad};
use crate::types::warning::{Warning, mj_warning};
use crate::types::{DISABLE_ACTUATION, DISABLE_CLAMPCTRL, DISABLE_GRAVITY};

use super::millard::{
    MillardMuscleParams, default_millard_curves, millard_active_gain, millard_passive_bias,
};
use super::muscle::{muscle_bias, muscle_f0, muscle_gain};

/// Map an actuator's `gainprm` (the HillMuscle/MillardMuscle layout) to the Millard
/// parameter struct: `[2]`=F0 (resolved by [`muscle_f0`] with `acc0`), `[4]`=L0,
/// `[5]`=Lts, `[6]`=vmax, `[7]`=pennation.
fn millard_params(prm: &[f64; 9], acc0: f64) -> MillardMuscleParams {
    MillardMuscleParams {
        f0: muscle_f0(prm, acc0),
        l0: prm[4],
        lts: prm[5],
        vmax: prm[6],
        penn0: prm[7],
    }
}

// ── Hill-type muscle curve functions (CortenForge extension) ──
// Native to sim-core. Simple mathematical functions with stable formulations.

/// Gaussian active force-length curve (Hill-type muscle).
/// Peak FL=1.0 at normalized length L=1.0. Returns 0 outside [0.5, 1.6].
#[must_use]
pub fn hill_active_fl(norm_len: f64) -> f64 {
    let (w_asc, w_desc) = (0.45, 0.56);
    let (l_min, l_max) = (0.5, 1.6);
    if norm_len < l_min || norm_len > l_max {
        return 0.0;
    }
    let w = if norm_len <= 1.0 { w_asc } else { w_desc };
    let x = (norm_len - 1.0) / w;
    (-x * x).exp()
}

/// Hill hyperbolic force-velocity curve.
/// FV(0) = 1.0. Concentric: Hill hyperbola. Eccentric: plateau approach.
#[must_use]
pub fn hill_force_velocity(norm_vel: f64) -> f64 {
    let a = 0.25; // curvature
    let fv_max = 1.5; // eccentric plateau
    if norm_vel <= -1.0 {
        0.0
    } else if norm_vel <= 0.0 {
        // Concentric: Hill hyperbola (normalized so FV(0) = 1)
        (1.0 + norm_vel) / (1.0 - norm_vel / a)
    } else {
        // Eccentric: plateau approach
        1.0 + (fv_max - 1.0) * norm_vel / (norm_vel + a)
    }
}

/// Exponential passive force-length curve (Hill-type muscle).
/// FP = 0 for L_norm <= 1.0, rises exponentially for L_norm > 1.0.
#[must_use]
pub fn hill_passive_fl(norm_len: f64) -> f64 {
    let shape = 4.0;
    if norm_len <= 1.0 {
        0.0
    } else {
        (shape * (norm_len - 1.0)).exp_m1() / shape.exp_m1()
    }
}

/// Compute actuator length and moment for site transmissions only.
///
/// For each Site-transmission actuator, computes `actuator_length` and
/// `actuator_moment` (nv-vector). Joint/Tendon transmissions are untouched.
/// Must run after `mj_fwd_position` (needs site poses) and before
/// `mj_sensor_pos` (which reads `actuator_length`).
pub fn mj_transmission_site(model: &Model, data: &mut Data) {
    for i in 0..model.nu {
        if model.actuator_trntype[i] != ActuatorTransmission::Site
            || transmission_skips_asleep(model, data, i)
        {
            continue;
        }

        let sid = model.actuator_trnid[i][0];
        let refid = model.actuator_trnid[i][1];
        let gear = model.actuator_gear[i];

        let (jac_t, jac_r) = mj_jac_site(model, data, sid);

        if refid == usize::MAX {
            // Mode A — no refsite: length = 0, moment from wrench projection.
            data.actuator_length[i] = 0.0;

            // Wrench in world frame: rotate gear from site-local to world.
            let wrench_t = data.site_xmat[sid] * Vector3::new(gear[0], gear[1], gear[2]);
            let wrench_r = data.site_xmat[sid] * Vector3::new(gear[3], gear[4], gear[5]);

            // moment = J_trans^T @ wrench_t + J_rot^T @ wrench_r
            let moment = &mut data.actuator_moment[i];
            for dof in 0..model.nv {
                moment[dof] = jac_t.column(dof).dot(&wrench_t) + jac_r.column(dof).dot(&wrench_r);
            }
        } else {
            // Mode B — with refsite: length from position/quaternion differences,
            // moment from difference Jacobian.
            let (ref_jac_t, ref_jac_r) = mj_jac_site(model, data, refid);

            // The length as MuJoCo's `mj_transmission` makes it: 0, plus each
            // part whose gear is not zero (`engine_core_smooth.c:1481-1482`,
            // `:1534-1541`, `:1567-1576`). The translational part:
            // gear[0:3] · (R_ref^T @ (p_site - p_ref)).
            data.actuator_length[i] = 0.0;
            if gear[0..3].iter().any(|&g| g != 0.0) {
                let dp = data.site_xpos[sid] - data.site_xpos[refid];
                let dp_ref = data.site_xmat[refid].transpose() * dp;
                data.actuator_length[i] +=
                    gear[0] * dp_ref.x + gear[1] * dp_ref.y + gear[2] * dp_ref.z;
            }
            // The rotational part: gear[3:6] · the difference of the two
            // sites' quaternions, each its own quaternion times its body's
            // (`site_quat ⊗ xquat`, the order MuJoCo multiplies them in).
            if gear[3..6].iter().any(|&g| g != 0.0) {
                let quat = |s: usize| {
                    mul_quat(
                        &quat_array(&model.site_quat[s]),
                        &quat_array(&data.xquat[model.site_body[s]]),
                    )
                };
                let dq = sub_quat(&quat(sid), &quat(refid));
                data.actuator_length[i] += gear[3] * dq[0] + gear[4] * dq[1] + gear[5] * dq[2];
            }

            // Difference Jacobian with common-ancestor DOF zeroing.
            let mut diff_jac_t = &jac_t - &ref_jac_t;
            let mut diff_jac_r = &jac_r - &ref_jac_r;

            // Zero common-ancestor DOF columns.
            let b0 = model.site_body[sid];
            let b1 = model.site_body[refid];
            // Find lowest common ancestor.
            let mut ancestors_b0 = Vec::new();
            {
                let mut b = b0;
                while b != 0 {
                    ancestors_b0.push(b);
                    b = model.body_parent[b];
                }
                ancestors_b0.push(0);
            }
            let bca = {
                let mut b = b1;
                loop {
                    if ancestors_b0.contains(&b) {
                        break b;
                    }
                    if b == 0 {
                        break 0;
                    }
                    b = model.body_parent[b];
                }
            };
            // Zero DOFs for bca and all its ancestors up to root.
            {
                let mut b = bca;
                loop {
                    let jnt_start = model.body_jnt_adr[b];
                    let jnt_end = jnt_start + model.body_jnt_num[b];
                    for jnt_id in jnt_start..jnt_end {
                        let dof_start = model.jnt_dof_adr[jnt_id];
                        let ndof = model.jnt_type[jnt_id].nv();
                        for d in dof_start..(dof_start + ndof) {
                            for k in 0..3 {
                                diff_jac_t[(k, d)] = 0.0;
                                diff_jac_r[(k, d)] = 0.0;
                            }
                        }
                    }
                    if b == 0 {
                        break;
                    }
                    b = model.body_parent[b];
                }
            }

            // Wrench in world frame: rotate gear by refsite frame.
            let wrench_t = data.site_xmat[refid] * Vector3::new(gear[0], gear[1], gear[2]);
            let wrench_r = data.site_xmat[refid] * Vector3::new(gear[3], gear[4], gear[5]);

            // moment = diff_J_trans^T @ wrench_t + diff_J_rot^T @ wrench_r
            let moment = &mut data.actuator_moment[i];
            for dof in 0..model.nv {
                moment[dof] =
                    diff_jac_t.column(dof).dot(&wrench_t) + diff_jac_r.column(dof).dot(&wrench_r);
            }
        }
    }
}

/// A contact's normal Jacobian row, `n · (Jp(b2) − Jp(b1))` at the contact
/// point (the normal points from `geom[0]` toward `geom[1]`), as a vector.
fn compute_contact_normal_jacobian(model: &Model, data: &Data, contact: &Contact) -> DVector<f64> {
    DVector::from_iterator(
        model.nv,
        compute_contact_normal_row(model, data, contact)
            .iter()
            .copied(),
    )
}

/// The moment of a body-transmission (adhesion) actuator, as MuJoCo's
/// `mjTRN_BODY` (`engine_core_smooth.c:1621-1731`): over the rigid contacts
/// of the body, an active contact counts through its rows — the normal row
/// (condim 1 or an elliptic cone), or each pyramid row at 0.5/(dim − 1) —
/// times the row Jacobians (`mj_mulJacTVec`), and a contact in the gap
/// through its normal Jacobian; the sum is negated and averaged over the
/// contacts counted, so a positive control pulls the body to the surface.
/// The length is 0, and the gear is not applied.
fn mj_transmission_body(model: &Model, data: &mut Data, actuator_id: usize) {
    let body_id = model.actuator_trnid[actuator_id][0];
    let nv = model.nv;
    let nefc = data.efc_type.len();
    let mut row_weight = vec![0.0; nefc];
    let mut moment_exclude = DVector::zeros(nv);
    let mut counter = 0usize;

    // Each contact's first row (its `efc_address`; none with no dofs or
    // excluded), in one pass over the rows.
    let mut first_row = vec![None; data.contacts.len()];
    for r in (0..nefc).rev() {
        if matches!(
            data.efc_type[r],
            ConstraintType::ContactFrictionless
                | ConstraintType::ContactPyramidal
                | ConstraintType::ContactElliptic
        ) {
            first_row[data.efc_id[r]] = Some(r);
        }
    }

    for (ci, contact) in data.contacts.iter().enumerate() {
        // A contact with a flex side (MuJoCo: a geom id below 0).
        let Some((geom1, geom2)) = contact.geoms() else {
            continue;
        };
        let b1 = model.geom_body[geom1];
        let b2 = model.geom_body[geom2];
        if b1 != body_id && b2 != body_id {
            continue;
        }
        if contact.is_excluded() {
            counter += 1;
            moment_exclude += &compute_contact_normal_jacobian(model, data, contact);
            continue;
        }
        let Some(first) = first_row[ci] else {
            continue;
        };
        counter += 1;
        if data.efc_type[first] == ConstraintType::ContactPyramidal {
            let npyramid = contact.dim - 1;
            #[allow(clippy::cast_precision_loss)] // a contact's dim is at most 6
            let weight = 0.5 / npyramid as f64;
            for w in &mut row_weight[first..first + 2 * npyramid] {
                *w = weight;
            }
        } else {
            row_weight[first] = 1.0;
        }
    }

    let mut moment = DVector::zeros(nv);
    if counter > 0 {
        // The rows' Jacobians weighted, summed row by row, a row of weight 0
        // skipped (`mj_mulJacTVec`, `mju_mulMatTVec`).
        for (r, &w) in row_weight.iter().enumerate() {
            // MuJoCo skips an exactly zero weight.
            #[allow(clippy::float_cmp)]
            let zero = w == 0.0;
            if zero {
                continue;
            }
            for j in 0..nv {
                moment[j] += data.efc_J[(r, j)] * w;
            }
        }
        moment += &moment_exclude;
        #[allow(clippy::cast_precision_loss)] // contact count is always small
        let scale = -1.0 / counter as f64;
        moment *= scale;
    }

    data.actuator_moment[actuator_id] = moment;
    data.actuator_length[actuator_id] = 0.0;
}

/// Dispatch body transmission computation for all body-transmission actuators.
///
/// Must run after `mj_collision()` (needs contacts) and before `mj_sensor_pos()`
/// (which reads `actuator_length`).
pub fn mj_transmission_body_dispatch(model: &Model, data: &mut Data) {
    for i in 0..model.nu {
        if model.actuator_trntype[i] == ActuatorTransmission::Body
            && !transmission_skips_asleep(model, data, i)
        {
            mj_transmission_body(model, data, i);
        }
    }
}

/// Compute actuator length and moment for slider-crank transmissions.
///
/// For each `SliderCrank`-transmission actuator:
/// 1. Extract slider axis (z-column of slider site rotation matrix)
/// 2. Compute vec = cranksite_pos - slidersite_pos
/// 3. Compute length = av - sqrt(det), with degenerate fallback
/// 4. Compute derivatives dlda, dldv via chain rule
/// 5. Compute Jacobians: `mj_jac_site` on crank, `mj_jac_point_axis` on slider
/// 6. Compose moment via chain rule
/// 7. Scale length and moment by `gear[0]`
///
/// Must run after `mj_fwd_position` (needs site_xpos, site_xmat, FK results).
/// MuJoCo equivalent: `mjTRN_SLIDERCRANK` case in `mj_transmission()`.
pub fn mj_transmission_slidercrank(model: &Model, data: &mut Data) {
    for i in 0..model.nu {
        if model.actuator_trntype[i] != ActuatorTransmission::SliderCrank
            || transmission_skips_asleep(model, data, i)
        {
            continue;
        }

        let crank_id = model.actuator_trnid[i][0]; // trnid[0] = cranksite
        let slider_id = model.actuator_trnid[i][1]; // trnid[1] = slidersite
        let rod = model.actuator_cranklength[i];
        let gear0 = model.actuator_gear[i][0];

        // Slider axis: z-column of slider site rotation matrix
        let axis: Vector3<f64> = data.site_xmat[slider_id].column(2).into_owned();

        // Vector from slider site to crank site
        let vec3 = data.site_xpos[crank_id] - data.site_xpos[slider_id];

        // Length and determinant
        let av = vec3.dot(&axis);
        let det = av * av + rod * rod - vec3.dot(&vec3);

        let (length, dl_daxis, dl_dvec);
        if det <= 0.0 {
            // Degenerate: silent degradation (matches MuJoCo)
            length = av;
            dl_daxis = vec3;
            dl_dvec = axis.clone_owned();
        } else {
            let sdet = det.sqrt();
            length = av - sdet;

            let factor = 1.0 - av / sdet;
            // dl_dvec = axis * (1 - av/sdet) + vec / sdet
            dl_dvec = axis.scale(factor) + vec3.scale(1.0 / sdet);
            // dl_daxis = vec * (1 - av/sdet)
            dl_daxis = vec3.scale(factor);
        }

        // Scale length by gear
        data.actuator_length[i] = length * gear0;

        // Jacobians:
        // mj_jac_point_axis on slider site -> (jac_slider_point, jac_axis)
        let slider_body = model.site_body[slider_id];
        let (jac_slider_point, jac_axis) =
            mj_jac_point_axis(model, data, slider_body, &data.site_xpos[slider_id], &axis);

        // mj_jac_site on crank site -> (jac_crank_point, _)
        // Translational only — rotational Jacobian not used
        let (jac_crank_point, _) = mj_jac_site(model, data, crank_id);

        // jac_vec = J_crank_point - J_slider_point
        let jac_vec = &jac_crank_point - &jac_slider_point;

        // Chain rule: moment[j] = sum_k(dl_daxis[k]*jacA[k,j] + dl_dvec[k]*jac_vec[k,j])
        let moment = &mut data.actuator_moment[i];
        for j in 0..model.nv {
            let mut m = 0.0;
            for k in 0..3 {
                m += dl_daxis[k] * jac_axis[(k, j)] + dl_dvec[k] * jac_vec[(k, j)];
            }
            // Gear scaling baked into moment
            moment[j] = m * gear0;
        }
    }
}

/// Compute the length of each joint and tendon transmission,
/// `actuator_length = gear * transmission_length`, in the position stage, as
/// MuJoCo's `mj_transmission` does (`engine_core_smooth.c:1250`, called from
/// `mj_fwdPosition` at `engine_forward.c:209`). Must run after
/// `mj_fwd_position` (which provides `ten_length`). A pass that skips the
/// position stage keeps the lengths it computed. A sleeping actuator keeps
/// its length ([`transmission_skips_asleep`]).
pub fn mj_transmission_joint_tendon(model: &Model, data: &mut Data) {
    for i in 0..model.nu {
        if transmission_skips_asleep(model, data, i) {
            continue;
        }
        let gear = model.actuator_gear[i][0];
        match model.actuator_trntype[i] {
            ActuatorTransmission::Joint | ActuatorTransmission::JointInParent => {
                let jid = model.actuator_trnid[i][0];
                if jid >= model.njnt {
                    continue;
                }
                if model.jnt_type[jid].nv() == 1 {
                    data.actuator_length[i] = gear * data.qpos[model.jnt_qpos_adr[jid]];
                } else {
                    let moment = &mut data.actuator_moment[i];
                    moment.fill(0.0);
                    data.actuator_length[i] =
                        ball_free_transmission(model, &data.qpos, i, jid, moment);
                }
            }
            ActuatorTransmission::Tendon => {
                let tid = model.actuator_trnid[i][0];
                if tid < model.ntendon {
                    data.actuator_length[i] = gear * data.ten_length[tid];
                }
            }
            ActuatorTransmission::Site
            | ActuatorTransmission::SliderCrank
            | ActuatorTransmission::Body => {}
        }
    }
}

/// Whether the transmission skips actuator `i`, as MuJoCo's `mj_transmission`
/// skips a sleeping actuator while some dof sleeps
/// (`engine_core_smooth.c:1279-1290`): its length keeps its last value and
/// its moment is empty (MuJoCo's `rownnz` 0), so its row is cleared here and
/// `actuator_moment_empty` records it, which the actuation reads.
fn transmission_skips_asleep(model: &Model, data: &mut Data, i: usize) -> bool {
    let asleep = actuator_skipped_asleep(model, data, i);
    if asleep {
        data.actuator_moment[i].fill(0.0);
    }
    data.actuator_moment_empty[i] = asleep;
    asleep
}

/// Whether actuator `i` sleeps while some dof sleeps, which MuJoCo's
/// `mj_transmission` skips (`engine_core_smooth.c:1279-1290`).
pub fn actuator_skipped_asleep(model: &Model, data: &Data, i: usize) -> bool {
    model.enableflags & ENABLE_SLEEP != 0
        && data.nv_awake < model.nv
        && crate::island::actuator_asleep(model, data, i)
}

/// Whether actuator `i` acts through its `actuator_moment` row: a site, body
/// or slider-crank transmission, or a joint transmission on a ball or free
/// joint, whose moment spans the joint's 3 or 6 dofs (MuJoCo
/// `mj_transmission`, `engine_core_smooth.c:1298-1375`).
pub fn acts_through_moment(model: &Model, i: usize) -> bool {
    match model.actuator_trntype[i] {
        ActuatorTransmission::Joint | ActuatorTransmission::JointInParent => {
            let jid = model.actuator_trnid[i][0];
            jid < model.njnt && model.jnt_type[jid].nv() > 1
        }
        ActuatorTransmission::Tendon => false,
        ActuatorTransmission::Site
        | ActuatorTransmission::Body
        | ActuatorTransmission::SliderCrank => true,
    }
}

/// A joint transmission on ball or free joint `jid` as MuJoCo's
/// (`mj_transmission`, `engine_core_smooth.c:1311-1375`): writes the moment
/// over the joint's dofs into `moment` and returns the length. A ball joint's
/// moment is its gear's first three entries, which under `jointinparent` are
/// given in the parent frame and turned into the joint's by its inverse
/// rotation, and its length the
/// rotation's axis-angle vector along that moment; a free joint's moment is
/// the six gear entries, the rotational three rotated the same way, and its
/// length 0.
pub fn ball_free_transmission(
    model: &Model,
    qpos: &DVector<f64>,
    i: usize,
    jid: usize,
    moment: &mut DVector<f64>,
) -> f64 {
    let gear = &model.actuator_gear[i];
    let in_parent = model.actuator_trntype[i] == ActuatorTransmission::JointInParent;
    let qadr = model.jnt_qpos_adr[jid];
    let dof_adr = model.jnt_dof_adr[jid];
    if model.jnt_type[jid] == MjJointType::Ball {
        let quat = qpos_quat(qpos, qadr);
        let axis = quat_to_vel(&quat, 1.0);
        let gear_axis = if in_parent {
            rot_vec_quat(&[gear[0], gear[1], gear[2]], &neg_quat(&quat))
        } else {
            [gear[0], gear[1], gear[2]]
        };
        moment.as_mut_slice()[dof_adr..dof_adr + 3].copy_from_slice(&gear_axis);
        axis[0] * gear_axis[0] + axis[1] * gear_axis[1] + axis[2] * gear_axis[2]
    } else {
        let gear_axis = if in_parent {
            rot_vec_quat(
                &[gear[3], gear[4], gear[5]],
                &neg_quat(&qpos_quat(qpos, qadr + 3)),
            )
        } else {
            [gear[3], gear[4], gear[5]]
        };
        moment.as_mut_slice()[dof_adr..dof_adr + 3].copy_from_slice(&gear[..3]);
        moment.as_mut_slice()[dof_adr + 3..dof_adr + 6].copy_from_slice(&gear_axis);
        0.0
    }
}

/// Compute each actuator's velocity in the velocity stage, after
/// `mj_fwd_velocity()`, as MuJoCo's `mj_fwdVelocity` does
/// (`engine_forward.c:240-246`): the sparse dot of the actuator's moment row
/// ([`MomentRows::entries`]) with `qvel` (`mju_mulMatVecSparse`), in
/// [`dot_sparse_entries`]'s grouping. Every velocity is 0 when actuation is
/// disabled.
pub fn mj_actuator_velocity(model: &Model, data: &mut Data) {
    if disabled(model, DISABLE_ACTUATION) {
        data.actuator_velocity.fill(0.0);
        return;
    }
    for i in 0..model.nu {
        let empty = data.actuator_moment_empty[i];
        let rows = MomentRows {
            moment: &data.actuator_moment,
            ten_j: &data.ten_J,
            ten_j_colind: &data.ten_J_colind,
            ten_j_rownnz: &data.ten_J_rownnz,
        };
        if let Some(entries) = rows.entries(model, i, empty) {
            data.actuator_velocity[i] = dot_sparse_entries(entries, data.qvel.as_slice());
        }
    }
}

/// What actuators' moment rows are read from: each actuator's dense row
/// (`Data::actuator_moment`), and each tendon's Jacobian and stored chain
/// (`Data::ten_J`, `ten_J_colind`, `ten_J_rownnz`). It borrows those fields
/// alone, so a caller may write another field of `Data` while it reads.
pub struct MomentRows<'a> {
    pub moment: &'a [DVector<f64>],
    pub ten_j: &'a [DVector<f64>],
    pub ten_j_colind: &'a [usize],
    pub ten_j_rownnz: &'a [usize],
}

impl<'a> MomentRows<'a> {
    /// Actuator `i`'s moment row as `mj_transmission` stores it
    /// (`engine_core_smooth.c:1250-1730`), its `(column, value)` entries in
    /// order: none where the last position stage left the moment empty
    /// (`empty`, `Data::actuator_moment_empty`; `:1287-1290`); a
    /// hinge's or slide's one entry, the gear (`:1301-1309`); a ball's or free
    /// joint's three or six, zeros kept (`:1311-1375`); a tendon's `ten_J`
    /// chain under the sparse Jacobian, zeros kept, each entry times the gear
    /// (`:1453-1460`); a tendon's row times the gear under the dense Jacobian,
    /// and a site's, slider-crank's or body's row, their nonzero entries
    /// (`:1436-1445`, alike at `:1464-1473`, `:1608-1617` and `:1720-1729`).
    /// `None` for a joint or tendon transmission to no object.
    pub fn entries(&self, model: &Model, i: usize, empty: bool) -> Option<MomentEntries<'a>> {
        let gear = model.actuator_gear[i][0];
        let trnid = model.actuator_trnid[i][0];
        let entries = match model.actuator_trntype[i] {
            ActuatorTransmission::Joint | ActuatorTransmission::JointInParent => {
                if trnid >= model.njnt {
                    return None;
                }
                let dof_adr = model.jnt_dof_adr[trnid];
                let n = model.jnt_type[trnid].nv();
                if n == 1 {
                    MomentEntries::One(Some((dof_adr, gear)))
                } else {
                    MomentEntries::Span {
                        start: dof_adr,
                        values: self.moment[i].as_slice()[dof_adr..dof_adr + n]
                            .iter()
                            .enumerate(),
                    }
                }
            }
            ActuatorTransmission::Tendon => {
                if trnid >= model.ntendon {
                    return None;
                }
                let row = self.ten_j[trnid].as_slice();
                if model.is_sparse() {
                    let nv = model.nv;
                    MomentEntries::Chain {
                        cols: self.ten_j_colind[trnid * nv..trnid * nv + self.ten_j_rownnz[trnid]]
                            .iter(),
                        row,
                        gear,
                    }
                } else {
                    MomentEntries::Nonzero {
                        row: row.iter().enumerate(),
                        scale: gear,
                    }
                }
            }
            ActuatorTransmission::Site
            | ActuatorTransmission::SliderCrank
            | ActuatorTransmission::Body => MomentEntries::Nonzero {
                row: self.moment[i].as_slice().iter().enumerate(),
                scale: 1.0,
            },
        };
        Some(if empty {
            MomentEntries::One(None)
        } else {
            entries
        })
    }
}

/// A moment row's stored entries, `(column, value)`, in order
/// ([`MomentRows::entries`]).
#[derive(Clone)]
pub enum MomentEntries<'a> {
    /// At most one entry.
    One(Option<(usize, f64)>),
    /// Consecutive columns from `start`, every value kept.
    Span {
        start: usize,
        values: std::iter::Enumerate<std::slice::Iter<'a, f64>>,
    },
    /// The chain's columns, each `row[column] · gear`, every value kept.
    Chain {
        cols: std::slice::Iter<'a, usize>,
        row: &'a [f64],
        gear: f64,
    },
    /// A dense row's entries times `scale`, those not 0.
    Nonzero {
        row: std::iter::Enumerate<std::slice::Iter<'a, f64>>,
        scale: f64,
    },
}

impl Iterator for MomentEntries<'_> {
    type Item = (usize, f64);

    fn next(&mut self) -> Option<(usize, f64)> {
        match self {
            Self::One(entry) => entry.take(),
            Self::Span { start, values } => values.next().map(|(k, &v)| (*start + k, v)),
            Self::Chain { cols, row, gear } => cols.next().map(|&c| (c, row[c] * *gear)),
            Self::Nonzero { row, scale } => row.find_map(|(c, &v)| {
                let m = v * *scale;
                (m != 0.0).then_some((c, m))
            }),
        }
    }
}

/// The last of actuator `i`'s activations, which its dynamics write and its
/// force reads, as MuJoCo's `actadr + actnum − 1` (`engine_forward.c:340-342`,
/// `:446-447`). An actuator with dynamics has at least one activation:
/// [`Model::try_make_data`] refuses a model where one has none.
pub fn last_activation(model: &Model, i: usize) -> usize {
    model.actuator_act_adr[i] + model.actuator_act_num[i] - 1
}

/// Compute next activation state: integrate act_dot and clamp to actrange.
///
/// Matches MuJoCo's `mj_nextActivation()` in `engine_forward.c`:
/// 1. Integrates activation using Euler (all types) or exact exponential (FilterExact).
/// 2. Clamps to `[actrange[0], actrange[1]]` when `actlimited` is true.
///
/// The `act_dot` input should be computed from the UNCLAMPED current activation
/// (MuJoCo computes act_dot before clamping). Clamping only applies after integration.
///
/// This function is called in two contexts:
/// - **`actearly` force computation**: predict next-step activation for force generation.
/// - **Integration step**: update the actual activation state.
pub fn mj_next_activation(
    model: &Model,
    actuator_id: usize,
    current_act: f64,
    act_dot: f64,
) -> f64 {
    let act = unclamped_next_activation(model, actuator_id, current_act, act_dot);

    // Activation clamping (§34)
    if model.actuator_actlimited[actuator_id] {
        let range = model.actuator_actrange[actuator_id];
        act.clamp(range.0, range.1)
    } else {
        act
    }
}

/// The next activation before [`mj_next_activation`] clamps it to the
/// actuator's `actrange`.
pub fn unclamped_next_activation(
    model: &Model,
    actuator_id: usize,
    current_act: f64,
    act_dot: f64,
) -> f64 {
    if model.actuator_dyntype[actuator_id] == ActuatorDynamics::FilterExact {
        let tau = model.actuator_dynprm[actuator_id][0].max(MIN_VAL);
        current_act + act_dot * tau * (1.0 - (-model.timestep / tau).exp())
    } else {
        current_act + act_dot * model.timestep
    }
}

/// The control input actuator `i` acts on: `data.ctrl[i]`, or for a delayed
/// actuator its history buffer read at `time - actuator_delay[i]`, clamped to
/// its `ctrlrange` unless `DISABLE_CLAMPCTRL` is set. sim-mjcf gives an
/// actuator without a control limit the range `(-inf, inf)`, which clamping
/// leaves as is.
pub fn actuator_ctrl_input(model: &Model, data: &Data, i: usize) -> f64 {
    // MuJoCo tests the delay for non-zero (`engine_forward.c:304`).
    let ctrl = if model.nhistory > 0 && model.actuator_delay[i] != 0.0 {
        crate::history::read_ctrl(model, data, i, data.time)
    } else {
        data.ctrl[i]
    };
    if disabled(model, DISABLE_CLAMPCTRL) {
        ctrl
    } else {
        ctrl.clamp(model.actuator_ctrlrange[i].0, model.actuator_ctrlrange[i].1)
    }
}

/// Compute actuator forces from control inputs, activation dynamics, and muscle FLV curves.
///
/// In MuJoCo's passes (`mj_fwdActuation`, `engine_forward.c:277-570`):
/// 1. every actuator's activation derivatives (`data.act_dot`), `data.act`
///    left as it is;
/// 2. the actuator plugins' activation derivatives;
/// 3. every actuator's force from its gain, input and bias, but a plugin's;
/// 4. the actuator plugins' forces;
///    4b. the forces of the actuators acting through a tendon whose actuator
///    force is limited scaled into its range (`:508-538`), where one this
///    pass's skips did not skip acts through one;
/// 5. every actuator's force clamped to its range, a sleeping or disabled
///    one's 0 too;
/// 6. the forces mapped to joint forces through the transmissions, none
///    through a moment the last position stage left empty
///    (`Data::actuator_moment_empty`, MuJoCo's empty row);
/// 7. each `jnt_actgravcomp` joint's gravity compensation added
///    (`:548-562`);
/// 8. each limited joint's first dof clipped to its actuator force range
///    (`:565-566`).
///
/// With no actuator, or actuation disabled, `qfrc_actuator` is zeroed and
/// no pass runs (`:288-291`): a joint's gravity compensation then reaches
/// it through neither `qfrc_actuator` nor `qfrc_passive`, as MuJoCo's.
///
/// A dynamics callback runs in the first pass, before any force (each is 0
/// then); a gain or bias callback in the third, after every activation
/// derivative. The built-in actuators' inputs are a clamped copy of the
/// controls taken before the first pass; `data.ctrl` is not written. `qfrc_actuator` holds what
/// the previous call left until pass 6 writes it whole, as MuJoCo's.
///
/// **Note**: `cb_control` is NOT invoked here. It fires after the velocity
/// stage and before this one — see `forward_core()`, `forward_skip()` and
/// `step1()`.
pub fn mj_fwd_actuation(model: &Model, data: &mut Data) {
    // S4.8: Unconditional zero of per-actuator forces (matches MuJoCo).
    for i in 0..model.nu {
        data.actuator_force[i] = 0.0;
    }

    // S4.8: Guard — skip force computation when no actuators or actuation disabled.
    if model.nu == 0 || disabled(model, DISABLE_ACTUATION) {
        data.qfrc_actuator.fill(0.0);
        return;
    }

    // A bad input (after clamping) makes every actuator's control input 0
    // for this pass, an actuator with an activation still acting on it;
    // `ctrl` itself is left as written (MuJoCo `mj_fwdActuation`).
    let mut controls: Vec<f64> = (0..model.nu)
        .map(|i| actuator_ctrl_input(model, data, i))
        .collect();
    if let Some(i) = controls.iter().position(|&c| is_bad(c)) {
        // MuJoCo's warning carries the actuator's index as an `int`.
        #[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
        mj_warning(data, Warning::BadCtrl, i as i32);
        controls.fill(0.0);
    }

    // A sleeping actuator keeps its act_dot and has no force of its own
    // (MuJoCo `mj_fwdActuation`, engine_forward.c:323, :394): pass 5 clamps
    // its 0 into its range, which pass 6 maps through the moment the last
    // position stage left (empty, if that stage found it asleep).
    let sleep_enabled = model.enableflags & ENABLE_SLEEP != 0;
    let asleep =
        |data: &Data, i: usize| sleep_enabled && crate::island::actuator_asleep(model, data, i);

    // --- 1. Activation derivatives (`engine_forward.c:321-372`) ---
    // A per-group disabled actuator has its act_dot, as MuJoCo's, and no
    // force of its own (pass 5 clamps its 0 into its range); the advance
    // leaves its activation.
    for (i, &ctrl) in controls.iter().enumerate() {
        // An actuator with no activation has no act_dot (MuJoCo's address is
        // −1; cf-design gives it `usize::MAX`).
        let act_num = model.actuator_act_num[i];
        if act_num == 0 || asleep(data, i) {
            continue;
        }
        // The actuator's activations' act_dot are zeroed before its dynamics
        // write the last of them (`engine_forward.c:332-335`).
        let act_first = model.actuator_act_adr[i];
        data.act_dot.as_mut_slice()[act_first..act_first + act_num].fill(0.0);
        let act_last = act_first + act_num - 1;
        match model.actuator_dyntype[i] {
            ActuatorDynamics::Integrator => data.act_dot[act_last] = ctrl,
            ActuatorDynamics::Filter | ActuatorDynamics::FilterExact => {
                // Both compute the same act_dot; they differ in the advance.
                let tau = model.actuator_dynprm[i][0].max(MIN_VAL);
                data.act_dot[act_last] = (ctrl - data.act[act_last]) / tau;
            }
            ActuatorDynamics::Muscle
            | ActuatorDynamics::HillMuscle
            | ActuatorDynamics::MillardMuscle => {
                // Hill/Millard reuse MuJoCo-conformant muscle activation
                // dynamics, from the unclamped activation.
                data.act_dot[act_last] =
                    muscle_activation_dynamics(ctrl, data.act[act_last], &model.actuator_dynprm[i]);
            }
            // MuJoCo's default branch is a user's dynamics, which a plugin's
            // actuator with no dynamics and an activation takes too.
            ActuatorDynamics::None | ActuatorDynamics::User => {
                // With one activation the callback returns its act_dot; with
                // more it writes theirs (`engine_forward.c:361-370`).
                if let Some(ref cb) = model.cb_act_dyn {
                    let act_dot = (cb.0)(model, data, i);
                    if act_num == 1 {
                        data.act_dot[act_last] = act_dot;
                    }
                }
            }
        }
    }

    // --- 2. The actuator plugins' activation derivatives (`:374-389`) ---
    for i in 0..model.nplugin {
        if model.plugin_capabilities[i].contains(crate::plugin::PluginCapabilityBit::Actuator) {
            model.plugin_objects[i].actuator_act_dot(model, data, i);
        }
    }

    // --- 3. Forces: gain * input + bias (`:391-488`) ---
    let mut tendon_frclimited = false;
    for (i, &ctrl) in controls.iter().enumerate() {
        // A plugin's actuator's force is the plugin's (pass 4).
        if asleep(data, i) || actuator_disabled(model, i) || actuator_plugin(model, i).is_some() {
            continue;
        }
        if !tendon_frclimited && model.actuator_trntype[i] == ActuatorTransmission::Tendon {
            tendon_frclimited = tendon_force_range(model, model.actuator_trnid[i][0]).is_some();
        }

        let length = data.actuator_length[i];
        let velocity = data.actuator_velocity[i];

        let gain = match model.actuator_gaintype[i] {
            GainType::Fixed => model.actuator_gainprm[i][0],
            GainType::Affine => {
                model.actuator_gainprm[i][0]
                    + model.actuator_gainprm[i][1] * length
                    + model.actuator_gainprm[i][2] * velocity
            }
            GainType::Muscle => muscle_gain(
                length,
                velocity,
                model.actuator_lengthrange[i],
                model.actuator_acc0[i],
                &model.actuator_gainprm[i],
            ),
            GainType::HillMuscle => {
                // Hill-type active force: -F0 × FL(L_norm) × FV(V_norm) × cos(α)
                let prm = &model.actuator_gainprm[i];
                let f0 = muscle_f0(prm, model.actuator_acc0[i]);
                let optimal_fiber_length = prm[4];
                let tendon_slack_length = prm[5];
                let max_contraction_velocity = prm[6];
                let pennation_angle = prm[7];

                let cos_penn = pennation_angle.cos().max(1e-10);

                // Rigid tendon: fiber geometry from MTU length
                let fiber_length = (length - tendon_slack_length) / cos_penn;
                let fiber_velocity = velocity / cos_penn;

                // Normalize
                let norm_len = fiber_length / optimal_fiber_length.max(1e-10);
                let norm_vel =
                    fiber_velocity / (optimal_fiber_length * max_contraction_velocity).max(1e-10);

                let fl = hill_active_fl(norm_len);
                let fv = hill_force_velocity(norm_vel);

                -f0 * fl * fv * cos_penn
            }
            GainType::MillardMuscle => {
                // Millard2012 active force gain (per unit activation): the faithful
                // OpenSim force model (validated vs OpenSim 4.6). Same gainprm layout
                // as HillMuscle; `length`/`velocity` are the MTU length/lengthening rate.
                millard_active_gain(
                    default_millard_curves(),
                    millard_params(&model.actuator_gainprm[i], model.actuator_acc0[i]),
                    length,
                    velocity,
                )
            }
            // Without a callback a user gain is 1, as MuJoCo's
            // (`engine_forward.c:434-440`).
            GainType::User => {
                if let Some(ref cb) = model.cb_act_gain {
                    (cb.0)(model, data, i)
                } else {
                    1.0
                }
            }
        };

        // The control with no activation, else the last activation, the
        // next one under actearly, from its act_dot as pass 1 and the plugins
        // left it.
        let input = if model.actuator_act_num[i] == 0 {
            ctrl
        } else {
            let act_adr = last_activation(model, i);
            if model.actuator_actearly[i] {
                mj_next_activation(model, i, data.act[act_adr], data.act_dot[act_adr])
            } else {
                data.act[act_adr]
            }
        };
        // The force before its bias, which a bias callback reads, as MuJoCo's.
        data.actuator_force[i] = gain * input;

        let bias = match model.actuator_biastype[i] {
            BiasType::None => 0.0,
            BiasType::Affine => {
                model.actuator_biasprm[i][0]
                    + model.actuator_biasprm[i][1] * length
                    + model.actuator_biasprm[i][2] * velocity
            }
            BiasType::Muscle => muscle_bias(
                length,
                model.actuator_lengthrange[i],
                model.actuator_acc0[i],
                &model.actuator_biasprm[i],
            ),
            BiasType::HillMuscle => {
                // Hill-type passive force: -F0 × FP(L_norm) × cos(α)
                let prm = &model.actuator_gainprm[i]; // HillMuscle shares gainprm layout
                let f0 = muscle_f0(prm, model.actuator_acc0[i]);
                let optimal_fiber_length = prm[4];
                let tendon_slack_length = prm[5];
                let pennation_angle = prm[7];

                let cos_penn = pennation_angle.cos().max(1e-10);
                let fiber_length = (length - tendon_slack_length) / cos_penn;
                let norm_len = fiber_length / optimal_fiber_length.max(1e-10);

                let fp = hill_passive_fl(norm_len);
                -f0 * fp * cos_penn
            }
            BiasType::MillardMuscle => {
                // Millard2012 passive + fiber-damping bias (shares gainprm layout).
                millard_passive_bias(
                    default_millard_curves(),
                    millard_params(&model.actuator_gainprm[i], model.actuator_acc0[i]),
                    length,
                    velocity,
                )
            }
            BiasType::User => {
                if let Some(ref cb) = model.cb_act_bias {
                    (cb.0)(model, data, i)
                } else {
                    0.0
                }
            }
        };
        data.actuator_force[i] += bias;

        // A muscle pulls, never pushes (engine convention: tension is ≤ 0). For
        // MillardMuscle the β·v̄ fiber-damping term can drive the assembled force
        // positive at fast shortening, so floor it here — independent of whether the
        // user set actuator_forcerange (HillMuscle's force is always ≤ 0, so it
        // never needs this). Matches the standalone millard_path_force's max(0, …).
        if model.actuator_gaintype[i] == GainType::MillardMuscle {
            data.actuator_force[i] = data.actuator_force[i].min(0.0);
        }
    }

    // --- 4. The actuator plugins' forces (`:490-506`) ---
    for i in 0..model.nplugin {
        if model.plugin_capabilities[i].contains(crate::plugin::PluginCapabilityBit::Actuator) {
            model.plugin_objects[i].compute(
                model,
                data,
                i,
                crate::plugin::PluginCapabilityBit::Actuator,
            );
        }
    }

    // --- 4b. A limited tendon's actuators' forces scaled into its range ---
    if tendon_frclimited {
        scale_tendon_forces(model, data);
    }

    // --- 5. Every actuator's force clamped to its range (`:540-541`) ---
    for i in 0..model.nu {
        let (lo, hi) = model.actuator_forcerange[i];
        data.actuator_force[i] = data.actuator_force[i].clamp(lo, hi);
    }

    // --- 6. Transmission: qfrc_actuator = moment^T * actuator_force (`:543-545`) ---
    // where moment = gear * raw_Jacobian. MuJoCo's `mju_mulMatTVecSparse`
    // clears qfrc_actuator here, not before the passes
    // (`engine_util_sparse.c:183`), and skips a zero force.
    data.qfrc_actuator.fill(0.0);
    for i in 0..model.nu {
        let force = data.actuator_force[i];
        // MuJoCo maps through the moment row the last position stage built
        // (`actuator_moment_empty`; `engine_core_smooth.c:1287-1291`).
        if force == 0.0 || data.actuator_moment_empty[i] {
            continue;
        }
        let gear = model.actuator_gear[i][0];
        let trnid = model.actuator_trnid[i][0];
        match model.actuator_trntype[i] {
            ActuatorTransmission::Joint | ActuatorTransmission::JointInParent
                if !acts_through_moment(model, i) =>
            {
                if trnid < model.njnt {
                    data.qfrc_actuator[model.jnt_dof_adr[trnid]] += gear * force;
                }
            }
            ActuatorTransmission::Tendon => {
                let tendon_id = trnid;
                if tendon_id < model.ntendon {
                    // MuJoCo's moment is the tendon's row scaled by the gear
                    // (`mj_transmission`), then times the force
                    // (`mj_fwdActuation`); a zero entry is skipped.
                    for (dof, &j) in data.ten_J[tendon_id].iter().enumerate() {
                        if j != 0.0 {
                            data.qfrc_actuator[dof] += j * gear * force;
                        }
                    }
                }
            }
            ActuatorTransmission::Joint
            | ActuatorTransmission::JointInParent
            | ActuatorTransmission::Site
            | ActuatorTransmission::Body
            | ActuatorTransmission::SliderCrank => {
                // Use cached moment vector from transmission function.
                for dof in 0..model.nv {
                    let m = data.actuator_moment[i][dof];
                    if m != 0.0 {
                        data.qfrc_actuator[dof] += m * force;
                    }
                }
            }
        }
    }

    // --- 7. Gravity compensation routed to the joints (`:548-562`) ---
    gravcomp_to_actuator(model, data);

    // --- 8. Each limited joint's first dof clipped to its range (`:565-566`) ---
    let joints = model
        .jnt_actfrclimited
        .iter()
        .zip(&model.jnt_actfrcrange)
        .zip(&model.jnt_dof_adr);
    for ((&limited, &(lo, hi)), &dof) in joints {
        if limited {
            data.qfrc_actuator[dof] = clip(data.qfrc_actuator[dof], lo, hi);
        }
    }
}

/// MuJoCo's `mju_clip` (`engine_util_misc.c:1306-1314`): its two comparisons,
/// so a `NaN` passes through, where `f64::clamp` would return it too but
/// panics on a `NaN` bound.
fn clip(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// Tendon `t`'s actuator force range, where it is limited.
fn tendon_force_range(model: &Model, t: usize) -> Option<(f64, f64)> {
    match (
        model.tendon_actfrclimited.get(t),
        model.tendon_actfrcrange.get(t),
    ) {
        (Some(true), Some(&range)) => Some(range),
        _ => None,
    }
}

/// Scale the forces of the actuators acting through each tendon whose
/// actuator force is limited so that their sum lies in its range, as
/// MuJoCo's `mj_fwdActuation` does (`engine_forward.c:508-538`): each by the
/// bound over the sum, where the sum is nonzero and outside the range.
fn scale_tendon_forces(model: &Model, data: &mut Data) {
    let tendon = |i: usize| {
        if model.actuator_trntype[i] != ActuatorTransmission::Tendon {
            return None;
        }
        let t = model.actuator_trnid[i][0];
        tendon_force_range(model, t).map(|range| (t, range))
    };
    let mut total = vec![0.0; model.ntendon];
    for i in 0..model.nu {
        if let Some((t, _)) = tendon(i)
            && let Some(sum) = total.get_mut(t)
        {
            *sum += data.actuator_force[i];
        }
    }
    for i in 0..model.nu {
        let Some((t, (lo, hi))) = tendon(i) else {
            continue;
        };
        let sum = total.get(t).copied().unwrap_or(0.0);
        if sum == 0.0 {
            continue;
        }
        if sum < lo {
            data.actuator_force[i] *= lo / sum;
        } else if sum > hi {
            data.actuator_force[i] *= hi / sum;
        }
    }
}

/// The plugin instance whose actuator `i` is, if any. A model built in code
/// may leave `actuator_plugin` empty.
pub fn actuator_plugin(model: &Model, i: usize) -> Option<usize> {
    model.actuator_plugin.get(i).copied().flatten()
}

/// Add each `jnt_actgravcomp` joint's gravity compensation
/// (`qfrc_gravcomp`, which the velocity stage's passive forces computed)
/// to `qfrc_actuator`, where gravity is on and a body has gravcomp: the
/// last pass of [`mj_fwd_actuation`], so past its early return.
fn gravcomp_to_actuator(model: &Model, data: &mut Data) {
    // MuJoCo routes it under any nonzero gravity (`engine_forward.c:548`).
    if model.ngravcomp == 0 || disabled(model, DISABLE_GRAVITY) || model.gravity.norm() == 0.0 {
        return;
    }
    for jnt in 0..model.njnt {
        if !model.jnt_actgravcomp[jnt] {
            continue;
        }
        let dofadr = model.jnt_dof_adr[jnt];
        let dofnum = model.jnt_type[jnt].nv();
        for i in 0..dofnum {
            data.qfrc_actuator[dofadr + i] += data.qfrc_gravcomp[dofadr + i];
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod millard_engine_tests {
    //! Ties the engine actuation pipeline (the `GainType::MillardMuscle` +
    //! `BiasType::MillardMuscle` dispatch, the `forcerange` non-negative floor) to
    //! the OpenSim-validated standalone `millard_path_force`: a forward pass over a
    //! Millard joint-actuator must reproduce it across the force regimes.
    use crate::forward::{MillardMuscleParams, default_millard_curves, millard_path_force};
    use crate::types::{
        ActuatorDynamics, ActuatorTransmission, BiasType, GainType, MjJointType, Model,
    };
    use nalgebra::{DVector, UnitQuaternion, Vector3};

    // gait2392-like Millard params (high pennation to exercise cos(penn)).
    const F0: f64 = 1000.0;
    const L0: f64 = 0.1;
    const LTS: f64 = 0.2;
    const VMAX: f64 = 10.0;
    const PENN: f64 = 0.26;

    fn params() -> MillardMuscleParams {
        MillardMuscleParams {
            f0: F0,
            l0: L0,
            lts: LTS,
            vmax: VMAX,
            penn0: PENN,
        }
    }

    /// Single-hinge body whose joint-transmission actuator is a Millard muscle. The
    /// joint coordinate doubles as the MTU length (gear 1), so setting qpos/qvel sets
    /// the muscle length/lengthening rate directly. The force range is left unbounded
    /// so the muscle's non-negative tension floor must come from the force model.
    fn build() -> Model {
        let mut model = Model::empty();
        model.nbody = 2;
        model.body_parent = vec![0, 0];
        model.body_rootid = vec![0, 1];
        model.body_jnt_adr = vec![0, 0];
        model.body_jnt_num = vec![0, 1];
        model.body_dof_adr = vec![0, 0];
        model.body_dof_num = vec![0, 1];
        model.body_geom_adr = vec![0, 0];
        model.body_geom_num = vec![0, 0];
        model.body_pos = vec![Vector3::zeros(), Vector3::zeros()];
        model.body_quat = vec![UnitQuaternion::identity(); 2];
        model.body_ipos = vec![Vector3::zeros(); 2];
        model.body_iquat = vec![UnitQuaternion::identity(); 2];
        model.body_mass = vec![0.0, 1.0];
        model.body_inertia = vec![Vector3::zeros(), Vector3::new(0.1, 0.1, 0.1)];
        model.body_name = vec![Some("world".into()), Some("arm".into())];
        model.body_subtreemass = vec![1.0, 1.0];

        model.njnt = 1;
        model.nq = 1;
        model.nv = 1;
        model.jnt_type = vec![MjJointType::Hinge];
        model.jnt_body = vec![1];
        model.jnt_qpos_adr = vec![0];
        model.jnt_dof_adr = vec![0];
        model.jnt_pos = vec![Vector3::zeros()];
        model.jnt_axis = vec![Vector3::y()];
        model.jnt_limited = vec![false];
        model.jnt_range = vec![(-10.0, 10.0)];
        model.jnt_stiffness = vec![0.0];
        model.jnt_springref = vec![0.0];
        model.qpos_spring = vec![0.0];
        model.jnt_damping = vec![0.0];
        model.jnt_solref = vec![[0.02, 1.0]];
        model.jnt_solimp = vec![[0.9, 0.95, 0.001, 0.5, 2.0]];
        model.jnt_name = vec![Some("hinge".into())];
        model.jnt_margin = vec![0.0];

        model.dof_body = vec![1];
        model.dof_jnt = vec![0];
        model.dof_parent = vec![None];
        model.dof_armature = vec![0.0];
        model.dof_damping = vec![0.0];
        model.dof_frictionloss = vec![0.0];

        model.nu = 1;
        model.na = 1;
        model.actuator_trntype = vec![ActuatorTransmission::Joint];
        model.actuator_dyntype = vec![ActuatorDynamics::MillardMuscle];
        model.actuator_trnid = vec![[0, usize::MAX]];
        model.actuator_gear = vec![[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        model.actuator_ctrlrange = vec![(f64::NEG_INFINITY, f64::INFINITY)];
        // DEFAULT (unbounded) force range on purpose: the muscle's non-negative floor
        // must come from the force model itself, not from a configured forcerange.
        model.actuator_forcerange = vec![(f64::NEG_INFINITY, f64::INFINITY)];
        model.actuator_name = vec![Some("millard".into())];
        model.actuator_act_adr = vec![0];
        model.actuator_act_num = vec![1];
        model.actuator_gaintype = vec![GainType::MillardMuscle];
        model.actuator_biastype = vec![BiasType::MillardMuscle];
        model.actuator_dynprm = vec![[0.01, 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        // gainprm layout: [2]=F0, [4]=L0, [5]=Lts, [6]=vmax, [7]=penn (F0>0 ⇒ no auto-resolve).
        model.actuator_gainprm = vec![[0.0, 0.0, F0, 0.0, L0, LTS, VMAX, PENN, 0.0]];
        model.actuator_biasprm = vec![[0.0, 0.0, F0, 0.0, L0, LTS, VMAX, PENN, 0.0]];
        model.actuator_lengthrange = vec![(0.0, 0.0)];
        model.actuator_acc0 = vec![0.0];
        model.actuator_actlimited = vec![true];
        model.actuator_actrange = vec![(0.0, 1.0)];
        model.actuator_actearly = vec![false];

        model.qpos0 = DVector::zeros(1);
        model.timestep = 0.001;
        model.body_ancestor_joints = vec![vec![]; 2];
        model.body_ancestor_mask = vec![vec![]; 2];
        model.compute_ancestors();
        model.compute_implicit_params();
        model.compute_dof_patterns();
        model.compute_actuator_params();
        model
    }

    #[test]
    fn engine_reproduces_standalone_millard_force() {
        let model = build();
        let curves = default_millard_curves();
        let p = params();
        // (mtu length, mtu velocity, activation) across the regimes: isometric near
        // optimal, eccentric (lengthening), plain shortening, the min-fiber curve
        // clamp (norm_len < 0.4441 ⇒ 0 N), and — the load-bearing case for the floor —
        // fast shortening at zero activation where the β·v̄ damping drives the
        // assembled force POSITIVE (a push) and the non-negative floor pins it to 0.
        for (len, vel, act) in [
            (0.30, 0.0, 1.0),
            (0.30, 0.3, 1.0),
            (0.30, -0.5, 0.5),
            (0.22, 0.2, 1.0),
            (0.30, -1.0, 0.0),
        ] {
            let mut data = model.make_data();
            data.qpos[0] = len;
            data.qvel[0] = vel;
            data.act[0] = act;
            data.ctrl[0] = act;
            data.forward(&model).expect("forward failed");
            // Engine convention: muscle force ≤ 0 (tension); standalone returns ≥ 0.
            let want = -millard_path_force(curves, p, len, vel, act);
            let got = data.actuator_force[0];
            assert!(
                (got - want).abs() < 1e-9,
                "len={len} vel={vel} act={act}: engine {got} vs standalone {want}"
            );
        }
    }
}
