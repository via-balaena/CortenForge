//! Fiber length computation and actuator parameter setup.
//!
//! Houses `Model::compute_actuator_params` (resolves `lengthrange`, `acc0` and
//! `dampratio` for all actuators) and `build_actuator_moment` (builds
//! the transmission Jacobian vector for a single actuator). Corresponds to
//! `engine_setconst.c` (set0, mj_setLengthRange).

use crate::dynamics::crba::mj_crba;
use crate::dynamics::factor::mj_solve_m;
use crate::forward::position::mj_fwd_position;
use crate::jacobian::{mj_jac_point_axis, mj_jac_site};
use crate::types::{ActuatorTransmission, Model};
use nalgebra::{DVector, Vector3};

impl Model {
    /// Compute actuator parameters: acc0 and dampratio.
    ///
    /// For each actuator:
    ///   1. Runs a forward pass at `qpos0` to get M, then computes
    ///      `acc0 = ||M^{-1} * moment||` for **every** actuator (not just muscles).
    ///   2. Converts positive `biasprm[2]` (dampratio) to negative damping for
    ///      position-like actuators using reflected inertia.
    ///
    /// A muscle's negative force stays in the model, as MuJoCo's does:
    /// [`muscle_f0`](crate::forward::muscle_f0) resolves it at each call. The
    /// length range is [`Self::set_length_range`]'s, which MuJoCo's compiler
    /// runs after `mj_setConst`.
    ///
    /// Must be called after `compute_ancestors()` and `compute_implicit_params()`,
    /// and after all tendon/actuator fields are populated.
    pub fn compute_actuator_params(&mut self) {
        if self.nu == 0 {
            return;
        }

        // --- Phase 1: Forward pass at qpos0 for acc0 (ALL actuators) ---
        // FK populates cinert (body spatial inertias) and tendon Jacobians (ten_J).
        // CRBA builds M and factors it (L^T D L). A tendon's J, fixed or spatial,
        // is read from data.ten_J[tid] (made by mj_fwd_tendon during FK).
        let mut data = self.make_data_for_derivation(); // qpos = qpos0
        mj_fwd_position(self, &mut data); // FK: cinert from qpos0
        mj_crba(self, &mut data); // Mass matrix M + sparse factorization

        // Compute acc0 for ALL actuators (not just muscles).
        // MuJoCo's set0() in engine_setconst.c computes acc0 for every actuator.
        // Store moment vectors for reuse in the dampratio phase.
        let mut moment_vecs: Vec<DVector<f64>> = Vec::with_capacity(self.nu);

        for i in 0..self.nu {
            // NO muscle-only guard — compute acc0 for every actuator
            let j_vec = build_actuator_moment(self, &data, i);

            // Solve M * x = J using the sparse L^T D L factorization from CRBA.
            let mut x = j_vec.clone();
            mj_solve_m(self, &data, x.as_mut_slice());

            // acc0 = ||M^{-1} J||_2, unclamped, in MuJoCo's order
            // (`engine_setconst.c:776`); its readers clamp it at mjMINVAL.
            self.actuator_acc0[i] = crate::linalg::mju_norm(x.as_slice());

            moment_vecs.push(j_vec);
        }

        // --- Phase 2: dampratio → damping for position-like actuators ---
        // MuJoCo's set0() in engine_setconst.c converts positive biasprm[2]
        // (interpreted as dampratio) to negative damping using reflected inertia.

        for (i, j_vec) in moment_vecs.iter().enumerate() {
            let kp = self.actuator_gainprm[i][0];

            // Position-actuator fingerprint: gainprm[0] == -biasprm[1]
            // MuJoCo uses exact != comparison (both values derive from the same kp).
            #[allow(clippy::float_cmp)]
            if kp != -self.actuator_biasprm[i][1] {
                continue;
            }

            // Only positive biasprm[2] is interpreted as dampratio.
            // Zero or negative means explicit kv (already correct sign).
            if self.actuator_biasprm[i][2] <= 0.0 {
                continue;
            }

            // Compute reflected inertia: sum of dof_M0[dof] / trn^2
            // where dof_M0[dof] = qM[(dof,dof)] at qpos0.
            #[allow(clippy::items_after_statements)]
            const MJ_MINVAL: f64 = 1e-15;
            let mut mass = 0.0;
            for dof in 0..self.nv {
                let trn = j_vec[dof].abs();
                let trn2 = trn * trn;
                if trn2 > MJ_MINVAL {
                    let dof_m0 = data.qM[(dof, dof)];
                    mass += dof_m0 / trn2;
                }
            }

            // Critical damping formula: kv = dampratio * 2 * sqrt(kp * mass)
            let dampratio = self.actuator_biasprm[i][2];
            let damping = dampratio * 2.0 * (kp * mass).sqrt();

            // Store as negative (bias convention: b2 * velocity opposes motion)
            self.actuator_biasprm[i][2] = -damping;
        }
    }
}

/// Build the actuator moment vector (transmission Jacobian) for a single actuator.
///
/// This is the dense equivalent of MuJoCo's sparse `actuator_moment` row. It maps
/// a unit actuator force to generalized forces: `qfrc = moment * force`.
///
/// Shared between `compute_actuator_params` (acc0, dampratio) and
/// `Model::set_length_range` (the length-range runs).
pub fn build_actuator_moment(
    model: &Model,
    data: &crate::types::Data,
    actuator_idx: usize,
) -> DVector<f64> {
    let gear = model.actuator_gear[actuator_idx][0];
    let mut j_vec = DVector::zeros(model.nv);

    match model.actuator_trntype[actuator_idx] {
        ActuatorTransmission::Joint | ActuatorTransmission::JointInParent => {
            let jid = model.actuator_trnid[actuator_idx][0];
            if jid < model.njnt {
                if model.jnt_type[jid].nv() == 1 {
                    j_vec[model.jnt_dof_adr[jid]] = gear;
                } else {
                    super::ball_free_transmission(model, &data.qpos, actuator_idx, jid, &mut j_vec);
                }
            }
        }
        ActuatorTransmission::Tendon => {
            let tid = model.actuator_trnid[actuator_idx][0];
            if tid < model.ntendon {
                // The tendon's Jacobian row from the caller's position stage,
                // a fixed tendon's as a spatial one's (MuJoCo's moment is
                // `gear · ten_J`, `mj_transmission`).
                for dof in 0..model.nv {
                    j_vec[dof] = gear * data.ten_J[tid][dof];
                }
            }
        }
        ActuatorTransmission::Site => {
            let sid = model.actuator_trnid[actuator_idx][0];
            let refid = model.actuator_trnid[actuator_idx][1];
            let (jac_t, jac_r) = mj_jac_site(model, data, sid);
            let full_gear = model.actuator_gear[actuator_idx];

            if refid == usize::MAX {
                // Mode A: wrench in world frame via site rotation.
                let wrench_t =
                    data.site_xmat[sid] * Vector3::new(full_gear[0], full_gear[1], full_gear[2]);
                let wrench_r =
                    data.site_xmat[sid] * Vector3::new(full_gear[3], full_gear[4], full_gear[5]);
                for dof in 0..model.nv {
                    j_vec[dof] =
                        jac_t.column(dof).dot(&wrench_t) + jac_r.column(dof).dot(&wrench_r);
                }
            } else {
                // Mode B: difference Jacobian with common-ancestor zeroing.
                let (ref_jac_t, ref_jac_r) = mj_jac_site(model, data, refid);
                let mut diff_t = &jac_t - &ref_jac_t;
                let mut diff_r = &jac_r - &ref_jac_r;

                // Zero common-ancestor DOF columns.
                let b0 = model.site_body[sid];
                let b1 = model.site_body[refid];
                let mut ancestors = Vec::new();
                {
                    let mut b = b0;
                    while b != 0 {
                        ancestors.push(b);
                        b = model.body_parent[b];
                    }
                    ancestors.push(0);
                }
                let bca = {
                    let mut b = b1;
                    loop {
                        if ancestors.contains(&b) {
                            break b;
                        }
                        if b == 0 {
                            break 0;
                        }
                        b = model.body_parent[b];
                    }
                };
                {
                    let mut b = bca;
                    loop {
                        for jid in model.body_jnt_range(b) {
                            let ds = model.jnt_dof_adr[jid];
                            let nd = model.jnt_type[jid].nv();
                            for d in ds..(ds + nd) {
                                for k in 0..3 {
                                    diff_t[(k, d)] = 0.0;
                                    diff_r[(k, d)] = 0.0;
                                }
                            }
                        }
                        if b == 0 {
                            break;
                        }
                        b = model.body_parent[b];
                    }
                }

                let wrench_t =
                    data.site_xmat[refid] * Vector3::new(full_gear[0], full_gear[1], full_gear[2]);
                let wrench_r =
                    data.site_xmat[refid] * Vector3::new(full_gear[3], full_gear[4], full_gear[5]);
                for dof in 0..model.nv {
                    j_vec[dof] =
                        diff_t.column(dof).dot(&wrench_t) + diff_r.column(dof).dot(&wrench_r);
                }
            }
        }
        ActuatorTransmission::Body => {
            // At qpos0 there are no contacts, so J-vector is zero.
            // No-op: j_vec already initialized to zeros.
        }
        ActuatorTransmission::SliderCrank => {
            let crank_id = model.actuator_trnid[actuator_idx][0];
            let slider_id = model.actuator_trnid[actuator_idx][1];
            let rod = model.actuator_cranklength[actuator_idx];

            let axis: Vector3<f64> = data.site_xmat[slider_id].column(2).into_owned();
            let vec3 = data.site_xpos[crank_id] - data.site_xpos[slider_id];
            let av = vec3.dot(&axis);
            let det = av * av + rod * rod - vec3.dot(&vec3);

            let (dl_daxis, dl_dvec);
            if det <= 0.0 {
                dl_daxis = vec3;
                dl_dvec = axis.clone_owned();
            } else {
                let sdet = det.sqrt();
                let factor = 1.0 - av / sdet;
                dl_dvec = axis.scale(factor) + vec3.scale(1.0 / sdet);
                dl_daxis = vec3.scale(factor);
            }

            let slider_body = model.site_body[slider_id];
            let (jac_slider_point, jac_axis) =
                mj_jac_point_axis(model, data, slider_body, &data.site_xpos[slider_id], &axis);
            let (jac_crank_point, _) = mj_jac_site(model, data, crank_id);
            let jac_vec = &jac_crank_point - &jac_slider_point;

            for j in 0..model.nv {
                let mut m = 0.0;
                for k in 0..3 {
                    m += dl_daxis[k] * jac_axis[(k, j)] + dl_dvec[k] * jac_vec[(k, j)];
                }
                j_vec[j] = m * gear;
            }
        }
    }
    j_vec
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::approx_constant,
    clippy::uninlined_format_args,
    clippy::while_float
)]
mod tests {
    use crate::forward::actuation::mj_fwd_actuation;
    use crate::forward::hill::{muscle_activation_dynamics, muscle_f0};
    use crate::types::{
        ActuatorDynamics, ActuatorTransmission, BiasType, GainType, Integrator, LengthRangeError,
        LengthRangeMode, LengthRangeOpt, MjJointType, Model,
    };
    use nalgebra::{DVector, UnitQuaternion, Vector3};

    // Helper: build a single-hinge model with a muscle actuator via joint transmission.
    // The muscle has the specified gear, inertia I from a box body.
    fn build_muscle_model_joint(gear: f64) -> Model {
        let mut model = Model::empty();

        // Add a body with a hinge joint
        model.nbody = 2; // world + body
        model.body_parent = vec![0, 0];
        model.body_rootid = vec![0, 1];
        model.body_jnt_adr = vec![None, Some(0)];
        model.body_jnt_num = vec![0, 1];
        model.body_dof_adr = vec![None, Some(0)];
        model.body_dof_num = vec![0, 1];
        model.body_geom_adr = vec![None, None];
        model.body_geom_num = vec![0, 0];
        model.body_pos = vec![Vector3::zeros(), Vector3::zeros()];
        model.body_quat = vec![UnitQuaternion::identity(); 2];
        model.body_ipos = vec![Vector3::zeros(); 2];
        model.body_iquat = vec![UnitQuaternion::identity(); 2];
        model.body_mass = vec![0.0, 1.0];
        model.body_inertia = vec![Vector3::zeros(), Vector3::new(0.1, 0.1, 0.1)];
        model.body_name = vec![Some("world".to_string()), Some("arm".to_string())];
        model.body_subtreemass = vec![1.0, 1.0];

        // Hinge joint
        model.njnt = 1;
        model.nq = 1;
        model.nv = 1;
        model.jnt_type = vec![MjJointType::Hinge];
        model.jnt_body = vec![1];
        model.jnt_qpos_adr = vec![0];
        model.jnt_dof_adr = vec![0];
        model.jnt_pos = vec![Vector3::zeros()];
        model.jnt_axis = vec![Vector3::y()];
        model.jnt_limited = vec![true];
        model.jnt_range = vec![(-1.0, 1.0)];
        model.jnt_stiffness = vec![0.0];
        model.jnt_springref = vec![0.0];
        model.qpos_spring = vec![0.0];
        model.jnt_damping = vec![0.0];
        model.jnt_solref = vec![[0.02, 1.0]];
        model.jnt_solimp = vec![[0.9, 0.95, 0.001, 0.5, 2.0]];
        model.jnt_name = vec![Some("hinge".to_string())];
        model.jnt_margin = vec![0.0];

        // DOFs
        model.dof_body = vec![1];
        model.dof_jnt = vec![0];
        model.dof_parent = vec![None]; // root DOF
        model.dof_armature = vec![0.0];
        model.dof_damping = vec![0.0];
        model.dof_frictionloss = vec![0.0];

        // Muscle actuator (joint transmission)
        model.nu = 1;
        model.na = 1;
        model.actuator_trntype = vec![ActuatorTransmission::Joint];
        model.actuator_dyntype = vec![ActuatorDynamics::Muscle];
        model.actuator_trnid = vec![[0, usize::MAX]]; // joint 0
        model.actuator_gear = vec![[gear, 0.0, 0.0, 0.0, 0.0, 0.0]];
        model.actuator_ctrllimited = vec![false];
        model.actuator_ctrlrange = vec![(0.0, 0.0)];
        model.actuator_forcelimited = vec![false];
        model.actuator_forcerange = vec![(0.0, 0.0)];
        model.actuator_name = vec![Some("muscle".to_string())];
        model.actuator_act_adr = vec![Some(0)];
        model.actuator_act_num = vec![1];
        model.actuator_gaintype = vec![GainType::Muscle];
        model.actuator_biastype = vec![BiasType::Muscle];
        model.actuator_dynprm = vec![[0.01, 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]]; // default tau_act, tau_deact
        model.actuator_gainprm = vec![[0.75, 1.05, -1.0, 200.0, 0.5, 1.6, 1.5, 1.3, 1.2]];
        model.actuator_biasprm = vec![[0.75, 1.05, -1.0, 200.0, 0.5, 1.6, 1.5, 1.3, 1.2]];
        // The joint's range in actuator length, as a written `lengthrange`
        // would give it (the loader computes a muscle's by a run).
        model.actuator_lengthrange = vec![(-gear.abs(), gear.abs())];
        model.actuator_acc0 = vec![0.0]; // will be computed
        // An activation limited to [0, 1].
        model.actuator_actlimited = vec![true];
        model.actuator_actrange = vec![(0.0, 1.0)];
        model.actuator_actearly = vec![false];

        model.qpos0 = DVector::zeros(1);
        model.timestep = 0.001;

        // Pre-compute
        model.body_ancestor_joints = vec![vec![]; 2];
        model.body_ancestor_mask = vec![vec![]; 2];
        model.compute_ancestors();
        model.compute_implicit_params();
        model.compute_dof_patterns();
        model.compute_actuator_params();

        model
    }

    // ---- AC #7: act_num fix ----
    #[test]
    fn test_muscle_act_num_is_one() {
        let model = build_muscle_model_joint(1.0);
        assert_eq!(model.actuator_act_num[0], 1);
        assert_eq!(model.na, 1);
    }

    // ---- AC #1: Activation dynamics correctness ----
    #[test]
    fn test_activation_dynamics_ramp_up() {
        let model = build_muscle_model_joint(1.0);
        let mut data = model.make_data();
        data.ctrl[0] = 1.0;

        for _ in 0..100 {
            data.step(&model).expect("step failed");
        }

        assert!(
            data.act[0] >= 0.95,
            "After 100 steps at dt=0.001 with ctrl=1, act should reach >= 0.95, got {}",
            data.act[0]
        );
    }

    #[test]
    fn test_activation_dynamics_ramp_down() {
        let model = build_muscle_model_joint(1.0);
        let mut data = model.make_data();
        // Start at act=1, ctrl=0
        data.act[0] = 1.0;
        data.ctrl[0] = 0.0;

        for _ in 0..200 {
            data.step(&model).expect("step failed");
        }

        assert!(
            data.act[0] <= 0.10,
            "After 200 steps at dt=0.001 with ctrl=0, act should fall to <= 0.10, got {}",
            data.act[0]
        );
    }

    // ---- AC #6: End-to-end muscle force ----
    #[test]
    fn test_muscle_force_at_optimal_length() {
        // A muscle at optimal length (L=1.0), isometric (V=0), with act=1.0
        // should produce actuator_force = -F0 * (FL*FV*act + FP)
        // FL(1.0) = 1.0, FV(0.0) = 1.0, FP(1.0) = 0.0
        // so force = -F0 * (1*1*1 + 0) = -F0
        let model = build_muscle_model_joint(1.0);
        let mut data = model.make_data();
        data.act[0] = 1.0;
        data.ctrl[0] = 1.0;

        // Set qpos so that actuator_length maps to normalized L=1.0
        // lengthrange = (-1.0, 1.0), the helper's
        // L0 = (1 - (-1)) / (1.05 - 0.75) = 2/0.3 = 6.667
        // norm_len = 0.75 + (len - (-1)) / L0
        // For norm_len = 1.0: len = (-1) + (1.0 - 0.75) * L0 = -1 + 0.25*6.667 = 0.667
        let l0 = 2.0 / 0.3;
        let target_len = -1.0 + (1.0 - 0.75) * l0;
        data.qpos[0] = target_len; // gear=1, so actuator_length = qpos

        // Run one forward pass to populate actuator_force
        data.forward(&model).expect("forward failed");

        let f0 = muscle_f0(&model.actuator_gainprm[0], model.actuator_acc0[0]);
        assert!(f0 > 0.0, "F0 should be positive, got {}", f0);

        let expected = -f0; // at optimal, FL=FV=1, FP=0, act=1 => force = -F0
        let actual = data.actuator_force[0];
        assert!(
            (actual - expected).abs() / f0.abs() < 0.05,
            "Force at optimal length should be ~-F0={}, got {}",
            expected,
            actual
        );
    }

    // ---- AC #8: Non-muscle DynType::None unchanged ----
    #[test]
    fn test_motor_actuator_unchanged() {
        let mut model = Model::empty();

        model.nbody = 2;
        model.body_parent = vec![0, 0];
        model.body_rootid = vec![0, 1];
        model.body_jnt_adr = vec![None, Some(0)];
        model.body_jnt_num = vec![0, 1];
        model.body_dof_adr = vec![None, Some(0)];
        model.body_dof_num = vec![0, 1];
        model.body_geom_adr = vec![None, None];
        model.body_geom_num = vec![0, 0];
        model.body_pos = vec![Vector3::zeros(); 2];
        model.body_quat = vec![UnitQuaternion::identity(); 2];
        model.body_ipos = vec![Vector3::zeros(); 2];
        model.body_iquat = vec![UnitQuaternion::identity(); 2];
        model.body_mass = vec![0.0, 1.0];
        model.body_inertia = vec![Vector3::zeros(), Vector3::new(0.1, 0.1, 0.1)];
        model.body_name = vec![Some("world".to_string()), Some("body".to_string())];
        model.body_subtreemass = vec![1.0, 1.0];

        model.njnt = 1;
        model.nq = 1;
        model.nv = 1;
        model.jnt_type = vec![MjJointType::Hinge];
        model.jnt_body = vec![1];
        model.jnt_qpos_adr = vec![0];
        model.jnt_dof_adr = vec![0];
        model.jnt_pos = vec![Vector3::zeros()];
        model.jnt_axis = vec![Vector3::z()];
        model.jnt_limited = vec![false];
        model.jnt_range = vec![(-3.14, 3.14)];
        model.jnt_stiffness = vec![0.0];
        model.jnt_springref = vec![0.0];
        model.qpos_spring = vec![0.0];
        model.jnt_damping = vec![0.0];
        model.jnt_solref = vec![[0.02, 1.0]];
        model.jnt_solimp = vec![[0.9, 0.95, 0.001, 0.5, 2.0]];
        model.jnt_name = vec![Some("hinge".to_string())];

        model.dof_body = vec![1];
        model.dof_jnt = vec![0];
        model.dof_parent = vec![None];
        model.dof_armature = vec![0.0];
        model.dof_damping = vec![0.0];
        model.dof_frictionloss = vec![0.0];

        // Motor actuator (DynType::None)
        model.nu = 1;
        model.na = 0;
        model.actuator_trntype = vec![ActuatorTransmission::Joint];
        model.actuator_dyntype = vec![ActuatorDynamics::None];
        model.actuator_trnid = vec![[0, usize::MAX]];
        model.actuator_gear = vec![[2.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        model.actuator_ctrllimited = vec![false];
        model.actuator_ctrlrange = vec![(0.0, 0.0)];
        model.actuator_forcelimited = vec![false];
        model.actuator_forcerange = vec![(0.0, 0.0)];
        model.actuator_name = vec![Some("motor".to_string())];
        model.actuator_act_adr = vec![None];
        model.actuator_act_num = vec![0];
        model.actuator_gaintype = vec![GainType::Fixed];
        model.actuator_biastype = vec![BiasType::None];
        model.actuator_dynprm = vec![[0.0; 10]];
        model.actuator_gainprm = vec![{
            let mut p = [0.0; 9];
            p[0] = 1.0; // Motor: unit gain
            p
        }];
        model.actuator_biasprm = vec![[0.0; 9]];
        model.actuator_lengthrange = vec![(0.0, 0.0)];
        model.actuator_acc0 = vec![0.0];
        model.actuator_actlimited = vec![false];
        model.actuator_actrange = vec![(0.0, 0.0)];
        model.actuator_actearly = vec![false];

        model.qpos0 = DVector::zeros(1);
        model.gravity = Vector3::zeros(); // no gravity for clean test

        model.body_ancestor_joints = vec![vec![]; 2];
        model.body_ancestor_mask = vec![vec![]; 2];
        model.compute_ancestors();
        model.compute_implicit_params();
        model.compute_dof_patterns();

        let mut data = model.make_data();
        data.ctrl[0] = 0.5;

        data.forward(&model).expect("forward failed");

        // Motor: force = ctrl = 0.5, qfrc = gear * force = 2.0 * 0.5 = 1.0
        assert!(
            (data.qfrc_actuator[0] - 1.0).abs() < 1e-10,
            "Motor qfrc should be gear * ctrl = 1.0, got {}",
            data.qfrc_actuator[0]
        );
        assert!(
            (data.actuator_force[0] - 0.5).abs() < 1e-10,
            "Motor actuator_force should be ctrl = 0.5, got {}",
            data.actuator_force[0]
        );
    }

    // ---- AC #9: Control clamping ----
    #[test]
    fn test_control_clamping() {
        let mut model = build_muscle_model_joint(1.0);
        model.actuator_ctrllimited[0] = true;
        model.actuator_ctrlrange[0] = (-1.0, 1.0);

        let mut data = model.make_data();
        data.ctrl[0] = 5.0; // should be clamped to 1.0

        data.forward(&model).expect("forward failed");

        // With ctrl clamped to 1.0 and act=0.0, act_dot should match ctrl=1.0 case
        let act_dot_clamped = data.act_dot[0];

        data.reset(&model);
        data.ctrl[0] = 1.0;
        data.forward(&model).expect("forward failed");

        let act_dot_normal = data.act_dot[0];

        assert!(
            (act_dot_clamped - act_dot_normal).abs() < 1e-10,
            "Clamped ctrl=5 should produce same act_dot as ctrl=1: {} vs {}",
            act_dot_clamped,
            act_dot_normal
        );
    }

    // ---- AC #10: Force clamping ----
    #[test]
    fn test_force_clamping() {
        let mut model = build_muscle_model_joint(1.0);
        model.actuator_forcelimited[0] = true;
        model.actuator_forcerange[0] = (-100.0, 0.0);

        let mut data = model.make_data();
        data.act[0] = 1.0;
        data.ctrl[0] = 1.0;

        // Set qpos to optimal length (same as AC #6)
        let l0 = 2.0 / 0.3;
        let target_len = -1.0 + (1.0 - 0.75) * l0;
        data.qpos[0] = target_len;

        data.forward(&model).expect("forward failed");

        let f0 = muscle_f0(&model.actuator_gainprm[0], model.actuator_acc0[0]);
        // Without clamping, force would be ~ -F0 (which is large negative)
        // With forcerange = (-100, 0), it should be clamped to -100 if |F0| > 100
        if f0 > 100.0 {
            assert!(
                (data.actuator_force[0] - (-100.0)).abs() < 1e-6,
                "Force should be clamped to -100, got {}",
                data.actuator_force[0]
            );
        } else {
            // F0 <= 100, force = -F0 which is within range
            assert!(
                data.actuator_force[0] >= -100.0,
                "Force should be >= -100, got {}",
                data.actuator_force[0]
            );
        }
    }

    // ---- AC #12: MJCF round-trip ----
    // (Tested in integration tests via sim-mjcf; here we test the builder output)
    #[test]
    fn test_muscle_params_transferred() {
        let model = build_muscle_model_joint(1.0);
        assert_eq!(
            model.actuator_dynprm[0],
            [0.01, 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        );
        assert!((model.actuator_gainprm[0][0] - 0.75).abs() < 1e-10); // range[0]
        assert!((model.actuator_gainprm[0][1] - 1.05).abs() < 1e-10); // range[1]
        assert!((model.actuator_gainprm[0][4] - 0.5).abs() < 1e-10); // lmin
        assert!((model.actuator_gainprm[0][5] - 1.6).abs() < 1e-10); // lmax
        assert!((model.actuator_gainprm[0][6] - 1.5).abs() < 1e-10); // vmax
        assert!((model.actuator_gainprm[0][7] - 1.3).abs() < 1e-10); // fpmax
        assert!((model.actuator_gainprm[0][8] - 1.2).abs() < 1e-10); // fvmax
    }

    // ---- AC #13: acc0 computation ----
    #[test]
    fn test_acc0_single_hinge() {
        // For a single-DOF hinge with inertia I and gear g:
        // M = I (scalar), J = g (scalar)
        // acc0 = ||M^{-1} * J|| = |g| / I
        let gear = 2.0;
        let model = build_muscle_model_joint(gear);

        // Inertia about Y axis (hinge axis) for a body with inertia (0.1, 0.1, 0.1)
        // Since it's a hinge about Y, the effective inertia is 0.1 (the Y component)
        // Plus mass * offset^2 (but body is at origin, so just 0.1)
        // Actually, CRBA computes the full mass matrix. For a single body at origin
        // with diagonal inertia, M[0,0] = I_yy = 0.1 (for Y-axis hinge)
        let expected_acc0 = gear.abs() / 0.1;
        let actual_acc0 = model.actuator_acc0[0];

        assert!(
            (actual_acc0 - expected_acc0).abs() / expected_acc0 < 0.01,
            "acc0 should be |gear|/I = {}, got {}",
            expected_acc0,
            actual_acc0
        );
    }

    // ---- AC #14: F0 auto-computation ----
    /// A muscle's force of -1 stays in the model, as MuJoCo's does, and
    /// resolves to `scale / acc0` at each call.
    #[test]
    fn test_f0_resolved_at_each_call() {
        let model = build_muscle_model_joint(1.0);
        let acc0 = model.actuator_acc0[0];
        assert_eq!(model.actuator_gainprm[0][2], -1.0);
        let scale = model.actuator_gainprm[0][3]; // 200.0
        assert!(acc0 > 0.0);
        assert_eq!(muscle_f0(&model.actuator_gainprm[0], acc0), scale / acc0);
    }

    #[test]
    fn test_f0_explicit_not_overridden() {
        let mut model = build_muscle_model_joint(1.0);
        // Re-set with explicit force (positive, so not auto-computed)
        model.actuator_gainprm[0][2] = 500.0;
        model.actuator_biasprm[0][2] = 500.0;

        // Re-run compute_actuator_params (it should NOT override explicit F0)
        model.compute_actuator_params();

        assert!(
            (model.actuator_gainprm[0][2] - 500.0).abs() < 1e-10,
            "Explicit F0=500 should not be overridden, got {}",
            model.actuator_gainprm[0][2]
        );
    }

    // ---- AC #15: RK4 activation integration ----
    #[test]
    fn test_rk4_activation_single_step() {
        let mut model = build_muscle_model_joint(1.0);
        model.integrator = Integrator::RungeKutta4;
        model.gravity = Vector3::zeros(); // isolate activation dynamics

        let mut data = model.make_data();
        data.ctrl[0] = 1.0;
        data.act[0] = 0.0;

        // Run 1 RK4 step
        data.step(&model).expect("step failed");

        // Manually compute RK4: 4 evaluations of muscle_activation_dynamics
        let dt = model.timestep;
        let dynprm = &model.actuator_dynprm[0];

        let k1 = muscle_activation_dynamics(1.0, 0.0, dynprm);
        let act1 = 0.0 + 0.5 * dt * k1;
        let k2 = muscle_activation_dynamics(1.0, act1, dynprm);
        let act2 = 0.0 + 0.5 * dt * k2;
        let k3 = muscle_activation_dynamics(1.0, act2, dynprm);
        let act3 = 0.0 + dt * k3;
        let k4 = muscle_activation_dynamics(1.0, act3, dynprm);

        let act_expected = 0.0 + dt * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;

        assert!(
            (data.act[0] - act_expected).abs() < 1e-6,
            "RK4 activation after 1 step: expected {}, got {}",
            act_expected,
            data.act[0]
        );
    }

    // ---- AC #11: Existing tests pass (verified by running full suite) ----
    // This is an implicit acceptance criterion verified at the integration test level.

    // =========================================================================
    // Spec A tests — acc0 for non-muscle actuators, dampratio, lengthrange
    // =========================================================================

    /// Build a single-hinge model with a non-muscle actuator (motor/position).
    ///
    /// Parameters:
    /// - `gear`: actuator gear ratio
    /// - `inertia_yy`: I_yy of the body (hinge about Y axis)
    /// - `dyntype`: actuator dynamics type
    /// - `gaintype`: actuator gain type
    /// - `biastype`: actuator bias type
    /// - `gainprm`: gain parameters (9 elements)
    /// - `biasprm`: bias parameters (9 elements)
    fn build_nonmuscle_model(
        gear: f64,
        inertia_yy: f64,
        dyntype: ActuatorDynamics,
        gaintype: GainType,
        biastype: BiasType,
        gainprm: [f64; 9],
        biasprm: [f64; 9],
    ) -> Model {
        let mut model = Model::empty();

        model.nbody = 2;
        model.body_parent = vec![0, 0];
        model.body_rootid = vec![0, 1];
        model.body_jnt_adr = vec![None, Some(0)];
        model.body_jnt_num = vec![0, 1];
        model.body_dof_adr = vec![None, Some(0)];
        model.body_dof_num = vec![0, 1];
        model.body_geom_adr = vec![None, None];
        model.body_geom_num = vec![0, 0];
        model.body_pos = vec![Vector3::zeros(), Vector3::zeros()];
        model.body_quat = vec![UnitQuaternion::identity(); 2];
        model.body_ipos = vec![Vector3::zeros(); 2];
        model.body_iquat = vec![UnitQuaternion::identity(); 2];
        model.body_mass = vec![0.0, 1.0];
        model.body_inertia = vec![Vector3::zeros(), Vector3::new(0.1, inertia_yy, 0.1)];
        model.body_name = vec![Some("world".to_string()), Some("body".to_string())];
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
        model.jnt_range = vec![(0.0, 0.0)];
        model.jnt_stiffness = vec![0.0];
        model.jnt_springref = vec![0.0];
        model.qpos_spring = vec![0.0];
        model.jnt_damping = vec![0.0];
        model.jnt_solref = vec![[0.02, 1.0]];
        model.jnt_solimp = vec![[0.9, 0.95, 0.001, 0.5, 2.0]];
        model.jnt_name = vec![Some("hinge".to_string())];

        model.dof_body = vec![1];
        model.dof_jnt = vec![0];
        model.dof_parent = vec![None];
        model.dof_armature = vec![0.0];
        model.dof_damping = vec![0.0];
        model.dof_frictionloss = vec![0.0];

        model.nu = 1;
        model.na = 0;
        model.actuator_trntype = vec![ActuatorTransmission::Joint];
        model.actuator_dyntype = vec![dyntype];
        model.actuator_trnid = vec![[0, usize::MAX]];
        model.actuator_gear = vec![[gear, 0.0, 0.0, 0.0, 0.0, 0.0]];
        model.actuator_ctrllimited = vec![false];
        model.actuator_ctrlrange = vec![(0.0, 0.0)];
        model.actuator_forcelimited = vec![false];
        model.actuator_forcerange = vec![(0.0, 0.0)];
        model.actuator_name = vec![Some("act".to_string())];
        model.actuator_act_adr = vec![None];
        model.actuator_act_num = vec![0];
        model.actuator_gaintype = vec![gaintype];
        model.actuator_biastype = vec![biastype];
        model.actuator_dynprm = vec![[0.0; 10]];
        model.actuator_gainprm = vec![gainprm];
        model.actuator_biasprm = vec![biasprm];
        model.actuator_lengthrange = vec![(0.0, 0.0)];
        model.actuator_acc0 = vec![0.0];
        model.actuator_actlimited = vec![false];
        model.actuator_actrange = vec![(0.0, 0.0)];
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

    // ---- T1: acc0 for motor actuator → AC1 ----
    #[test]
    fn test_acc0_motor_actuator() {
        // Motor: gaintype=Fixed, biastype=None, gear=2.0, I_yy=0.1
        // For a single hinge: M = I_yy = 0.1, J = gear = 2.0
        // acc0 = ||M^{-1} J|| = |gear / I_yy| = 2.0 / 0.1 = 20.0
        let model = build_nonmuscle_model(
            2.0, // gear
            0.1, // I_yy
            ActuatorDynamics::None,
            GainType::Fixed,
            BiasType::None,
            {
                let mut gp = [0.0; 9];
                gp[0] = 1.0; // gain = 1
                gp
            },
            [0.0; 9],
        );

        assert!(
            (model.actuator_acc0[0] - 20.0).abs() < 1e-6,
            "Motor acc0 should be |gear|/I_yy = 20.0, got {}",
            model.actuator_acc0[0]
        );
    }

    // ---- T2: acc0 for position actuator → AC2 ----
    #[test]
    fn test_acc0_position_actuator() {
        // Position: kp=100, kv=10, gear=1.0, I_yy=0.1
        // acc0 = ||M^{-1} J|| = |gear / I_yy| = 1.0 / 0.1 = 10.0
        let kp = 100.0;
        let kv = 10.0;
        let model = build_nonmuscle_model(
            1.0,
            0.1,
            ActuatorDynamics::None,
            GainType::Fixed,
            BiasType::Affine,
            {
                let mut gp = [0.0; 9];
                gp[0] = kp;
                gp
            },
            {
                let mut bp = [0.0; 9];
                bp[1] = -kp;
                bp[2] = -kv;
                bp
            },
        );

        assert!(
            (model.actuator_acc0[0] - 10.0).abs() < 1e-6,
            "Position acc0 should be |gear|/I_yy = 10.0, got {}",
            model.actuator_acc0[0]
        );
    }

    // ---- T3: acc0 muscle regression → AC3 ----
    #[test]
    fn test_acc0_muscle_regression() {
        // Existing muscle model: gear=2.0, I_yy=0.1
        // acc0 should still be 20.0 ± 0.2
        let model = build_muscle_model_joint(2.0);
        assert!(
            (model.actuator_acc0[0] - 20.0).abs() < 0.2,
            "Muscle acc0 regression: expected 20.0 ± 0.2, got {}",
            model.actuator_acc0[0]
        );
    }

    // ---- T4: dampratio conversion → AC4 ----
    #[test]
    fn test_dampratio_conversion() {
        // Position actuator with kp=100, dampratio=1.0, gear=1.0, I_yy=0.1
        // reflected_mass = I_yy / gear^2 = 0.1
        // kv = dampratio * 2 * sqrt(kp * mass) = 1.0 * 2 * sqrt(100 * 0.1) = 2*sqrt(10)
        // biasprm[2] = -kv ≈ -6.3246
        let kp = 100.0;
        let model = build_nonmuscle_model(
            1.0,
            0.1,
            ActuatorDynamics::None,
            GainType::Fixed,
            BiasType::Affine,
            {
                let mut gp = [0.0; 9];
                gp[0] = kp;
                gp
            },
            {
                let mut bp = [0.0; 9];
                bp[1] = -kp; // position-actuator fingerprint
                bp[2] = 1.0; // positive = dampratio
                bp
            },
        );

        let expected = -2.0 * (100.0_f64 * 0.1).sqrt();
        assert!(
            (model.actuator_biasprm[0][2] - expected).abs() < 1e-4,
            "dampratio conversion: expected {}, got {}",
            expected,
            model.actuator_biasprm[0][2]
        );
    }

    // ---- T5: dampratio skip for motor → AC5 ----
    #[test]
    fn test_dampratio_skip_motor() {
        // Motor: gainprm[0]=1.0, biasprm[1]=0.0
        // Fingerprint fails: 1.0 != -0.0 → skip
        let model = build_nonmuscle_model(
            1.0,
            0.1,
            ActuatorDynamics::None,
            GainType::Fixed,
            BiasType::None,
            {
                let mut gp = [0.0; 9];
                gp[0] = 1.0;
                gp
            },
            [0.0; 9],
        );

        assert_eq!(
            model.actuator_biasprm[0][2], 0.0,
            "Motor biasprm[2] should remain 0.0"
        );
    }

    // ---- T6: dampratio skip for explicit kv → AC6 ----
    #[test]
    fn test_dampratio_skip_explicit_kv() {
        // Position actuator with explicit kv=10.0 → biasprm[2] = -10.0
        // Negative → already explicit, skip.
        let kp = 100.0;
        let model = build_nonmuscle_model(
            1.0,
            0.1,
            ActuatorDynamics::None,
            GainType::Fixed,
            BiasType::Affine,
            {
                let mut gp = [0.0; 9];
                gp[0] = kp;
                gp
            },
            {
                let mut bp = [0.0; 9];
                bp[1] = -kp;
                bp[2] = -10.0; // explicit kv (negative)
                bp
            },
        );

        assert_eq!(
            model.actuator_biasprm[0][2], -10.0,
            "Explicit kv should remain -10.0"
        );
    }

    // ---- S1 supplementary: acc0 with nv=0 ----
    #[test]
    fn test_acc0_no_dofs() {
        // Model with nu=1 but nv=0 → acc0 should not panic and remain 0
        let mut model = Model::empty();
        model.nbody = 1;
        model.body_parent = vec![0];
        model.body_rootid = vec![0];
        model.body_jnt_adr = vec![None];
        model.body_jnt_num = vec![0];
        model.body_dof_adr = vec![None];
        model.body_dof_num = vec![0];
        model.body_geom_adr = vec![None];
        model.body_geom_num = vec![0];
        model.body_pos = vec![Vector3::zeros()];
        model.body_quat = vec![UnitQuaternion::identity()];
        model.body_ipos = vec![Vector3::zeros()];
        model.body_iquat = vec![UnitQuaternion::identity()];
        model.body_mass = vec![0.0];
        model.body_inertia = vec![Vector3::zeros()];
        model.body_name = vec![Some("world".to_string())];
        model.body_subtreemass = vec![0.0];

        model.njnt = 0;
        model.nq = 0;
        model.nv = 0;

        model.nu = 1;
        model.na = 0;
        model.actuator_trntype = vec![ActuatorTransmission::Joint];
        model.actuator_dyntype = vec![ActuatorDynamics::None];
        model.actuator_trnid = vec![[0, usize::MAX]];
        model.actuator_gear = vec![[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        model.actuator_ctrllimited = vec![false];
        model.actuator_ctrlrange = vec![(0.0, 0.0)];
        model.actuator_forcelimited = vec![false];
        model.actuator_forcerange = vec![(0.0, 0.0)];
        model.actuator_name = vec![Some("act".to_string())];
        model.actuator_act_adr = vec![None];
        model.actuator_act_num = vec![0];
        model.actuator_gaintype = vec![GainType::Fixed];
        model.actuator_biastype = vec![BiasType::None];
        model.actuator_dynprm = vec![[0.0; 10]];
        model.actuator_gainprm = vec![[0.0; 9]];
        model.actuator_biasprm = vec![[0.0; 9]];
        model.actuator_lengthrange = vec![(0.0, 0.0)];
        model.actuator_acc0 = vec![0.0];
        model.actuator_actlimited = vec![false];
        model.actuator_actrange = vec![(0.0, 0.0)];
        model.actuator_actearly = vec![false];

        model.qpos0 = DVector::zeros(0);
        model.timestep = 0.001;

        model.body_ancestor_joints = vec![vec![]];
        model.body_ancestor_mask = vec![vec![]];
        model.compute_ancestors();
        model.compute_implicit_params();
        model.compute_dof_patterns();
        model.compute_actuator_params();

        // acc0 with nv=0: the norm of an empty vector, 0, as MuJoCo's
        // (`engine_setconst.c:780`)
        assert_eq!(model.actuator_acc0[0], 0.0);
    }

    // ---- T13: Multi-body acc0 + dampratio conformance → AC14 ----

    /// Build a 2-link chain (world → link1 → link2) with 2 Y-axis hinges and
    /// 2 actuators: position on joint 0, motor on joint 1.
    ///
    /// Analytical mass matrix at qpos=0:
    ///   M = [[I1_yy + I2_yy, I2_yy], [I2_yy, I2_yy]]
    ///   with I1_yy=0.2, I2_yy=0.1 → M = [[0.3, 0.1], [0.1, 0.1]]
    ///
    /// M⁻¹ = (1/det) * [[0.1, -0.1], [-0.1, 0.3]]  where det = 0.02
    ///      = [[5, -5], [-5, 15]]
    ///
    /// Actuator 0 (position, joint 0, gear=1): J = [1, 0]
    ///   M⁻¹ J = [5, -5]  → acc0 = √50 = 5√2 ≈ 7.0710678
    ///   reflected_mass = M[0,0]/1² = 0.3
    ///   kv = 1.0 * 2 * √(200 * 0.3) = 2√60 → biasprm[2] = -2√60 ≈ -15.4919334
    ///
    /// Actuator 1 (motor, joint 1, gear=3): J = [0, 3]
    ///   M⁻¹ J = [-15, 45]  → acc0 = √(225+2025) = √2250 = 15√10 ≈ 47.4341649
    fn build_two_link_chain() -> Model {
        let mut model = Model::empty();

        // 3 bodies: world (0), link1 (1), link2 (2)
        model.nbody = 3;
        model.body_parent = vec![0, 0, 1]; // link1 → world, link2 → link1
        model.body_rootid = vec![0, 1, 1];
        model.body_jnt_adr = vec![None, Some(0), Some(1)];
        model.body_jnt_num = vec![0, 1, 1];
        model.body_dof_adr = vec![None, Some(0), Some(1)];
        model.body_dof_num = vec![0, 1, 1];
        model.body_geom_adr = vec![None, None, None];
        model.body_geom_num = vec![0, 0, 0];
        model.body_pos = vec![Vector3::zeros(); 3];
        model.body_quat = vec![UnitQuaternion::identity(); 3];
        model.body_ipos = vec![Vector3::zeros(); 3];
        model.body_iquat = vec![UnitQuaternion::identity(); 3];
        model.body_mass = vec![0.0, 2.0, 1.0];
        // I_yy: link1=0.2, link2=0.1 (only Y matters for Y-axis hinges)
        model.body_inertia = vec![
            Vector3::zeros(),
            Vector3::new(0.1, 0.2, 0.1),
            Vector3::new(0.05, 0.1, 0.05),
        ];
        model.body_name = vec![
            Some("world".to_string()),
            Some("link1".to_string()),
            Some("link2".to_string()),
        ];
        model.body_subtreemass = vec![3.0, 3.0, 1.0];

        // 2 hinge joints (both Y-axis)
        model.njnt = 2;
        model.nq = 2;
        model.nv = 2;
        model.jnt_type = vec![MjJointType::Hinge, MjJointType::Hinge];
        model.jnt_body = vec![1, 2];
        model.jnt_qpos_adr = vec![0, 1];
        model.jnt_dof_adr = vec![0, 1];
        model.jnt_pos = vec![Vector3::zeros(); 2];
        model.jnt_axis = vec![Vector3::y(), Vector3::y()];
        model.jnt_limited = vec![false, false];
        model.jnt_range = vec![(0.0, 0.0); 2];
        model.jnt_stiffness = vec![0.0; 2];
        model.jnt_springref = vec![0.0; 2];
        model.qpos_spring = vec![0.0; 2];
        model.jnt_damping = vec![0.0; 2];
        model.jnt_solref = vec![[0.02, 1.0]; 2];
        model.jnt_solimp = vec![[0.9, 0.95, 0.001, 0.5, 2.0]; 2];
        model.jnt_name = vec![Some("hinge0".to_string()), Some("hinge1".to_string())];

        // 2 DOFs
        model.dof_body = vec![1, 2];
        model.dof_jnt = vec![0, 1];
        model.dof_parent = vec![None, Some(0)]; // dof1 parent = dof0
        model.dof_armature = vec![0.0; 2];
        model.dof_damping = vec![0.0; 2];
        model.dof_frictionloss = vec![0.0; 2];

        // 2 actuators: position on joint 0, motor on joint 1
        let kp = 200.0;
        model.nu = 2;
        model.na = 0;
        model.actuator_trntype = vec![ActuatorTransmission::Joint; 2];
        model.actuator_dyntype = vec![ActuatorDynamics::None; 2];
        model.actuator_trnid = vec![[0, usize::MAX], [1, usize::MAX]];
        model.actuator_gear = vec![
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], // position: gear=1
            [3.0, 0.0, 0.0, 0.0, 0.0, 0.0], // motor: gear=3
        ];
        model.actuator_ctrllimited = vec![false; 2];
        model.actuator_ctrlrange = vec![(0.0, 0.0); 2];
        model.actuator_forcelimited = vec![false; 2];
        model.actuator_forcerange = vec![(0.0, 0.0); 2];
        model.actuator_name = vec![Some("pos_act".to_string()), Some("motor_act".to_string())];
        model.actuator_act_adr = vec![None, None];
        model.actuator_act_num = vec![0, 0];
        model.actuator_gaintype = vec![GainType::Fixed, GainType::Fixed];
        model.actuator_biastype = vec![BiasType::Affine, BiasType::None];
        model.actuator_dynprm = vec![[0.0; 10]; 2];
        model.actuator_gainprm = vec![
            {
                let mut gp = [0.0; 9];
                gp[0] = kp; // kp=200
                gp
            },
            {
                let mut gp = [0.0; 9];
                gp[0] = 1.0; // motor gain=1
                gp
            },
        ];
        model.actuator_biasprm = vec![
            {
                let mut bp = [0.0; 9];
                bp[1] = -kp; // position-actuator fingerprint
                bp[2] = 1.0; // positive = dampratio
                bp
            },
            [0.0; 9], // motor: no bias
        ];
        model.actuator_lengthrange = vec![(0.0, 0.0); 2];
        model.actuator_acc0 = vec![0.0; 2];
        model.actuator_actlimited = vec![false; 2];
        model.actuator_actrange = vec![(0.0, 0.0); 2];
        model.actuator_actearly = vec![false; 2];

        model.qpos0 = DVector::zeros(2);
        model.timestep = 0.001;

        model.body_ancestor_joints = vec![vec![]; 3];
        model.body_ancestor_mask = vec![vec![]; 3];
        model.compute_ancestors();
        model.compute_implicit_params();
        model.compute_dof_patterns();
        model.compute_actuator_params();

        model
    }

    #[test]
    fn test_acc0_dampratio_multibody() {
        let model = build_two_link_chain();

        // Actuator 0 (position, joint 0, gear=1):
        // acc0 = 5√2 ≈ 7.0710678
        let expected_acc0_0 = 5.0 * 2.0_f64.sqrt();
        assert!(
            (model.actuator_acc0[0] - expected_acc0_0).abs() < 1e-6,
            "acc0[0] should be 5√2 = {:.7}, got {}",
            expected_acc0_0,
            model.actuator_acc0[0]
        );

        // Actuator 1 (motor, joint 1, gear=3):
        // acc0 = 15√10 ≈ 47.4341649
        let expected_acc0_1 = 15.0 * 10.0_f64.sqrt();
        assert!(
            (model.actuator_acc0[1] - expected_acc0_1).abs() < 1e-6,
            "acc0[1] should be 15√10 = {:.7}, got {}",
            expected_acc0_1,
            model.actuator_acc0[1]
        );

        // Dampratio conversion on actuator 0:
        // reflected_mass = M[0,0]/gear² = 0.3/1 = 0.3
        // kv = 1.0 * 2 * √(200 * 0.3) = 2√60 ≈ 15.4919334
        // biasprm[2] = -kv
        let expected_kv = 2.0 * 60.0_f64.sqrt();
        assert!(
            (model.actuator_biasprm[0][2] + expected_kv).abs() < 1e-6,
            "biasprm[0][2] should be -2√60 = {:.7}, got {}",
            -expected_kv,
            model.actuator_biasprm[0][2]
        );

        // Motor actuator biasprm[2] should remain 0 (no dampratio conversion)
        assert_eq!(
            model.actuator_biasprm[1][2], 0.0,
            "Motor biasprm[2] should remain 0.0"
        );
    }

    // ---- LR simulation test: non-muscle with mode=All → AC8/AC9 coverage ----

    /// A motor on a limited slide under mode=All: the run computes its range,
    /// as MuJoCo's `mj_setLengthRange` computes any actuator's under that
    /// mode.
    #[test]
    fn test_lengthrange_simulation_motor_mode_all() {
        // A motor on a *limited* slide joint.
        let mut model = Model::empty();

        model.nbody = 2;
        model.body_parent = vec![0, 0];
        model.body_rootid = vec![0, 1];
        model.body_jnt_adr = vec![None, Some(0)];
        model.body_jnt_num = vec![0, 1];
        model.body_dof_adr = vec![None, Some(0)];
        model.body_dof_num = vec![0, 1];
        model.body_geom_adr = vec![None, None];
        model.body_geom_num = vec![0, 0];
        model.body_pos = vec![Vector3::zeros(), Vector3::zeros()];
        model.body_quat = vec![UnitQuaternion::identity(); 2];
        model.body_ipos = vec![Vector3::zeros(); 2];
        model.body_iquat = vec![UnitQuaternion::identity(); 2];
        model.body_mass = vec![0.0, 2.0];
        model.body_inertia = vec![Vector3::zeros(), Vector3::new(0.1, 0.1, 0.1)];
        model.body_name = vec![Some("world".to_string()), Some("body".to_string())];
        model.body_subtreemass = vec![2.0, 2.0];

        model.njnt = 1;
        model.nq = 1;
        model.nv = 1;
        model.jnt_type = vec![MjJointType::Slide];
        model.jnt_body = vec![1];
        model.jnt_qpos_adr = vec![0];
        model.jnt_dof_adr = vec![0];
        model.jnt_pos = vec![Vector3::zeros()];
        model.jnt_axis = vec![Vector3::z()]; // slide along Z
        model.jnt_limited = vec![true];
        model.jnt_range = vec![(-1.0, 1.0)]; // limited: -1 to 1 meter
        model.jnt_stiffness = vec![0.0];
        model.jnt_springref = vec![0.0];
        model.qpos_spring = vec![0.0];
        model.jnt_damping = vec![0.0];
        model.jnt_solref = vec![[0.02, 1.0]];
        model.jnt_solimp = vec![[0.9, 0.95, 0.001, 0.5, 2.0]];
        model.jnt_name = vec![Some("slide".to_string())];
        model.jnt_margin = vec![0.0];

        model.dof_body = vec![1];
        model.dof_jnt = vec![0];
        model.dof_parent = vec![None];
        model.dof_armature = vec![0.0];
        model.dof_damping = vec![0.0];
        model.dof_frictionloss = vec![0.0];

        model.nu = 1;
        model.na = 0;
        model.actuator_trntype = vec![ActuatorTransmission::Joint];
        model.actuator_dyntype = vec![ActuatorDynamics::None];
        model.actuator_trnid = vec![[0, usize::MAX]];
        model.actuator_gear = vec![[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        model.actuator_ctrllimited = vec![false];
        model.actuator_ctrlrange = vec![(0.0, 0.0)];
        model.actuator_forcelimited = vec![false];
        model.actuator_forcerange = vec![(0.0, 0.0)];
        model.actuator_name = vec![Some("motor".to_string())];
        model.actuator_act_adr = vec![None];
        model.actuator_act_num = vec![0];
        model.actuator_gaintype = vec![GainType::Fixed];
        model.actuator_biastype = vec![BiasType::None];
        model.actuator_dynprm = vec![[0.0; 10]];
        model.actuator_gainprm = vec![{
            let mut gp = [0.0; 9];
            gp[0] = 1.0;
            gp
        }];
        model.actuator_biasprm = vec![[0.0; 9]];
        model.actuator_lengthrange = vec![(0.0, 0.0)];
        model.actuator_acc0 = vec![0.0];
        model.actuator_actlimited = vec![false];
        model.actuator_actrange = vec![(0.0, 0.0)];
        model.actuator_actearly = vec![false];

        model.qpos0 = DVector::zeros(1);
        model.timestep = 0.001;

        model.body_ancestor_joints = vec![vec![]; 2];
        model.body_ancestor_mask = vec![vec![]; 2];
        model.compute_ancestors();
        model.compute_implicit_params();
        model.compute_dof_patterns();

        model.compute_actuator_params();

        // A motor's range is computed under mode=All only.
        let opt = LengthRangeOpt {
            mode: LengthRangeMode::All,
            useexisting: false,
            ..LengthRangeOpt::default()
        };
        model.set_length_range(&opt).expect("the run converges");

        let (lo, hi) = model.actuator_lengthrange[0];

        // The simulation should find range close to joint limits (-1, 1) * gear(1).
        // With 10s of simulation, velocity damping, and
        // joint limit constraints, the body converges to within a few percent of
        // the limits. Tolerance of 0.1 (10%) is conservative but catches real
        // regressions — a broken simulation would produce (0, 0) or wildly wrong values.
        assert!(
            lo < -0.9,
            "LR simulation lo should be near -1.0, got {}",
            lo
        );
        assert!(hi > 0.9, "LR simulation hi should be near 1.0, got {}", hi);
    }

    // ---- Hill muscle tests: F0 auto-computation, length-range, force ----

    /// Build a single-hinge model with a HillMuscle actuator.
    fn build_hill_model(
        f0: f64,
        opt_len: f64,
        slack_len: f64,
        vmax: f64,
        pennation: f64,
        stiffness: f64,
        gear: f64,
    ) -> Model {
        let mut model = Model::empty();

        model.nbody = 2;
        model.body_parent = vec![0, 0];
        model.body_rootid = vec![0, 1];
        model.body_jnt_adr = vec![None, Some(0)];
        model.body_jnt_num = vec![0, 1];
        model.body_dof_adr = vec![None, Some(0)];
        model.body_dof_num = vec![0, 1];
        model.body_geom_adr = vec![None, None];
        model.body_geom_num = vec![0, 0];
        model.body_pos = vec![Vector3::zeros(), Vector3::zeros()];
        model.body_quat = vec![UnitQuaternion::identity(); 2];
        model.body_ipos = vec![Vector3::zeros(); 2];
        model.body_iquat = vec![UnitQuaternion::identity(); 2];
        model.body_mass = vec![0.0, 1.0];
        model.body_inertia = vec![Vector3::zeros(), Vector3::new(0.1, 0.1, 0.1)];
        model.body_name = vec![Some("world".to_string()), Some("arm".to_string())];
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
        model.jnt_limited = vec![true];
        model.jnt_range = vec![(-0.5, 0.5)];
        model.jnt_stiffness = vec![0.0];
        model.jnt_springref = vec![0.0];
        model.qpos_spring = vec![0.0];
        model.jnt_damping = vec![0.0];
        model.jnt_solref = vec![[0.02, 1.0]];
        model.jnt_solimp = vec![[0.9, 0.95, 0.001, 0.5, 2.0]];
        model.jnt_name = vec![Some("hinge".to_string())];
        model.jnt_margin = vec![0.0];

        model.dof_body = vec![1];
        model.dof_jnt = vec![0];
        model.dof_parent = vec![None];
        model.dof_armature = vec![0.0];
        model.dof_damping = vec![0.0];
        model.dof_frictionloss = vec![0.0];

        // HillMuscle actuator
        model.nu = 1;
        model.na = 1;
        model.actuator_trntype = vec![ActuatorTransmission::Joint];
        model.actuator_dyntype = vec![ActuatorDynamics::HillMuscle];
        model.actuator_trnid = vec![[0, usize::MAX]];
        model.actuator_gear = vec![[gear, 0.0, 0.0, 0.0, 0.0, 0.0]];
        model.actuator_ctrllimited = vec![false];
        model.actuator_ctrlrange = vec![(0.0, 0.0)];
        model.actuator_forcelimited = vec![false];
        model.actuator_forcerange = vec![(0.0, 0.0)];
        model.actuator_name = vec![Some("hill".to_string())];
        model.actuator_act_adr = vec![Some(0)];
        model.actuator_act_num = vec![1];
        model.actuator_gaintype = vec![GainType::HillMuscle];
        model.actuator_biastype = vec![BiasType::HillMuscle];
        // dynprm: [tau_act, tau_deact, tausmooth, ...]
        model.actuator_dynprm = vec![[0.01, 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        // gainprm: [range_lo, range_hi, F0, scale, opt_len, slack_len, vmax, penn, stiff]
        model.actuator_gainprm = vec![[
            0.75, 1.05, f0, 200.0, opt_len, slack_len, vmax, pennation, stiffness,
        ]];
        model.actuator_biasprm = vec![[0.0; 9]];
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

    // ---- T3: Isometric at optimal length (AC3) ----
    #[test]
    fn test_hill_force_isometric_optimal() {
        let model = build_hill_model(
            1000.0, // F0
            0.10,   // optimal_fiber_length
            0.20,   // tendon_slack_length
            10.0,   // max_contraction_velocity
            0.0,    // pennation (0°)
            35.0,   // tendon_stiffness
            1.0,    // gear
        );
        let mut data = model.make_data();
        // Set actuator length = L_slack + L_opt = 0.30 (isometric at optimal)
        data.qpos[0] = 0.30; // joint = actuator_length / gear = 0.30
        data.actuator_length[0] = 0.30;
        data.actuator_velocity[0] = 0.0;
        data.act[0] = 1.0; // full activation
        data.ctrl[0] = 1.0;

        mj_fwd_actuation(&model, &mut data);

        // At optimal fiber length: FL(1.0)=1.0, FV(0)=1.0, cos(0)=1
        // gain = -1000 × 1 × 1 × 1 = -1000
        // bias = -1000 × FP(1.0) × 1 = 0 (FP=0 at norm_len=1)
        // force = -1000 × 1.0 + 0 = -1000
        assert!(
            (data.actuator_force[0] - (-1000.0)).abs() < 1e-8,
            "force at optimal length = {}, expected -1000",
            data.actuator_force[0]
        );
    }

    // ---- T4: Pennation angle effect (AC4) ----
    #[test]
    fn test_hill_force_pennation() {
        let pennation = 0.349_066; // 20° in radians
        let model = build_hill_model(1000.0, 0.10, 0.20, 10.0, pennation, 35.0, 1.0);
        let mut data = model.make_data();
        // Need to set actuator_length so fiber_length = L_opt
        // fiber_length = (mt_length - slack_len) / cos(α)
        // L_opt = (mt_length - 0.20) / cos(20°)
        // mt_length = L_opt × cos(20°) + 0.20
        let cos_penn = pennation.cos();
        let mt_length = 0.10 * cos_penn + 0.20;
        data.qpos[0] = mt_length;
        data.actuator_length[0] = mt_length;
        data.actuator_velocity[0] = 0.0;
        data.act[0] = 1.0;
        data.ctrl[0] = 1.0;

        mj_fwd_actuation(&model, &mut data);

        // gain = -1000 × FL(1.0) × FV(0) × cos(20°) = -1000 × cos(20°)
        let expected_gain = -1000.0 * cos_penn;
        // bias = -1000 × FP(1.0) × cos(20°) = 0
        // force = gain × act + bias = gain × 1.0 + 0
        assert!(
            (data.actuator_force[0] - expected_gain).abs() < 1e-4,
            "force with 20° pennation = {}, expected {expected_gain}",
            data.actuator_force[0]
        );
    }

    // ---- T5: F0 auto-computation (AC5) ----
    #[test]
    fn test_hill_f0_auto_computation() {
        let model = build_hill_model(
            -1.0, // auto-compute F0
            0.10, 0.20, 10.0, 0.0, 35.0, 1.0,
        );
        // compute_actuator_params() ran during build_hill_model and left
        // the force as it was; it resolves to scale / acc0 = 200 / acc0.
        assert_eq!(model.actuator_gainprm[0][2], -1.0);
        assert_eq!(
            muscle_f0(&model.actuator_gainprm[0], model.actuator_acc0[0]),
            200.0 / model.actuator_acc0[0]
        );
    }

    /// A Hill muscle's force of -1 resolves at each call: its gain and its
    /// passive force equal, bit for bit, those of the same muscle with the
    /// resolved force written in, past the optimal fiber length (where the
    /// passive force is not 0).
    #[test]
    fn test_hill_force_resolves_auto_f0_at_each_call() {
        let auto = build_hill_model(-1.0, 0.10, 0.20, 10.0, 0.0, 35.0, 1.0);
        let mut explicit = auto.clone();
        explicit.actuator_gainprm[0][2] =
            muscle_f0(&auto.actuator_gainprm[0], auto.actuator_acc0[0]);
        let force = |model: &Model| {
            let mut data = model.make_data();
            let mt_length = 1.3 * 0.10 + 0.20;
            data.qpos[0] = mt_length;
            data.actuator_length[0] = mt_length;
            data.actuator_velocity[0] = 0.0;
            data.act[0] = 0.5;
            data.ctrl[0] = 0.5;
            mj_fwd_actuation(model, &mut data);
            data.actuator_force[0]
        };
        let mut no_passive = explicit.clone();
        no_passive.actuator_biastype[0] = BiasType::None;
        assert!(
            (force(&explicit) - force(&no_passive)).abs() > 0.0,
            "the passive force is 0"
        );
        assert_eq!(force(&auto), force(&explicit));
    }

    /// The actuator derivatives resolve a force of -1 at each call too: the
    /// velocity and position derivatives of a Hill muscle and of a muscle,
    /// off the optimal length and shortening, equal bit for bit those of the
    /// same actuator with the resolved force written in. A forward pass first
    /// builds the actuator's moment, which a reset leaves empty.
    #[test]
    fn test_muscle_derivatives_resolve_auto_f0_at_each_call() {
        use crate::derivatives::{mjd_actuator_pos, mjd_actuator_vel};
        let hill = build_hill_model(-1.0, 0.10, 0.20, 10.0, 0.0, 35.0, 1.0);
        let muscle = build_muscle_model_joint(1.0);
        for (name, auto, length, velocity) in [
            ("hill", &hill, 0.20 + 0.9 * 0.10, -0.1 * 0.10 * 10.0),
            (
                "muscle",
                &muscle,
                {
                    let lr = muscle.actuator_lengthrange[0];
                    lr.0 + 0.4 * (lr.1 - lr.0)
                },
                -0.05,
            ),
        ] {
            let f0 = muscle_f0(&auto.actuator_gainprm[0], auto.actuator_acc0[0]);
            let mut explicit = auto.clone();
            explicit.actuator_gainprm[0][2] = f0;
            explicit.actuator_biasprm[0][2] = f0;
            let derivatives = |model: &Model| {
                let mut data = model.make_data();
                data.forward(model).expect("forward");
                data.actuator_length[0] = length;
                data.actuator_velocity[0] = velocity;
                data.act[0] = 0.5;
                data.ctrl[0] = 0.5;
                mjd_actuator_vel(model, &mut data);
                mjd_actuator_pos(model, &mut data);
                (data.qDeriv.clone(), data.qDeriv_pos.clone())
            };
            let (vel, pos) = derivatives(&explicit);
            assert!(
                vel[(0, 0)] != 0.0 && pos[(0, 0)] != 0.0,
                "{name}: {vel} {pos}"
            );
            assert_eq!(derivatives(auto), (vel, pos), "{name}");
        }
    }

    // ---- T6: Dynamics dispatch equivalence (AC6) ----
    #[test]
    fn test_hill_dynamics_matches_muscle() {
        // Build model with two actuators: one Muscle, one HillMuscle
        let mut model = build_hill_model(1000.0, 0.10, 0.20, 10.0, 0.0, 35.0, 1.0);

        // Add a second (Muscle) actuator on the same joint
        model.nu = 2;
        model.na = 2;
        model.actuator_trntype.push(ActuatorTransmission::Joint);
        model.actuator_dyntype.push(ActuatorDynamics::Muscle);
        model.actuator_trnid.push([0, usize::MAX]);
        model.actuator_gear.push([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        model.actuator_ctrllimited.push(false);
        model.actuator_ctrlrange.push((0.0, 0.0));
        model.actuator_forcelimited.push(false);
        model.actuator_forcerange.push((0.0, 0.0));
        model.actuator_name.push(Some("muscle_ref".to_string()));
        model.actuator_act_adr.push(Some(1));
        model.actuator_act_num.push(1);
        model.actuator_gaintype.push(GainType::Muscle);
        model.actuator_biastype.push(BiasType::Muscle);
        model
            .actuator_dynprm
            .push([0.01, 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        model
            .actuator_gainprm
            .push([0.75, 1.05, 1000.0, 200.0, 0.5, 1.6, 1.5, 1.3, 1.2]);
        model
            .actuator_biasprm
            .push([0.75, 1.05, 1000.0, 200.0, 0.5, 1.6, 1.5, 1.3, 1.2]);
        model.actuator_lengthrange.push((0.0, 0.0));
        model.actuator_acc0.push(0.0);
        model.actuator_actlimited.push(true);
        model.actuator_actrange.push((0.0, 1.0));
        model.actuator_actearly.push(false);

        let mut data = model.make_data();
        data.ctrl[0] = 0.8;
        data.ctrl[1] = 0.8;
        data.act[0] = 0.3;
        data.act[1] = 0.3;
        data.actuator_length[0] = 0.30;
        data.actuator_length[1] = 0.30;

        mj_fwd_actuation(&model, &mut data);

        // act_dot should be identical (same activation dynamics function)
        assert_eq!(
            data.act_dot[0], data.act_dot[1],
            "HillMuscle act_dot ({}) should equal Muscle act_dot ({})",
            data.act_dot[0], data.act_dot[1]
        );
    }

    // ---- T7: Actearly interaction (AC7) ----
    #[test]
    fn test_hill_actearly() {
        let mut model = build_hill_model(1000.0, 0.10, 0.20, 10.0, 0.0, 35.0, 1.0);
        model.actuator_actearly[0] = true;

        let mut data = model.make_data();
        data.ctrl[0] = 1.0;
        data.act[0] = 0.0; // start at zero activation
        data.actuator_length[0] = 0.30;
        data.actuator_velocity[0] = 0.0;

        mj_fwd_actuation(&model, &mut data);

        // With actearly=true and ctrl=1.0, act=0.0, the predicted next-step
        // activation should be > 0, leading to nonzero force.
        assert!(
            data.actuator_force[0].abs() > 0.0,
            "force should be nonzero with actearly=true, got {}",
            data.actuator_force[0]
        );
    }

    // ---- T12: Length-range mode filtering (AC14) ----
    #[test]
    fn test_hill_lengthrange_mode_filter() {
        // MuJoCo's filter takes a gain or bias type of `Muscle` as a muscle
        // (`engine_setconst.c:1152-1162`): a HillMuscle on a limited hinge is
        // left out under mode=Muscle and computed under mode=All.
        let mut model = build_hill_model(1000.0, 0.10, 0.20, 10.0, 0.0, 35.0, 1.0);
        assert_eq!(model.actuator_lengthrange[0], (0.0, 0.0));

        let muscle = LengthRangeOpt {
            mode: LengthRangeMode::Muscle,
            useexisting: false,
            ..LengthRangeOpt::default()
        };
        model.set_length_range(&muscle).expect("nothing to compute");
        assert_eq!(model.actuator_lengthrange[0], (0.0, 0.0));

        let all = LengthRangeOpt {
            mode: LengthRangeMode::All,
            ..muscle.clone()
        };
        model.set_length_range(&all).expect("the run converges");
        let (lo, hi) = model.actuator_lengthrange[0];
        assert!(
            lo < hi,
            "mode=All computes the HillMuscle's range: ({lo}, {hi})"
        );

        model.actuator_lengthrange[0] = (0.0, 0.0);
        let none = LengthRangeOpt {
            mode: LengthRangeMode::None,
            ..muscle
        };
        model.set_length_range(&none).expect("nothing to compute");
        assert_eq!(model.actuator_lengthrange[0], (0.0, 0.0));
    }

    /// A step of the run that resets the state (an acceleration past
    /// `MAX_VAL`, `mj_check_acc`'s reset) refuses the run as unstable, where
    /// MuJoCo restarts the side from `qpos0` and, each step resetting, never
    /// returns (registry `D-LENGTHRANGE-RESET`; measured on MuJoCo 3.5.0 with a
    /// muscle on a limited hinge under `<lengthrange accel="1e12"/>`, killed
    /// at 120 s).
    #[test]
    fn a_step_of_the_run_that_resets_is_unstable() {
        let mut model = build_muscle_model_joint(1.0);
        let opt = LengthRangeOpt {
            useexisting: false,
            accel: 1e12,
            ..LengthRangeOpt::default()
        };
        assert_eq!(
            model.set_length_range(&opt),
            Err(LengthRangeError::Unstable { actuator: 0 })
        );
    }

    /// Under `uselimit` a limited joint's range is copied as written, not
    /// scaled by the gear, as MuJoCo's `mj_setLengthRange` copies it.
    #[test]
    fn uselimit_copies_the_joint_range_as_written() {
        let mut model = build_muscle_model_joint(2.0);
        let opt = LengthRangeOpt {
            useexisting: false,
            uselimit: true,
            ..LengthRangeOpt::default()
        };
        model.set_length_range(&opt).expect("copied");
        assert_eq!(model.actuator_lengthrange[0], (-1.0, 1.0));
    }

    /// A zero timestep, the model's where the run's is not positive, leaves
    /// the time at 0: MuJoCo's "Unstable".
    #[test]
    fn a_zero_timestep_is_unstable() {
        let mut model = build_muscle_model_joint(1.0);
        model.timestep = 0.0;
        let opt = LengthRangeOpt {
            useexisting: false,
            timestep: 0.0,
            ..LengthRangeOpt::default()
        };
        assert_eq!(
            model.set_length_range(&opt),
            Err(LengthRangeError::Unstable { actuator: 0 })
        );
    }

    /// An infinite `inttotal` refuses the run it would take (it never ends,
    /// MuJoCo's too), and is not read where no actuator runs.
    #[test]
    fn an_infinite_inttotal_is_refused_where_a_run_needs_it() {
        let mut model = build_muscle_model_joint(1.0);
        let opt = LengthRangeOpt {
            useexisting: false,
            inttotal: f64::INFINITY,
            ..LengthRangeOpt::default()
        };
        assert_eq!(
            model.set_length_range(&opt),
            Err(LengthRangeError::InfiniteInttotal { actuator: 0 })
        );
        assert_eq!(
            LengthRangeError::InfiniteInttotal { actuator: 0 }.to_string(),
            "Lengthrange simulation in actuator 0 never ends: inttotal is infinite"
        );
        let none = LengthRangeOpt {
            mode: LengthRangeMode::None,
            ..opt
        };
        assert_eq!(model.set_length_range(&none), Ok(()));
    }

    /// A run timestep that is not positive, a NaN's among them, is the
    /// model's, as MuJoCo's compiler takes it (`user_model.cc:2413-2415`).
    #[test]
    fn a_nan_run_timestep_is_the_models() {
        let run = |timestep: f64| {
            let mut model = build_muscle_model_joint(1.0);
            let opt = LengthRangeOpt {
                useexisting: false,
                timestep,
                ..LengthRangeOpt::default()
            };
            model.set_length_range(&opt).expect("the run converges");
            let (lo, hi) = model.actuator_lengthrange[0];
            (lo.to_bits(), hi.to_bits())
        };
        assert_eq!(run(f64::NAN), run(0.0));
        assert_ne!(run(0.0), run(0.01));
    }

    // ---- T13: Zero lengthrange (AC15) ----
    #[test]
    fn test_hill_zero_lengthrange() {
        let model = build_hill_model(1000.0, 0.10, 0.20, 10.0, 0.0, 35.0, 1.0);
        // lengthrange is (0,0) or whatever compute_actuator_params set it to.
        // HillMuscle uses fiber_length/optimal_fiber_length, not MuJoCo's L0 normalization.
        let mut data = model.make_data();
        data.actuator_length[0] = 0.30;
        data.actuator_velocity[0] = 0.0;
        data.act[0] = 1.0;
        data.ctrl[0] = 1.0;

        mj_fwd_actuation(&model, &mut data);

        assert!(
            data.actuator_force[0].is_finite(),
            "force should be finite with zero lengthrange, got {}",
            data.actuator_force[0]
        );
        // Should match isometric optimal force
        assert!(
            (data.actuator_force[0] - (-1000.0)).abs() < 1e-8,
            "force = {}, expected -1000",
            data.actuator_force[0]
        );
    }
}
