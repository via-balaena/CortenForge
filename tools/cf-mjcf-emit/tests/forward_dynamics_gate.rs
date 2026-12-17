//! G3-PR2b: the muscle-driven twin's FORWARD DYNAMICS (activations → joint
//! ACCELERATION) matches OpenSim's `Manager` forward dynamics — the end-to-end
//! "activations → motion" check that closes the G3 loop.
//!
//! Apples-to-apples with `gen_forward_dynamics.py`: reduced 5-DOF right leg, GRAVITY
//! OFF (isolate muscle→accel), rigid tendon, activations set directly. The emit now
//! ships the **real gait2392 segment inertias** (femur/tibia direct, talus = the
//! locked-foot composite), so the gate validates the SHIPPED twin's forward dynamics
//! end-to-end — solver + coupled-knee equality constraint + Millard force AND
//! anthropometry — with NO injected mass matrix (it used to inject; now it cross-
//! checks that the emitted inertias equal the oracle's instead). The slides are posed
//! ON the constraint manifold (`poly(knee)`), and only the 4 right-leg muscles apply
//! force.
//!
//! **GATE:** at the functional-ROM sample angles (knee −0.3/−0.55/−0.8 rad ≈
//! 17°/31°/46°), the full-activation knee acceleration matches OpenSim within 8% —
//! possible because G3-PR2b stiffened the coupled-knee equality impedance enough to
//! couple the heavy shank+foot-bearing tibia slides at the ACCELERATION level (a
//! too-soft constraint left the knee's effective inertia wrong and the udot ~2.4×
//! too high). The 8% budget leaves headroom over the ~2.6% actual match (for
//! cross-platform float/solver variance) while staying well below the
//! geometry-limited deep-flexion residual. **REPORTED:** deep flexion + per-muscle, where the
//! residual is the emit's dropped-conditional via-point GEOMETRY (semimem extension,
//! quad deep-flexion — the same limit PR1 documented for the static moment arm), not
//! a dynamics error.

use cf_mjcf_emit::emit;
use cf_osim::parse_leg_chain;
use mujoco::types::MJ_NEQDATA;
use mujoco::{EqualityType, MjData, MjModel};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use serde_json::Value;
use sim_bridge::{
    actuator_id, attach_millard_muscle_from_gainprm, attach_millard_muscles_from_gainprm, body_id,
    body_inertia, body_ipos, body_iquat, dim, forward_checked, joint_id, load_xml,
};
use std::collections::HashMap;

fn asset(name: &str) -> String {
    format!(
        "{}/../../sim/L0/tests/assets/opensim_gait2392/{name}",
        env!("CARGO_MANIFEST_DIR")
    )
}

fn poly(coef: &[f64], q: f64) -> f64 {
    let mut p = coef[coef.len() - 1];
    for k in (0..coef.len() - 1).rev() {
        p = p * q + coef[k];
    }
    p
}

fn v3(a: &Value) -> Vector3<f64> {
    let v = a.as_array().unwrap();
    Vector3::new(
        v[0].as_f64().unwrap(),
        v[1].as_f64().unwrap(),
        v[2].as_f64().unwrap(),
    )
}

#[test]
fn forward_dynamics_matches_opensim() {
    let template = parse_leg_chain(&std::fs::read_to_string(asset("gait2392.osim")).unwrap());
    let emitted = emit(&template);
    let mut base_model = load_xml(&emitted.mjcf).expect("twin loads");
    let d: Value = serde_json::from_str(
        &std::fs::read_to_string(asset("forward_dynamics_opensim.json")).unwrap(),
    )
    .unwrap();

    // Match OpenSim's gravity-off setup. The segment inertias are NO LONGER injected:
    // the emit now ships the real gait2392 anthropometric inertias (femur/tibia direct,
    // talus = the locked-foot composite — `cf_osim::parse_leg_chain`), so the twin
    // carries its own mass matrix. This gate now validates the SHIPPED twin's forward
    // dynamics end-to-end, anthropometry included — the injection it used to need is
    // gone. (Cross-check that the emitted inertias match the oracle's: below.)
    base_model.opt.gravity = [0.0, 0.0, 0.0];
    let mut model = base_model.clone();
    attach_millard_muscles_from_gainprm(&mut model, &emitted.muscles);

    // The emitted twin's segment inertias must equal the gait2392 values the OpenSim
    // oracle was computed with — otherwise the udot match below would be a coincidence
    // of two different mass matrices. femur/tibia compare to the direct body inertia;
    // talus to the locked-foot composite. (Loaded as principal diag + iquat; compare
    // in the body frame via the inertia matrix R·diag·Rᵀ to stay representation-agnostic.)
    for (name, iner) in d["inertias"].as_object().unwrap() {
        let b = body_id(&model, name)
            .unwrap_or_else(|| panic!("oracle inertia body '{name}' is not in the emitted twin"));
        assert!(
            (model.body_mass[b] - iner["mass"].as_f64().unwrap()).abs() < 1e-6,
            "emitted {name} mass {} != oracle {}",
            model.body_mass[b],
            iner["mass"]
        );
        assert!(
            (body_ipos(&model, b) - v3(&iner["com"])).norm() < 1e-6,
            "emitted {name} CoM != oracle"
        );
        // Reconstruct the inertia tensor in the body frame (R·diag·Rᵀ) on both sides:
        // the principal diag + iquat are eigendecomposition-order/sign ambiguous, the
        // full tensor is not.
        let r = body_iquat(&model, b).to_rotation_matrix();
        let got = r.matrix()
            * nalgebra::Matrix3::from_diagonal(&body_inertia(&model, b))
            * r.matrix().transpose();
        let oq = iner["iquat"].as_array().unwrap();
        let orq = UnitQuaternion::from_quaternion(Quaternion::new(
            oq[0].as_f64().unwrap(),
            oq[1].as_f64().unwrap(),
            oq[2].as_f64().unwrap(),
            oq[3].as_f64().unwrap(),
        ))
        .to_rotation_matrix();
        let want = orq.matrix()
            * nalgebra::Matrix3::from_diagonal(&v3(&iner["idiag"]))
            * orq.matrix().transpose();
        // Tolerance is loose for two distinct reasons: the femur/tibia `idiag` in the
        // JSON are 6-decimal-rounded (~3e-7 vs the full-precision .osim parse), and the
        // talus composite differs from the JSON's (full-precision) numpy composite at
        // the f64 level (~1e-8, a composition-order gap — not rounding).
        let diff = (got - want).abs();
        assert!(
            diff.iter().all(|v| v.is_finite()),
            "emitted {name} inertia tensor has non-finite entry: {got:?}"
        );
        assert!(diff.max() < 1e-5, "emitted {name} inertia tensor != oracle");
    }

    let adr: HashMap<String, usize> = emitted
        .driven
        .iter()
        .map(|j| {
            let jid = joint_id(&model, &j.joint).unwrap();
            (
                j.joint.clone(),
                usize::try_from(model.jnt_qposadr[jid]).unwrap(),
            )
        })
        .collect();
    let knee_dof = {
        let jid = joint_id(&model, "knee_angle_r").unwrap();
        usize::try_from(model.jnt_dofadr[jid]).unwrap()
    };
    // Coupled slides (slide qpos adr, knee qpos adr, polycoef) — to pose on-manifold.
    let njnt_i32 = i32::try_from(model.njnt).unwrap();
    let couplings: Vec<(usize, usize, [f64; 11])> = (0..dim(model.neq))
        .filter(|&e| {
            model.eq_type[e] == EqualityType::Joint as i32
                && model.eq_obj2id[e] >= 0
                && model.eq_obj2id[e] < njnt_i32
        })
        .map(|e| {
            let j1 = usize::try_from(model.eq_obj1id[e]).unwrap();
            let j2 = usize::try_from(model.eq_obj2id[e]).unwrap();
            let mut coef = [0.0_f64; 11];
            let base = MJ_NEQDATA * e;
            coef.copy_from_slice(&model.eq_data[base..base + 11]);
            (
                usize::try_from(model.jnt_qposadr[j1]).unwrap(),
                usize::try_from(model.jnt_qposadr[j2]).unwrap(),
                coef,
            )
        })
        .collect();
    let act_adr = |m: &str| {
        let aid = actuator_id(&model, m).unwrap();
        usize::try_from(model.actuator_actadr[aid]).expect("a muscle has an activation")
    };
    let muscles: Vec<String> = d["muscles"]
        .as_array()
        .unwrap()
        .iter()
        .map(|m| m.as_str().unwrap().to_string())
        .collect();

    // Pose at `knee` on the constraint manifold and set the given activations.
    let pose = |model: &MjModel, knee: f64, acts: &[(&str, f64)]| {
        let mut data = MjData::new(model);
        let coords = HashMap::from([("knee_angle_r".to_string(), knee)]);
        for (joint, val) in emitted.qpos_targets(&coords) {
            data.qpos[adr[&joint]] = val;
        }
        for &(s, k, c) in &couplings {
            data.qpos[s] = poly(&c, data.qpos[k]);
        }
        for &(m, a) in acts {
            data.act[act_adr(m)] = a;
        }
        forward_checked(model, &mut data).expect("forward");
        data
    };

    println!(
        "\n===== muscle-driven twin FORWARD DYNAMICS vs {} =====",
        d["source"].as_str().unwrap()
    );
    let mut worst_func = 0.0_f64;
    let mut worst_deep = 0.0_f64;
    for case in d["cases"].as_array().unwrap() {
        let knee = case["knee_rad"].as_f64().unwrap();
        let os_full = case["full_activation_knee_udot"].as_f64().unwrap();
        let all: Vec<(&str, f64)> = muscles.iter().map(|m| (m.as_str(), 1.0)).collect();
        let twin_full = pose(&model, knee, &all).qacc[knee_dof];
        let rel = (twin_full - os_full).abs() / os_full.abs();
        assert!(
            rel.is_finite(),
            "non-finite rel accel error at knee={knee}: twin={twin_full}, os={os_full}"
        );
        if knee.abs() <= 1.0 {
            worst_func = worst_func.max(rel);
        } else {
            worst_deep = worst_deep.max(rel);
        }
        // Per-muscle (reported): attach Millard plugin only to this muscle;
        // unattached actuators have gainprm[0] = 0 so they exert zero force.
        let mut solo = String::new();
        for m in &muscles {
            let os = case["solo_knee_udot"][m].as_f64().unwrap();
            let mut m_only = base_model.clone();
            let aid = actuator_id(&m_only, m).unwrap();
            attach_millard_muscle_from_gainprm(&mut m_only, aid).expect("attach solo muscle");
            let twin = pose(&m_only, knee, &[(m, 1.0)]).qacc[knee_dof];
            solo.push_str(&format!(" {}:{:+.0}/{:+.0}", &m[..4], twin, os));
        }
        println!(
            "  knee={knee:+.2}  full_act twin {twin_full:+.1} vs OS {os_full:+.1}  ({:.1}%)  solo[twin/OS]{solo}",
            rel * 100.0
        );
    }
    println!(
        "  GATE functional-ROM worst {:.1}%   (deep-flexion {:.1}% + per-muscle = the emit's \
         dropped-conditional via-point geometry, reported)\n",
        worst_func * 100.0,
        worst_deep * 100.0
    );

    // 8% budget: headroom over the ~2.6% actual match (cross-platform float/solver
    // variance), well under the geometry-limited deep-flexion residual (~14.3%).
    assert!(
        worst_func < 0.08,
        "functional-ROM forward-dynamics knee acceleration vs OpenSim worst {:.1}% exceeds 8%",
        worst_func * 100.0
    );
}
