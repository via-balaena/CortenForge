//! A joint's and a tendon's actuator force limit (`actuatorfrclimited`,
//! `actuatorfrcrange`), as MuJoCo 3.5.0's `mj_fwdActuation` applies it: the
//! forces of the actuators acting through a limited tendon scaled so their
//! sum lies in its range, before each actuator's own force range
//! (`engine_forward.c:508-541`); each limited joint's first dof's
//! `qfrc_actuator` clipped to its range after the gravity compensation
//! (`:548-566`). Each force comes from an actuator's affine bias (its gain
//! 0), so both engines see it at a control of 0; each value is MuJoCo's
//! `actuator_force` and `qfrc_actuator` after a forward pass on the same
//! document (measured 2026-12-01). Which pairs are limited, and the faults of
//! a pair, are `limits.rs`'s.

#![allow(clippy::expect_used, clippy::unreadable_literal)]

use sim_mjcf::load_model;

/// `(case, document, MuJoCo's actuator_force, MuJoCo's qfrc_actuator)`.
const CASES: &[(&str, &str, &[f64], &[f64])] = &[
    (
        "joint_over",
        // a joint's force over its range: clipped to the upper bound
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="5 0 0" /></actuator></mujoco>"#,
        &[5.0],
        &[1.0],
    ),
    (
        "joint_under",
        // under it: the lower bound
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="-5 0 0" /></actuator></mujoco>"#,
        &[-5.0],
        &[-1.0],
    ),
    (
        "joint_inside",
        // inside it: kept
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0.5 0 0" /></actuator></mujoco>"#,
        &[0.5],
        &[0.5],
    ),
    (
        "range_excludes_zero_other_actuator",
        // a range above 0 on a joint no actuator drives, beside one that does: its bound
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="1 2"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><actuator><general joint="j2" gainprm="0" biastype="affine" biasprm="0.3 0 0" /></actuator></mujoco>"#,
        &[0.3],
        &[1.0, 0.3],
    ),
    (
        "range_excludes_zero_no_actuator",
        // the same with no actuator: none, the actuation not run
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="1 2"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody></mujoco>"#,
        &[],
        &[0.0],
    ),
    (
        "actuation_disabled",
        // actuation disabled: none
        r#"<mujoco><option><flag actuation="disable"/></option><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="5 0 0" /></actuator></mujoco>"#,
        &[0.0],
        &[0.0],
    ),
    (
        "gravcomp_clamped",
        // the gravity compensation routed to the joint, then clipped
        r#"<mujoco><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true" actuatorfrcrange="-0.5 0.5"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0 0 0" /></actuator></mujoco>"#,
        &[0.0],
        &[-0.5],
    ),
    (
        "gravcomp_no_actuator_limited",
        // a limited joint's gravity compensation with no actuator: none
        r#"<mujoco><worldbody><body pos="0 0 1" gravcomp="1"><joint name="j" type="hinge" axis="0 1 0" actuatorgravcomp="true" actuatorfrcrange="-0.5 0.5"/><geom size="0.1" pos="0.3 0 0" mass="2"/></body></worldbody></mujoco>"#,
        &[],
        &[0.0],
    ),
    (
        "tendon_scaled",
        // a tendon's actuators summing over its range: each scaled by the bound over the sum
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /></actuator></mujoco>"#,
        &[0.75, 0.25],
        &[1.0, 0.5],
    ),
    (
        "tendon_total_zero",
        // summing to 0: kept
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="-1 0 0" /></actuator></mujoco>"#,
        &[1.0, -1.0],
        &[0.0, 0.0],
    ),
    (
        "tendon_then_forcerange",
        // scaled before each actuator's own force range
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" forcerange="-0.5 0.5"/><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /></actuator></mujoco>"#,
        &[0.5, 0.25],
        &[0.75, 0.375],
    ),
    (
        "tendon_inside",
        // summing inside the range: kept
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="0.3 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="0.2 0 0" /></actuator></mujoco>"#,
        &[0.3, 0.2],
        &[0.5, 0.25],
    ),
    (
        "tendon_under",
        // summing under it: scaled by the lower bound over the sum
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="-3 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /></actuator></mujoco>"#,
        &[-1.5, 0.5],
        &[-1.0, -0.5],
    ),
    (
        "spatial_tendon",
        // a spatial tendon's actuator
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/><site name="s1" pos="0.1 0 0"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0"/><geom size="0.1"/><site name="s2" pos="0.1 0 -0.2"/></body></body></worldbody><tendon><spatial name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><site site="s1"/><site site="s2"/></spatial></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="4 0 0" /></actuator></mujoco>"#,
        &[1.0],
        &[0.0, 0.1],
    ),
    (
        "slide",
        // a slide joint
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="slide" axis="1 0 0" actuatorfrcrange="-2 2"/><geom size="0.1"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="7 0 0" /></actuator></mujoco>"#,
        &[7.0],
        &[2.0],
    ),
    (
        "joint_limit_via_tendon",
        // a limited joint driven through an unlimited tendon
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" ><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="4 0 0" /></actuator></mujoco>"#,
        &[4.0],
        &[1.0, 2.0],
    ),
    (
        "class",
        // a class's range
        r#"<mujoco><default><default class="k"><joint actuatorfrcrange="-0.25 0.25"/></default></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" class="k"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="5 0 0" /></actuator></mujoco>"#,
        &[5.0],
        &[0.25],
    ),
    (
        "gear",
        // an actuator's gear: the joint force clipped, not the actuator's
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0.8 0 0" gear="2"/></actuator></mujoco>"#,
        &[0.8],
        &[1.0],
    ),
    (
        "two_actuators_one_joint",
        // two actuators on one joint: their sum clipped
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0.8 0 0" /><general joint="j" gainprm="0" biastype="affine" biasprm="0.7 0 0" /></actuator></mujoco>"#,
        &[0.8, 0.7],
        &[1.0],
    ),
    (
        "site_transmission",
        // a site transmission's force on a limited joint
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-0.1 0.1"/><joint name="j2" type="hinge" axis="1 0 0"/><geom size="0.1" pos="0 0 -0.3"/><site name="s" pos="0 0 -0.3"/></body></worldbody><actuator><general site="s" gainprm="0" biastype="affine" biasprm="3 0 0" gear="1 0 0 0 0 0"/></actuator></mujoco>"#,
        &[3.0],
        &[-0.1, 0.0],
    ),
    (
        "tendon_and_joint_both",
        // a limited tendon's scaled force and a joint actuator's on a limited joint
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" /><general joint="j" gainprm="0" biastype="affine" biasprm="2 0 0" /></actuator></mujoco>"#,
        &[1.0, 2.0],
        &[1.0, 0.5],
    ),
    (
        "two_tendons",
        // two limited tendons, each scaled by its own range
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0" /><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed><fixed name="u" actuatorfrclimited="true" actuatorfrcrange="-2 2"><joint joint="j2" coef="1"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" /><general tendon="u" gainprm="0" biastype="affine" biasprm="3 0 0" /></actuator></mujoco>"#,
        &[1.0, 2.0],
        &[1.0, 2.5],
    ),
    (
        "autolimits_false_limited_true",
        // limited written true under autolimits="false"
        r#"<mujoco><compiler autolimits="false"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrclimited="true" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="5 0 0" /></actuator></mujoco>"#,
        &[5.0],
        &[1.0],
    ),
    (
        "implicitfast",
        // under implicitfast (one forward pass; its steps are the census's)
        r#"<mujoco><option integrator="implicitfast"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1" damping="0.1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="5 0 0" /></actuator></mujoco>"#,
        &[5.0],
        &[1.0],
    ),
    (
        "hinge_below_free_body",
        // a limited hinge below a free body: its dof (6), not its index (1), clipped
        r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom size="0.1"/><body pos="0 0 -0.3"><joint name="h" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.05" pos="0 0 -0.2"/></body></body></worldbody><actuator><general joint="h" gainprm="0" biastype="affine" biasprm="5 0 0" /></actuator></mujoco>"#,
        &[5.0],
        &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    ),
    (
        "joint_actuator_before_tendons",
        // a joint's actuator before a limited tendon's: the tendon's still scaled
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="0.5 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /></actuator></mujoco>"#,
        &[0.5, 0.75, 0.25],
        &[1.5, 0.5],
    ),
    (
        "limited_then_unlimited_tendon",
        // a limited tendon's actuators, then an unlimited one's: the first scaled, the last kept
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed><fixed name="u"><joint joint="j2" coef="1"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /><general tendon="u" gainprm="0" biastype="affine" biasprm="0.9 0 0" /></actuator></mujoco>"#,
        &[0.75, 0.25, 0.9],
        &[1.0, 1.4],
    ),
    (
        "tendon_gear",
        // a geared actuator on a limited tendon: the sum is of forces, not of gear times force
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" gear="2"/><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /></actuator></mujoco>"#,
        &[0.75, 0.25],
        &[1.75, 0.875],
    ),
    (
        "joint_clip_sleep_enabled",
        // with sleep enabled: the clip
        r#"<mujoco><option><flag sleep="enable"/></option><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="5 0 0" /></actuator></mujoco>"#,
        &[5.0],
        &[1.0],
    ),
    (
        "tendon_scaling_sleep_enabled",
        // with sleep enabled: the scaling
        r#"<mujoco><option><flag sleep="enable"/></option><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/><body pos="0 0 -0.5"><joint name="j2" type="hinge" axis="0 1 0"/><geom size="0.1" pos="0 0 -0.3"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/><joint joint="j2" coef="0.5"/></fixed></tendon><actuator><general tendon="t" gainprm="0" biastype="affine" biasprm="3 0 0" /><general tendon="t" gainprm="0" biastype="affine" biasprm="1 0 0" /></actuator></mujoco>"#,
        &[0.75, 0.25],
        &[1.0, 0.5],
    ),
    (
        "joint_clip_group_disabled",
        // an actuator group disabled: the other actuator's force clipped
        r#"<mujoco><option actuatorgroupdisable="1"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" actuatorfrcrange="-1 1"/><geom size="0.1" pos="0 0 -0.3"/></body></worldbody><actuator><general joint="j" gainprm="0" biastype="affine" biasprm="1.5 0 0" /><general joint="j" gainprm="0" biastype="affine" biasprm="0.7 0 0" group="1"/></actuator></mujoco>"#,
        &[1.5, 0.0],
        &[1.0],
    ),
];

/// Within 1e-12 of MuJoCo's, relative above 1; false for a `NaN`.
fn close(got: &[f64], want: &[f64]) -> bool {
    got.len() == want.len()
        && got
            .iter()
            .zip(want)
            .all(|(g, w)| (g - w).abs() <= 1e-12 * w.abs().max(1.0))
}

#[test]
fn each_actuator_force_is_mujocos() {
    let mut differ = Vec::new();
    for &(case, xml, force, qfrc) in CASES {
        let model = load_model(xml).expect(case);
        let mut data = model.make_data();
        data.forward(&model).expect(case);
        let got_force = data.actuator_force.clone();
        let got_qfrc: Vec<f64> = data.qfrc_actuator.iter().copied().collect();
        if !close(&got_force, force) || !close(&got_qfrc, qfrc) {
            differ.push(format!(
                "{case}: actuator_force {got_force:?} (MuJoCo {force:?}), qfrc_actuator {got_qfrc:?} (MuJoCo {qfrc:?})"
            ));
        }
    }
    assert!(differ.is_empty(), "{}", differ.join("\n"));
}

/// A limited joint beside a muscle's length range MuJoCo cannot compute: the
/// length range is named, as MuJoCo names it (the limit is not a refusal).
#[test]
fn a_limited_joint_beside_a_length_range_mujoco_cannot_compute_names_the_range() {
    let xml = r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody><actuator><muscle joint="j"/></actuator></mujoco>"#;
    let error = load_model(xml)
        .err()
        .map(|e| e.to_string())
        .unwrap_or_default();
    assert!(
        error.starts_with("Lengthrange computation did not converge in actuator 0:"),
        "{error}"
    );
}

/// A plugin's actuator on a limited tendon (`sim_core`'s plugin API; the MJCF
/// loader reads no `<actuator><plugin>`): MuJoCo sets the scaling's flag only
/// from an actuator its force pass computes (`engine_forward.c:409-411`),
/// which skips a plugin's, so a plugin's force alone is not scaled, and
/// beside a motor both are (MuJoCo 3.5.0 with `mujoco.pid`, kp 40, controls
/// 1 and 0.5: 40 alone; 0.2962962962962963 and 0.0037037037037037034 beside).
#[test]
fn a_plugins_actuator_on_a_limited_tendon_is_scaled_only_beside_another() {
    use sim_core::plugin::{Plugin, PluginCapabilities, PluginCapabilityBit, PluginStage};
    use std::sync::Arc;

    /// MuJoCo's `mujoco.pid` with only `kp`: `kp · (ctrl − length)`.
    struct Kp(f64);
    impl Plugin for Kp {
        fn name(&self) -> &'static str {
            "mujoco.pid"
        }
        fn capabilities(&self) -> PluginCapabilities {
            PluginCapabilityBit::Actuator.into()
        }
        fn compute(
            &self,
            model: &sim_core::Model,
            data: &mut sim_core::Data,
            instance: usize,
            _: PluginCapabilityBit,
        ) {
            for i in 0..model.nu {
                if model.actuator_plugin[i] == Some(instance) {
                    data.actuator_force[i] = self.0 * (data.ctrl[i] - data.actuator_length[i]);
                }
            }
        }
    }
    let run = |actuators: &str, ctrl: &[f64]| {
        let xml = format!(
            r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j1" type="hinge" axis="0 1 0"/><geom type="capsule" size="0.05" fromto="0 0 0 0.3 0 0" mass="1"/></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-0.3 0.3"><joint joint="j1" coef="1"/></fixed></tendon><actuator>{actuators}</actuator></mujoco>"#
        );
        let mut model = load_model(&xml).expect("loads");
        model.actuator_plugin[0] = Some(0);
        let plugin: Arc<dyn Plugin> = Arc::new(Kp(40.0));
        model.nplugin = 1;
        model.plugin_capabilities.push(plugin.capabilities());
        model.plugin_needstage.push(PluginStage::Acc);
        model.plugin_objects.push(plugin);
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(0);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        let mut data = model.make_data();
        data.ctrl.copy_from_slice(ctrl);
        data.forward(&model).expect("forward");
        data.actuator_force.clone()
    };
    let alone = run(r#"<motor tendon="t"/>"#, &[1.0]);
    assert!(close(&alone, &[40.0]), "alone: {alone:?}");
    let beside = run(r#"<motor tendon="t"/><motor tendon="t"/>"#, &[1.0, 0.5]);
    assert!(
        close(&beside, &[0.2962962962962963, 0.0037037037037037034]),
        "beside a motor: {beside:?}"
    );
}
