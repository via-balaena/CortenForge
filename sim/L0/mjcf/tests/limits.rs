//! A joint's and a tendon's `limited` and `range`, a tendon's
//! `springlength`, an actuator's control, force and activation limits, a
//! muscle's parameters, and the limit of a limit sensor's joint or tendon, as
//! MuJoCo 3.5.0 resolves and checks them (book L21, U01; ledger L1, L55, L69,
//! L272, L331, L349, L350; `builder/limits.rs`).
//!
//! Every document below was loaded by MuJoCo 3.5.0 on the census's unfused
//! oracle (2026-11-01): each refusal expects MuJoCo's words; each load,
//! MuJoCo's `jnt_limited` and `jnt_range`, or `tendon_limited`,
//! `tendon_range` and `tendon_lengthspring`, or an actuator's limited ranges,
//! bit for bit (an unlimited control or force range, which MuJoCo stores as
//! written, is unbounded here, and an unlimited activation range `0 0`; a
//! range is the written one, or, limited in degrees, times `pi/180`; a spring
//! length is the written one or the tendon's length at `qpos_spring`, a
//! written joint position times 1: no library call to differ between
//! platforms). An automatic range that does not increase, which MuJoCo
//! leaves unlimited, is refused (`D-AUTO-RANGE`), with the words of its
//! pair. A joint's and a tendon's actuator force (`actuatorfrclimited`,
//! `actuatorfrcrange`; measured 2026-11-30) is resolved and checked as
//! MuJoCo's, with its words, and each load gives MuJoCo's
//! `jnt_actfrclimited`, `jnt_actfrcrange`, `tendon_actfrclimited` and
//! `tendon_actfrcrange` (measured 2026-12-01).

// The values are MuJoCo's, printed to the last digit; some are fractions of pi.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::unreadable_literal,
    clippy::approx_constant
)]

use sim_mjcf::load_model;

/// What loading a document gives.
enum Expect {
    /// MuJoCo refuses it, with these words.
    Refused(&'static str),
    /// MuJoCo leaves the automatic range unlimited; refused (`D-AUTO-RANGE`)
    /// with these words.
    Automatic(&'static str),
    /// MuJoCo loads it with these joints.
    Joints {
        limited: &'static [bool],
        range: &'static [(f64, f64)],
    },
    /// MuJoCo loads it with these tendons.
    Tendons {
        limited: &'static [bool],
        range: &'static [(f64, f64)],
        lengthspring: &'static [[f64; 2]],
    },
    /// MuJoCo loads it with these joints' and tendons' actuator force limits,
    /// `(limited, range)` each, and its data is made.
    Forces {
        joints: &'static [(bool, (f64, f64))],
        tendons: &'static [(bool, (f64, f64))],
    },
    /// MuJoCo loads it with these actuators' ranges, `None` where unlimited.
    Actuators {
        ctrl: &'static [Option<(f64, f64)>],
        force: &'static [Option<(f64, f64)>],
        act: &'static [Option<(f64, f64)>],
    },
}

/// Each pair's bits, so that a comparison is exact.
fn bits(r: &[(f64, f64)]) -> Vec<(u64, u64)> {
    r.iter().map(|(a, b)| (a.to_bits(), b.to_bits())).collect()
}

/// `(name, document, expected)`, generated from the oracle's results.
const JOINTS: &[(&str, &str, Expect)] = &[
    (
        "j_ball_auto_0_60",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" range="0 60"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(0.0_f64, 1.0471975511965976_f64)],
        },
    ),
    (
        "j_ball_auto_0_m10",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" range="0 -10"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "j_ball_auto_0_m1_rad",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" range="0 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "j_ball_auto_45_0",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" range="45 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "j_ball_auto_zero",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" range="0 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
        },
    ),
    (
        "j_ball_true_0_m10",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" limited="true" range="0 -10"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(0.0_f64, -0.17453292519943295_f64)],
        },
    ),
    (
        "j_ball_true_45_0",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" limited="true" range="45 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be 0 in ball joint"),
    ),
    (
        "j_ball_true_neg_lower",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" limited="true" range="-10 30"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be 0 in ball joint"),
    ),
    (
        "j_ball_true_norange",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" limited="true"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(0.0_f64, 0.0_f64)],
        },
    ),
    (
        "j_ball_true_zero",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" limited="true" range="0 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(0.0_f64, 0.0_f64)],
        },
    ),
    (
        "j_class_backwards_true",
        r#"<mujoco><default><joint range="1 -1"/></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
    (
        "j_class_true_backwards",
        r#"<mujoco><default><joint limited="true"/></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="1 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
    (
        "j_free_auto_range",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="free" range="0 0.5"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.5_f64)],
        },
    ),
    (
        "j_free_backwards",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="free" range="1 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(1.0_f64, -1.0_f64)],
        },
    ),
    (
        "j_free_class_range",
        r#"<mujoco><default><joint range="0 0.5"/></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="free"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.5_f64)],
        },
    ),
    (
        "j_free_noauto_range",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="free" range="0 0.5"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.5_f64)],
        },
    ),
    (
        "j_free_true_range",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="free" limited="true" range="0 0.5"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.5_f64)],
        },
    ),
    (
        "j_hinge_auto_backwards",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="1 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "j_hinge_auto_deg",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-90 90"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(-1.5707963267948966_f64, 1.5707963267948966_f64)],
        },
    ),
    (
        "j_hinge_auto_equal",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "j_hinge_auto_rad",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(-1.0_f64, 1.0_f64)],
        },
    ),
    (
        "j_hinge_auto_zero",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="0 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
        },
    ),
    (
        "j_hinge_false_backwards",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="false" range="1 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(1.0_f64, -1.0_f64)],
        },
    ),
    (
        "j_hinge_false_range_deg",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="false" range="-90 90"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(-90.0_f64, 90.0_f64)],
        },
    ),
    (
        "j_hinge_none",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
        },
    ),
    (
        "j_hinge_true_backwards",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="1 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
    (
        "j_hinge_true_norange",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
    (
        "j_hinge_true_zero",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="0 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
    (
        "j_noauto_backwards",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="1 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused(
            "joint has `range` but not `limited`. set the autolimits=\"true\" compiler option, specify `limited` explicitly (\"true\" or \"false\"), or remove the `range` attribute.",
        ),
    ),
    (
        "j_noauto_false",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="false" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(-1.0_f64, 1.0_f64)],
        },
    ),
    (
        "j_noauto_range",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused(
            "joint has `range` but not `limited`. set the autolimits=\"true\" compiler option, specify `limited` explicitly (\"true\" or \"false\"), or remove the `range` attribute.",
        ),
    ),
    (
        "j_noauto_true",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(-0.017453292519943295_f64, 0.017453292519943295_f64)],
        },
    ),
    (
        "j_noauto_written_auto",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="auto" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused(
            "joint has `range` but not `limited`. set the autolimits=\"true\" compiler option, specify `limited` explicitly (\"true\" or \"false\"), or remove the `range` attribute.",
        ),
    ),
    (
        "j_noauto_zero",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="0 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Joints {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
        },
    ),
    (
        "j_slide_true_backwards",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="slide" axis="1 0 0" limited="true" range="1 -1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
    (
        "j_slide_true_norange",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="slide" axis="1 0 0" limited="true"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
];

/// The model's joints' and tendons' actuator force limits are `joints` and
/// `tendons`, `(limited, range)` each, bit for bit, and its data is made.
fn check_forces(
    name: &str,
    model: &sim_core::Model,
    joints: &[(bool, (f64, f64))],
    tendons: &[(bool, (f64, f64))],
) {
    let got = |limited: &[bool], range: &[(f64, f64)]| {
        limited.iter().copied().zip(bits(range)).collect::<Vec<_>>()
    };
    let want = |pairs: &[(bool, (f64, f64))]| {
        pairs
            .iter()
            .map(|&(l, r)| (l, bits(&[r])[0]))
            .collect::<Vec<_>>()
    };
    assert_eq!(
        got(&model.jnt_actfrclimited, &model.jnt_actfrcrange),
        want(joints),
        "{name}: joints"
    );
    assert_eq!(
        got(&model.tendon_actfrclimited, &model.tendon_actfrcrange),
        want(tendons),
        "{name}: tendons"
    );
    model
        .try_make_data()
        .unwrap_or_else(|e| panic!("{name}: make_data {e}"));
}

/// Each document loads, or is refused, as `expected` says.
fn check(cases: &[(&str, &str, Expect)]) {
    for (name, xml, expected) in cases {
        let loaded = load_model(xml);
        match expected {
            Expect::Refused(words) => {
                let error = loaded.err().map(|e| e.to_string()).unwrap_or_default();
                assert!(
                    error.contains(words),
                    "{name}: expected '{words}', got '{error}'"
                );
            }
            Expect::Automatic(words) => {
                let error = loaded.err().map(|e| e.to_string()).unwrap_or_default();
                assert!(
                    error.contains(words),
                    "{name}: expected '{words}', got '{error}'"
                );
            }
            Expect::Forces { joints, tendons } => {
                let model = loaded.unwrap_or_else(|e| panic!("{name}: {e}"));
                check_forces(name, &model, joints, tendons);
            }
            Expect::Joints { limited, range } => {
                let model = loaded.unwrap_or_else(|e| panic!("{name}: {e}"));
                assert_eq!(model.jnt_limited, *limited, "{name}: jnt_limited");
                assert_eq!(
                    bits(&model.jnt_range),
                    bits(range),
                    "{name}: jnt_range {:?}",
                    model.jnt_range
                );
                model
                    .try_make_data()
                    .unwrap_or_else(|e| panic!("{name}: make_data {e}"));
            }
            Expect::Tendons {
                limited,
                range,
                lengthspring,
            } => {
                let model = loaded.unwrap_or_else(|e| panic!("{name}: {e}"));
                assert_eq!(model.tendon_limited, *limited, "{name}: tendon_limited");
                assert_eq!(
                    bits(&model.tendon_range),
                    bits(range),
                    "{name}: tendon_range"
                );
                let pairs = |s: &[[f64; 2]]| -> Vec<(f64, f64)> {
                    s.iter().map(|&pair| pair.into()).collect()
                };
                assert_eq!(
                    bits(&pairs(&model.tendon_lengthspring)),
                    bits(&pairs(lengthspring)),
                    "{name}: tendon_lengthspring {:?}",
                    model.tendon_lengthspring
                );
                model
                    .try_make_data()
                    .unwrap_or_else(|e| panic!("{name}: make_data {e}"));
            }
            Expect::Actuators { ctrl, force, act } => {
                let model = loaded.unwrap_or_else(|e| panic!("{name}: {e}"));
                // The bounds each clamp reads: a limited range, else none.
                let unbounded = (f64::NEG_INFINITY, f64::INFINITY);
                let clamp = |r: &[Option<(f64, f64)>]| -> Vec<(f64, f64)> {
                    r.iter().map(|r| r.unwrap_or(unbounded)).collect()
                };
                let ctrl_bounds: Vec<_> = (0..model.nu)
                    .map(|i| model.actuator_ctrl_bounds(i))
                    .collect();
                let force_bounds: Vec<_> = (0..model.nu)
                    .map(|i| model.actuator_force_bounds(i))
                    .collect();
                assert_eq!(bits(&ctrl_bounds), bits(&clamp(ctrl)), "{name}: ctrlrange");
                assert_eq!(
                    bits(&force_bounds),
                    bits(&clamp(force)),
                    "{name}: forcerange"
                );
                let limited: Vec<bool> = act.iter().map(Option::is_some).collect();
                assert_eq!(model.actuator_actlimited, limited, "{name}: actlimited");
                let ranges: Vec<(f64, f64)> = act.iter().map(|r| r.unwrap_or((0.0, 0.0))).collect();
                assert_eq!(
                    bits(&model.actuator_actrange),
                    bits(&ranges),
                    "{name}: actrange"
                );
                model
                    .try_make_data()
                    .unwrap_or_else(|e| panic!("{name}: make_data {e}"));
            }
        }
    }
}

#[test]
fn each_joint_limit_is_mujocos() {
    check(JOINTS);
}

const TENDONS: &[(&str, &str, Expect)] = &[
    (
        "t_fixed_auto_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" range="1 0"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "t_fixed_auto_equal",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" range="1 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "t_fixed_auto_ok",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" range="-0.5 0.5"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[true],
            range: &[(-0.5_f64, 0.5_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_fixed_auto_zero",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" range="0 0"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_fixed_false_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" limited="false" range="1 -1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(1.0_f64, -1.0_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_fixed_noauto_range",
        r#"<mujoco><compiler angle="radian" autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" range="-0.5 0.5"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused(
            "tendon has `range` but not `limited`. set the autolimits=\"true\" compiler option, specify `limited` explicitly (\"true\" or \"false\"), or remove the `range` attribute.",
        ),
    ),
    (
        "t_fixed_noauto_zero",
        r#"<mujoco><compiler angle="radian" autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" range="0 0"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_fixed_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" ><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_fixed_true_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" limited="true" range="1 -1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid limits in tendon"),
    ),
    (
        "t_fixed_true_norange",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" limited="true"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid limits in tendon"),
    ),
    (
        "t_fixed_true_zero",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" limited="true" range="0 0"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid limits in tendon"),
    ),
    (
        "t_spatial_auto_backwards",
        r#"<mujoco><worldbody><site name="s0" pos="0 0 1.2"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/><site name="s1" pos="0.1 0 0"/></body></worldbody><tendon><spatial name="t" range="1 -1"><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "t_spatial_spring_neg",
        r#"<mujoco><worldbody><site name="s0" pos="0 0 1.2"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/><site name="s1" pos="0.1 0 0"/></body></worldbody><tendon><spatial name="t" springlength="-0.5"><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[-0.5_f64, -0.5_f64]],
        },
    ),
    (
        "t_spatial_true_backwards",
        r#"<mujoco><worldbody><site name="s0" pos="0 0 1.2"/><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/><site name="s1" pos="0.1 0 0"/></body></worldbody><tendon><spatial name="t" limited="true" range="1 -1"><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        Expect::Refused("invalid limits in tendon"),
    ),
    (
        "t_spring_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="0.7 0.3"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid springlength in tendon"),
    ),
    (
        "t_spring_class_backwards",
        r#"<mujoco><compiler angle="radian"/><default><tendon springlength="0.7 0.3"/></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" ><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid springlength in tendon"),
    ),
    (
        "t_spring_class_backwards_overridden",
        r#"<mujoco><compiler angle="radian"/><default><tendon springlength="0.7 0.3"/></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="0.1 0.2"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.1_f64, 0.2_f64]],
        },
    ),
    (
        "t_spring_class_backwards_unused",
        r#"<mujoco><compiler angle="radian"/><default><default class="c"><tendon springlength="0.7 0.3"/></default></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_spring_class_neg",
        r#"<mujoco><compiler angle="radian"/><default><tendon springlength="-0.5"/></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" ><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[-0.5_f64, -0.5_f64]],
        },
    ),
    (
        "t_spring_m1",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="-1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_spring_m1_0",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="-1 0"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[-1.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_spring_m1_m1",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="-1 -1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.0_f64, 0.0_f64]],
        },
    ),
    (
        "t_spring_m1_springref",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1" springref="0.3"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="-1 -1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[0.3_f64, 0.3_f64]],
        },
    ),
    (
        "t_spring_neg",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="-0.5"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[-0.5_f64, -0.5_f64]],
        },
    ),
    (
        "t_spring_neg_pos",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" springlength="-0.5 0.5"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Tendons {
            limited: &[false],
            range: &[(0.0_f64, 0.0_f64)],
            lengthspring: &[[-0.5_f64, 0.5_f64]],
        },
    ),
];

#[test]
fn each_tendon_limit_and_spring_length_is_mujocos() {
    check(TENDONS);
}

/// A joint's and a tendon's actuator force, each case's expectation
/// MuJoCo's outcome (`jnt_actfrclimited`, `tendon_actfrclimited` or its
/// words): a tendon's `actuatorfrclimited` is `false` where unwritten, a
/// joint's `auto`; a free or ball joint's is never limited; MuJoCo's
/// `checklimited` names `range` and `limited` for this pair too.
const ACTUATOR_FORCES: &[(&str, &str, Expect)] = &[
    (
        "f16_force_limit_beside_automatic_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j0" type="hinge" actuatorfrcrange="-1 1"/><geom size="0.1"/><body pos="0 0 -0.5"><joint name="j1" type="hinge" range="1 -1"/><geom size="0.1"/></body></body></worldbody></mujoco>"#,
        // MuJoCo loads it; this crate refuses the automatic range
        // (D-AUTO-RANGE).
        Expect::Automatic("an automatic `limited` needs `range`"),
    ),
    (
        "a_auto_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(true, (-1.0, 1.0))],
            tendons: &[],
        },
    ),
    (
        "b_false_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrclimited="false" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (-1.0, 1.0))],
            tendons: &[],
        },
    ),
    (
        "c_true_norange",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrclimited="true"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused("actfrcrange[0] should be smaller than actfrcrange[1] in joint"),
    ),
    (
        "d_auto_backwards",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrcrange="1 -1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Automatic("an automatic `actuatorfrclimited` needs `actuatorfrcrange`"),
    ),
    (
        "e_true_backwards",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrclimited="true" actuatorfrcrange="1 -1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused("actfrcrange[0] should be smaller than actfrcrange[1] in joint"),
    ),
    (
        "f_noautolimits",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused(
            "joint has `range` but not `limited`. set the autolimits=\"true\" compiler option, specify `limited` explicitly (\"true\" or \"false\"), or remove the `range` attribute.",
        ),
    ),
    (
        "f2_noautolimits_false",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrclimited="false" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (-1.0, 1.0))],
            tendons: &[],
        },
    ),
    (
        "g_ball_true",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="ball" actuatorfrclimited="true"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0))],
            tendons: &[],
        },
    ),
    (
        "g2_ball_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="ball" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (-1.0, 1.0))],
            tendons: &[],
        },
    ),
    (
        "h_free_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="free" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (-1.0, 1.0))],
            tendons: &[],
        },
    ),
    (
        "h2_slide_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="slide" actuatorfrcrange="-1 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(true, (-1.0, 1.0))],
            tendons: &[],
        },
    ),
    (
        "i_class",
        r#"<mujoco><default><default class="k"><joint actuatorfrcrange="-2 2"/></default></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" class="k"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(true, (-2.0, 2.0))],
            tendons: &[],
        },
    ),
    (
        "i2_class_unused",
        r#"<mujoco><default><default class="k"><joint actuatorfrcrange="-2 2"/></default></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" /><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0))],
            tendons: &[],
        },
    ),
    (
        "i3_root_default",
        r#"<mujoco><default><joint actuatorfrcrange="-2 2"/></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" /><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(true, (-2.0, 2.0))],
            tendons: &[],
        },
    ),
    (
        "i4_nested_class",
        r#"<mujoco><default><default class="p"><joint actuatorfrcrange="-2 2"/><default class="k"><joint damping="1"/></default></default></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" class="k"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(true, (-2.0, 2.0))],
            tendons: &[],
        },
    ),
    (
        "i5_nested_class_limited_false",
        r#"<mujoco><default><default class="p"><joint actuatorfrcrange="-2 2"/><default class="k"><joint actuatorfrclimited="false"/></default></default></default><worldbody><body pos="0 0 1"><joint name="j" type="hinge" class="k"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (-2.0, 2.0))],
            tendons: &[],
        },
    ),
    (
        "j_fixed_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(false, (-1.0, 1.0))],
        },
    ),
    (
        "j2_spatial_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><spatial name="t" actuatorfrcrange="-1 1"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(false, (-1.0, 1.0))],
        },
    ),
    (
        "k_fixed_positive",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrcrange="0.5 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(false, (0.5, 1.0))],
        },
    ),
    (
        "k2_fixed_negative",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrcrange="-1 -0.5"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(false, (-1.0, -0.5))],
        },
    ),
    (
        "k3_fixed_zero_lo",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrcrange="0 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(false, (0.0, 1.0))],
        },
    ),
    (
        "l_spatial_true_norange",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><spatial name="t" actuatorfrclimited="true"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
        Expect::Refused("invalid actuatorfrcrange in tendon"),
    ),
    (
        "l2_fixed_backwards_auto",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrcrange="1 -1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(false, (1.0, -1.0))],
        },
    ),
    (
        "m_tendon_noautolimits",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(false, (-1.0, 1.0))],
        },
    ),
    (
        "n_keyword_bad",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrclimited="bogus"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused("invalid keyword"),
    ),
    (
        "o_range_short",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrcrange="1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused("actuatorfrcrange"),
    ),
    (
        "o2_range_long",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrcrange="1 2 3"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused("actuatorfrcrange"),
    ),
    (
        "p_range_and_actfrc",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" limited="true" range="1 -1" actuatorfrclimited="true"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused("range[0] should be smaller than range[1] in joint"),
    ),
    (
        "q_actfrc_and_axis",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge" actuatorfrclimited="true" axis="0 0 0"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Refused("actfrcrange[0] should be smaller than actfrcrange[1] in joint"),
    ),
    (
        "r_tendon_range_and_actfrc",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" limited="true" range="1 -1" actuatorfrclimited="true"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid limits in tendon"),
    ),
    (
        "s_free_true",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="free" actuatorfrclimited="true"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0))],
            tendons: &[],
        },
    ),
    (
        "t_auto_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="auto" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(true, (-1.0, 1.0))],
        },
    ),
    (
        "t_auto_noautolimits",
        r#"<mujoco><compiler autolimits="false"/><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="auto" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused(
            "tendon has `range` but not `limited`. set the autolimits=\"true\" compiler option, specify `limited` explicitly (\"true\" or \"false\"), or remove the `range` attribute.",
        ),
    ),
    (
        "t_auto_positive",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="auto" actuatorfrcrange="0.5 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid actuatorfrcrange in tendon"),
    ),
    (
        "t_auto_backwards",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="auto" actuatorfrcrange="1 -1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Automatic("an automatic `actuatorfrclimited` needs `actuatorfrcrange`"),
    ),
    (
        "t_true_range",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(true, (-1.0, 1.0))],
        },
    ),
    (
        "t_true_positive",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="0.5 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Refused("invalid actuatorfrcrange in tendon"),
    ),
    (
        "t_true_zero_hi",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint type="hinge"/><geom size="0.1"/><site name="s2"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 0"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(true, (-1.0, 0.0))],
        },
    ),
    (
        "t_fixed_true_negative",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint name="j2" type="hinge"/><geom size="0.1"/><site name="s2" pos="0 0.1 0"/></body></body></worldbody><tendon><fixed name="t" actuatorfrclimited="true" actuatorfrcrange="-1 -0.5"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        // MuJoCo refuses a limited tendon force range that excludes 0 below
        // it too (review RB-1).
        Expect::Refused("invalid actuatorfrcrange in tendon"),
    ),
    (
        "t_spatial_true_zero_lo",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="j" type="hinge"/><geom size="0.1"/><site name="s1"/><body pos="0 0 -0.5"><joint name="j2" type="hinge"/><geom size="0.1"/><site name="s2" pos="0 0.1 0"/></body></body></worldbody><tendon><spatial name="t" actuatorfrclimited="true" actuatorfrcrange="0 1"><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
        // MuJoCo loads it limited (tendon_actfrclimited [1]): a range from 0
        // holds 0 (review RB-1).
        Expect::Forces {
            joints: &[(false, (0.0, 0.0)), (false, (0.0, 0.0))],
            tendons: &[(true, (0.0, 1.0))],
        },
    ),
    (
        "f_hinge_auto_excludes_zero",
        r#"<mujoco><worldbody><body pos="0 0 1"><joint name="h" type="hinge" actuatorfrcrange="0.5 1"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        // MuJoCo loads it limited (jnt_actfrclimited [1]): a joint's range
        // need not hold 0, only a tendon's (review RB-1).
        Expect::Forces {
            joints: &[(true, (0.5, 1.0))],
            tendons: &[],
        },
    ),
    (
        "i_nested_parent_false_child_range",
        r#"<mujoco><default><default class="p"><joint actuatorfrclimited="false"/><default class="c"><joint actuatorfrcrange="-1 1"/></default></default></default><worldbody><body pos="0 0 1"><joint type="hinge" class="c"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        // MuJoCo loads it unlimited (jnt_actfrclimited [0]): the child takes
        // its parent's `false` (review RB-2).
        Expect::Forces {
            joints: &[(false, (-1.0, 1.0))],
            tendons: &[],
        },
    ),
    (
        "i_nested_parent_true_child_backwards",
        r#"<mujoco><default><default class="p"><joint actuatorfrclimited="true"/><default class="c"><joint actuatorfrcrange="1 -1"/></default></default></default><worldbody><body pos="0 0 1"><joint type="hinge" class="c"/><geom size="0.1"/></body></worldbody></mujoco>"#,
        // MuJoCo refuses it, the child taking its parent's `true` (review
        // RB-2).
        Expect::Refused("actfrcrange[0] should be smaller than actfrcrange[1] in joint"),
    ),
];

#[test]
fn each_actuator_force_limit_is_mujocos_or_refused() {
    check(ACTUATOR_FORCES);
}

const ACTUATORS: &[(&str, &str, Expect)] = &[
    (
        "a_act_auto_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" dyntype="integrator" actrange="1 -1"/></actuator></mujoco>"#,
        Expect::Automatic("an automatic `actlimited` needs `actrange`"),
    ),
    (
        "a_act_auto_dyn_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" actrange="0 1"/></actuator></mujoco>"#,
        Expect::Refused("actrange specified but dyntype is 'none' in actuator"),
    ),
    (
        "a_act_dyn_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" actlimited="true" actrange="0 1"/></actuator></mujoco>"#,
        Expect::Refused("actrange specified but dyntype is 'none' in actuator"),
    ),
    (
        "a_act_true_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" dyntype="integrator" actlimited="true" actrange="1 -1"/></actuator></mujoco>"#,
        Expect::Refused("invalid actrange for actuator"),
    ),
    (
        "a_act_true_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" dyntype="integrator" actlimited="true"/></actuator></mujoco>"#,
        Expect::Refused("invalid actrange for actuator"),
    ),
    (
        "a_adhesion_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><geom type="sphere" size="0.1"/></body></worldbody><actuator><adhesion body="b" gain="1"/></actuator></mujoco>"#,
        Expect::Refused("invalid control range for actuator"),
    ),
    (
        "a_class_damper_motor",
        r#"<mujoco><compiler angle="radian"/><default><default class="c"><damper kv="4"/></default></default><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor class="c" joint="j"/></actuator></mujoco>"#,
        Expect::Refused("invalid control range for actuator"),
    ),
    (
        "a_ctrl_auto_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" ctrlrange="1 -1"/></actuator></mujoco>"#,
        Expect::Automatic("an automatic `ctrllimited` needs `ctrlrange`"),
    ),
    (
        "a_ctrl_auto_equal",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" ctrlrange="1 1"/></actuator></mujoco>"#,
        Expect::Automatic("an automatic `ctrllimited` needs `ctrlrange`"),
    ),
    (
        "a_ctrl_auto_zero",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" ctrlrange="0 0"/></actuator></mujoco>"#,
        Expect::Actuators {
            ctrl: &[None],
            force: &[None],
            act: &[None],
        },
    ),
    (
        "a_ctrl_true_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" ctrllimited="true" ctrlrange="1 -1"/></actuator></mujoco>"#,
        Expect::Refused("invalid control range for actuator"),
    ),
    (
        "a_ctrl_true_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" ctrllimited="true"/></actuator></mujoco>"#,
        Expect::Refused("invalid control range for actuator"),
    ),
    (
        "a_damper_negative",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><damper joint="j" kv="1" ctrlrange="-1 1"/></actuator></mujoco>"#,
        Expect::Refused("damper control range cannot be negative"),
    ),
    (
        "a_damper_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><damper joint="j" kv="1"/></actuator></mujoco>"#,
        Expect::Refused("invalid control range for actuator"),
    ),
    (
        "a_damper_ok",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><damper joint="j" kv="1" ctrlrange="0 1"/></actuator></mujoco>"#,
        Expect::Actuators {
            ctrl: &[Some((0.0_f64, 1.0_f64))],
            force: &[None],
            act: &[None],
        },
    ),
    (
        "a_force_auto_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" forcerange="1 -1"/></actuator></mujoco>"#,
        Expect::Automatic("an automatic `forcelimited` needs `forcerange`"),
    ),
    (
        "a_force_true_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" forcelimited="true" forcerange="1 -1"/></actuator></mujoco>"#,
        Expect::Refused("invalid force range for actuator"),
    ),
    (
        "a_force_true_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" forcelimited="true"/></actuator></mujoco>"#,
        Expect::Refused("invalid force range for actuator"),
    ),
    (
        "a_intvel_none",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><intvelocity joint="j" kp="1"/></actuator></mujoco>"#,
        Expect::Refused("invalid actrange for actuator"),
    ),
    (
        "a_intvel_ok",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><intvelocity joint="j" kp="1" actrange="-1 1"/></actuator></mujoco>"#,
        Expect::Actuators {
            ctrl: &[None],
            force: &[None],
            act: &[Some((-1.0_f64, 1.0_f64))],
        },
    ),
    (
        "a_motor_plain",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>"#,
        Expect::Actuators {
            ctrl: &[None],
            force: &[None],
            act: &[None],
        },
    ),
    (
        "a_noauto_act",
        r#"<mujoco><compiler angle="radian" autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" dyntype="integrator" actrange="-1 1"/></actuator></mujoco>"#,
        Expect::Refused(
            "actuator has `actrange` but not `actlimited`. set the autolimits=\"true\" compiler option, specify `actlimited` explicitly (\"true\" or \"false\"), or remove the `actrange` attribute.",
        ),
    ),
    (
        "a_noauto_ctrl",
        r#"<mujoco><compiler angle="radian" autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" ctrlrange="-1 1"/></actuator></mujoco>"#,
        Expect::Refused(
            "actuator has `ctrlrange` but not `ctrllimited`. set the autolimits=\"true\" compiler option, specify `ctrllimited` explicitly (\"true\" or \"false\"), or remove the `ctrlrange` attribute.",
        ),
    ),
    (
        "a_noauto_force",
        r#"<mujoco><compiler angle="radian" autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" forcerange="-1 1"/></actuator></mujoco>"#,
        Expect::Refused(
            "actuator has `forcerange` but not `forcelimited`. set the autolimits=\"true\" compiler option, specify `forcelimited` explicitly (\"true\" or \"false\"), or remove the `forcerange` attribute.",
        ),
    ),
    (
        "a_noauto_order",
        r#"<mujoco><compiler angle="radian" autolimits="false"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><motor joint="j" ctrlrange="-1 1" forcerange="-1 1"/></actuator></mujoco>"#,
        Expect::Refused(
            "actuator has `forcerange` but not `forcelimited`. set the autolimits=\"true\" compiler option, specify `forcelimited` explicitly (\"true\" or \"false\"), or remove the `forcerange` attribute.",
        ),
    ),
    (
        "a_position_auto_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><position joint="j" kp="1" ctrlrange="1 -1"/></actuator></mujoco>"#,
        Expect::Automatic("an automatic `ctrllimited` needs `ctrlrange`"),
    ),
];

const MUSCLES: &[(&str, &str, Expect)] = &[
    (
        "m_fpmax_0",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" fpmax="0"/></actuator></mujoco>"#,
        Expect::Refused("positive scale, vmax, fpmax, fvmax required in muscle"),
    ),
    (
        "m_fvmax_0",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" fvmax="0"/></actuator></mujoco>"#,
        Expect::Refused("positive scale, vmax, fpmax, fvmax required in muscle"),
    ),
    (
        "m_general_actlimited",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" dyntype="muscle" gaintype="muscle" biastype="muscle" actlimited="true" actrange="0 1" gainprm="0.75 1.05 -1 200 0.5 1.6 1.5 1.3 1.2" biasprm="0.75 1.05 -1 200 0.5 1.6 1.5 1.3 1.2"/></actuator></mujoco>"#,
        Expect::Actuators {
            ctrl: &[None],
            force: &[None],
            act: &[Some((0.0_f64, 1.0_f64))],
        },
    ),
    (
        "m_general_bias_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" dyntype="muscle" gaintype="muscle" biastype="muscle" gainprm="0.75 1.05 -1 200 0.5 1.6 1.5 1.3 1.2" biasprm="1 0.5 -1 200 0.5 1.6 1.5 1.3 1.2"/></actuator></mujoco>"#,
        Expect::Refused("range[0]<range[1] required in muscle"),
    ),
    (
        "m_general_gain_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" dyntype="muscle" gaintype="muscle" biastype="muscle" gainprm="1 0.5 -1 200 0.5 1.6 1.5 1.3 1.2" biasprm="0.75 1.05 -1 200 0.5 1.6 1.5 1.3 1.2"/></actuator></mujoco>"#,
        Expect::Refused("range[0]<range[1] required in muscle"),
    ),
    (
        "m_general_gain_only",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><general joint="j" gaintype="muscle" gainprm="0.75 1.05 -1 0 0.5 1.6 1.5 1.3 1.2"/></actuator></mujoco>"#,
        Expect::Refused("positive scale, vmax, fpmax, fvmax required in muscle"),
    ),
    (
        "m_lmax_09",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" lmax="0.9"/></actuator></mujoco>"#,
        Expect::Refused("lmin<1<lmax required in muscle"),
    ),
    (
        "m_lmin_12",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" lmin="1.2"/></actuator></mujoco>"#,
        Expect::Refused("lmin<1<lmax required in muscle"),
    ),
    (
        "m_order_ctrl_then_muscle",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" ctrllimited="true" ctrlrange="1 -1" lmin="1.2"/></actuator></mujoco>"#,
        Expect::Refused("invalid control range for actuator"),
    ),
    (
        "m_range_backwards",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" range="1 0.5"/></actuator></mujoco>"#,
        Expect::Refused("range[0]<range[1] required in muscle"),
    ),
    (
        "m_scale_0",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" scale="0"/></actuator></mujoco>"#,
        Expect::Refused("positive scale, vmax, fpmax, fvmax required in muscle"),
    ),
    (
        "m_tausmooth_neg",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" tausmooth="-1"/></actuator></mujoco>"#,
        Expect::Refused("muscle tausmooth cannot be negative"),
    ),
    (
        "m_unwritten_actlimited",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j"/></actuator></mujoco>"#,
        Expect::Actuators {
            ctrl: &[None],
            force: &[None],
            act: &[None],
        },
    ),
    (
        "m_vmax_0",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><actuator><muscle joint="j" vmax="0"/></actuator></mujoco>"#,
        Expect::Refused("positive scale, vmax, fpmax, fvmax required in muscle"),
    ),
];

#[test]
fn each_actuator_limit_is_mujocos() {
    check(ACTUATORS);
}

#[test]
fn each_muscle_parameter_check_is_mujocos() {
    check(MUSCLES);
}

const SENSORS: &[(&str, &str, Expect)] = &[
    (
        "s_jlf_ball_true_norange",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="ball" limited="true"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><sensor><jointlimitfrc joint="j"/></sensor></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(0.0_f64, 0.0_f64)],
        },
    ),
    (
        "s_jlf_free_true",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="free" limited="true" range="0 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><sensor><jointlimitfrc joint="j"/></sensor></mujoco>"#,
        Expect::Refused("joint must be limited in sensor"),
    ),
    (
        "s_jlf_limited",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-30 30"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><sensor><jointlimitfrc joint="j"/></sensor></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(-0.5235987755982988_f64, 0.5235987755982988_f64)],
        },
    ),
    (
        "s_jlf_unlimited",
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><sensor><jointlimitfrc joint="j"/></sensor></mujoco>"#,
        Expect::Refused("joint must be limited in sensor"),
    ),
    (
        "s_tlf_limited",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" range="-0.5 0.5"><joint joint="j" coef="1"/></fixed></tendon><sensor><tendonlimitfrc tendon="t"/></sensor></mujoco>"#,
        Expect::Joints {
            limited: &[true],
            range: &[(-1.0_f64, 1.0_f64)],
        },
    ),
    (
        "s_tlf_unlimited",
        r#"<mujoco><compiler angle="radian"/><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" range="-1 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t" ><joint joint="j" coef="1"/></fixed></tendon><sensor><tendonlimitfrc tendon="t"/></sensor></mujoco>"#,
        Expect::Refused("tendon must be limited in sensor"),
    ),
];

#[test]
fn each_limit_sensor_check_is_mujocos() {
    check(SENSORS);
}

/// A limited hinge range in degrees whose two bounds become one value in
/// radians loads, as MuJoCo 3.5.0 loads it (it checks the range before it
/// converts it; measured: `jnt_limited` 1, both bounds 0.523598775598299),
/// and `try_make_data` refuses it (registry D-MODEL-CHECKS): a parsed route to
/// `build.rs`'s derivation guard.
#[test]
fn a_range_degree_conversion_makes_empty_loads_and_make_data_refuses_it() {
    let model = load_model(
        r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="j" type="hinge" axis="0 1 0" limited="true" range="30.000000000000007 30.00000000000001"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#,
    )
    .expect("loads, as MuJoCo loads it");
    assert!(model.jnt_limited[0]);
    let (lo, hi) = model.jnt_range[0];
    assert_eq!(
        (lo.to_bits(), hi.to_bits()),
        (
            0.523598775598299_f64.to_bits(),
            0.523598775598299_f64.to_bits()
        )
    );
    assert!(matches!(
        model.try_make_data().err(),
        Some(sim_core::MakeDataError::Range(_))
    ));
}

/// An actuator on a fixed tendon over an unlimited hinge has the length range
/// MuJoCo 3.5.0 gives it, `0 0` (measured, with no range and with
/// `limited="false" range="-90 90"`). MuJoCo computes none for an actuator
/// that is not a muscle (`engine_setconst.c:1157-1161`), nor does this
/// crate since Rigid-loading PR RL-11a.
#[test]
fn a_motor_on_a_fixed_tendon_has_mujocos_zero_length_range() {
    for joint in [
        r#"<joint name="j" type="hinge" axis="0 1 0"/>"#,
        r#"<joint name="j" type="hinge" axis="0 1 0" limited="false" range="-90 90"/>"#,
    ] {
        let model = load_model(&format!(
            r#"<mujoco><worldbody><body name="b" pos="0 0 1">{joint}<inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody><tendon><fixed name="t"><joint joint="j" coef="1"/></fixed></tendon><actuator><motor tendon="t"/></actuator></mujoco>"#
        ))
        .expect(joint);
        assert_eq!(model.actuator_lengthrange[0], (0.0, 0.0), "{joint}");
    }
}
