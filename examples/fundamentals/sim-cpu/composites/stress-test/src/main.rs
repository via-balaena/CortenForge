//! Stress test — headless validation of cable composite body generation.
//!
//! 8 checks covering: body count, joint count/types, contact exclusions,
//! gravity hang, segment convergence, length preservation, curve shapes,
//! multi-cable independence.
//!
//! Run: `cargo run -p example-composite-stress-test --release`

#![allow(
    clippy::doc_markdown,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::similar_names,
    clippy::too_many_lines,
    clippy::suboptimal_flops,
    clippy::needless_range_loop,
    clippy::cast_sign_loss,
    clippy::cast_lossless
)]

use std::f64::consts::PI;
use std::fmt::Write as _;

use mujoco::{JointType, MjData, MjModel};
use sim_bridge::{body_xpos, dim, forward_checked, load_xml, step_checked};

// ── Helpers ──────────────────────────────────────────────────────────────────

fn check(name: &str, pass: bool, detail: &str) -> bool {
    let tag = if pass { "PASS" } else { "FAIL" };
    println!("  [{tag}] {name}: {detail}");
    pass
}

fn load(xml: &str) -> MjModel {
    load_xml(xml).expect("MJCF should parse")
}

fn step_seconds(model: &MjModel, data: &mut MjData, seconds: f64) {
    let steps = (seconds / model.opt.timestep).round() as usize;
    for _ in 0..steps {
        step_checked(model, data).expect("step");
    }
}

// ── Procedural cable MJCF builder (MuJoCo 4.1 nested bodies + excludes) ─────

const MJ_EPS: f64 = 1e-14;

const fn dot3(lhs: [f64; 3], rhs: [f64; 3]) -> f64 {
    lhs[0] * rhs[0] + lhs[1] * rhs[1] + lhs[2] * rhs[2]
}

const fn cross3(lhs: [f64; 3], rhs: [f64; 3]) -> [f64; 3] {
    [
        lhs[1] * rhs[2] - lhs[2] * rhs[1],
        lhs[2] * rhs[0] - lhs[0] * rhs[2],
        lhs[0] * rhs[1] - lhs[1] * rhs[0],
    ]
}

fn normalize3(vec: [f64; 3]) -> ([f64; 3], f64) {
    let nrm_sq = dot3(vec, vec);
    if nrm_sq < MJ_EPS {
        return (vec, 0.0);
    }
    let nrm = nrm_sq.sqrt();
    ([vec[0] / nrm, vec[1] / nrm, vec[2] / nrm], nrm)
}

fn normalize4(quat: [f64; 4]) -> [f64; 4] {
    let nrm_sq = quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3];
    if nrm_sq < MJ_EPS {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let inv = 1.0 / nrm_sq.sqrt();
    [quat[0] * inv, quat[1] * inv, quat[2] * inv, quat[3] * inv]
}

fn mulquat(lhs: [f64; 4], rhs: [f64; 4]) -> [f64; 4] {
    normalize4([
        lhs[0] * rhs[0] - lhs[1] * rhs[1] - lhs[2] * rhs[2] - lhs[3] * rhs[3],
        lhs[0] * rhs[1] + lhs[1] * rhs[0] + lhs[2] * rhs[3] - lhs[3] * rhs[2],
        lhs[0] * rhs[2] - lhs[1] * rhs[3] + lhs[2] * rhs[0] + lhs[3] * rhs[1],
        lhs[0] * rhs[3] + lhs[1] * rhs[2] - lhs[2] * rhs[1] + lhs[3] * rhs[0],
    ])
}

fn rot_vec_quat(vec: [f64; 3], quat: [f64; 4]) -> [f64; 3] {
    let tmp = [
        quat[0] * vec[0] + quat[2] * vec[2] - quat[3] * vec[1],
        quat[0] * vec[1] + quat[3] * vec[0] - quat[1] * vec[2],
        quat[0] * vec[2] + quat[1] * vec[1] - quat[2] * vec[0],
    ];
    [
        vec[0] + 2.0 * (quat[2] * tmp[2] - quat[3] * tmp[1]),
        vec[1] + 2.0 * (quat[3] * tmp[0] - quat[1] * tmp[2]),
        vec[2] + 2.0 * (quat[1] * tmp[1] - quat[2] * tmp[0]),
    ]
}

fn frame2quat(cols: [[f64; 3]; 3]) -> [f64; 4] {
    let trace = cols[0][0] + cols[1][1] + cols[2][2];
    let quat = if trace > 0.0 {
        let diag = 0.5 * (1.0 + trace).sqrt();
        [
            diag,
            0.25 * (cols[1][2] - cols[2][1]) / diag,
            0.25 * (cols[2][0] - cols[0][2]) / diag,
            0.25 * (cols[0][1] - cols[1][0]) / diag,
        ]
    } else if cols[0][0] > cols[1][1] && cols[0][0] > cols[2][2] {
        let diag = 0.5 * (1.0 + cols[0][0] - cols[1][1] - cols[2][2]).sqrt();
        [
            0.25 * (cols[1][2] - cols[2][1]) / diag,
            diag,
            0.25 * (cols[1][0] + cols[0][1]) / diag,
            0.25 * (cols[2][0] + cols[0][2]) / diag,
        ]
    } else if cols[1][1] > cols[2][2] {
        let diag = 0.5 * (1.0 - cols[0][0] + cols[1][1] - cols[2][2]).sqrt();
        [
            0.25 * (cols[2][0] - cols[0][2]) / diag,
            0.25 * (cols[1][0] + cols[0][1]) / diag,
            diag,
            0.25 * (cols[2][1] + cols[1][2]) / diag,
        ]
    } else {
        let diag = 0.5 * (1.0 - cols[0][0] - cols[1][1] + cols[2][2]).sqrt();
        [
            0.25 * (cols[0][1] - cols[1][0]) / diag,
            0.25 * (cols[2][0] + cols[0][2]) / diag,
            0.25 * (cols[2][1] + cols[1][2]) / diag,
            diag,
        ]
    };
    normalize4(quat)
}

fn update_frame(
    normal: &mut [f64; 3],
    edge: [f64; 3],
    prev_dir: [f64; 3],
    next_dir: [f64; 3],
    first: bool,
) -> ([f64; 4], f64) {
    let (tangent, length) = normalize3(edge);
    let binormal = if first {
        let (mut binorm, bn) = normalize3(cross3(tangent, next_dir));
        if bn < MJ_EPS {
            let seed = if tangent[0].abs() < 0.9 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            };
            let (fallback_b, _) = normalize3(cross3(tangent, seed));
            let (fallback_n, _) = normalize3(cross3(fallback_b, tangent));
            *normal = fallback_n;
            binorm = fallback_b;
        } else {
            let (init_n, _) = normalize3(cross3(binorm, tangent));
            *normal = init_n;
        }
        binorm
    } else {
        let (rot_axis, sin_ang) = normalize3(cross3(prev_dir, tangent));
        let angle = sin_ang.atan2(dot3(prev_dir, tangent));
        let darboux = if angle.abs() < MJ_EPS {
            [1.0, 0.0, 0.0, 0.0]
        } else {
            let half = 0.5 * angle;
            let sin_h = half.sin();
            [
                half.cos(),
                rot_axis[0] * sin_h,
                rot_axis[1] * sin_h,
                rot_axis[2] * sin_h,
            ]
        };
        let (next_n, _) = normalize3(rot_vec_quat(*normal, darboux));
        *normal = next_n;
        let (next_b, _) = normalize3(cross3(tangent, *normal));
        next_b
    };
    (frame2quat([tangent, *normal, binormal]), length)
}

struct CableParams<'a> {
    count: u32,
    prefix: &'a str,
    initial: &'a str,
    curve: &'a str,
    size: &'a str,
    damping: f64,
    rgba: &'a str,
}

fn build_cable_fragment(params: &CableParams<'_>) -> (String, String) {
    let n = params.count as usize;
    let num_bodies = n - 1;
    let mut size_vals = [0.0_f64; 3];
    for (dst, tok) in size_vals.iter_mut().zip(params.size.split_whitespace()) {
        *dst = tok.parse::<f64>().expect("cable size float");
    }
    let curve_tokens: Vec<&str> = params.curve.split_whitespace().collect();

    let verts: Vec<[f64; 3]> = (0..n)
        .map(|ix| {
            let frac = ix as f64 / num_bodies as f64;
            let eval = |axis: usize| -> f64 {
                match curve_tokens.get(axis).copied().unwrap_or("0") {
                    "s" => frac * size_vals[0],
                    "sin(s)" => size_vals[1] * (PI * frac * size_vals[2]).sin(),
                    "cos(s)" => size_vals[1] * (PI * frac * size_vals[2]).cos(),
                    _ => 0.0,
                }
            };
            [eval(0), eval(1), eval(2)]
        })
        .collect();

    let prefix = params.prefix;
    let body_name = |ix: usize| -> String {
        if ix == 0 {
            format!("{prefix}B_first")
        } else if ix + 1 == num_bodies {
            format!("{prefix}B_last")
        } else {
            format!("{prefix}B_{ix}")
        }
    };

    let mut bodies = String::new();
    let mut excludes = String::new();
    let mut normal = [0.0, 1.0, 0.0];
    let mut prev_quat = [1.0, 0.0, 0.0, 0.0];

    for ix in 0..num_bodies {
        let edge = [
            verts[ix + 1][0] - verts[ix][0],
            verts[ix + 1][1] - verts[ix][1],
            verts[ix + 1][2] - verts[ix][2],
        ];
        let (prev_dir, length_prev) = if ix == 0 {
            ([0.0; 3], 0.0)
        } else {
            normalize3([
                verts[ix][0] - verts[ix - 1][0],
                verts[ix][1] - verts[ix - 1][1],
                verts[ix][2] - verts[ix - 1][2],
            ])
        };
        let next_dir = if ix + 1 == num_bodies {
            [0.0; 3]
        } else {
            normalize3([
                verts[ix + 2][0] - verts[ix + 1][0],
                verts[ix + 2][1] - verts[ix + 1][1],
                verts[ix + 2][2] - verts[ix + 1][2],
            ])
            .0
        };
        let (curr_quat, length) = update_frame(&mut normal, edge, prev_dir, next_dir, ix == 0);
        let (pos, quat) = if ix == 0 {
            (verts[0], curr_quat)
        } else {
            let inv_prev = [prev_quat[0], -prev_quat[1], -prev_quat[2], -prev_quat[3]];
            ([length_prev, 0.0, 0.0], mulquat(inv_prev, curr_quat))
        };
        prev_quat = curr_quat;

        let name = body_name(ix);
        writeln!(
            bodies,
            r#"<body name="{name}" pos="{:.12} {:.12} {:.12}" quat="{:.12} {:.12} {:.12} {:.12}">"#,
            pos[0], pos[1], pos[2], quat[0], quat[1], quat[2], quat[3]
        )
        .expect("fmt");
        if !(ix == 0 && params.initial == "none") {
            let jname = if ix == 0 {
                format!("{prefix}J_first")
            } else if ix + 1 == num_bodies {
                format!("{prefix}J_last")
            } else {
                format!("{prefix}J_{ix}")
            };
            writeln!(
                bodies,
                r#"  <joint name="{jname}" type="ball" damping="{}"/>"#,
                params.damping
            )
            .expect("fmt");
        }
        writeln!(
            bodies,
            r#"  <geom name="{prefix}G{ix}" type="capsule" fromto="0 0 0 {length:.12} 0 0" size="0.01" rgba="{}" density="500"/>"#,
            params.rgba
        )
        .expect("fmt");
        if ix + 1 < num_bodies {
            let next_name = body_name(ix + 1);
            writeln!(
                excludes,
                r#"    <exclude body1="{name}" body2="{next_name}"/>"#
            )
            .expect("fmt");
        }
    }
    for _ in 0..num_bodies {
        bodies.push_str("</body>\n");
    }
    (bodies, excludes)
}

fn cable_mjcf_full(model_name: &str, anchor_z: f64, params: &CableParams<'_>) -> String {
    let (bodies, excludes) = build_cable_fragment(params);
    format!(
        r#"
        <mujoco model="{model_name}">
          <option gravity="0 0 -9.81" timestep="0.002" integrator="implicitfast"/>
          <worldbody>
            <body name="anchor" pos="0 0 {anchor_z}">
{bodies}
            </body>
          </worldbody>
          <contact>
{excludes}          </contact>
        </mujoco>
        "#
    )
}

fn cable_mjcf(count: u32, prefix: &str, initial: &str, curve: &str, size: &str) -> String {
    cable_mjcf_full(
        "cable-test",
        1.0,
        &CableParams {
            count,
            prefix,
            initial,
            curve,
            size,
            damping: 0.05,
            rgba: "0.8 0.2 0.1 1",
        },
    )
}

// ── Check 1: Body count ─────────────────────────────────────────────────────

fn check_1_body_count() -> (u32, u32) {
    let xml = cable_mjcf(11, "", "ball", "s 0 0", "1");
    let model = load(&xml);

    // world + anchor + 10 cable bodies = 12
    // count=11 vertices → 10 cable bodies
    let expected = 12;
    let p = check(
        "Body count",
        model.nbody == expected,
        &format!("nbody={}, expected={expected}", model.nbody),
    );
    (u32::from(p), 1)
}

// ── Check 2: Joint count and types ──────────────────────────────────────────

fn check_2_joint_count_and_types() -> (u32, u32) {
    let xml = cable_mjcf(8, "", "ball", "s 0 0", "1");
    let model = load(&xml);

    // count=8 → 7 cable bodies → 7 ball joints (initial="ball")
    let njnt = dim(model.njnt);
    let count_ok = njnt == 7;
    let all_ball = (0..njnt).all(|i| model.jnt_type[i] == JointType::Ball as i32);

    let p1 = check("Joint count", count_ok, &format!("njnt={njnt}, expected=7"));
    let p2 = check(
        "All joints are ball",
        all_ball,
        &format!(
            "types: {:?}",
            (0..njnt)
                .map(|i| JointType::try_from(model.jnt_type[i]))
                .collect::<Vec<_>>()
        ),
    );
    (u32::from(p1) + u32::from(p2), 2)
}

// ── Check 3: Contact exclusions ─────────────────────────────────────────────

fn check_3_contact_exclusions() -> (u32, u32) {
    let xml = cable_mjcf(6, "", "none", "s 0 0", "1");
    let model = load(&xml);
    let mut data = mujoco::make_data(&model);

    // count=6 → 5 cable bodies → 4 adjacent exclude pairs
    let exclude_count = dim(model.nexclude);
    let p1 = check(
        "Exclude pair count",
        exclude_count == 4,
        &format!("excludes={exclude_count}, expected=4"),
    );

    // Step and verify no adjacent cable bodies appear in contacts
    step_seconds(&model, &mut data, 2.0);

    let ncon = dim(i64::from(data.ncon));
    let mut adjacent_contact = false;
    for contact in data.contact.iter().take(ncon) {
        if contact.geom[0] >= 0 && contact.geom[1] >= 0 {
            let b1 = model.geom_bodyid[dim(i64::from(contact.geom[0]))];
            let b2 = model.geom_bodyid[dim(i64::from(contact.geom[1]))];
            let sig = (b1.min(b2) << 16) + b1.max(b2);
            if model.exclude_signature.contains(&sig) {
                adjacent_contact = true;
                break;
            }
        }
    }
    let p2 = check(
        "No excluded-pair contacts",
        !adjacent_contact,
        &format!("ncon={}, adjacent_found={adjacent_contact}", data.ncon),
    );
    (u32::from(p1) + u32::from(p2), 2)
}

// ── Check 4: Cable hangs below anchor ───────────────────────────────────────

fn check_4_hangs_below_anchor() -> (u32, u32) {
    // Horizontal cable with high damping, long settling time.
    let xml = cable_mjcf_full(
        "hang-test",
        1.5,
        &CableParams {
            count: 11,
            prefix: "",
            initial: "none",
            curve: "s 0 0",
            size: "1",
            damping: 0.5,
            rgba: "0.8 0.2 0.1 1",
        },
    );
    let model = load(&xml);
    let mut data = mujoco::make_data(&model);

    step_seconds(&model, &mut data, 10.0);

    // Anchor at z=1.5. First cable body (index 2) is pinned at anchor.
    // The pinned body's z may equal anchor_z. All bodies from index 3+
    // should be at or below anchor z after settling (gravity pulls down).
    let anchor_z = body_xpos(&data, 2)[2]; // pinned cable body z = anchor z
    let mut all_below = true;
    let mut min_z = f64::MAX;
    let mut max_z = f64::MIN;

    for i in 3..dim(model.nbody) {
        let z = body_xpos(&data, i)[2];
        if !anchor_z.is_finite() || !z.is_finite() || z > anchor_z + 1e-3 {
            all_below = false;
        }
        min_z = sim_bridge::validation::min_or_nan(min_z, z);
        max_z = sim_bridge::validation::max_or_nan(max_z, z);
    }

    let p = check(
        "Non-pinned cable bodies below anchor",
        all_below,
        &format!("anchor_z={anchor_z:.3}, cable z range=[{min_z:.3}, {max_z:.3}]"),
    );
    (u32::from(p), 1)
}

// ── Check 5: Convergence with more segments ─────────────────────────────────

fn check_5_convergence() -> (u32, u32) {
    // Three cables with 5, 10, 20 segments (count = 6, 11, 21)
    // Use higher damping and longer settling for convergence
    let counts = [6u32, 11, 21];
    let mut tips = Vec::new();

    for &count in &counts {
        let xml = cable_mjcf_full(
            &format!("converge-{count}"),
            1.0,
            &CableParams {
                count,
                prefix: "",
                initial: "none",
                curve: "s 0 0",
                size: "1",
                damping: 0.5,
                rgba: "0.8 0.2 0.1 1",
            },
        );
        let model = load(&xml);
        let mut data = mujoco::make_data(&model);
        step_seconds(&model, &mut data, 20.0);

        // Last cable body = model.nbody - 1
        let tip = body_xpos(&data, dim(model.nbody) - 1);
        tips.push(tip);
    }

    // |tip_10 - tip_20| < |tip_5 - tip_20|
    let err_5_vs_20 = (tips[0] - tips[2]).norm();
    let err_10_vs_20 = (tips[1] - tips[2]).norm();

    let p = check(
        "10-seg closer to 20-seg than 5-seg",
        err_10_vs_20 < err_5_vs_20,
        &format!("err_5v20={err_5_vs_20:.6}, err_10v20={err_10_vs_20:.6}"),
    );
    (u32::from(p), 1)
}

// ── Check 6: Cable preserves total length ───────────────────────────────────

fn check_6_length_preservation() -> (u32, u32) {
    let xml = cable_mjcf(11, "", "none", "s 0 0", "1");
    let model = load(&xml);
    let mut data = mujoco::make_data(&model);

    step_seconds(&model, &mut data, 5.0);

    // Sum distances between consecutive cable bodies (indices 2..nbody).
    // Body positions represent vertices 0..N-1. The last edge (vertex N-1 to N)
    // extends along the last body's local x-axis by edge_length, so we add it.
    let mut inter_body_sum = 0.0;
    for i in 3..dim(model.nbody) {
        let seg = body_xpos(&data, i) - body_xpos(&data, i - 1);
        inter_body_sum += seg.norm();
    }
    // Last edge: size / (count - 1) = 1.0 / 10 = 0.1
    let edge_length = 1.0 / 10.0;
    let total_length = inter_body_sum + edge_length;

    let expected = 1.0;
    let error_pct = ((total_length - expected) / expected).abs() * 100.0;

    let p = check(
        "Total length preserved",
        error_pct < 2.0,
        &format!(
            "length={total_length:.4} (inter-body={inter_body_sum:.4} + last_edge={edge_length:.4}), \
             expected={expected:.1}, error={error_pct:.2}%"
        ),
    );
    (u32::from(p), 1)
}

// ── Check 7: Cosine curve initial shape ─────────────────────────────────────

fn check_7_curve_shape() -> (u32, u32) {
    // curve="sin(s) cos(s) 0" → sin in x, cos in y, zero in z
    // size="1 0.3 2" → length=1, amplitude=0.3, frequency=2
    let xml = cable_mjcf(21, "", "ball", "sin(s) cos(s) 0", "1 0.3 2");
    let model = load(&xml);
    let mut data = mujoco::make_data(&model);

    // Forward kinematics only — don't step, read initial shape
    forward_checked(&model, &mut data).expect("forward");

    // Cable bodies: indices 2..nbody (0=world, 1=anchor)
    let cable_start = 2;
    let cable_end = dim(model.nbody);
    let n_cable = cable_end - cable_start;

    // Check y-positions are not all zero (cosine envelope present)
    let mut has_nonzero_y = false;
    for i in cable_start..cable_end {
        if body_xpos(&data, i)[1].abs() > 0.01 {
            has_nonzero_y = true;
            break;
        }
    }
    let p1 = check(
        "Cosine envelope present (y not all zero)",
        has_nonzero_y,
        &format!("n_cable={n_cable}"),
    );

    // Check smoothness: no consecutive-segment angle > 30°
    let mut max_angle_deg = 0.0_f64;
    for i in (cable_start + 1)..(cable_end - 1) {
        let v1 = body_xpos(&data, i) - body_xpos(&data, i - 1);
        let v2 = body_xpos(&data, i + 1) - body_xpos(&data, i);
        let n1 = v1.norm();
        let n2 = v2.norm();
        if !n1.is_finite() || !n2.is_finite() {
            max_angle_deg = f64::NAN;
        } else if n1 > 1e-12 && n2 > 1e-12 {
            let cos_angle = v1.dot(&v2) / (n1 * n2);
            let angle = cos_angle.clamp(-1.0, 1.0).acos().to_degrees();
            max_angle_deg = sim_bridge::validation::max_or_nan(max_angle_deg, angle);
        }
    }
    let p2 = check(
        "Smooth curve (max angle < 30°)",
        max_angle_deg < 30.0,
        &format!("max_angle={max_angle_deg:.1}°"),
    );

    (u32::from(p1) + u32::from(p2), 2)
}

// ── Check 8: Multiple cables don't interfere ────────────────────────────────

fn check_8_multi_cable_independence() -> (u32, u32) {
    let (a_bodies, a_excl) = build_cable_fragment(&CableParams {
        count: 6,
        prefix: "A",
        initial: "none",
        curve: "s 0 0",
        size: "0.8",
        damping: 0.05,
        rgba: "0.8 0.2 0.1 1",
    });
    let (b_bodies, b_excl) = build_cable_fragment(&CableParams {
        count: 8,
        prefix: "B",
        initial: "none",
        curve: "s 0 0",
        size: "0.8",
        damping: 0.05,
        rgba: "0.2 0.8 0.1 1",
    });

    // Cable A alone
    let xml_a = format!(
        r#"
        <mujoco model="solo-A">
          <option gravity="0 0 -9.81" timestep="0.002" integrator="implicitfast"/>
          <worldbody>
            <body name="anchor" pos="0 0 1">
{a_bodies}
            </body>
          </worldbody>
          <contact>
{a_excl}          </contact>
        </mujoco>
        "#
    );

    // Cable A + Cable B together
    let xml_ab = format!(
        r#"
        <mujoco model="dual-AB">
          <option gravity="0 0 -9.81" timestep="0.002" integrator="implicitfast"/>
          <worldbody>
            <body name="anchor_A" pos="0 0 1">
{a_bodies}
            </body>
            <body name="anchor_B" pos="2 0 1">
{b_bodies}
            </body>
          </worldbody>
          <contact>
{a_excl}{b_excl}          </contact>
        </mujoco>
        "#
    );

    let model_a = load(&xml_a);
    let mut data_a = mujoco::make_data(&model_a);
    step_seconds(&model_a, &mut data_a, 3.0);

    let model_ab = load(&xml_ab);
    let mut data_ab = mujoco::make_data(&model_ab);
    step_seconds(&model_ab, &mut data_ab, 3.0);

    // Compare cable A body positions: solo vs dual
    // Solo: cable A bodies at indices 2..7 (world=0, anchor=1, 5 cable bodies)
    // Dual: cable A bodies at indices 2..7 (world=0, anchor_A=1, 5 cable A bodies)
    //       cable B bodies at 8..15 (anchor_B=7, 7 cable B bodies)
    let mut max_diff = 0.0_f64;
    let cable_a_count = dim(model_a.nbody) - 2; // 5 cable bodies
    for i in 0..cable_a_count {
        let solo_idx = i + 2;
        let dual_idx = i + 2;
        let diff = (body_xpos(&data_a, solo_idx) - body_xpos(&data_ab, dual_idx)).norm();
        max_diff = sim_bridge::validation::max_or_nan(max_diff, diff);
    }

    let p = check(
        "Cable A independent of cable B",
        max_diff < 1e-10,
        &format!("max_pos_diff={max_diff:.2e}"),
    );
    (u32::from(p), 1)
}

// ── Main ─────────────────────────────────────────────────────────────────────

fn main() {
    println!("=== Composites — Stress Test ===\n");

    let checks: &[(&str, fn() -> (u32, u32))] = &[
        ("Body count", check_1_body_count),
        ("Joint count and types", check_2_joint_count_and_types),
        ("Contact exclusions", check_3_contact_exclusions),
        ("Cable hangs below anchor", check_4_hangs_below_anchor),
        ("Convergence with segments", check_5_convergence),
        ("Length preservation", check_6_length_preservation),
        ("Cosine curve shape", check_7_curve_shape),
        ("Multi-cable independence", check_8_multi_cable_independence),
    ];

    let mut total = 0u32;
    let mut passed = 0u32;

    for (i, (label, func)) in checks.iter().enumerate() {
        println!("-- {}. {} --", i + 1, label);
        let (p, t) = func();
        passed += p;
        total += t;
        println!();
    }

    println!("============================================================");
    println!("  TOTAL: {passed}/{total} checks passed");
    if passed == total {
        println!("  ALL PASS");
    } else {
        println!("  {} FAILED", total - passed);
        std::process::exit(1);
    }
}
