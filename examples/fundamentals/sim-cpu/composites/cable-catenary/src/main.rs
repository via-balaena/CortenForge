//! Cable Catenary — Both-Ends-Fixed Passive Sag
//!
//! A cable composite pinned at both ends sags under its own weight into a
//! catenary shape. The left end is pinned via `initial="none"` (no joint on
//! the first body). The right end is pinned via an equality `connect`
//! constraint that attaches the cable tip to the right pylon.
//!
//! Validates:
//! - Cable sags below anchor height
//! - Cable settles (max angular velocity < threshold)
//! - Horizontal span preserved (endpoints stay at pylons)
//! - Sag is symmetric (left and right halves match)
//!
//! Run with: `cargo run -p example-composite-cable-catenary --release`

#![allow(
    clippy::doc_markdown,
    clippy::needless_pass_by_value,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::let_underscore_must_use,
    clippy::suboptimal_flops,
    clippy::cast_precision_loss,
    clippy::unwrap_used
)]

use std::f64::consts::PI;
use std::fmt::Write as _;

use bevy::prelude::*;
use mujoco::MjData;
use sim_bevy::camera::OrbitCameraPlugin;
use sim_bevy::examples::{
    PhysicsDelay, PhysicsHud, ValidationHarness, physics_delay_elapsed, render_physics_hud,
    spawn_example_camera, spawn_physics_hud, tick_physics_delay, validation_system,
};
use sim_bevy::model_data::{
    PhysicsAccumulator, PhysicsData, PhysicsModel, spawn_model_geoms, step_physics_realtime,
    sync_geom_transforms,
};
use sim_bridge::validation::{Check, print_report};
use sim_bridge::{body_id, body_xpos, forward_checked, load_xml};

// ── MJCF Model ──────────────────────────────────────────────────────────────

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
            let (orth_binorm, _) = normalize3(cross3(tangent, seed));
            let (orth_norm, _) = normalize3(cross3(orth_binorm, tangent));
            *normal = orth_norm;
            binorm = orth_binorm;
        } else {
            let (init_norm, _) = normalize3(cross3(binorm, tangent));
            *normal = init_norm;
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
        let (rot_norm, _) = normalize3(rot_vec_quat(*normal, darboux));
        *normal = rot_norm;
        let (rot_binorm, _) = normalize3(cross3(tangent, *normal));
        rot_binorm
    };
    (frame2quat([tangent, *normal, binormal]), length)
}

fn build_cable_bodies() -> (String, String) {
    let count = 16_usize;
    let num_bodies = count - 1;
    let offset = [0.0, 0.0, 0.4];
    let verts: Vec<[f64; 3]> = (0..count)
        .map(|ix| {
            let frac = ix as f64 / num_bodies as f64;
            [frac * 1.0, 0.0, 0.2 * (PI * frac).sin()]
        })
        .collect();

    let body_name = |ix: usize| -> String {
        if ix == 0 {
            "AB_first".to_owned()
        } else if ix + 1 == num_bodies {
            "AB_last".to_owned()
        } else {
            format!("AB_{ix}")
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
            (
                [
                    offset[0] + verts[0][0],
                    offset[1] + verts[0][1],
                    offset[2] + verts[0][2],
                ],
                curr_quat,
            )
        } else {
            let inv_prev = [prev_quat[0], -prev_quat[1], -prev_quat[2], -prev_quat[3]];
            ([length_prev, 0.0, 0.0], mulquat(inv_prev, curr_quat))
        };
        prev_quat = curr_quat;

        let name = body_name(ix);
        let joint_name = if ix == 0 {
            "AJ_first".to_owned()
        } else if ix + 1 == num_bodies {
            "AJ_last".to_owned()
        } else {
            format!("AJ_{ix}")
        };
        writeln!(
            bodies,
            r#"<body name="{name}" pos="{:.12} {:.12} {:.12}" quat="{:.12} {:.12} {:.12} {:.12}">"#,
            pos[0], pos[1], pos[2], quat[0], quat[1], quat[2], quat[3]
        )
        .expect("fmt");
        writeln!(
            bodies,
            r#"  <joint name="{joint_name}" type="ball" damping="0.05"/>"#
        )
        .expect("fmt");
        writeln!(
            bodies,
            r#"  <geom name="AG{ix}" type="capsule" fromto="0 0 0 {length:.12} 0 0" size="0.01" rgba="0.9 0.75 0.2 1" density="800" contype="0" conaffinity="0"/>"#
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

/// Build explicit MuJoCo 4.1 nested-body MJCF for a 15-segment bowed cable
/// (`curve="s 0 sin(s)"`, `size="1.0 0.2 1.0"`, `offset="0 0 0.4"`) pinned
/// between the two pylons.
fn build_mjcf() -> String {
    let (bodies, excludes) = build_cable_bodies();
    format!(
        r#"
<mujoco model="cable-catenary">
  <option gravity="0 0 -9.81" timestep="0.002" integrator="implicitfast"
          solver="Newton" iterations="50"/>

  <worldbody>
    <!-- Ground plane -->
    <geom name="floor" type="plane" size="2 2 0.01" rgba="0.25 0.25 0.28 1"
          pos="0 0 0" contype="0" conaffinity="0"/>

    <!-- Left pylon -->
    <body name="pylon_L" pos="-0.5 0 0.8">
      <geom name="pylon_L_geom" type="box" size="0.025 0.025 0.4"
            rgba="0.5 0.5 0.5 1" contype="0" conaffinity="0"/>

      <!-- Cable: 15 segments, gold, starts with sine-dip for slack -->
{bodies}
    </body>

    <!-- Right pylon -->
    <body name="pylon_R" pos="0.5 0 0.8">
      <geom name="pylon_R_geom" type="box" size="0.025 0.025 0.4"
            rgba="0.5 0.5 0.5 1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>

  <contact>
{excludes}  </contact>

  <equality>
    <!-- Pin cable tip to right pylon top.
         anchor = S_last position in AB_last's local frame.
         Last segment is nearly straight (sine ≈ 0 near endpoints),
         so edge_length ≈ 1.0/15 = 0.06667. -->
    <connect body1="AB_last" body2="pylon_R"
             anchor="0.06667 0 0" solref="0.002 1.0"/>
  </equality>
</mujoco>
"#
    )
}

// ── Constants ───────────────────────────────────────────────────────────────

const ANCHOR_Z: f64 = 1.2;

// ── Bevy App ────────────────────────────────────────────────────────────────

fn main() {
    println!("=== CortenForge: Cable Catenary ===");
    println!("  Both-ends-fixed cable sagging under own weight");
    println!("  Gold cable, 15 segments, 1.0m span between gray pylons");
    println!("  Orbit: left-drag | Pan: right-drag | Zoom: scroll\n");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "CortenForge — Cable Catenary".into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(OrbitCameraPlugin)
        .init_resource::<PhysicsAccumulator>()
        .init_resource::<PhysicsHud>()
        .insert_resource(PhysicsDelay::new(2.0))
        .insert_resource(
            ValidationHarness::new()
                .report_at(15.0)
                .print_every(2.0)
                .display(|m, d| {
                    let first = body_id(m, "AB_first").unwrap();
                    let last = body_id(m, "AB_last").unwrap();
                    let (sag, _) = compute_sag(d, first, last);
                    let span = (body_xpos(d, last)[0] - body_xpos(d, first)[0]).abs();
                    format!("sag={sag:.4}  span={span:.4}")
                }),
        )
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                tick_physics_delay,
                step_physics_realtime.run_if(physics_delay_elapsed),
            )
                .chain(),
        )
        .add_systems(
            PostUpdate,
            (
                sync_geom_transforms,
                validation_system,
                catenary_diagnostics,
                update_hud,
                render_physics_hud,
            )
                .chain(),
        )
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let model = load_xml(&build_mjcf()).expect("MJCF should parse");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("initial forward");

    println!(
        "  Model: {} bodies, {} joints, {} geoms, {} eq constraints\n",
        model.nbody, model.njnt, model.ngeom, model.neq
    );

    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model,
        &data,
        &[],
    );

    // Side view: camera looks along Y axis at the cable profile
    spawn_example_camera(
        &mut commands,
        Vec3::new(0.0, 0.9, 0.0), // center between anchor z=1.2 and sagged cable
        2.0,                      // distance
        std::f32::consts::FRAC_PI_2, // azimuth: 90° — face the X-Z plane
        0.15,                     // slight elevation
    );

    spawn_physics_hud(&mut commands);

    commands.insert_resource(PhysicsModel(model));
    commands.insert_resource(PhysicsData(data));
}

// ── HUD ─────────────────────────────────────────────────────────────────────

fn update_hud(model: Res<PhysicsModel>, data: Res<PhysicsData>, mut hud: ResMut<PhysicsHud>) {
    hud.clear();
    hud.section("Cable Catenary — Both-Ends-Fixed");

    let first = body_id(&model, "AB_first").unwrap();
    let last = body_id(&model, "AB_last").unwrap();
    let (sag, _) = compute_sag(&data, first, last);
    let span = (body_xpos(&data, last)[0] - body_xpos(&data, first)[0]).abs();

    hud.scalar("t", data.time, 1);
    hud.scalar("sag depth", sag, 4);
    hud.scalar("span", span, 3);
}

// ── Helpers ─────────────────────────────────────────────────────────────────

/// Compute sag depth and the body index of the lowest point.
/// Sag = anchor_z - min(body_z) over all cable bodies.
fn compute_sag(data: &MjData, first: usize, last: usize) -> (f64, usize) {
    let mut min_z = f64::MAX;
    let mut min_idx = first;
    for i in first..=last {
        let z = body_xpos(data, i)[2];
        if z < min_z {
            min_z = z;
            min_idx = i;
        }
    }
    (ANCHOR_Z - min_z, min_idx)
}

// ── Validation ──────────────────────────────────────────────────────────────

fn catenary_diagnostics(
    model: Res<PhysicsModel>,
    data: Res<PhysicsData>,
    mut harness: ResMut<ValidationHarness>,
) {
    if !harness.take_reported() {
        return;
    }

    let first = body_id(&model, "AB_first").unwrap();
    let last = body_id(&model, "AB_last").unwrap();

    // Sag depth
    let (sag, _) = compute_sag(&data, first, last);

    // Settled check
    let max_qvel = data.qvel.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));

    // Span preservation
    let span = (body_xpos(&data, last)[0] - body_xpos(&data, first)[0]).abs();
    let span_err = (span - 1.0).abs();

    // Symmetry: compare sag depth of left half vs right half
    let n_cable = last - first + 1;
    let mid = first + n_cable / 2;
    let mut min_z_left = f64::MAX;
    let mut min_z_right = f64::MAX;
    for i in first..mid {
        min_z_left = min_z_left.min(body_xpos(&data, i)[2]);
    }
    for i in mid..=last {
        min_z_right = min_z_right.min(body_xpos(&data, i)[2]);
    }
    let sag_left = ANCHOR_Z - min_z_left;
    let sag_right = ANCHOR_Z - min_z_right;
    let sag_asym = (sag_left - sag_right).abs();

    let checks = vec![
        Check {
            name: "Cable sags below anchors",
            pass: sag > 0.0,
            detail: format!("sag_depth={sag:.4}"),
        },
        Check {
            name: "Cable settled",
            pass: max_qvel < 0.01,
            detail: format!("max_qvel={max_qvel:.4}"),
        },
        Check {
            name: "Span preserved",
            pass: span_err < 0.07,
            detail: format!("span={span:.4}, error={span_err:.4}"),
        },
        Check {
            name: "Symmetric sag",
            pass: sag_asym < 0.01,
            detail: format!("left={sag_left:.4}, right={sag_right:.4}, diff={sag_asym:.4}"),
        },
    ];
    let _ = print_report("Cable Catenary (t=15s)", &checks);
}
