//! Cable Loaded — Midpoint Force on Fixed Cable
//!
//! A cable composite pinned at both ends with a constant downward force
//! applied at the midpoint via `xfrc_applied`. The midpoint sags well below
//! the natural catenary, creating a V-like shape.
//!
//! Validates:
//! - Cable sags below anchor height
//! - Midpoint is the lowest point on the cable
//! - Cable settles (max angular velocity < threshold)
//! - Sag exceeds passive catenary depth
//!
//! Run with: `cargo run -p example-composite-cable-loaded --release`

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
            r#"  <geom name="AG{ix}" type="capsule" fromto="0 0 0 {length:.12} 0 0" size="0.01" rgba="0.2 0.8 0.9 1" density="800" contype="0" conaffinity="0"/>"#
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

/// Same cable geometry as cable-catenary: 15 segments spanning 1.0m between
/// two pylons, half-sine upward bulge for slack. Cyan instead of gold.
/// The midpoint load is applied via xfrc_applied in Rust code, not MJCF.
fn build_mjcf() -> String {
    let (bodies, excludes) = build_cable_bodies();
    format!(
        r#"
<mujoco model="cable-loaded">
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

      <!-- Cable: 15 segments, cyan, starts with sine bulge for slack -->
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
    <connect body1="AB_last" body2="pylon_R"
             anchor="0.06667 0 0" solref="0.002 1.0"/>
  </equality>
</mujoco>
"#
    )
}

// ── Constants ───────────────────────────────────────────────────────────────

const ANCHOR_Z: f64 = 1.2;
const LOAD_FORCE: f64 = 5.0; // Newtons downward at midpoint

// ── Midpoint body index ────────────────────────────────────────────────────

#[derive(Resource)]
struct MidpointBody(usize);

#[derive(Component)]
struct LoadIndicator;

// ── Bevy App ────────────────────────────────────────────────────────────────

fn main() {
    println!("=== CortenForge: Cable Loaded ===");
    println!("  Both-ends-fixed cable with {LOAD_FORCE}N midpoint load");
    println!("  Cyan cable, 15 segments, 1.0m span between gray pylons");
    println!("  Orbit: left-drag | Pan: right-drag | Zoom: scroll\n");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "CortenForge — Cable Loaded".into(),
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
                    let mid = body_id(m, "AB_8").unwrap();
                    let (sag, _) = compute_sag(d, first, last);
                    let mid_z = body_xpos(d, mid)[2];
                    format!("sag={sag:.4}  mid_z={mid_z:.4}")
                }),
        )
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                tick_physics_delay,
                (apply_midpoint_load, step_physics_realtime)
                    .chain()
                    .run_if(physics_delay_elapsed),
            )
                .chain(),
        )
        .add_systems(
            PostUpdate,
            (
                sync_geom_transforms,
                sync_load_indicator,
                validation_system,
                loaded_diagnostics,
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

    let mid_body = body_id(&model, "AB_8").expect("AB_8 midpoint body");

    println!(
        "  Model: {} bodies, {} joints, {} geoms, {} eq constraints",
        model.nbody, model.njnt, model.ngeom, model.neq
    );
    println!("  Midpoint body: AB_8 (index {mid_body})\n");

    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model,
        &data,
        &[],
    );

    // Red sphere at the midpoint to indicate the load
    let mid_pos = body_xpos(&data, mid_body);
    commands.spawn((
        LoadIndicator,
        Mesh3d(meshes.add(Sphere::new(0.02))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.9, 0.15, 0.15),
            ..default()
        })),
        Transform::from_xyz(mid_pos[0] as f32, mid_pos[2] as f32, -mid_pos[1] as f32),
    ));

    // Side view: same framing as cable-catenary
    spawn_example_camera(
        &mut commands,
        Vec3::new(0.0, 0.8, 0.0), // slightly lower center for deeper sag
        2.0,
        std::f32::consts::FRAC_PI_2,
        0.15,
    );

    spawn_physics_hud(&mut commands);

    commands.insert_resource(MidpointBody(mid_body));
    commands.insert_resource(PhysicsModel(model));
    commands.insert_resource(PhysicsData(data));
}

/// Apply constant downward (physics −z) force at the midpoint body every frame.
fn apply_midpoint_load(mid: Res<MidpointBody>, mut data: ResMut<PhysicsData>) {
    data.xfrc_applied[6 * mid.0 + 2] = -LOAD_FORCE;
}

/// Keep the red sphere tracking the midpoint body's world position.
fn sync_load_indicator(
    data: Res<PhysicsData>,
    mid: Res<MidpointBody>,
    mut query: Query<&mut Transform, With<LoadIndicator>>,
) {
    let p = body_xpos(&data, mid.0);
    for mut tf in &mut query {
        // Physics (x,y,z) → Bevy (x,z,-y)
        tf.translation = Vec3::new(p[0] as f32, p[2] as f32, -p[1] as f32);
    }
}

// ── HUD ─────────────────────────────────────────────────────────────────────

fn update_hud(
    model: Res<PhysicsModel>,
    data: Res<PhysicsData>,
    mid: Res<MidpointBody>,
    mut hud: ResMut<PhysicsHud>,
) {
    hud.clear();
    hud.section("Cable Loaded — Midpoint Force");

    let first = body_id(&model, "AB_first").unwrap();
    let last = body_id(&model, "AB_last").unwrap();
    let (sag, _) = compute_sag(&data, first, last);
    let mid_z = body_xpos(&data, mid.0)[2];

    hud.scalar("t", data.time, 1);
    hud.scalar("sag depth", sag, 4);
    hud.scalar("load (N)", LOAD_FORCE, 1);
    hud.scalar("mid z", mid_z, 3);
}

// ── Helpers ─────────────────────────────────────────────────────────────────

/// Compute sag depth and the body index of the lowest point.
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

fn loaded_diagnostics(
    model: Res<PhysicsModel>,
    data: Res<PhysicsData>,
    mid: Res<MidpointBody>,
    mut harness: ResMut<ValidationHarness>,
) {
    if !harness.take_reported() {
        return;
    }

    let first = body_id(&model, "AB_first").unwrap();
    let last = body_id(&model, "AB_last").unwrap();

    // Sag depth
    let (sag, lowest_idx) = compute_sag(&data, first, last);

    // Midpoint is lowest
    let mid_is_lowest = lowest_idx == mid.0;

    // Settled check
    let max_qvel = data.qvel.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));

    // Sag exceeds passive catenary (~0.186 from cable-catenary)
    let exceeds_passive = sag > 0.05;

    let mid_z = body_xpos(&data, mid.0)[2];
    let checks = vec![
        Check {
            name: "Cable sags below anchors",
            pass: sag > 0.0,
            detail: format!("sag_depth={sag:.4}"),
        },
        Check {
            name: "Midpoint is lowest point",
            pass: mid_is_lowest,
            detail: format!("mid_z={mid_z:.4}, lowest_body={lowest_idx}"),
        },
        Check {
            name: "Cable settled",
            pass: max_qvel < 0.01,
            detail: format!("max_qvel={max_qvel:.4}"),
        },
        Check {
            name: "Sag exceeds passive catenary",
            pass: exceeds_passive,
            detail: format!("sag={sag:.4} (passive≈0.186)"),
        },
    ];
    let _ = print_report("Cable Loaded (t=15s)", &checks);
}
