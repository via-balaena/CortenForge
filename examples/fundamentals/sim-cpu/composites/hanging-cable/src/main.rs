//! Hanging Cable — Pendulum Chain Under Gravity
//!
//! Three cable composites pinned at one end, hanging freely under gravity.
//! Different segment counts (5, 10, 20) show how resolution affects the
//! equilibrium shape. More segments produce a smoother curve that converges
//! toward the continuous catenary.
//!
//! Validates:
//! - All cable tips hang below anchor (gravity works)
//! - 10-seg tip closer to 20-seg tip than 5-seg (convergence)
//! - All cables settle (max angular velocity < threshold)
//!
//! Run with: `cargo run -p example-composite-hanging-cable --release`

#![allow(
    clippy::doc_markdown,
    clippy::needless_pass_by_value,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::let_underscore_must_use,
    clippy::suboptimal_flops,
    clippy::cast_precision_loss,
    clippy::struct_field_names
)]

use std::fmt::Write as _;

use bevy::prelude::*;
use mujoco::MjModel;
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

/// Generate explicit MuJoCo 4.1 nested-body XML (and adjacent contact
/// exclusions) for a straight cable pinned at one end (`initial="none"`).
fn build_straight_cable_xml(prefix: &str, count: usize, rgba: &str) -> (String, String) {
    let num_bodies = count - 1;
    let step = 0.8 / num_bodies as f64;
    let mut bodies = String::new();
    let mut excludes = String::new();

    let body_name = |ix: usize| -> String {
        if ix == 0 {
            format!("{prefix}B_first")
        } else if ix + 1 == num_bodies {
            format!("{prefix}B_last")
        } else {
            format!("{prefix}B_{ix}")
        }
    };

    for ix in 0..num_bodies {
        let name = body_name(ix);
        let pos_x = if ix == 0 { 0.0 } else { step };
        writeln!(bodies, r#"<body name="{name}" pos="{pos_x:.12} 0 0">"#).expect("fmt");
        if ix > 0 {
            let joint_name = if ix + 1 == num_bodies {
                format!("{prefix}J_last")
            } else {
                format!("{prefix}J_{ix}")
            };
            writeln!(
                bodies,
                r#"  <joint name="{joint_name}" type="ball" damping="0.4"/>"#
            )
            .expect("fmt");
        }
        writeln!(
            bodies,
            r#"  <geom name="{prefix}G{ix}" type="capsule" fromto="0 0 0 {step:.12} 0 0" size="0.012" rgba="{rgba}" density="500" contype="0" conaffinity="0"/>"#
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

/// Three cables side by side: 5 segments (red), 10 segments (green), 20
/// segments (blue). All pinned at one end (`initial="none"`), same total
/// length (0.8m), same density, same damping. Capsule geoms for a rope-like
/// look. Ground plane for spatial reference.
fn build_mjcf() -> String {
    let (c5_bodies, c5_excl) = build_straight_cable_xml("C5", 6, "0.9 0.25 0.2 1");
    let (c10_bodies, c10_excl) = build_straight_cable_xml("C10", 11, "0.2 0.8 0.3 1");
    let (c20_bodies, c20_excl) = build_straight_cable_xml("C20", 21, "0.2 0.4 0.9 1");

    format!(
        r#"
<mujoco model="hanging-cable">
  <option gravity="0 0 -9.81" timestep="0.002" integrator="implicitfast"/>

  <worldbody>
    <!-- Ground plane for spatial reference -->
    <geom name="floor" type="plane" size="2 2 0.01" rgba="0.25 0.25 0.28 1"
          pos="0 0 0" contype="0" conaffinity="0"/>

    <!-- 5-segment cable (red) — count=6 vertices → 5 bodies -->
    <body name="anchor_5" pos="-0.4 0 1.2">
{c5_bodies}
    </body>

    <!-- 10-segment cable (green) — count=11 vertices → 10 bodies -->
    <body name="anchor_10" pos="0 0 1.2">
{c10_bodies}
    </body>

    <!-- 20-segment cable (blue) — count=21 vertices → 20 bodies -->
    <body name="anchor_20" pos="0.4 0 1.2">
{c20_bodies}
    </body>

    <!-- Anchor bar for visual context -->
    <geom name="bar" type="box" size="0.55 0.015 0.015"
          pos="0 0 1.2" rgba="0.5 0.5 0.5 1"
          contype="0" conaffinity="0"/>
  </worldbody>

  <contact>
{c5_excl}{c10_excl}{c20_excl}  </contact>
</mujoco>
"#
    )
}

// ── Cable body indices ──────────────────────────────────────────────────────

/// Body layout (from MJCF expansion):
///   0 = world
///   1 = anchor_5     →  2..6   = C5 cable (5 bodies)
///   7 = anchor_10    →  8..17  = C10 cable (10 bodies)
///  18 = anchor_20    → 19..38  = C20 cable (20 bodies)
///
/// We look up by name at startup to avoid hard-coding indices.
struct CableInfo {
    /// Body index of the last cable body (tip)
    tip_5: usize,
    tip_10: usize,
    tip_20: usize,
}

impl CableInfo {
    fn from_model(model: &MjModel) -> Self {
        Self {
            tip_5: body_id(model, "C5B_last").expect("C5B_last"),
            tip_10: body_id(model, "C10B_last").expect("C10B_last"),
            tip_20: body_id(model, "C20B_last").expect("C20B_last"),
        }
    }
}

// ── Bevy App ────────────────────────────────────────────────────────────────

fn main() {
    println!("=== CortenForge: Hanging Cable ===");
    println!("  Three cables pinned at one end, hanging under gravity");
    println!("  Red: 5 segments | Green: 10 segments | Blue: 20 segments");
    println!("  More segments = smoother curve, converging to catenary");
    println!("  Orbit: left-drag | Pan: right-drag | Zoom: scroll\n");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "CortenForge — Hanging Cable".into(),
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
                    let info = CableInfo::from_model(m);
                    let t5 = body_xpos(d, info.tip_5);
                    let t10 = body_xpos(d, info.tip_10);
                    let t20 = body_xpos(d, info.tip_20);
                    format!(
                        "tip_5=({:.3},{:.3},{:.3})  tip_10=({:.3},{:.3},{:.3})  tip_20=({:.3},{:.3},{:.3})",
                        t5[0], t5[1], t5[2],
                        t10[0], t10[1], t10[2],
                        t20[0], t20[1], t20[2],
                    )
                }),
        )
        .add_systems(Startup, setup)
        .add_systems(Update, (tick_physics_delay, step_physics_realtime.run_if(physics_delay_elapsed)).chain())
        .add_systems(
            PostUpdate,
            (
                sync_geom_transforms,
                validation_system,
                hang_diagnostics,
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
    // Run forward kinematics so geoms have valid initial positions
    forward_checked(&model, &mut data).expect("initial forward");

    println!(
        "  Model: {} bodies, {} joints, {} geoms\n",
        model.nbody, model.njnt, model.ngeom
    );

    // Use MJCF rgba colors directly — no material overrides needed
    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model,
        &data,
        &[],
    );

    spawn_example_camera(
        &mut commands,
        Vec3::new(0.0, 0.7, 0.0), // center between bar (y=1.2) and tips (y≈0.2)
        2.5,                      // distance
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
    hud.section("Hanging Cable — Resolution Comparison");

    let info = CableInfo::from_model(&model);
    let t5 = body_xpos(&data, info.tip_5);
    let t10 = body_xpos(&data, info.tip_10);
    let t20 = body_xpos(&data, info.tip_20);

    hud.scalar("t", data.time, 1);
    hud.vec3("5-seg  tip", t5.as_slice(), 3);
    hud.vec3("10-seg tip", t10.as_slice(), 3);
    hud.vec3("20-seg tip", t20.as_slice(), 3);
}

// ── Validation ──────────────────────────────────────────────────────────────

const ANCHOR_Z: f64 = 1.2;

fn hang_diagnostics(
    model: Res<PhysicsModel>,
    data: Res<PhysicsData>,
    mut harness: ResMut<ValidationHarness>,
) {
    if !harness.take_reported() {
        return;
    }

    let info = CableInfo::from_model(&model);

    // Check 1-3: each cable tip below anchor
    let tip_5 = body_xpos(&data, info.tip_5);
    let tip_10 = body_xpos(&data, info.tip_10);
    let tip_20 = body_xpos(&data, info.tip_20);
    let tip_5_z = tip_5[2];
    let tip_10_z = tip_10[2];
    let tip_20_z = tip_20[2];

    // Check 4: convergence — 10 closer to 20 than 5 is
    let err_5v20 = (tip_5 - tip_20).norm();
    let err_10v20 = (tip_10 - tip_20).norm();

    // Check 5: all cables settled (max angular velocity < threshold)
    let max_qvel = data.qvel.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));

    let checks = vec![
        Check {
            name: "5-seg tip below anchor",
            pass: tip_5_z < ANCHOR_Z,
            detail: format!("tip_z={tip_5_z:.3}, anchor_z={ANCHOR_Z}"),
        },
        Check {
            name: "10-seg tip below anchor",
            pass: tip_10_z < ANCHOR_Z,
            detail: format!("tip_z={tip_10_z:.3}, anchor_z={ANCHOR_Z}"),
        },
        Check {
            name: "20-seg tip below anchor",
            pass: tip_20_z < ANCHOR_Z,
            detail: format!("tip_z={tip_20_z:.3}, anchor_z={ANCHOR_Z}"),
        },
        Check {
            name: "Convergence: 10 vs 20",
            pass: err_10v20 < err_5v20,
            detail: format!("err_5v20={err_5v20:.4}, err_10v20={err_10v20:.4}"),
        },
        Check {
            name: "All cables settled",
            pass: max_qvel < 0.1,
            detail: format!("max_qvel={max_qvel:.4}"),
        },
    ];
    let _ = print_report("Hanging Cable (t=15s)", &checks);
}
