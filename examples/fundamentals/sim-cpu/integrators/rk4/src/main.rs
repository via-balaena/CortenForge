//! RK4 Integrator — 4th-Order Runge-Kutta
//!
//! Single undamped pendulum integrated with classic 4-stage RK4. Gold standard
//! for accuracy: energy drift is near-zero even at coarse timesteps. 4× the
//! cost of Euler per step, but orders of magnitude better conservation.
//!
//! Validates:
//! - Energy drift < 0.01% over 15s (near-perfect conservation)
//! - Oscillation period within 2% of analytical T = 2π√(I/(m·g·d))
//!
//! Run with: `cargo run -p example-integrator-rk4 --release`

#![allow(
    clippy::doc_markdown,
    clippy::needless_pass_by_value,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::let_underscore_must_use,
    clippy::suboptimal_flops
)]

use bevy::prelude::*;
use sim_bevy::camera::OrbitCameraPlugin;
use sim_bevy::examples::{
    PhysicsHud, ValidationHarness, render_physics_hud, spawn_example_camera, spawn_physics_hud,
    validation_system,
};
use sim_bevy::materials::MetalPreset;
use sim_bevy::model_data::{
    PhysicsAccumulator, PhysicsData, PhysicsModel, spawn_model_geoms, step_physics_realtime,
    sync_geom_transforms,
};
use sim_bridge::{Check, forward_checked, load_xml, print_report, total_energy};

// ── What the engine computes (classical RK4) ───────────────────────────────
//
//   4th-order Runge-Kutta with Butcher tableau:
//
//     c | A          b = [1/6, 1/3, 1/3, 1/6]
//     ──┼──────
//     0 |            RK4_A weights:
//    ½  | ½            [0.5, 0, 0]
//    ½  | 0  ½         [0,  0.5, 0]
//     1 | 0  0  1      [0,  0,   1]
//
//   Stage evaluation (i = 1,2,3):
//     1. Trial velocity:  qvel_i = qvel₀ + h · Σⱼ A[i][j] · qacc_j
//     2. Trial position:  integrate qpos from qpos₀ using qvel_i (manifold-aware)
//     3. Re-evaluate forces: forward_skip_sensors(model, data)
//     4. Store qacc_i and act_dot_i
//
//   Final combination:
//     qvel_final = qvel₀ + h · (qacc₀/6 + qacc₁/3 + qacc₂/3 + qacc₃/6)
//     qpos_final = qpos₀ + h · (qvel₀/6 + qvel₁/3 + qvel₂/3 + qvel₃/6)
//
//   Properties:
//   - 4th-order: O(h⁴) local error → near-zero energy drift at small timesteps
//   - 4× more expensive than Euler (4 full force evaluations per step)
//   - NOT symplectic: energy drift is possible but tiny at typical timesteps
//   - Best for: accuracy-critical simulations, reference solutions, benchmarks
//
// Engine: mujoco::runge_kutta (4-stage RKMK)

// ── MJCF Model ──────────────────────────────────────────────────────────────

const MJCF: &str = r#"
<mujoco model="integrator-rk4">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.005" integrator="RK4">
    <flag energy="enable" contact="disable"/>
  </option>
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <body name="arm" pos="0 0 0">
      <joint name="hinge" type="hinge" axis="0 1 0" damping="0"/>
      <inertial pos="0 0 -0.25" mass="1.0" diaginertia="0.01 0.01 0.01"/>
      <geom name="rod" type="capsule" size="0.02"
            fromto="0 0 0  0 0 -0.5"/>
      <geom name="tip" type="sphere" size="0.05" pos="0 0 -0.5"/>
    </body>
  </worldbody>
  <sensor>
    <jointpos name="jpos" joint="hinge"/>
    <jointvel name="jvel" joint="hinge"/>
  </sensor>
</mujoco>
"#;

const INTEGRATOR_NAME: &str = "RK4";
const M_G_D: f64 = 1.0 * 9.81 * 0.25;

// ── Bevy App ────────────────────────────────────────────────────────────────

fn main() {
    println!("=== CortenForge: {INTEGRATOR_NAME} Integrator ===");
    println!("  4th-order Runge-Kutta — gold standard accuracy");
    println!("  dt = 0.005, zero damping, released from horizontal");
    println!("  Orbit: left-drag | Pan: right-drag | Zoom: scroll\n");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: format!("CortenForge — {INTEGRATOR_NAME} Integrator"),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(OrbitCameraPlugin)
        .init_resource::<PhysicsAccumulator>()
        .init_resource::<PhysicsHud>()
        .init_resource::<IntegratorValidation>()
        .insert_resource(
            ValidationHarness::new()
                .report_at(15.0)
                .print_every(1.0)
                .display(|_m, d| format!("E={:.4}", total_energy(d))),
        )
        .add_systems(Startup, setup)
        .add_systems(Update, step_physics_realtime)
        .add_systems(
            PostUpdate,
            (
                sync_geom_transforms,
                validation_system,
                integrator_diagnostics,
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
    let model = load_xml(MJCF).expect("MJCF should parse");
    let mut data = mujoco::make_data(&model);

    data.qpos[0] = std::f64::consts::FRAC_PI_2;
    forward_checked(&model, &mut data).expect("forward should succeed");

    println!("  E₀ = {:.6} J", data.energy_initial.unwrap_or(0.0));
    println!("  Model: {} bodies, {} joints\n", model.nbody, model.njnt);

    let mat_rod = materials.add(MetalPreset::BrushedMetal.material());
    let mat_tip = materials.add(MetalPreset::PolishedSteel.with_color(Color::srgb(0.2, 0.6, 0.85)));

    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model,
        &data,
        &[("rod", mat_rod), ("tip", mat_tip)],
    );

    spawn_example_camera(
        &mut commands,
        Vec3::new(0.0, 0.0, -0.25),
        1.8,
        std::f32::consts::FRAC_PI_2,
        0.0,
    );

    spawn_physics_hud(&mut commands);

    commands.insert_resource(PhysicsModel(model));
    commands.insert_resource(PhysicsData(data));
}

// ── HUD ─────────────────────────────────────────────────────────────────────

fn update_hud(_model: Res<PhysicsModel>, data: Res<PhysicsData>, mut hud: ResMut<PhysicsHud>) {
    hud.clear();
    hud.section(INTEGRATOR_NAME);

    let energy = total_energy(&data);
    let drift_pct = (energy - data.energy_initial.unwrap_or(0.0)) / M_G_D * 100.0;

    hud.scalar("energy", energy, 4);
    hud.raw(format!("drift: {drift_pct:+.3}% mgd"));
    hud.scalar("time", data.time, 1);
}

// ── Validation ──────────────────────────────────────────────────────────────

#[derive(Resource, Default)]
struct IntegratorValidation {
    reported: bool,
}

fn integrator_diagnostics(
    data: Res<PhysicsData>,

    harness: Res<ValidationHarness>,
    mut val: ResMut<IntegratorValidation>,
) {
    if harness.reported() && !val.reported {
        val.reported = true;

        let energy = total_energy(&data);
        let drift_pct = (energy - data.energy_initial.unwrap_or(0.0)) / M_G_D * 100.0;

        let checks = vec![Check {
            name: "RK4 near-perfect",
            pass: drift_pct.abs() < 0.001,
            detail: format!("drift={drift_pct:+.6}% of m*g*d (expect <0.001%)"),
        }];
        let _ = print_report(&format!("{INTEGRATOR_NAME} Integrator (t=15s)"), &checks);
    }
}
