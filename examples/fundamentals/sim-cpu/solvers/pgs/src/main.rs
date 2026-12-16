//! PGS Solver — Projected Gauss-Seidel on a Two-Box Stack
//!
//! Two boxes stacked on a ground plane, solved with PGS (dual-space,
//! iterative). The HUD shows per-step iteration count and max contact
//! penetration. PGS is the workhorse solver — it always converges, but
//! needs more iterations than CG or Newton.
//!
//! Validates:
//! - Stack stable: `box_a` z-drift < 1mm over 5s
//! - PGS converges: avg iterations <= 50
//!
//! Run with: `cargo run -p example-solver-pgs --release`

#![allow(
    clippy::doc_markdown,
    clippy::needless_pass_by_value,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::let_underscore_must_use,
    clippy::suboptimal_flops,
    clippy::cast_precision_loss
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
use sim_bridge::validation::{Check, print_report};
use sim_bridge::{forward_checked, load_xml, total_energy};

// ── What the engine computes (PGS solver) ──────────────────────────────────
//
//   Projected Gauss-Seidel — dual-space iterative constraint solver, MuJoCo's
//   mj_solPGS operation for operation:
//
//   Setup (the position stage, MuJoCo's mj_projectConstraint):
//     AR = J·M⁻¹·Jᵀ + diag(R)     (the rows' inverse inertia, efc_AR)
//   Warmstart: the forces at the last step's acceleration, kept unless their
//     dual cost f·b + ½·f·(AR·f) is positive, else zero
//
//   Main loop (for iter = 0..max_iters):
//     For each constraint row i (an elliptic contact's rows as one block):
//       1. Residual:  r = efc_b[i] + AR[i]·f
//       2. Update:    f[i] ← f[i] − r / AR[i][i]
//       3. Project per constraint type:
//            Equality:            no projection
//            Friction loss:       f[i] = clamp(f[i], −frictionloss, frictionloss)
//            Limit, contact rows: f[i] = max(0, f[i])
//            Elliptic contact:    the block's friction by MuJoCo's QCQP
//       4. Keep the move only if it lowers the dual cost
//     Stop when the sweep's cost improvement, scaled, is below tolerance
//
//   Post-solve (dualFinish):
//     qfrc_constraint = Jᵀ · efc_force,  qacc = qacc_smooth + M⁻¹·qfrc_constraint
//
//   Properties:
//   - Linear convergence rate — needs more iterations than CG/Newton
//   - Each row's residual reads its row of AR: at the dense size a sweep's
//     work grows as nefc², and AR itself as nefc²·nv
//
// Engine: mujoco::solver (dual-space PGS solver)

// ── MJCF Model ──────────────────────────────────────────────────────────────

const MJCF: &str = r#"
<mujoco model="solver-pgs">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.002" solver="PGS"
          iterations="100" tolerance="1e-10">
    <flag energy="enable"/>
  </option>

  <worldbody>
    <geom name="ground" type="plane" size="2 2 0.01"
          friction="0.5 0.005 0.001" rgba="0.35 0.35 0.38 1"/>

    <body name="box_a" pos="0 0 0.1">
      <joint type="free" name="jnt_a"/>
      <geom name="box_a" type="box" size="0.1 0.1 0.1" mass="1.0"
            friction="0.5 0.005 0.001" rgba="0.82 0.22 0.15 1"/>
    </body>

    <body name="box_b" pos="0.01 0.01 0.3">
      <joint type="free" name="jnt_b"/>
      <geom name="box_b" type="box" size="0.1 0.1 0.1" mass="0.5"
            friction="0.5 0.005 0.001" rgba="0.15 0.45 0.82 1"/>
    </body>
  </worldbody>
</mujoco>
"#;

const SOLVER_NAME: &str = "PGS";

// ── Bevy App ────────────────────────────────────────────────────────────────

fn main() {
    println!("=== CortenForge: {SOLVER_NAME} Solver ===");
    println!("  Projected Gauss-Seidel — dual-space iterative solver");
    println!("  Two boxes stacked on ground, dt = 0.002");
    println!("  Orbit: left-drag | Pan: right-drag | Zoom: scroll\n");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: format!("CortenForge — {SOLVER_NAME} Solver"),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(OrbitCameraPlugin)
        .init_resource::<PhysicsAccumulator>()
        .init_resource::<PhysicsHud>()
        .init_resource::<SolverValidation>()
        .insert_resource(
            ValidationHarness::new()
                .report_at(5.0)
                .print_every(1.0)
                .display(|_m, d| format!("iter={} ncon={}", d.solver_niter[0], d.ncon)),
        )
        .add_systems(Startup, setup)
        .add_systems(Update, step_physics_realtime)
        .add_systems(
            PostUpdate,
            (
                sync_geom_transforms,
                validation_system,
                solver_diagnostics,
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

    forward_checked(&model, &mut data).expect("forward should succeed");

    println!(
        "  Model: {} bodies, {} joints, {} geoms\n",
        model.nbody, model.njnt, model.ngeom
    );

    let mat_ground = materials.add(MetalPreset::BrushedMetal.material());
    let mat_box_a =
        materials.add(MetalPreset::PolishedSteel.with_color(Color::srgb(0.82, 0.22, 0.15)));
    let mat_box_b =
        materials.add(MetalPreset::PolishedSteel.with_color(Color::srgb(0.15, 0.45, 0.82)));

    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model,
        &data,
        &[
            ("ground", mat_ground),
            ("box_a", mat_box_a),
            ("box_b", mat_box_b),
        ],
    );

    spawn_example_camera(
        &mut commands,
        Vec3::new(0.0, 0.0, 0.15),
        1.2,
        std::f32::consts::FRAC_PI_4,
        0.3,
    );

    spawn_physics_hud(&mut commands);

    commands.insert_resource(PhysicsModel(model));
    commands.insert_resource(PhysicsData(data));
}

// ── HUD ─────────────────────────────────────────────────────────────────────

fn update_hud(_model: Res<PhysicsModel>, data: Res<PhysicsData>, mut hud: ResMut<PhysicsHud>) {
    hud.clear();
    hud.section(SOLVER_NAME);

    hud.raw(format!("iter: {}", data.solver_niter[0]));
    hud.raw(format!("contacts: {}", data.ncon));

    let ncon = usize::try_from(data.ncon.max(0)).unwrap_or(0);
    let max_depth = data.contact[..ncon]
        .iter()
        .map(|c| -c.dist)
        .fold(0.0_f64, f64::max);
    hud.raw(format!("max depth: {:.4} mm", max_depth * 1000.0));

    hud.scalar("energy", total_energy(&data), 4);
    hud.scalar("time", data.time, 1);
}

// ── Validation ──────────────────────────────────────────────────────────────

#[derive(Resource, Default)]
struct SolverValidation {
    reported: bool,
    total_iter: usize,
    steps: usize,
    rest_z: Option<f64>,
    max_drift: f64,
    settled: bool,
}

fn solver_diagnostics(
    data: Res<PhysicsData>,
    harness: Res<ValidationHarness>,
    mut val: ResMut<SolverValidation>,
) {
    // Accumulate stats every frame
    val.total_iter += usize::try_from(data.solver_niter[0].max(0)).unwrap_or(0);
    val.steps += 1;

    let box_a_z = data.qpos[2];

    // After 0.5s, record rest position
    if !val.settled && data.time >= 0.5 {
        val.settled = true;
        val.rest_z = Some(box_a_z);
    }

    if val.settled
        && let Some(rz) = val.rest_z
    {
        let drift = (box_a_z - rz).abs();
        if drift > val.max_drift {
            val.max_drift = drift;
        }
    }

    if harness.reported() && !val.reported {
        val.reported = true;

        let avg_iter = val.total_iter as f64 / val.steps as f64;
        let drift_mm = val.max_drift * 1000.0;

        let checks = vec![
            Check {
                name: "Stack stable: drift < 1mm",
                pass: drift_mm < 1.0,
                detail: format!("max drift = {drift_mm:.3} mm"),
            },
            Check {
                name: "PGS converges: avg iter <= 50",
                pass: avg_iter <= 50.0,
                detail: format!("avg = {avg_iter:.1}"),
            },
        ];
        let _ = print_report(&format!("{SOLVER_NAME} Solver (t=5s)"), &checks);
    }
}
