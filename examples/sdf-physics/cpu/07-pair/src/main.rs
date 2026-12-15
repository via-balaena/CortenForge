//! SDF Physics 07 — Pair
//!
//! Two `Solid::sphere(5.0)` bodies. The lower one rests on the ground, the
//! upper one starts just above it, settles onto it, and rolls off: ball on
//! ball is an unstable equilibrium. First test of SDF-vs-SDF collision with
//! surface-tracing multi-contact.
//!
//! Verifies, from t = 5 s:
//! - Both spheres on the ground (SDF-plane, proven in step 04)
//! - The spheres apart, the upper one fallen off the lower one
//! - Neither bouncing, contacts active
//!
//! Interactive: press Space to nudge the upper ball sideways.
//!
//! New concept: `sdf_sdf_contact` (surface-tracing with margin)
//! Depends on: 04-rest (SDF-plane works)
//!
//! Run with: `cargo run -p example-sdf-cpu-07-pair --release`

#![allow(
    clippy::needless_pass_by_value,
    clippy::expect_used,
    clippy::let_underscore_must_use,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation
)]

use bevy::prelude::*;
use cf_design::{JointDef, JointKind, Material, Mechanism, Part, Solid};
use nalgebra::{Point3, Vector3};
use sim_bevy::camera::OrbitCameraPlugin;
use sim_bevy::model_data::{
    PhysicsAccumulator, PhysicsData, PhysicsModel, spawn_model_geoms, step_physics_realtime,
    sync_geom_transforms,
};
use sim_bevy::scene::ExampleScene;

const RADIUS: f64 = 5.0;

fn main() {
    let material = Material::new("PLA", 1250.0);

    let z_lower = RADIUS + 0.5;
    let z_upper = 3.0f64.mul_add(RADIUS, 0.5); // just above lower

    let mechanism = Mechanism::builder("pair")
        .part(Part::new("lower", Solid::sphere(RADIUS), material.clone()))
        .part(Part::new("upper", Solid::sphere(RADIUS), material))
        .joint(JointDef::new(
            "free_lower",
            "world",
            "lower",
            JointKind::Free,
            Point3::new(0.0, 0.0, z_lower),
            Vector3::z(),
        ))
        .joint(JointDef::new(
            "free_upper",
            "world",
            "upper",
            JointKind::Free,
            Point3::new(0.0, 0.0, z_upper),
            Vector3::z(),
        ))
        .build();

    let mut model = mechanism
        .to_model(1.0, 0.3)
        .expect("failed to build sim model");
    sim_bridge::add_ground_plane(&mut model);

    eprintln!();
    eprintln!("  Pair Diagnostics");
    eprintln!("  ----------------");
    eprintln!("  Bodies: {}, Geoms: {}", model.nbody, model.ngeom);
    eprintln!("  Timestep: {:.4} s", model.opt.timestep);
    eprintln!(
        "  Lower z0: {:.2}, Upper z0: {:.2}",
        model.qpos0[2], model.qpos0[9]
    );
    eprintln!("  Press SPACE to nudge the upper ball");
    eprintln!();

    let mut data = mujoco::make_data(&model);
    sim_bridge::forward_checked(&model, &mut data).expect("forward kinematics");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "SDF Physics 07 — Pair".into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(OrbitCameraPlugin)
        .insert_resource(PhysicsModel(model))
        .insert_resource(PhysicsData(data))
        .insert_resource(PairTracker::default())
        .insert_resource(PhysicsAccumulator::default())
        .add_systems(Startup, setup)
        .add_systems(Update, (step_physics_realtime, nudge_upper, track_pair))
        .add_systems(PostUpdate, sync_geom_transforms)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    model: Res<PhysicsModel>,
    data: Res<PhysicsData>,
) {
    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model.0,
        &data.0,
        &[],
    );

    ExampleScene::new(50.0, 60.0)
        .with_target(Vec3::new(0.0, 8.0, 0.0))
        .with_angles(0.3, 0.4)
        .with_ground_y(-0.1)
        .spawn(&mut commands, &mut meshes, &mut materials);
}

#[derive(Resource, Default)]
struct PairTracker {
    last_print: f64,
    settled: bool,
    nudged: bool,
}

fn nudge_upper(
    keys: Res<ButtonInput<KeyCode>>,
    mut data: ResMut<PhysicsData>,
    mut tracker: ResMut<PairTracker>,
) {
    if keys.just_pressed(KeyCode::Space) {
        // Apply sideways impulse to upper sphere (qvel[6] = vx)
        data.0.qvel[6] += 50.0;
        tracker.nudged = true;
        eprintln!("  *** NUDGE! Applied +50 mm/s to upper ball ***");
    }
}

fn track_pair(data: Res<PhysicsData>, mut tracker: ResMut<PairTracker>) {
    let t = data.0.time;
    // Debug: print full contact details at first timestep
    if tracker.last_print < 0.001 && t > 0.0 {
        let ncon = sim_bridge::dim(i64::from(data.0.ncon));
        for (i, c) in data.0.contact[..ncon].iter().take(3).enumerate() {
            eprintln!(
                "  [con {i}] geom={:?} depth={:.6} n=({:.3},{:.3},{:.3}) margin={:.4} dim={} solref=[{:.4},{:.4}] mu={:.4}",
                c.geom,
                -c.dist,
                c.frame[0],
                c.frame[1],
                c.frame[2],
                c.includemargin,
                c.dim,
                c.solref[0],
                c.solref[1],
                c.friction[0]
            );
        }
    }
    let interval = if t < 3.0 { 0.5 } else { 2.0 };
    if t - tracker.last_print < interval || t > 15.0 {
        return;
    }
    tracker.last_print = t;

    let z_lower = data.0.qpos[2];
    let z_upper = data.0.qpos[9];
    let vz_lower = data.0.qvel[2];
    let vz_upper = data.0.qvel[8];
    let ncon = data.0.ncon;

    eprintln!(
        "  t={t:.1}s  z_lo={z_lower:.3}  z_up={z_upper:.3}  vz_lo={vz_lower:.3}  vz_up={vz_upper:.3}  con={ncon}"
    );

    if t >= 5.0 && !tracker.settled && !tracker.nudged {
        tracker.settled = true;
        let apart = (data.0.qpos[7] - data.0.qpos[0]).hypot(data.0.qpos[8] - data.0.qpos[1]);

        eprintln!();
        check(
            &format!("lower z ≈ {RADIUS:.0} (got {z_lower:.3})"),
            (z_lower - RADIUS).abs() < 1.0,
        );
        check(
            &format!("upper z ≈ {RADIUS:.0}, fallen (got {z_upper:.3})"),
            (z_upper - RADIUS).abs() < 1.0,
        );
        check(
            &format!(
                "centres ≥ {} mm apart horizontally (got {apart:.1})",
                2.0 * RADIUS
            ),
            apart >= 2.0 * RADIUS,
        );
        check(
            &format!("|vz_lower| < 1.0 (got {vz_lower:.3})"),
            vz_lower.abs() < 1.0,
        );
        check(
            &format!("|vz_upper| < 1.0 (got {vz_upper:.3})"),
            vz_upper.abs() < 1.0,
        );
        check(&format!("contacts active ({ncon})"), ncon > 0);
        eprintln!();
    }
}

fn check(label: &str, ok: bool) -> bool {
    if ok {
        eprintln!("  PASS: {label}");
    } else {
        eprintln!("  FAIL: {label}");
    }
    ok
}
