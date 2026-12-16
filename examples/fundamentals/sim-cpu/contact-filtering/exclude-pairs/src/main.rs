//! Exclude Pairs — Explicit Body-Pair Exclusion
//!
//! Side-by-side comparison: two identical mocap platforms, two falling spheres.
//! The left sphere has an `<exclude>` with its platform — it passes cleanly
//! through. The right sphere has no exclusion — it lands and rests on top.
//!
//! Run with: `cargo run -p example-contact-filtering-exclude-pairs --release`

#![allow(
    clippy::doc_markdown,
    clippy::needless_pass_by_value,
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::let_underscore_must_use,
    clippy::suboptimal_flops,
    clippy::cast_sign_loss,
    clippy::similar_names
)]

use bevy::prelude::*;
use mujoco::{MjData, MjModel};
use sim_bevy::camera::OrbitCameraPlugin;
use sim_bevy::convert::physics_pos;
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
use sim_bridge::{body_id, body_xpos, dim, load_xml};

// ── MJCF Model ────────────────────────────────────────────────────────────

/// Two mocap platforms (fixed in space, no physics jitter).
/// Two spheres drop from above in slow gravity.
/// Left sphere is excluded from left platform → passes through.
/// Right sphere is NOT excluded → collides and rests on top.
const MJCF: &str = r#"
<mujoco model="exclude-pairs-demo">
  <compiler angle="radian"/>
  <option gravity="0 0 -2.0" timestep="0.002"/>

  <worldbody>
    <!-- Left platform: mocap (fixed), excluded from left_sphere -->
    <body name="plat_left" mocap="true" pos="-0.4 0 0">
      <geom name="pl_geom" type="box" size="0.2 0.2 0.04" mass="1.0"
            rgba="0.3 0.5 0.85 1"/>
    </body>

    <!-- Right platform: mocap (fixed), NOT excluded -->
    <body name="plat_right" mocap="true" pos="0.4 0 0">
      <geom name="pr_geom" type="box" size="0.2 0.2 0.04" mass="1.0"
            rgba="0.3 0.5 0.85 1"/>
    </body>

    <!-- Left sphere: excluded from left platform -->
    <body name="sphere_excluded" pos="-0.4 0 1.0">
      <freejoint name="ex_free"/>
      <geom name="ex_geom" type="sphere" size="0.08" mass="0.5"
            rgba="0.85 0.25 0.2 0.6"/>
    </body>

    <!-- Right sphere: normal collision with right platform -->
    <body name="sphere_normal" pos="0.4 0 1.0">
      <freejoint name="nm_free"/>
      <geom name="nm_geom" type="sphere" size="0.08" mass="0.5"
            rgba="0.85 0.7 0.2 1"/>
    </body>
  </worldbody>

  <contact>
    <exclude body1="plat_left" body2="sphere_excluded"/>
  </contact>
</mujoco>
"#;

/// Count active geom-geom contacts between bodies `b1` and `b2`.
fn contacts_between_bodies(model: &MjModel, data: &MjData, b1: usize, b2: usize) -> usize {
    let ncon = dim(i64::from(data.ncon));
    data.contact
        .iter()
        .take(ncon)
        .filter(|c| {
            if c.geom[0] < 0 || c.geom[1] < 0 {
                return false;
            }
            let g1 = dim(i64::from(c.geom[0]));
            let g2 = dim(i64::from(c.geom[1]));
            let cb1 = dim(i64::from(model.geom_bodyid[g1]));
            let cb2 = dim(i64::from(model.geom_bodyid[g2]));
            (cb1 == b1 && cb2 == b2) || (cb1 == b2 && cb2 == b1)
        })
        .count()
}

// ── Bevy App ──────────────────────────────────────────────────────────────

fn main() {
    println!("=== CortenForge: Exclude Pairs — Body-Pair Exclusion ===");
    println!("  Left:  red sphere + blue platform = EXCLUDED (passes through)");
    println!("  Right: gold sphere + blue platform = normal (lands on top)");
    println!("  Orbit: left-drag | Pan: right-drag | Zoom: scroll\n");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "CortenForge — Exclude Pairs (Contact Filtering)".into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(OrbitCameraPlugin)
        .init_resource::<PhysicsAccumulator>()
        .init_resource::<PhysicsHud>()
        .insert_resource(
            ValidationHarness::new()
                .report_at(5.0)
                .print_every(0.5)
                .display(|m, d| {
                    let ex = body_xpos(d, body_id(m, "sphere_excluded").unwrap()).z;
                    let nm = body_xpos(d, body_id(m, "sphere_normal").unwrap()).z;
                    format!("excluded={ex:.3} normal={nm:.3} ncon={}", d.ncon)
                }),
        )
        .add_systems(Startup, setup)
        .add_systems(Update, step_physics_realtime)
        .add_systems(
            PostUpdate,
            (
                sync_geom_transforms,
                validation_system,
                diagnostics,
                update_hud,
                render_physics_hud,
            )
                .chain(),
        )
        .run();
}

// ── Setup ─────────────────────────────────────────────────────────────────

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let model = load_xml(MJCF).expect("MJCF should parse");
    let data = mujoco::make_data(&model);

    let mat_platform =
        materials.add(MetalPreset::PolishedSteel.with_color(Color::srgb(0.3, 0.5, 0.85)));
    let mat_excluded = materials.add(StandardMaterial {
        base_color: Color::srgba(0.85, 0.25, 0.2, 0.6),
        alpha_mode: AlphaMode::Blend,
        metallic: 0.6,
        perceptual_roughness: 0.35,
        ..default()
    });
    let mat_normal =
        materials.add(MetalPreset::PolishedSteel.with_color(Color::srgb(0.85, 0.7, 0.2)));

    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model,
        &data,
        &[
            ("pl_geom", mat_platform.clone()),
            ("pr_geom", mat_platform),
            ("ex_geom", mat_excluded),
            ("nm_geom", mat_normal),
        ],
    );

    spawn_example_camera(
        &mut commands,
        physics_pos(0.0, 0.0, 0.3),
        4.0,
        std::f32::consts::FRAC_PI_2,
        0.15,
    );
    spawn_physics_hud(&mut commands);

    commands.insert_resource(PhysicsModel(model));
    commands.insert_resource(PhysicsData(data));
}

// ── HUD ───────────────────────────────────────────────────────────────────

fn update_hud(model: Res<PhysicsModel>, data: Res<PhysicsData>, mut hud: ResMut<PhysicsHud>) {
    hud.clear();
    hud.section("Exclude Pairs — Body-Pair Exclusion");

    let pl = body_id(&model, "plat_left").expect("plat_left");
    let ex = body_id(&model, "sphere_excluded").expect("excluded");
    let pr = body_id(&model, "plat_right").expect("plat_right");
    let nm = body_id(&model, "sphere_normal").expect("normal");

    hud.raw(String::from("LEFT (excluded):"));
    hud.raw(format!("  sphere z={:.3}", body_xpos(&data, ex).z));
    let ex_con = contacts_between_bodies(&model, &data, pl, ex);
    hud.raw(format!("  contacts: {ex_con}"));

    hud.raw(String::from("RIGHT (normal):"));
    hud.raw(format!("  sphere z={:.3}", body_xpos(&data, nm).z));
    let nm_con = contacts_between_bodies(&model, &data, pr, nm);
    hud.raw(format!("  contacts: {nm_con}"));

    hud.scalar("time", data.time, 1);
}

// ── Validation ────────────────────────────────────────────────────────────

#[derive(Default)]
struct DiagState {
    max_excluded_contacts: usize,
    normal_ever_collided: bool,
    reported: bool,
}

fn diagnostics(
    model: Res<PhysicsModel>,
    data: Res<PhysicsData>,
    harness: Res<ValidationHarness>,
    mut state: Local<DiagState>,
) {
    let pl = body_id(&model, "plat_left").expect("plat_left");
    let ex = body_id(&model, "sphere_excluded").expect("excluded");
    let pr = body_id(&model, "plat_right").expect("plat_right");
    let nm = body_id(&model, "sphere_normal").expect("normal");

    state.max_excluded_contacts = state
        .max_excluded_contacts
        .max(contacts_between_bodies(&model, &data, pl, ex));

    if contacts_between_bodies(&model, &data, pr, nm) > 0 {
        state.normal_ever_collided = true;
    }

    if !harness.reported() || state.reported {
        return;
    }
    state.reported = true;

    let ex_z = body_xpos(&data, ex).z;
    let nm_z = body_xpos(&data, nm).z;
    let plat_z = body_xpos(&data, pl).z; // mocap, should be 0.0

    let checks = vec![
        Check {
            name: "Excluded sphere fell through platform",
            pass: ex_z < plat_z - 1.0,
            detail: format!("sphere z = {ex_z:.3}, platform z = {plat_z:.3}"),
        },
        Check {
            name: "Normal sphere resting on platform",
            pass: nm_z > plat_z,
            detail: format!("sphere z = {nm_z:.3}, platform z = {plat_z:.3}"),
        },
        Check {
            name: "Zero contacts between excluded pair (entire run)",
            pass: state.max_excluded_contacts == 0,
            detail: format!("max = {}", state.max_excluded_contacts),
        },
        Check {
            name: "Normal pair collided at least once",
            pass: state.normal_ever_collided,
            detail: format!("collided = {}", state.normal_ever_collided),
        },
    ];
    let _ = print_report("Exclude Pairs (t=5s)", &checks);
}

// ── Gate ────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use sim_bridge::{body_name, dim, forward_checked, load_xml, step_checked};

    use super::MJCF;

    /// The settled contact set, pinned against MuJoCo 3.4.0.
    ///
    /// `sphere_normal` rests on `plat_right`, while `sphere_excluded` passes
    /// through `plat_left` because the pair is in `<contact><exclude>`. The set
    /// equality asserts that absence.
    ///
    /// ⛔ This example is a Bevy binary, so nothing in CI ever RAN it — and it
    /// demonstrates contact FILTERING, which made it the code most exposed to a
    /// change in the collision filter and the least covered. Asserting the exact
    /// SET catches a filter that is too permissive AND one that is too
    /// aggressive, which matters because the weld-group fix was wrong in both
    /// directions at once.
    ///
    /// ⚠ **What this gate does and does not witness.** It guards the
    /// `<contact><exclude>` path: demonstrated failing by ignoring `contact_excludes`.
    /// It does NOT witness the weld-group rule — this model has no welded
    /// bodies, and disabling same-weld filtering leaves the set unchanged. The
    /// weld rule is gated by `weld_model` in the conformance suite.
    ///
    /// ⚠ Measured, not guessed: MuJoCo reports the same set after the same
    /// 800 steps. A reference-pose assertion would have read zero contacts
    /// here — the bodies are still falling — and proved nothing.
    #[test]
    fn the_settled_contact_set_matches_mujoco() {
        let model = load_xml(MJCF).expect("parse");
        let mut data = mujoco::make_data(&model);
        forward_checked(&model, &mut data).expect("forward");
        for _ in 0..800 {
            step_checked(&model, &mut data).expect("step");
        }

        let name = |b: usize| {
            body_name(&model, b)
                .filter(|s| !s.is_empty())
                .unwrap_or("world")
                .to_owned()
        };
        let ncon = dim(i64::from(data.ncon));
        let mut got: Vec<String> = data
            .contact
            .iter()
            .take(ncon)
            .map(|c| {
                assert!(
                    c.geom[0] >= 0 && c.geom[1] >= 0,
                    "a rigid scene: geom contacts only"
                );
                let g1 = dim(i64::from(c.geom[0]));
                let g2 = dim(i64::from(c.geom[1]));
                let b1 = dim(i64::from(model.geom_bodyid[g1]));
                let b2 = dim(i64::from(model.geom_bodyid[g2]));
                let (mut a, mut b) = (name(b1), name(b2));
                if a > b {
                    std::mem::swap(&mut a, &mut b);
                }
                format!("{a}<->{b}")
            })
            .collect();
        got.sort();
        got.dedup();

        let want: Vec<String> = vec!["plat_right<->sphere_normal".to_owned()];
        assert_eq!(got, want, "contact set drifted from MuJoCo's");
    }
}
