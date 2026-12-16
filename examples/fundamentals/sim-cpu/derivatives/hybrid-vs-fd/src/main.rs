//! Analytical vs FD — Velocity Derivative Comparison
//!
//! Compares MuJoCo's native analytical velocity derivative (`mujoco::smooth_vel`,
//! via `sim_bridge::smooth_vel_dense`) against finite-difference velocity
//! derivatives (`mujoco::smooth_vel_fd`, via `sim_bridge::smooth_vel_fd_dense`),
//! plus centered vs one-sided `transition_derivatives_fd` for `A`. Same output,
//! lower cost. A 3-link damped pendulum at non-trivial angles and velocities
//! shows the two methods agree to < 1e-4 relative error while analytical is
//! faster.
//!
//! The HUD stages the comparison as a race: FD computes first, then analytical,
//! then the winner is declared with speedup and error analysis.
//!
//! Run: `cargo run -p example-derivatives-hybrid-vs-fd --release`

#![allow(
    clippy::doc_markdown,
    clippy::needless_pass_by_value,
    clippy::expect_used,
    clippy::cast_possible_truncation,
    clippy::suboptimal_flops,
    clippy::let_underscore_must_use,
    clippy::too_many_lines,
    clippy::many_single_char_names,
    non_snake_case
)]

use std::time::Instant;

use bevy::prelude::*;
use nalgebra::DMatrix;
use sim_bevy::camera::OrbitCameraPlugin;
use sim_bevy::examples::{PhysicsHud, render_physics_hud, spawn_example_camera, spawn_physics_hud};
use sim_bevy::materials::MetalPreset;
use sim_bevy::model_data::{PhysicsData, PhysicsModel, spawn_model_geoms};
use sim_bridge::{
    Check, DerivativeConfig, forward_checked, load_xml, max_relative_error, print_report,
    smooth_vel_dense, smooth_vel_fd_dense, transition_derivatives_fd,
};

// ── MJCF Model ──────────────────────────────────────────────────────────────

const MJCF: &str = r#"
<mujoco model="hybrid-vs-fd">
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="0.002"/>

  <default>
    <geom contype="0" conaffinity="0"/>
  </default>

  <worldbody>
    <body name="link1" pos="0 0 0">
      <joint name="j1" type="hinge" axis="0 1 0" damping="0.2"/>
      <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
      <geom name="rod1" type="capsule" size="0.025"
            fromto="0 0 0  0 0 -1" rgba="0.48 0.48 0.50 1"/>

      <body name="link2" pos="0 0 -1">
        <joint name="j2" type="hinge" axis="0 1 0" damping="0.2"/>
        <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
        <geom name="rod2" type="capsule" size="0.025"
              fromto="0 0 0  0 0 -1" rgba="0.48 0.48 0.50 1"/>

        <body name="link3" pos="0 0 -1">
          <joint name="j3" type="hinge" axis="0 1 0" damping="0.2"/>
          <inertial pos="0 0 -0.5" mass="1.0" diaginertia="0.1 0.1 0.001"/>
          <geom name="rod3" type="capsule" size="0.025"
                fromto="0 0 0  0 0 -1" rgba="0.48 0.48 0.50 1"/>
          <geom name="tip" type="sphere" size="0.06"
                pos="0 0 -1" rgba="0.2 0.6 0.9 1"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"#;

// ── Race state machine ────────────────────────────────────────────────────

/// Phases of the computation race.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Ready,        // Show pose, countdown
    ComputingFd,  // Flash "Computing FD..."
    FdDone,       // Show FD result, pause
    ComputingAna, // Flash "Computing Analytical..."
    Done,         // Show everything + winner
}

#[derive(Resource)]
struct RaceState {
    phase: Phase,
    phase_start: f64,
    // Results (filled as phases complete)
    fd_time_us: f64,
    ana_time_us: f64,
    qderiv_fd: Option<DMatrix<f64>>,
    qderiv_diff: Option<DMatrix<f64>>,
    err_qderiv: f64,
    err_a: f64,
}

const READY_DURATION: f64 = 3.0;
const COMPUTING_FLASH: f64 = 0.5;
const RESULT_PAUSE: f64 = 2.0;
const BENCH_ITERS: u32 = 200;

// ── Bevy App ────────────────────────────────────────────────────────────────

fn main() {
    println!("=== CortenForge: Analytical vs FD ===");
    println!("  mujoco::smooth_vel vs mujoco::smooth_vel_fd (+ transition_fd A)");
    println!("  3-link pendulum at non-trivial angles and velocities");
    println!("  Orbit: left-drag | Pan: right-drag | Zoom: scroll\n");

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "CortenForge — Analytical vs FD".into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(OrbitCameraPlugin)
        .init_resource::<PhysicsHud>()
        .insert_resource(RaceState {
            phase: Phase::Ready,
            phase_start: 0.0,
            fd_time_us: 0.0,
            ana_time_us: 0.0,
            qderiv_fd: None,
            qderiv_diff: None,
            err_qderiv: 0.0,
            err_a: 0.0,
        })
        .add_systems(Startup, setup)
        .add_systems(Update, race_driver)
        .add_systems(PostUpdate, (update_hud, render_physics_hud).chain())
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let model = load_xml(MJCF).expect("MJCF should parse");
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.5;
    data.qpos[1] = -0.8;
    data.qpos[2] = 1.2;
    data.qvel[0] = 0.8;
    data.qvel[1] = -0.6;
    data.qvel[2] = 0.4;
    forward_checked(&model, &mut data).expect("forward");

    println!(
        "  Model: {} bodies, {} joints, nv={}",
        model.nbody, model.njnt, model.nv
    );

    // Spawn visuals
    let mat_rod = materials.add(MetalPreset::BrushedMetal.material());
    let mat_tip = materials.add(MetalPreset::PolishedSteel.with_color(Color::srgb(0.2, 0.6, 0.9)));

    spawn_model_geoms(
        &mut commands,
        &mut meshes,
        &mut materials,
        &model,
        &data,
        &[
            ("rod1", mat_rod.clone()),
            ("rod2", mat_rod.clone()),
            ("rod3", mat_rod),
            ("tip", mat_tip),
        ],
    );

    spawn_example_camera(
        &mut commands,
        Vec3::new(-0.5, -1.25, -1.5),
        5.0,
        std::f32::consts::FRAC_PI_2,
        0.0,
    );
    spawn_physics_hud(&mut commands);

    commands.insert_resource(PhysicsModel(model));
    commands.insert_resource(PhysicsData(data));
}

// ── Race driver ─────────────────────────────────────────────────────────────

fn race_driver(
    wall: Res<Time>,
    model: Option<Res<PhysicsModel>>,
    data: Option<Res<PhysicsData>>,
    mut race: ResMut<RaceState>,
) {
    let t = wall.elapsed_secs_f64();
    let in_phase = t - race.phase_start;

    match race.phase {
        Phase::Ready => {
            if in_phase >= READY_DURATION {
                race.phase = Phase::ComputingFd;
                race.phase_start = t;
            }
        }
        Phase::ComputingFd => {
            if in_phase >= COMPUTING_FLASH {
                let (Some(model), Some(data)) = (model, data) else {
                    return;
                };
                let t0 = Instant::now();
                let mut fd = DMatrix::zeros(0, 0);
                for _ in 0..BENCH_ITERS {
                    fd = smooth_vel_fd_dense(&model, &data, 1e-6).expect("smooth_vel_fd");
                }
                race.fd_time_us = t0.elapsed().as_secs_f64() * 1e6 / f64::from(BENCH_ITERS);
                race.qderiv_fd = Some(fd);

                println!("  smooth_vel_fd time: {:.1} us/eval", race.fd_time_us);

                race.phase = Phase::FdDone;
                race.phase_start = wall.elapsed_secs_f64();
            }
        }
        Phase::FdDone => {
            if in_phase >= RESULT_PAUSE {
                race.phase = Phase::ComputingAna;
                race.phase_start = t;
            }
        }
        Phase::ComputingAna => {
            if in_phase >= COMPUTING_FLASH {
                let (Some(model), Some(data)) = (model, data) else {
                    return;
                };
                let t0 = Instant::now();
                let mut ana = DMatrix::zeros(0, 0);
                for _ in 0..BENCH_ITERS {
                    ana = smooth_vel_dense(&model, &data);
                }
                race.ana_time_us = t0.elapsed().as_secs_f64() * 1e6 / f64::from(BENCH_ITERS);

                // Compare analytical vs FD qDeriv
                let q_fd = race.qderiv_fd.clone().expect("FD should be done");
                let (err_qderiv, loc_q) = max_relative_error(&q_fd, &ana, 1e-10);
                race.err_qderiv = err_qderiv;

                // Also compare centered vs one-sided transition_derivatives_fd for A
                let t_centered = transition_derivatives_fd(
                    &model,
                    &data,
                    &DerivativeConfig {
                        eps: 1e-6,
                        centered: true,
                    },
                    false,
                )
                .expect("centered transition_fd");
                let t_forward = transition_derivatives_fd(
                    &model,
                    &data,
                    &DerivativeConfig {
                        eps: 1e-6,
                        centered: false,
                    },
                    false,
                )
                .expect("forward transition_fd");
                let (err_a, _) = max_relative_error(&t_centered.a, &t_forward.a, 1e-10);
                race.err_a = err_a;

                // Difference matrix
                let n = q_fd.nrows();
                let mut diff = DMatrix::zeros(n, n);
                for r in 0..n {
                    for c in 0..n {
                        diff[(r, c)] = (q_fd[(r, c)] - ana[(r, c)]).abs();
                    }
                }
                race.qderiv_diff = Some(diff);

                println!("  smooth_vel time: {:.1} us/eval", race.ana_time_us);
                println!(
                    "  Max |qDeriv| err: {err_qderiv:.2e} at ({}, {})",
                    loc_q.0, loc_q.1
                );
                println!("  Max |A| centered vs forward err: {err_a:.2e}");

                // Validation checks
                let dims_ok =
                    q_fd.nrows() == 3 && q_fd.ncols() == 3 && ana.nrows() == 3 && ana.ncols() == 3;
                let timing_ok = race.ana_time_us <= race.fd_time_us * 1.2;
                let checks = vec![
                    Check {
                        name: "qDeriv dimensions match (3x3)",
                        pass: dims_ok,
                        detail: format!(
                            "fd={}x{}, ana={}x{}",
                            q_fd.nrows(),
                            q_fd.ncols(),
                            ana.nrows(),
                            ana.ncols()
                        ),
                    },
                    Check {
                        name: "qDeriv agreement < 1e-4",
                        pass: err_qderiv < 1e-4,
                        detail: format!("max rel err = {err_qderiv:.2e}"),
                    },
                    Check {
                        name: "Transition A centered vs forward < 1e-3",
                        pass: err_a < 1e-3,
                        detail: format!("max rel err = {err_a:.2e}"),
                    },
                    Check {
                        name: "Analytical not slower (within 20%)",
                        pass: timing_ok,
                        detail: format!(
                            "fd={:.1}us, ana={:.1}us",
                            race.fd_time_us, race.ana_time_us
                        ),
                    },
                ];
                let _ = print_report("Analytical vs FD", &checks);

                race.phase = Phase::Done;
                race.phase_start = wall.elapsed_secs_f64();
            }
        }
        Phase::Done => {}
    }
}

// ── HUD ─────────────────────────────────────────────────────────────────────

fn update_hud(race: Res<RaceState>, wall: Res<Time>, mut hud: ResMut<PhysicsHud>) {
    hud.clear();
    hud.section("Analytical vs FD Race");
    hud.raw("3-link pendulum, qpos=[0.5, -0.8, 1.2]".into());
    hud.raw("                 qvel=[0.8, -0.6, 0.4]".into());
    hud.raw(String::new());

    match race.phase {
        Phase::Ready => {
            let remaining =
                (READY_DURATION - (wall.elapsed_secs_f64() - race.phase_start)).max(0.0);
            hud.raw(format!("Starting race in {remaining:.1}s..."));
        }
        Phase::ComputingFd => {
            hud.raw("  smooth_vel_fd: computing...".into());
            hud.raw("  smooth_vel:    waiting".into());
        }
        Phase::FdDone => {
            hud.raw(format!("  smooth_vel_fd: {:>6.1} us", race.fd_time_us));
            hud.raw("  smooth_vel:    waiting...".into());
        }
        Phase::ComputingAna => {
            hud.raw(format!("  smooth_vel_fd: {:>6.1} us", race.fd_time_us));
            hud.raw("  smooth_vel:    computing...".into());
        }
        Phase::Done => {
            let speedup = race.fd_time_us / race.ana_time_us.max(1e-6);
            let winner = if race.ana_time_us < race.fd_time_us {
                "ANALYTICAL WINS"
            } else {
                "FD WINS"
            };

            hud.raw(format!("  smooth_vel_fd: {:>6.1} us", race.fd_time_us));
            hud.raw(format!("  smooth_vel:    {:>6.1} us", race.ana_time_us));
            hud.raw(String::new());
            hud.raw(format!("  >>> {winner} ({speedup:.1}x speedup) <<<"));
            hud.raw(String::new());

            // Agreement
            hud.raw(format!("Max |qDeriv| error: {:.2e}", race.err_qderiv));
            hud.raw(format!("Max |A| (c vs f):   {:.2e}", race.err_a));
            hud.raw(if race.err_qderiv < 1e-4 {
                "Same answer? YES".into()
            } else {
                "Same answer? NO (disagreement!)".into()
            });
            hud.raw(String::new());

            // Difference matrix
            if let Some(ref diff) = race.qderiv_diff {
                hud.raw("|qDeriv_fd - qDeriv_ana|:".into());
                for row in 0..diff.nrows() {
                    let vals: Vec<String> = (0..diff.ncols())
                        .map(|c| {
                            let v = diff[(row, c)];
                            if v < 1e-12 {
                                "     0   ".into()
                            } else {
                                format!("{v:>9.1e}")
                            }
                        })
                        .collect();
                    hud.raw(format!(" [{}]", vals.join(",")));
                }
            }
        }
    }
}
