//! The tube sliding onto its mandrel, live (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`,
//! M6c): Leg 0's run, stepped on the CUDA soft executor on a thread of its
//! own, paced to the wall clock, and drawn as it runs.
//!
//! The run is plan §15b's case 0, the tube example's defaults. The mandrel,
//! 1.1 times the bore, is inserted over ten shear periods and held for
//! 0.2 s, 1.235 s of simulated time in all. The tube's surface is coloured by
//! its hoop stretch, how far each point has been pulled out around the axis:
//! blue at rest, through white, to red at the mandrel's 10 %.
//!
//! On screen: simulated time, wall time and their ratio. At 1 or more the
//! run keeps up with the clock and plays in real time; below 1 it plays in
//! slow motion and says so. At the end the ratio and the frame rate are
//! printed.
//!
//! `cargo run --release -p example-sim-soft-explicit-tube-live -- [10k|50k|100k] [--speed X] [--max]`
//!
//! - `--speed X` paces the run at X times real time (1 by default).
//! - `--max` runs it as fast as it goes, unpaced, to show the headroom.
//!
//! Needs an NVIDIA GPU and its driver.

#![allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]

use std::f64::consts::TAU;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use cf_bevy_common::camera::{OrbitCamera, OrbitCameraPlugin};
use sim_cuda::soft::CudaExecutor;
use sim_soft_explicit::executor::Executor;
use sim_soft_explicit::fixtures::golden::THICK_TUBE;
use sim_soft_explicit::fixtures::tube::{
    ECOFLEX_00_30_VISCOUS_TIME, Insertion, Mesh as TubeMesh, Tube, TubeRun,
};
use sim_soft_explicit::stepping::{Stepper, StepperConfig};

const MU: f64 = 23.0e3;
const DENSITY: f64 = 1070.0;

/// The scene is drawn ten times its size: the tube is 0.12 m long, and
/// Bevy's defaults (the near plane, the light) suit a metre or more.
const RENDER_SCALE: f32 = 10.0;

/// A frame for the window, this often.
const FRAME: Duration = Duration::from_micros(16_667);

/// The hoop stretch the colour scale tops out at: the mandrel's, 1.1 times
/// the bore.
const FULL_STRETCH: f32 = 0.1;

/// Leg 0's run on `mesh`: plan §15b's case 0, the tube example's defaults.
fn leg0_run(mesh: TubeMesh) -> TubeRun {
    let mut insertion = Insertion::plan(10.0 * TubeRun::shear_period(MU, DENSITY));
    insertion.hold = 0.2;
    TubeRun {
        mesh,
        case: THICK_TUBE[0],
        mu: MU,
        viscous_time: ECOFLEX_00_30_VISCOUS_TIME,
        density: DENSITY,
        insertion,
        window: 0.1,
        friction: 0.0,
        grid_cell: Tube::plan(mesh).inner_radius / 20.0,
        stabilization: 0.0,
    }
}

/// How the run is paced.
#[derive(Clone, Copy, Debug)]
enum Pace {
    /// At this many times real time.
    Speed(f64),
    /// As fast as it goes.
    Max,
}

/// What the simulation thread hands the window.
#[derive(Default)]
struct Latest {
    /// The newest frame, taken by the window when it draws it.
    frame: Option<Frame>,
    /// The run's end, or why it stopped.
    end: Option<Result<RunEnd, String>>,
}

/// One frame: every node's position, in Bevy's axes (physics `z` up), and
/// its hoop stretch; the obstacle's tip; and the clocks.
struct Frame {
    positions: Vec<[f32; 3]>,
    stretch: Vec<f32>,
    tip: f32,
    simulated: f64,
    wall: f64,
    steps: u64,
}

/// How the run ended.
#[derive(Clone, Copy)]
struct RunEnd {
    simulated: f64,
    wall: f64,
    steps: u64,
}

/// The node constants the window needs to draw the tube.
struct Shape {
    rest: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    mandrel_radius: f64,
    length: f64,
    nodes: usize,
}

/// Physics `(x, y, z)` to Bevy's Y-up `(x, z, y)`.
const fn bevy_axes(p: [f64; 3]) -> [f32; 3] {
    [p[0] as f32, p[2] as f32, p[1] as f32]
}

/// Each node's hoop stretch: its distance from the axis over its rest
/// distance, less 1.
fn hoop_stretch(rest: &[[f64; 3]], positions: &[[f64; 3]]) -> Vec<f32> {
    rest.iter()
        .zip(positions)
        .map(|(r, p)| {
            let at_rest = r[0].hypot(r[1]);
            if at_rest > 0.0 {
                (p[0].hypot(p[1]) / at_rest - 1.0) as f32
            } else {
                0.0
            }
        })
        .collect()
}

/// What a run needs, built once on the simulation thread: the device, the
/// tube's model and its mandrel.
struct Prepared {
    context: sim_cuda::Context,
    model: sim_soft_explicit::ExplicitModel,
    obstacle: sim_soft_explicit::executor::Obstacle,
}

fn prepare(run: &TubeRun) -> Result<Prepared, String> {
    let context = sim_cuda::Context::first().map_err(|e| format!("no CUDA device: {e}"))?;
    let tube = Tube::plan(run.mesh);
    Ok(Prepared {
        context,
        model: run.model(&tube).map_err(|e| e.to_string())?,
        obstacle: run.obstacle(&tube).map_err(|e| e.to_string())?,
    })
}

/// Step `run` from rest on a fresh CUDA executor, paced by `pace`, handing
/// frames to `latest` until the end of the hold.
fn simulate(
    run: &TubeRun,
    prepared: &Prepared,
    pace: Pace,
    latest: &Mutex<Latest>,
) -> Result<RunEnd, String> {
    let executor = CudaExecutor::new(&prepared.context, &prepared.model, &prepared.obstacle)
        .map_err(|e| e.to_string())?;
    let rest = prepared.model.rest_positions().to_vec();
    let damping = 2.0 * 0.05 * (TAU / TubeRun::shear_period(run.mu, run.density));
    let mut stepper = Stepper::new(executor, StepperConfig::new(damping), 0.0);
    let (end, window) = (run.insertion.end(), run.insertion.end() - run.window);
    let mut windowed = false;
    let start = Instant::now();
    let mut next_frame = start;
    loop {
        let wall = start.elapsed().as_secs_f64();
        let target = match pace {
            Pace::Speed(speed) => (wall * speed).min(end),
            Pace::Max => end,
        };
        // Step toward the clock until the next frame is due.
        while stepper.time() < target && Instant::now() < next_frame {
            if !windowed && stepper.time() >= window {
                stepper.open_window();
                windowed = true;
            }
            stepper.step().map_err(|e| e.to_string())?;
        }
        let finished = stepper.time() >= end;
        if Instant::now() >= next_frame || finished {
            let snapshot = stepper.executor_mut().snapshot();
            let positions: Vec<[f64; 3]> = rest
                .iter()
                .zip(&snapshot.displacements)
                .map(|(r, u)| [r[0] + u[0], r[1] + u[1], r[2] + u[2]])
                .collect();
            let frame = Frame {
                stretch: hoop_stretch(&rest, &positions),
                positions: positions.iter().map(|&p| bevy_axes(p)).collect(),
                tip: run.insertion.tip(stepper.time()) as f32,
                simulated: stepper.time(),
                wall: start.elapsed().as_secs_f64(),
                steps: stepper.steps(),
            };
            latest.lock().unwrap_or_else(PoisonError::into_inner).frame = Some(frame);
            next_frame = Instant::now() + FRAME;
        }
        if finished {
            return Ok(RunEnd {
                simulated: stepper.time(),
                wall: start.elapsed().as_secs_f64(),
                steps: stepper.steps(),
            });
        }
        // Ahead of the clock: wait for it, or for the next frame.
        if let Pace::Speed(speed) = pace
            && stepper.time() >= target
        {
            let due = stepper.time() / speed - start.elapsed().as_secs_f64();
            let until_frame = next_frame.saturating_duration_since(Instant::now());
            std::thread::sleep(Duration::from_secs_f64(due.max(0.0)).min(until_frame));
        }
    }
}

/// The simulation thread: prepare once, then run each time the window asks
/// (once it has warmed up, and on R), reporting each run's end.
fn serve(run: &TubeRun, pace: Pace, latest: &Mutex<Latest>, starts: &Receiver<()>) {
    let prepared = match prepare(run) {
        Ok(prepared) => prepared,
        Err(why) => {
            latest.lock().unwrap_or_else(PoisonError::into_inner).end = Some(Err(why));
            return;
        }
    };
    for () in starts {
        let end = simulate(run, &prepared, pace, latest);
        latest.lock().unwrap_or_else(PoisonError::into_inner).end = Some(end);
    }
}

#[derive(Resource)]
struct Shared {
    latest: Arc<Mutex<Latest>>,
    /// Asks the simulation thread for a run.
    start: Sender<()>,
}

#[derive(Resource)]
struct SceneShape(Shape);

/// Frames the window draws before the first run starts: its first second
/// or so goes to compiling its shaders.
const WARM_UP_FRAMES: u64 = 90;

/// What the frame system updates.
#[derive(Resource)]
struct Drawn {
    tube: Handle<Mesh>,
    mandrel: Entity,
    hud: Entity,
    /// Frames drawn in all.
    frames: u64,
    /// The frame count and real time at the current run's first frame.
    run_started: Option<(u64, f64)>,
    /// Whether a run is under way: asked for, not yet ended.
    running: bool,
}

/// A colour for a hoop stretch: blue at rest, through white, to red at
/// [`FULL_STRETCH`].
fn stretch_colour(stretch: f32) -> [f32; 4] {
    let t = (stretch / FULL_STRETCH).clamp(0.0, 1.0);
    let (blue, white, red) = ([0.20, 0.42, 0.85], [0.93, 0.93, 0.93], [0.86, 0.16, 0.12]);
    let mix = |a: [f32; 3], b: [f32; 3], s: f32| {
        [
            a[0] + (b[0] - a[0]) * s,
            a[1] + (b[1] - a[1]) * s,
            a[2] + (b[2] - a[2]) * s,
        ]
    };
    let [r, g, b] = if t < 0.5 {
        mix(blue, white, 2.0 * t)
    } else {
        mix(white, red, 2.0 * t - 1.0)
    };
    [r, g, b, 1.0]
}

/// The tube's surface at rest, its triangles wound for Bevy's swapped axes.
fn tube_mesh(shape: &Shape) -> Mesh {
    let positions: Vec<[f32; 3]> = shape.rest.iter().map(|&p| bevy_axes(p)).collect();
    // Swapping two axes mirrors the scene, so each triangle's winding flips.
    let indices: Vec<u32> = shape
        .triangles
        .iter()
        .flat_map(|t| [t[0], t[2], t[1]])
        .collect();
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(
        Mesh::ATTRIBUTE_COLOR,
        vec![stretch_colour(0.0); positions.len()],
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_indices(Indices::U32(indices));
    mesh.compute_area_weighted_normals();
    mesh
}

#[allow(clippy::needless_pass_by_value)] // Bevy systems take resources by value
fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    shape: Res<SceneShape>,
) {
    let shape = &shape.0;
    let tube = meshes.add(tube_mesh(shape));
    let tube_material = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        perceptual_roughness: 0.6,
        double_sided: true,
        cull_mode: None,
        ..default()
    });
    commands.spawn((
        Mesh3d(tube.clone()),
        MeshMaterial3d(tube_material),
        Transform::from_scale(Vec3::splat(RENDER_SCALE)),
    ));

    // The mandrel: in its body frame the tip is at the origin and the axis
    // runs down, a hemispherical nose on a cylinder long enough to leave the
    // view. Its parent moves with the tip.
    let radius = shape.mandrel_radius as f32;
    let shaft = (shape.length + 0.05) as f32;
    let steel = materials.add(StandardMaterial {
        base_color: Color::srgb(0.62, 0.64, 0.68),
        metallic: 0.8,
        perceptual_roughness: 0.35,
        ..default()
    });
    let mandrel = commands
        .spawn((
            Transform::from_scale(Vec3::splat(RENDER_SCALE)),
            Visibility::default(),
        ))
        .with_children(|parent| {
            parent.spawn((
                Mesh3d(meshes.add(Sphere::new(radius))),
                MeshMaterial3d(steel.clone()),
                Transform::from_xyz(0.0, -radius, 0.0),
            ));
            parent.spawn((
                Mesh3d(meshes.add(Cylinder::new(radius, shaft))),
                MeshMaterial3d(steel),
                Transform::from_xyz(0.0, -radius - shaft / 2.0, 0.0),
            ));
        })
        .id();

    let middle = (shape.length / 2.0) as f32 * RENDER_SCALE;
    commands.spawn((
        Camera3d::default(),
        Transform::default(),
        OrbitCamera::new()
            .with_target(Vec3::new(0.0, middle, 0.0))
            .with_distance(3.0)
            .with_angles(0.7, 0.25),
        AmbientLight {
            color: Color::WHITE,
            brightness: 120.0,
            ..default()
        },
    ));
    commands.spawn((
        DirectionalLight {
            illuminance: 10_000.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(1.0, 2.0, 1.5).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    let hud = commands
        .spawn((
            Text::new("starting the run on CUDA…"),
            TextFont {
                font_size: 16.0,
                ..default()
            },
            TextColor(Color::srgb(0.95, 0.95, 0.7)),
            Node {
                position_type: PositionType::Absolute,
                top: Val::Px(12.0),
                left: Val::Px(12.0),
                ..default()
            },
        ))
        .id();
    commands.insert_resource(Drawn {
        tube,
        mandrel,
        hud,
        frames: 0,
        run_started: None,
        running: false,
    });
}

/// The HUD's line for a frame.
fn clocks(frame: &Frame, nodes: usize) -> String {
    let ratio = frame.simulated / frame.wall.max(1e-9);
    let pace = if ratio >= 0.995 {
        format!("{ratio:.2}x real time")
    } else {
        format!("slow motion: {ratio:.2}x real time")
    };
    format!(
        "tube on its mandrel, {nodes} nodes, stepped on CUDA\n\
         simulated {:.3} s   wall {:.3} s   {pace}\n\
         step {}   colour: hoop stretch, blue 0 % to red {:.0} %\n\
         mouse: drag to orbit, scroll to zoom",
        frame.simulated,
        frame.wall,
        frame.steps,
        FULL_STRETCH * 100.0
    )
}

// A Bevy system: it takes each resource and query it touches, by value.
#[allow(clippy::needless_pass_by_value, clippy::too_many_arguments)]
fn draw(
    shared: Res<Shared>,
    shape: Res<SceneShape>,
    keys: Res<ButtonInput<KeyCode>>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut transforms: Query<&mut Transform>,
    mut texts: Query<&mut Text>,
    time: Res<Time<Real>>,
) {
    let now = time.elapsed_secs_f64();
    drawn.frames += 1;
    // The first run once the window has warmed up; another on R once it ends.
    let asked = (drawn.frames == WARM_UP_FRAMES)
        || (drawn.frames > WARM_UP_FRAMES && !drawn.running && keys.just_pressed(KeyCode::KeyR));
    if asked && shared.start.send(()).is_ok() {
        drawn.running = true;
        drawn.run_started = None;
    }
    let (frame, end) = {
        let mut latest = shared.latest.lock().unwrap_or_else(PoisonError::into_inner);
        (latest.frame.take(), latest.end.take())
    };
    if let Some(frame) = frame {
        if drawn.run_started.is_none() {
            drawn.run_started = Some((drawn.frames, now));
        }
        if let Some(mesh) = meshes.get_mut(&drawn.tube) {
            let colours: Vec<[f32; 4]> = frame.stretch.iter().map(|&s| stretch_colour(s)).collect();
            mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, frame.positions.clone());
            mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours);
            mesh.compute_area_weighted_normals();
        }
        if let Ok(mut transform) = transforms.get_mut(drawn.mandrel) {
            transform.translation = Vec3::new(0.0, frame.tip * RENDER_SCALE, 0.0);
        }
        if let Ok(mut text) = texts.get_mut(drawn.hud) {
            **text = clocks(&frame, shape.0.nodes);
        }
    }
    let Some(end) = end else {
        return;
    };
    drawn.running = false;
    let line = match end {
        Ok(run) => {
            // The frames the window drew while the run was under way.
            let fps = drawn.run_started.map_or(0.0, |(frames, at)| {
                (drawn.frames - frames) as f64 / (now - at).max(1e-9)
            });
            format!(
                "done: {:.3} s simulated in {:.3} s of wall time, {:.2}x real time, {} steps; \
                 {fps:.0} frames a second drawn during it",
                run.simulated,
                run.wall,
                run.simulated / run.wall,
                run.steps
            )
        }
        Err(why) => format!("the run stopped: {why}"),
    };
    println!("{line}");
    if let Ok(mut text) = texts.get_mut(drawn.hud) {
        text.push('\n');
        text.push_str(&line);
        text.push_str("\npress R to run it again");
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mesh = match args.iter().find(|a| a.ends_with('k')).map(String::as_str) {
        Some("50k") => TubeMesh::FiftyK,
        Some("100k") => TubeMesh::HundredK,
        _ => TubeMesh::TenK,
    };
    let pace = if args.iter().any(|a| a == "--max") {
        Pace::Max
    } else {
        let speed = args
            .iter()
            .position(|a| a == "--speed")
            .and_then(|i| args.get(i + 1))
            .and_then(|s| s.parse().ok())
            .unwrap_or(1.0);
        Pace::Speed(speed)
    };
    let run = leg0_run(mesh);
    let tube = Tube::plan(mesh);
    let Ok(model) = run.model(&tube) else {
        eprintln!("the tube's model could not be built");
        return;
    };
    let shape = Shape {
        rest: model.rest_positions().to_vec(),
        triangles: model.surface_triangles().to_vec(),
        mandrel_radius: run.mandrel(&tube).radius,
        length: tube.length,
        nodes: model.node_count(),
    };
    let latest = Arc::new(Mutex::new(Latest::default()));
    let (start, starts) = channel();
    let served = Arc::clone(&latest);
    std::thread::spawn(move || serve(&run, pace, &served, &starts));
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "The tube on its mandrel, live on CUDA".into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(OrbitCameraPlugin)
        .insert_resource(Shared { latest, start })
        .insert_resource(SceneShape(shape))
        .add_systems(Startup, setup)
        .add_systems(Update, draw)
        .run();
}
