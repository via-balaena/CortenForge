//! The tube sliding onto its mandrel, live (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`,
//! M6c): Leg 0's run, stepped on the CUDA soft executor on a thread of its
//! own, paced to the wall clock, and drawn as it runs.
//!
//! The run is plan §15b's case 0, the tube example's defaults. The mandrel,
//! 1.1 times the bore, is inserted over ten shear periods and held for
//! 0.2 s, 1.235 s of simulated time in all. The tube's surface is coloured by
//! its hoop stretch, how far each point has been pulled out around the axis:
//! blue at rest, through white, to red at 5 %. The bore is stretched to the
//! mandrel's 10 %; the outer wall reaches about 3 %.
//!
//! On screen: simulated time, wall time and their ratio. At 1 or more the
//! run keeps up with the clock and plays in real time; below 1 it plays in
//! slow motion and says so, as it does when it falls behind the pace asked
//! for. At the end the ratio, the new states drawn a second and the window's
//! frame rate are printed.
//!
//! `cargo run --release -p example-sim-soft-explicit-tube-live -- [10k|50k|100k] [--speed X] [--max]`
//!
//! - `--speed X` paces the run at X times real time (1 by default).
//! - `--max` runs it as fast as it goes, unpaced, to show the headroom.
//!
//! Needs an NVIDIA GPU and its driver.

#![allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]

use std::f64::consts::TAU;
use std::panic::AssertUnwindSafe;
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

/// The hoop stretch the colour scale tops out at. The bore is stretched to the
/// mandrel's 10 %, but it is hidden inside; the outer wall, what is seen,
/// reaches about 3 % (a thick tube 10 mm in, 20 mm out, nearly incompressible).
const FULL_STRETCH: f32 = 0.05;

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
    /// How the run ended.
    end: Option<Ended>,
}

/// How a run ended.
enum Ended {
    /// At the end of the hold.
    Done(RunEnd),
    /// Before it, for a reason another run may not share (a blow-up).
    Stopped(String),
    /// For good: no device, or the device failed. The simulation thread has
    /// ended, so there is no other run to ask for.
    Gone(String),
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
            // On a fixed schedule, so a snapshot's own time does not stretch the
            // gap; never in the past, so a slow frame is not chased.
            next_frame = (next_frame + FRAME).max(Instant::now());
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
            // `speed` is finite and positive (`main`), but a tiny one makes
            // `due` too large for a `Duration`: the next frame bounds it.
            let wait = Duration::try_from_secs_f64(due.max(0.0)).unwrap_or(until_frame);
            std::thread::sleep(wait.min(until_frame));
        }
    }
}

/// The simulation thread: prepare once, then run each time the window asks
/// (once it has warmed up, and on R), reporting each run's end.
///
/// A panic in a run, which is how the CUDA executor reports a failed device,
/// ends the thread with a message rather than leaving the window waiting.
fn serve(run: &TubeRun, pace: Pace, latest: &Mutex<Latest>, starts: &Receiver<()>) {
    let report = |ended| latest.lock().unwrap_or_else(PoisonError::into_inner).end = Some(ended);
    let prepared = match prepare(run) {
        Ok(prepared) => prepared,
        Err(why) => return report(Ended::Gone(why)),
    };
    for () in starts {
        let attempt =
            std::panic::catch_unwind(AssertUnwindSafe(|| simulate(run, &prepared, pace, latest)));
        match attempt {
            Ok(Ok(done)) => report(Ended::Done(done)),
            Ok(Err(why)) => report(Ended::Stopped(why)),
            Err(panic) => {
                let why = panic
                    .downcast_ref::<String>()
                    .map(String::as_str)
                    .or_else(|| panic.downcast_ref::<&str>().copied())
                    .unwrap_or("a panic");
                return report(Ended::Gone(format!("the simulation failed: {why}")));
            }
        }
    }
}

#[derive(Resource)]
struct Shared {
    latest: Arc<Mutex<Latest>>,
    /// Asks the simulation thread for a run.
    start: Sender<()>,
    /// The pace the run was asked for.
    pace: Pace,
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
    /// The frame count and real time at the current run's first state.
    run_started: Option<(u64, f64)>,
    /// New states drawn in the current run.
    states: u64,
    /// Whether a run is under way: asked for, not yet ended.
    running: bool,
    /// Whether another run can be asked for: false once the simulation
    /// thread has ended.
    serving: bool,
}

/// A colour for a hoop stretch: blue at rest, through white, to red at
/// [`FULL_STRETCH`], mixed in sRGB and handed to Bevy as the linear colour a
/// vertex colour is (it replaces the material's base colour as it is).
fn stretch_colour(stretch: f32) -> [f32; 4] {
    let [r, g, b, a] = stretch_srgb(stretch);
    Color::srgba(r, g, b, a).to_linear().to_f32_array()
}

/// [`stretch_colour`] in sRGB.
fn stretch_srgb(stretch: f32) -> [f32; 4] {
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
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_xyz(1.0, 2.0, 1.5).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    let hud = commands
        .spawn((
            Text::new("starting the run on CUDA…"),
            TextFont {
                font_size: FontSize::Px(16.0),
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
        states: 0,
        running: false,
        serving: true,
    });
}

/// How a run's simulated time over wall time reads against the pace asked
/// for: falling behind it, and slow motion, said in words.
fn pace_words(ratio: f64, pace: Pace) -> String {
    let mut words = format!("{ratio:.2}x real time");
    match pace {
        Pace::Max => words.push_str(", unpaced"),
        Pace::Speed(speed) if ratio < 0.995 * speed => {
            words.push_str(", behind the ");
            words.push_str(&speed.to_string());
            words.push_str("x asked");
        }
        Pace::Speed(_) => {}
    }
    if ratio < 0.995 {
        words.push_str(" (slow motion)");
    }
    words
}

/// The HUD's lines for a frame.
fn clocks(frame: &Frame, nodes: usize, pace: Pace) -> String {
    // The run's first frame comes before its clock has run long enough to
    // say anything.
    let pace = if frame.wall < 0.05 {
        "starting".to_string()
    } else {
        pace_words(frame.simulated / frame.wall, pace)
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
    let asked = drawn.serving
        && !drawn.running
        && (drawn.frames == WARM_UP_FRAMES
            || (drawn.frames > WARM_UP_FRAMES && keys.just_pressed(KeyCode::KeyR)));
    if asked && shared.start.send(()).is_ok() {
        drawn.running = true;
        drawn.run_started = None;
        drawn.states = 0;
    }
    let (frame, end) = {
        let mut latest = shared.latest.lock().unwrap_or_else(PoisonError::into_inner);
        (latest.frame.take(), latest.end.take())
    };
    if let Some(frame) = frame {
        if drawn.run_started.is_none() {
            drawn.run_started = Some((drawn.frames, now));
        }
        drawn.states += 1;
        if let Some(mut mesh) = meshes.get_mut(&drawn.tube) {
            let colours: Vec<[f32; 4]> = frame.stretch.iter().map(|&s| stretch_colour(s)).collect();
            mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, frame.positions.clone());
            mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours);
            mesh.compute_area_weighted_normals();
        }
        if let Ok(mut transform) = transforms.get_mut(drawn.mandrel) {
            transform.translation = Vec3::new(0.0, frame.tip * RENDER_SCALE, 0.0);
        }
        if let Ok(mut text) = texts.get_mut(drawn.hud) {
            **text = clocks(&frame, shape.0.nodes, shared.pace);
        }
    }
    let Some(end) = end else {
        return;
    };
    drawn.running = false;
    let line = match end {
        Ended::Done(run) => {
            // Over the run: the new states the window drew, and every frame
            // it drew, most of them the same state again.
            let (states, fps) = drawn.run_started.map_or((0.0, 0.0), |(frames, at)| {
                let seconds = (now - at).max(1e-9);
                (
                    drawn.states as f64 / seconds,
                    (drawn.frames - frames) as f64 / seconds,
                )
            });
            format!(
                "done: {:.3} s simulated in {:.3} s of wall time, {}, {} steps; \
                 {states:.0} new states a second drawn, the window at {fps:.0} frames a second\n\
                 press R to run it again",
                run.simulated,
                run.wall,
                pace_words(run.simulated / run.wall, shared.pace),
                run.steps
            )
        }
        Ended::Stopped(why) => format!("the run stopped: {why}\npress R to run it again"),
        Ended::Gone(why) => {
            drawn.serving = false;
            format!("no run: {why}")
        }
    };
    println!("{line}");
    if let Ok(mut text) = texts.get_mut(drawn.hud) {
        text.push('\n');
        text.push_str(&line);
    }
}

const USAGE: &str = "usage: example-sim-soft-explicit-tube-live [10k|50k|100k] [--speed X | --max]";

/// The mesh and the pace the command line asks for, or why it cannot be read.
fn parse(args: &[String]) -> Result<(TubeMesh, Pace), String> {
    let (mut mesh, mut pace) = (TubeMesh::TenK, Pace::Speed(1.0));
    let mut args = args.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "10k" => mesh = TubeMesh::TenK,
            "50k" => mesh = TubeMesh::FiftyK,
            "100k" => mesh = TubeMesh::HundredK,
            "--max" => pace = Pace::Max,
            "--speed" => {
                let value = args.next().ok_or("--speed needs a value")?;
                let speed: f64 = value
                    .parse()
                    .map_err(|_| format!("--speed {value}: not a number"))?;
                if !(speed.is_finite() && speed > 0.0) {
                    return Err(format!("--speed {value}: it must be positive and finite"));
                }
                pace = Pace::Speed(speed);
            }
            other => return Err(format!("{other}: not an argument this takes")),
        }
    }
    Ok((mesh, pace))
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (mesh, pace) = match parse(&args) {
        Ok(parsed) => parsed,
        Err(why) => {
            eprintln!("{why}\n{USAGE}");
            std::process::exit(2);
        }
    };
    let run = leg0_run(mesh);
    let tube = Tube::plan(mesh);
    let Ok(model) = run.model(&tube) else {
        eprintln!("the tube's model could not be built");
        std::process::exit(1);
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
        .insert_resource(Shared {
            latest,
            start,
            pace,
        })
        .insert_resource(SceneShape(shape))
        .add_systems(Startup, setup)
        .add_systems(Update, draw)
        .run();
}

#[cfg(test)]
// The values compared are exact: literals parsed and constants mixed.
#[allow(clippy::float_cmp)]
mod tests {
    use super::*;

    fn args(text: &str) -> Vec<String> {
        text.split_whitespace().map(String::from).collect()
    }

    #[test]
    fn the_command_line_takes_a_mesh_and_a_positive_finite_speed() {
        assert!(matches!(parse(&args("")), Ok((TubeMesh::TenK, Pace::Speed(s))) if s == 1.0));
        assert!(matches!(
            parse(&args("50k --max")),
            Ok((TubeMesh::FiftyK, Pace::Max))
        ));
        assert!(matches!(parse(&args("--speed 2")), Ok((_, Pace::Speed(s))) if s == 2.0));
        for bad in [
            "--speed 0",
            "--speed -1",
            "--speed nan",
            "--speed inf",
            "--speed",
            "--speed x",
            "20k",
            "--speed=2",
        ] {
            assert!(parse(&args(bad)).is_err(), "{bad}");
        }
    }

    #[test]
    fn the_pace_is_read_against_the_one_asked_for() {
        assert_eq!(pace_words(1.0, Pace::Speed(1.0)), "1.00x real time");
        assert_eq!(
            pace_words(1.1, Pace::Speed(2.0)),
            "1.10x real time, behind the 2x asked"
        );
        assert_eq!(
            pace_words(0.5, Pace::Speed(0.5)),
            "0.50x real time (slow motion)"
        );
        assert_eq!(
            pace_words(0.4, Pace::Speed(1.0)),
            "0.40x real time, behind the 1x asked (slow motion)"
        );
        assert_eq!(pace_words(1.11, Pace::Max), "1.11x real time, unpaced");
    }

    #[test]
    fn the_colour_scale_runs_blue_to_white_to_red_as_bevy_takes_it() {
        assert_eq!(stretch_srgb(0.0), [0.20, 0.42, 0.85, 1.0]);
        let red = stretch_srgb(FULL_STRETCH);
        let near = |a: [f32; 4], b: [f32; 4]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6);
        assert!(near(red, [0.86, 0.16, 0.12, 1.0]), "{red:?}");
        assert_eq!(stretch_srgb(2.0 * FULL_STRETCH), stretch_srgb(FULL_STRETCH));
        // A vertex colour is linear: the sRGB white of the middle is darker
        // as a linear value.
        let linear = stretch_colour(FULL_STRETCH / 2.0);
        assert!((linear[0] - Color::srgb(0.93, 0.93, 0.93).to_linear().red).abs() < 1e-6);
        assert!(linear[0] < 0.93);
    }
}
