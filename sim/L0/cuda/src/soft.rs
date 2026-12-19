//! The explicit soft-body executor on CUDA (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`,
//! M5).
//!
//! `sim-soft-explicit`'s [`Executor`] over its model and obstacle, at f32,
//! bit for bit with its CPU executor at f32: every phase's outputs, the
//! state, the window sums, the counts, the monitors and the step estimate.
//! A `NaN` is the one exception: where an output is `NaN` both executors give
//! a `NaN`, but not the same bits (x86 and PTX make different `NaN`s), and no
//! kernel reads a `NaN`'s bits, so it changes nothing else.
//!
//! - **The kernels are the CPU's.** The per-item work is
//!   `sim-soft-explicit`'s kernel dialect (`src/kernels/explicit.rs`), which
//!   the CPU executor calls item by item and `sim-wgsl-gen` emits as PTX
//!   ([`GENERATED`]). The rest is a handful of hand-written kernels
//!   (`soft/hand.rs`): copies between a kernel's record and the arrays the
//!   next kernel reads, counts, the f64 window and energy sums, and trees.
//!   Each mirrors the CPU executor's line operation for operation.
//! - **Sums over nodes.** A step's contact sums (the resultant, its moment
//!   and the normal force) are `sim_soft_explicit::reduce::tree_sum`'s fixed
//!   f64 tree on both. The sums the monitors and the estimate read only at a
//!   read are summed on the host in the CPU's order from the device's
//!   per-item terms. Per-node f64 accumulators (contact work, damping loss,
//!   the window) are added on the device as the CPU adds them.
//! - **One graph a step.** The phases a step calls are queued, and launched
//!   when the next phase does not follow them, a phase's step or damping
//!   changes, or something is read. A whole step, phases 1–8 with or without
//!   the window's sums, runs as a CUDA graph, captured once. The step's
//!   values (the obstacle's poses and motion, the step and the damping) are
//!   written before it by one small kernel, so the graph replays unchanged.
//!   Anything less than a step is launched kernel by kernel.
//! - **The pose, on the host.** As the CPU executor does, the contact phase
//!   interpolates the obstacle's pose at f32, and its motion over the step at
//!   f64; [`Executor::set_poses`] writes nothing to the device.
//!
//! [`Executor`]'s methods return no errors, so a driver failure (a fault, or
//! a device lost) panics, naming it: the device cannot go on.
//!
//! # Launches
//!
//! A launch is unsafe because nothing checks what a kernel does with its
//! buffers ([`Stream::launch`]). Every launch here keeps that contract for
//! three reasons:
//!
//! - **Its counts.** Each kernel runs over the elements, nodes or surface
//!   nodes its output was laid out for, and guards its item by that count.
//! - **Its arguments.** They are the buffers and values of its parameters, in
//!   order; the driver checks each one's size against the kernel's.
//! - **Its reads at a computed index.**
//!   - The model's arrays are read at the indices its own data gives (an
//!     element's nodes, a node's incidence list, a surface node's index),
//!     which `ExplicitModel::new` checked.
//!   - The obstacle's grids are read at indices that integer clamps bound for
//!     any float at all, `NaN` and infinities included. `sdf_tricubic_base`
//!     takes `.min(size.max(2) - 2)` of the floored coordinate, and
//!     `sdf_tricubic_axis` takes `.min(last)` of each stencil index. A float
//!     becomes an integer by `as`, which saturates and sends `NaN` to 0, and
//!     the PTX backend emits it as `cvt.rzi` with the same result. The fine
//!     grid is read only where `sdf_on_grid` holds, which is false at a
//!     `NaN`, and only at brick slots that `check_obstacle` checked.
//!   - A hand-written kernel reads and writes within its records' strides,
//!     its addresses formed at 64 bits.
//!
//!   M5's review drove the executor through the safe API with `NaN`,
//!   infinite, huge and subnormal states, steps, damping and obstacles, and
//!   the device reported no fault (`tests/soft_extremes.rs`).

mod hand;

use bytemuck::Pod;
use sim_soft_explicit::ExplicitModel;
use sim_soft_explicit::executor::{
    Executor, HeldMass, Monitors, Obstacle, ObstacleError, PhaseOutputs, Snapshot, StepContact,
    TopMode, check_obstacle, check_poses, check_step_poses, rigid_motion,
};
use sim_soft_explicit::f32 as shared;

use crate::Error;
use crate::driver::{Arg, Capture, Context, DeviceBuffer, Function, Graph, Grid, Stream};

/// The generated kernels, with their module header.
///
/// They are `sim-soft-explicit`'s per-item kernels (`src/kernels/explicit.rs`)
/// after its shared math, through `sim-wgsl-gen`'s PTX backend. A test
/// regenerates them and fails, naming the command, when they are stale
/// (`tests/soft_module.rs`).
///
/// Committed as `soft/explicit.ptx.txt`: `.ptx` is also a point-cloud format,
/// which the repository's scan guard refuses.
pub const GENERATED: &str = include_str!("soft/explicit.ptx.txt");

/// The generated kernels, by entry name, in the order of [`GENERATED`].
pub const GENERATED_KERNELS: [&str; 23] = [
    "element_dilation",
    "element_inverted",
    "node_volume_change",
    "node_pressure",
    "element_elastic_forces",
    "element_viscous_forces",
    "node_force",
    "element_energy",
    "node_energy",
    "node_kinetic_energy",
    "surface_contact",
    "held_mass",
    "surface_maxima",
    "coarse_correction",
    "node_advance",
    "node_boundary",
    "estimate_shift",
    "estimate_stiffness",
    "estimate_damping",
    "estimate_operator",
    "estimate_next",
    "estimate_scaled",
    "quotient_terms",
];

/// The whole module the executor loads: [`GENERATED`], then the
/// hand-written kernels.
#[must_use]
pub fn module_text() -> String {
    let mut text = GENERATED.to_string();
    text.push_str(&hand::text());
    text
}

/// Threads a block for a generated kernel.
const THREADS: u32 = 128;

/// Words of the records the kernels exchange.
const STEP_WORDS: u32 = 14;
const CONTACT_WORDS: u32 = 10;
const ADVANCE_WORDS: u32 = 6;
const BOUNDARY_WORDS: u32 = 10;
/// Words of a surface node's share of a coupled body's added mass.
// 27: it fits.
#[allow(clippy::cast_possible_truncation)]
const HELD_WORDS: u32 = HeldMass::TERMS as u32;

/// The larger of `a` and `b`, or `NaN` when either operand is `NaN`.
#[inline]
const fn max_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

/// Why a [`CudaExecutor`] could not be built.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum SoftError {
    /// The obstacle was rejected.
    #[error(transparent)]
    Obstacle(#[from] ObstacleError),
    /// The driver refused an allocation, a copy or the module.
    #[error(transparent)]
    Driver(#[from] Error),
}

/// The executor's kernels, loaded from [`module_text`].
struct Kernels {
    element_dilation: Function,
    element_inverted: Function,
    node_volume_change: Function,
    node_pressure: Function,
    element_elastic_forces: Function,
    element_viscous_forces: Function,
    node_force: Function,
    element_energy: Function,
    node_energy: Function,
    node_kinetic_energy: Function,
    surface_contact: Function,
    held_mass: Function,
    surface_maxima: Function,
    coarse_correction: Function,
    node_advance: Function,
    node_boundary: Function,
    estimate_shift: Function,
    estimate_stiffness: Function,
    estimate_damping: Function,
    estimate_operator: Function,
    estimate_next: Function,
    estimate_scaled: Function,
    quotient_terms: Function,
    step_values: Function,
    copy_words: Function,
    count_flags: Function,
    accumulate_words: Function,
    largest_partials: Function,
    estimate_set: Function,
    estimate_begin: Function,
    estimate_end: Function,
    contact_partials: Function,
    contact_row: Function,
    terms_partials: Function,
    terms_row: Function,
}

impl Kernels {
    fn load(context: &Context) -> Result<Self, Error> {
        let module = context.load_module(&module_text())?;
        let f = |name: &str| module.function(name);
        Ok(Self {
            element_dilation: f("element_dilation")?,
            element_inverted: f("element_inverted")?,
            node_volume_change: f("node_volume_change")?,
            node_pressure: f("node_pressure")?,
            element_elastic_forces: f("element_elastic_forces")?,
            element_viscous_forces: f("element_viscous_forces")?,
            node_force: f("node_force")?,
            element_energy: f("element_energy")?,
            node_energy: f("node_energy")?,
            node_kinetic_energy: f("node_kinetic_energy")?,
            surface_contact: f("surface_contact")?,
            held_mass: f("held_mass")?,
            surface_maxima: f("surface_maxima")?,
            coarse_correction: f("coarse_correction")?,
            node_advance: f("node_advance")?,
            node_boundary: f("node_boundary")?,
            estimate_shift: f("estimate_shift")?,
            estimate_stiffness: f("estimate_stiffness")?,
            estimate_damping: f("estimate_damping")?,
            estimate_operator: f("estimate_operator")?,
            estimate_next: f("estimate_next")?,
            estimate_scaled: f("estimate_scaled")?,
            quotient_terms: f("quotient_terms")?,
            step_values: f("step_values")?,
            copy_words: f("copy_words")?,
            count_flags: f("count_flags")?,
            accumulate_words: f("accumulate_words")?,
            largest_partials: f("largest_partials")?,
            estimate_set: f("estimate_set")?,
            estimate_begin: f("estimate_begin")?,
            estimate_end: f("estimate_end")?,
            contact_partials: f("contact_partials")?,
            contact_row: f("contact_row")?,
            terms_partials: f("terms_partials")?,
            terms_row: f("terms_row")?,
        })
    }
}

/// Where work goes: straight onto the stream, or into a graph being
/// captured.
trait Queue {
    /// Launch `function` over `grid` with `args`.
    ///
    /// # Safety
    ///
    /// As [`Stream::launch`]: every access the kernel makes stays inside the
    /// buffers among `args`.
    // SAFETY: its callers keep the contract under `# Safety`.
    unsafe fn launch(
        &mut self,
        function: &Function,
        grid: Grid,
        args: &[Arg<'_>],
    ) -> Result<(), Error>;

    /// Copy `from` into `to`.
    fn copy<T: Pod>(
        &mut self,
        from: &DeviceBuffer<T>,
        to: &mut DeviceBuffer<T>,
    ) -> Result<(), Error>;
}

impl Queue for &Stream {
    // SAFETY: the trait's contract, passed on to `Stream::launch`, which
    // states the same.
    unsafe fn launch(
        &mut self,
        function: &Function,
        grid: Grid,
        args: &[Arg<'_>],
    ) -> Result<(), Error> {
        // SAFETY: the caller keeps `Stream::launch`'s contract.
        unsafe { Stream::launch(self, function, grid, args) }
    }

    fn copy<T: Pod>(
        &mut self,
        from: &DeviceBuffer<T>,
        to: &mut DeviceBuffer<T>,
    ) -> Result<(), Error> {
        Stream::copy(self, from, to)
    }
}

impl Queue for Capture<'_> {
    // SAFETY: the trait's contract, passed on to `Capture::launch`, which
    // states the same.
    unsafe fn launch(
        &mut self,
        function: &Function,
        grid: Grid,
        args: &[Arg<'_>],
    ) -> Result<(), Error> {
        // SAFETY: the caller keeps `Capture::launch`'s contract, which is
        // `Stream::launch`'s.
        unsafe { Capture::launch(self, function, grid, args) }
    }

    fn copy<T: Pod>(
        &mut self,
        from: &DeviceBuffer<T>,
        to: &mut DeviceBuffer<T>,
    ) -> Result<(), Error> {
        Capture::copy(self, from, to)
    }
}

/// A line of blocks over `items`, [`THREADS`] a block: a generated kernel's.
const fn items(items: u32) -> Grid {
    Grid::items(items, THREADS)
}

/// A line of blocks of [`hand::TREE`] over `items`: a tree's.
const fn trees(items: u32) -> Grid {
    Grid::items(items, hand::TREE)
}

/// The partials a tree over `items` writes: at least one, so the buffer has
/// a place for a launch over none to leave alone.
const fn blocks(items: u32) -> u32 {
    let blocks = items.div_ceil(hand::TREE);
    if blocks == 0 { 1 } else { blocks }
}

/// The counts the kernels run over.
#[derive(Clone, Copy, Debug)]
struct Counts {
    nodes: u32,
    elements: u32,
    surface: u32,
}

/// The obstacle's grids, as the contact kernel takes them by value.
#[derive(Clone, Copy, Debug)]
struct Grids {
    grid: shared::SdfGridLayout,
    fine: shared::SdfGridLayout,
    has_fine: bool,
    friction: f32,
}

/// A grid's layout as a launch's arguments, in the field order the kernel
/// flattens it to.
fn layout_args(grid: shared::SdfGridLayout) -> [Arg<'static>; 7] {
    [
        grid.origin_x.into(),
        grid.origin_y.into(),
        grid.origin_z.into(),
        grid.cell_size.into(),
        grid.size_x.into(),
        grid.size_y.into(),
        grid.size_z.into(),
    ]
}

/// The executor's device memory.
struct Buffers {
    // The model and the obstacle.
    rest: DeviceBuffer<[f32; 3]>,
    elements: DeviceBuffer<[u32; 4]>,
    materials: DeviceBuffer<[f32; 5]>,
    rest_edge_inverses: DeviceBuffer<[f32; 9]>,
    rest_volumes: DeviceBuffer<f32>,
    masses: DeviceBuffer<f32>,
    inverse_masses: DeviceBuffer<f32>,
    /// Each node's weight, `−0` along an axis without gravity
    /// (`ExplicitModel::node_gravity_forces`).
    gravity_forces: DeviceBuffer<[f32; 3]>,
    node_rest_volumes: DeviceBuffer<f32>,
    averaged_lambdas: DeviceBuffer<f32>,
    element_stabilizations: DeviceBuffer<f32>,
    constraints: DeviceBuffer<[[f32; 3]; 2]>,
    offsets: DeviceBuffer<u32>,
    entries: DeviceBuffer<u32>,
    surface_nodes: DeviceBuffer<u32>,
    surface_index: DeviceBuffer<u32>,
    grid_values: DeviceBuffer<f32>,
    fine_map: DeviceBuffer<u32>,
    fine_values: DeviceBuffer<f32>,

    // The step.
    values: DeviceBuffer<u32>,
    /// A `u32` 1: the guard of a copy that always runs.
    always: DeviceBuffer<u32>,
    displacements: DeviceBuffer<[f32; 3]>,
    velocities: DeviceBuffer<[f32; 3]>,
    previous_velocities: DeviceBuffer<[f32; 3]>,
    dilations: DeviceBuffer<f32>,
    inverted_flags: DeviceBuffer<u32>,
    volume_changes: DeviceBuffer<f32>,
    pressures: DeviceBuffer<f32>,
    element_forces: DeviceBuffer<[f32; 12]>,
    element_viscous_forces: DeviceBuffer<[f32; 12]>,
    elastic_forces: DeviceBuffer<[f32; 3]>,
    viscous_forces: DeviceBuffer<[f32; 3]>,
    steps: DeviceBuffer<[u32; STEP_WORDS as usize]>,
    contacts: DeviceBuffer<[f32; CONTACT_WORDS as usize]>,
    anchors: DeviceBuffer<[f32; 3]>,
    maxima: DeviceBuffer<[f32; 2]>,
    coarse_flags: DeviceBuffer<u32>,
    advances: DeviceBuffer<[f32; ADVANCE_WORDS as usize]>,
    boundaries: DeviceBuffer<[f32; BOUNDARY_WORDS as usize]>,
    contact_partials: DeviceBuffer<[f64; hand::CONTACT_TERMS as usize]>,
    /// The step's contact sums since the last read: the resultant, the
    /// moment and the normal force.
    since_read: DeviceBuffer<[f64; hand::CONTACT_TERMS as usize]>,
    obstacle_work: DeviceBuffer<f64>,
    /// The last step's contact sums alone (`Executor::step_contact`).
    step_contact: DeviceBuffer<[f64; hand::CONTACT_TERMS as usize]>,
    /// Each surface node's share of a coupled body's added mass
    /// (`kernels::HeldMass`, [`HELD_WORDS`] `f32`s), its trees' partials and
    /// their sums.
    held: DeviceBuffer<f32>,
    held_partials: DeviceBuffer<f64>,
    held_sums: DeviceBuffer<f64>,
    inverted_count: DeviceBuffer<u64>,
    coarse_count: DeviceBuffer<u64>,
    contact_work: DeviceBuffer<f64>,
    damping_losses: DeviceBuffer<f64>,
    gravity_work: DeviceBuffer<f64>,
    displacement_sums: DeviceBuffer<[f64; 3]>,
    normal_force_sums: DeviceBuffer<f64>,
    friction_sums: DeviceBuffer<[f64; 3]>,

    // A read's terms, and the scratch arrays of a read and an estimate.
    kinetic_terms: DeviceBuffer<f32>,
    element_terms: DeviceBuffer<f32>,
    node_terms: DeviceBuffer<f32>,
    normal_forces: DeviceBuffer<f32>,
    scratch_dilations: DeviceBuffer<f32>,
    scratch_volume_changes: DeviceBuffer<f32>,
    /// The last step's start, `u − Δt v`, for the half-step energy.
    step_start_displacements: DeviceBuffer<[f32; 3]>,
    scratch_pressures: DeviceBuffer<f32>,
    scratch_element_forces: DeviceBuffer<[f32; 12]>,

    // The estimate.
    start_vector: DeviceBuffer<[f32; 3]>,
    vector: DeviceBuffer<[f32; 3]>,
    measured: DeviceBuffer<[f32; 3]>,
    shifted: DeviceBuffer<[f32; 3]>,
    base_forces: DeviceBuffer<[f32; 3]>,
    shifted_forces: DeviceBuffer<[f32; 3]>,
    stiffness: DeviceBuffer<[f32; 3]>,
    viscous_at: DeviceBuffer<[f32; 3]>,
    damping: DeviceBuffer<[f32; 3]>,
    operator: DeviceBuffer<[f32; 3]>,
    next: DeviceBuffer<[f32; 3]>,
    /// The terms of the last quotient an iteration took, kept while it runs.
    quotient_terms: DeviceBuffer<[f32; 2]>,
    /// Each iteration's terms, before they are kept.
    quotient_scratch: DeviceBuffer<[f32; 2]>,
    /// The next iterate scaled, before it becomes the iterate.
    scaled: DeviceBuffer<[f32; 3]>,
    largest_partials: DeviceBuffer<f32>,
    /// The iteration's values (`hand::ESTIMATE_VALUES`) and flags
    /// (`hand::ESTIMATE_FLAGS`).
    estimate_values: DeviceBuffer<f32>,
    estimate_flags: DeviceBuffer<u32>,
}

/// The node constants the host needs: to project a state, and to anchor a
/// surface node where it sits.
struct Host {
    rest: Vec<[f32; 3]>,
    inverse_masses: Vec<f32>,
    constraints: Vec<[[f32; 3]; 2]>,
    surface_nodes: Vec<u32>,
}

impl Host {
    /// `v` without node `a`'s held and constrained directions, as the CPU
    /// executor projects it.
    fn free_part(&self, a: usize, v: [f32; 3]) -> [f32; 3] {
        shared::free_part(self.inverse_masses[a], self.constraints[a], v)
    }
}

/// A pose track at f64, as the CPU executor keeps it: the obstacle's motion
/// over each step, for its work, is read from it.
#[derive(Clone, Debug)]
struct Track {
    start: f64,
    interval: f64,
    poses: Vec<sim_soft_explicit::f64::Pose>,
}

impl Track {
    // A pose track is a few thousand samples.
    #[allow(clippy::cast_possible_truncation)]
    fn at(&self, time: f64) -> sim_soft_explicit::f64::Pose {
        let span = sim_soft_explicit::f64::pose_sample_span(
            time,
            self.start,
            self.interval,
            self.poses.len() as u32,
        );
        sim_soft_explicit::f64::pose_interpolate(
            self.poses[span.lower as usize],
            self.poses[span.upper as usize],
            span.fraction,
        )
    }
}

/// The pose track at f32, which the contact phase reads, and at f64, which
/// the obstacle's motion is read from.
struct Tracks {
    start: f32,
    interval: f32,
    poses: Vec<shared::Pose>,
    exact: Track,
}

impl Tracks {
    // f64 → f32 rounds, as the CPU executor at f32 narrows its boundary values.
    #[allow(clippy::cast_possible_truncation)]
    fn of(start: f64, interval: f64, poses: &[sim_soft_explicit::f64::Pose]) -> Self {
        Self {
            start: start as f32,
            interval: interval as f32,
            poses: poses.iter().map(|&p| narrow_pose(p)).collect(),
            exact: Track {
                start,
                interval,
                poses: poses.to_vec(),
            },
        }
    }

    /// The pose at `time`, as the CPU executor at f32 interpolates it.
    // f64 → f32 rounds, as the CPU executor narrows; a track is a few
    // thousand samples.
    #[allow(clippy::cast_possible_truncation)]
    fn at(&self, time: f64) -> shared::Pose {
        let span = shared::pose_sample_span(
            time as f32,
            self.start,
            self.interval,
            self.poses.len() as u32,
        );
        shared::pose_interpolate(
            self.poses[span.lower as usize],
            self.poses[span.upper as usize],
            span.fraction,
        )
    }
}

/// A boundary value at f32, rounded as the CPU executor at f32 rounds it.
// f64 → f32 rounds, which is the point.
#[allow(clippy::cast_possible_truncation)]
const fn narrow(x: f64) -> f32 {
    x as f32
}

const fn narrow3(v: [f64; 3]) -> [f32; 3] {
    [narrow(v[0]), narrow(v[1]), narrow(v[2])]
}

fn widen3(v: [f32; 3]) -> [f64; 3] {
    v.map(f64::from)
}

const fn narrow_pose(p: sim_soft_explicit::f64::Pose) -> shared::Pose {
    shared::Pose {
        qw: narrow(p.qw),
        qx: narrow(p.qx),
        qy: narrow(p.qy),
        qz: narrow(p.qz),
        tx: narrow(p.tx),
        ty: narrow(p.ty),
        tz: narrow(p.tz),
    }
}

const fn narrow_layout(grid: sim_soft_explicit::f64::SdfGridLayout) -> shared::SdfGridLayout {
    shared::SdfGridLayout {
        origin_x: narrow(grid.origin_x),
        origin_y: narrow(grid.origin_y),
        origin_z: narrow(grid.origin_z),
        cell_size: narrow(grid.cell_size),
        size_x: grid.size_x,
        size_y: grid.size_y,
        size_z: grid.size_z,
    }
}

/// The fine grid's layout where the obstacle has none: never read, since the
/// lookup is told there is no fine grid.
const NO_GRID: shared::SdfGridLayout = shared::SdfGridLayout {
    origin_x: 0.0,
    origin_y: 0.0,
    origin_z: 0.0,
    cell_size: 1.0,
    size_x: 1,
    size_y: 1,
    size_z: 1,
};

/// A pose the phases that read only the step and the damping never read.
const NO_POSE: shared::Pose = shared::Pose {
    qw: 1.0,
    qx: 0.0,
    qy: 0.0,
    qz: 0.0,
    tx: 0.0,
    ty: 0.0,
    tz: 0.0,
};

/// What [`hand`]'s `step_values` writes before a step's kernels.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Values {
    pose: shared::Pose,
    next: shared::Pose,
    step: f32,
    alpha: f32,
    /// The obstacle's body origin at the step's start, and its move and turn
    /// over the step, at f64.
    origin: [f64; 3],
    moved: [f64; 3],
    turn: [f64; 3],
}

impl Values {
    /// The values of the phases that read only the step `dt` and the mass
    /// damping `damping`.
    const fn timing(step: f32, alpha: f32) -> Self {
        Self {
            pose: NO_POSE,
            next: NO_POSE,
            step,
            alpha,
            origin: [0.0; 3],
            moved: [0.0; 3],
            turn: [0.0; 3],
        }
    }

    /// The arguments of `step_values`, after its output.
    fn args(&self) -> Vec<Arg<'static>> {
        let pose = |p: shared::Pose| [p.qw, p.qx, p.qy, p.qz, p.tx, p.ty, p.tz];
        let mut args: Vec<Arg<'static>> = pose(self.pose)
            .into_iter()
            .chain(pose(self.next))
            .chain([self.step, self.alpha])
            .map(Arg::from)
            .collect();
        args.extend(
            self.origin
                .iter()
                .chain(&self.moved)
                .chain(&self.turn)
                .map(|&x| Arg::from(x)),
        );
        args
    }
}

/// The phases of a step, in the loop's order, and the window's sums after
/// them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Phase {
    Dilations,
    VolumeChanges,
    Pressures,
    ElementForces,
    GatherForces,
    HeldMass,
    Contact,
    Integrate,
    BoundaryConditions,
    Accumulate,
}

/// A whole step, without the window's sums.
const STEP: [Phase; 8] = [
    Phase::Dilations,
    Phase::VolumeChanges,
    Phase::Pressures,
    Phase::ElementForces,
    Phase::GatherForces,
    Phase::Contact,
    Phase::Integrate,
    Phase::BoundaryConditions,
];

/// A coupled step's first part: phases 1–5 and the held mass, which the
/// host reads before the rest (`Executor::held_mass`).
const HEAD: [Phase; 6] = [
    Phase::Dilations,
    Phase::VolumeChanges,
    Phase::Pressures,
    Phase::ElementForces,
    Phase::GatherForces,
    Phase::HeldMass,
];

/// A coupled step's rest: phases 6–8.
const TAIL: [Phase; 3] = [Phase::Contact, Phase::Integrate, Phase::BoundaryConditions];

/// The phase sequences launched as graphs, each captured at its first
/// launch: a whole step and a coupled step's two parts, the last two with
/// the window's sums after them and without.
const GRAPHED: usize = 5;

/// The graph slot of `phases`, if it is a sequence launched as a graph.
fn graph_slot(phases: &[Phase]) -> Option<usize> {
    let windowed = |base: &[Phase]| {
        phases.len() == base.len() + 1
            && phases[..base.len()] == *base
            && phases[base.len()] == Phase::Accumulate
    };
    if phases == STEP {
        Some(0)
    } else if windowed(&STEP) {
        Some(1)
    } else if phases == HEAD {
        Some(2)
    } else if phases == TAIL {
        Some(3)
    } else if windowed(&TAIL) {
        Some(4)
    } else {
        None
    }
}

/// The phases queued since the last launch, and the values they read.
#[derive(Default)]
struct Pending {
    phases: Vec<Phase>,
    values: Option<Values>,
}

impl Pending {
    /// Whether `phase`, taking `values`, must wait for what is queued to be
    /// launched: it does not follow the last phase, or its step or damping
    /// differs.
    fn must_launch_before(&self, phase: Phase, values: Option<&Values>) -> bool {
        let changed = match (&self.values, values) {
            (Some(held), Some(given)) => {
                held.step.to_bits() != given.step.to_bits()
                    || held.alpha.to_bits() != given.alpha.to_bits()
            }
            _ => false,
        };
        self.phases.last().is_some_and(|&last| phase <= last) || changed
    }
}

/// The explicit solver's state on a CUDA device, at f32, bit for bit with
/// the CPU executor at f32.
///
/// Built from a lowered [`ExplicitModel`] and an [`Obstacle`]; stepped by
/// [`sim_soft_explicit::stepping::Stepper`] through the [`Executor`] phases.
///
/// # Panics
///
/// Every [`Executor`] method panics, naming the error, if the driver fails:
/// the trait returns no errors, and a device that faulted cannot go on.
pub struct CudaExecutor {
    stream: Stream,
    kernels: Kernels,
    buffers: Buffers,
    host: Host,
    tracks: Tracks,
    /// The step's two poses at f64, given in place of the track
    /// (`Executor::set_step_poses`); `None` on the track.
    step_poses: Option<(sim_soft_explicit::f64::Pose, sim_soft_explicit::f64::Pose)>,
    counts: Counts,
    grids: Grids,
    shortest_edge: f64,
    viscous: bool,
    pending: Pending,
    /// The graphs of the sequences [`graph_slot`] names, each captured at
    /// its first launch.
    graphs: [Option<Graph>; GRAPHED],
    /// One iteration of the step estimate's power iteration, captured at its
    /// first launch: without the viscous term, and with it.
    estimate_graphs: [Option<Graph>; 2],
    /// Steps whose contact sums are in `since_read`.
    since_read_steps: u64,
    /// The last `integrate`'s step, zero before one and after `set_state`,
    /// as the CPU executor keeps it.
    last_step: f32,
    /// Steps the window's sums hold.
    accumulated_steps: u64,
}

impl std::fmt::Debug for CudaExecutor {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CudaExecutor")
            .field("counts", &self.counts)
            .field("viscous", &self.viscous)
            .finish_non_exhaustive()
    }
}

/// The value of a driver call on a device that has not failed.
// The `Executor` trait returns no errors; a failed device cannot go on.
#[allow(clippy::panic)]
fn ok<T>(result: Result<T, Error>) -> T {
    match result {
        Ok(value) => value,
        Err(e) => panic!("the CUDA soft executor's device failed: {e}"),
    }
}

impl CudaExecutor {
    /// An executor for `model` against `obstacle` on `context`'s device, at
    /// rest.
    ///
    /// # Errors
    ///
    /// [`SoftError::Obstacle`] naming the first problem with `obstacle`;
    /// [`SoftError::Driver`] when the module does not load or memory runs
    /// out.
    // One constructor lays out every buffer; split, each piece would take
    // most of the others as arguments.
    #[allow(clippy::too_many_lines, clippy::cast_possible_truncation)]
    pub fn new(
        context: &Context,
        model: &ExplicitModel,
        obstacle: &Obstacle,
    ) -> Result<Self, SoftError> {
        check_obstacle(obstacle)?;
        let stream = context.stream()?;
        let kernels = Kernels::load(context)?;
        // `ExplicitModel::new` refuses a model whose elements, nodes or slots
        // do not fit a u32 (`ModelError::TooLarge`).
        let (nodes, elements) = (model.node_count() as u32, model.element_count() as u32);
        let surface = model.surface_incidence();
        let surface_nodes: Vec<u32> = (0..nodes)
            .filter(|&a| !surface.of(a as usize).is_empty())
            .collect();
        let surface_count = surface_nodes.len() as u32;
        let mut surface_index = vec![shared::NOT_SURFACE; nodes as usize];
        for (i, &a) in (0_u32..).zip(&surface_nodes) {
            surface_index[a as usize] = i;
        }
        let host = Host {
            rest: model.rest_positions().iter().map(|&p| narrow3(p)).collect(),
            inverse_masses: model
                .node_masses()
                .iter()
                .zip(model.held())
                .map(|(&m, &held)| shared::inverse_mass(narrow(m), held))
                .collect(),
            constraints: model
                .constraints()
                .iter()
                .map(|[a, b]| [narrow3(*a), narrow3(*b)])
                .collect(),
            surface_nodes,
        };
        let tracks = Tracks::of(obstacle.start, obstacle.interval, &obstacle.poses);
        // Each surface node starts anchored where it sits against the track's
        // first pose, as the CPU executor starts it.
        let first = tracks.poses[0];
        let anchors: Vec<[f32; 3]> = host
            .surface_nodes
            .iter()
            .map(|&a| shared::pose_to_body(first, host.rest[a as usize]))
            .collect();
        // Every estimate's start, formed as the CPU executor forms it.
        #[allow(clippy::cast_precision_loss)]
        let start_vector: Vec<[f32; 3]> = (0..nodes as usize)
            .map(|a| {
                let x = a as f32;
                host.free_part(a, [(1.1 * x).sin(), (0.7 * x).cos(), (0.3 * x + 1.0).sin()])
            })
            .collect();
        let narrowed = |values: &[f64]| values.iter().map(|&v| narrow(v)).collect::<Vec<f32>>();
        let incidence = model.element_incidence();
        let (n, e, s) = (nodes as usize, elements as usize, surface_count as usize);
        let up = |stream: &Stream| -> Result<Buffers, Error> {
            Ok(Buffers {
                rest: stream.upload(&host.rest)?,
                elements: stream.upload(model.elements())?,
                materials: stream.upload(
                    &model
                        .materials()
                        .iter()
                        .map(|m| [m.mu, m.lambda, m.c2, m.viscosity, m.density].map(narrow))
                        .collect::<Vec<_>>(),
                )?,
                rest_edge_inverses: stream.upload(
                    &model
                        .rest_edge_inverses()
                        .iter()
                        .map(|m| m.map(narrow))
                        .collect::<Vec<_>>(),
                )?,
                rest_volumes: stream.upload(&narrowed(model.rest_volumes()))?,
                masses: stream.upload(&narrowed(model.node_masses()))?,
                inverse_masses: stream.upload(&host.inverse_masses)?,
                gravity_forces: stream.upload(
                    &model
                        .node_gravity_forces()
                        .iter()
                        .map(|&f| narrow3(f))
                        .collect::<Vec<_>>(),
                )?,
                node_rest_volumes: stream.upload(&narrowed(model.node_rest_volumes()))?,
                averaged_lambdas: stream.upload(
                    &model
                        .node_lambdas()
                        .iter()
                        .zip(model.node_stabilizations())
                        .map(|(&lambda, &stabilization)| narrow(lambda - stabilization))
                        .collect::<Vec<_>>(),
                )?,
                element_stabilizations: stream.upload(&narrowed(model.element_stabilizations()))?,
                constraints: stream.upload(&host.constraints)?,
                offsets: stream.upload(incidence.offsets())?,
                entries: stream.upload(incidence.entries())?,
                surface_nodes: stream.upload(&host.surface_nodes)?,
                surface_index: stream.upload(&surface_index)?,
                grid_values: stream.upload(&narrowed(&obstacle.values))?,
                fine_map: stream.upload(obstacle.fine.as_ref().map_or(&[][..], |f| &f.map))?,
                fine_values: stream.upload(
                    &obstacle
                        .fine
                        .as_ref()
                        .map_or_else(Vec::new, |f| narrowed(&f.values)),
                )?,
                values: stream.zeros(hand::VALUES_BYTES / 4)?,
                always: stream.upload(&[1_u32])?,
                displacements: stream.zeros(n)?,
                velocities: stream.zeros(n)?,
                previous_velocities: stream.zeros(n)?,
                dilations: stream.zeros(e)?,
                inverted_flags: stream.zeros(e)?,
                volume_changes: stream.zeros(n)?,
                pressures: stream.zeros(n)?,
                element_forces: stream.zeros(e)?,
                element_viscous_forces: stream.zeros(e)?,
                elastic_forces: stream.zeros(n)?,
                viscous_forces: stream.zeros(n)?,
                steps: stream.zeros(s)?,
                contacts: stream.zeros(s)?,
                anchors: stream.upload(&anchors)?,
                maxima: stream.zeros(s)?,
                coarse_flags: stream.zeros(s)?,
                advances: stream.zeros(n)?,
                boundaries: stream.zeros(n)?,
                contact_partials: stream.zeros(blocks(surface_count) as usize)?,
                since_read: stream.zeros(1)?,
                obstacle_work: stream.zeros(1)?,
                step_contact: stream.zeros(1)?,
                held: stream.zeros(s * HELD_WORDS as usize)?,
                held_partials: stream
                    .zeros(blocks(surface_count) as usize * HELD_WORDS as usize)?,
                held_sums: stream.zeros(HELD_WORDS as usize)?,
                inverted_count: stream.zeros(1)?,
                coarse_count: stream.zeros(1)?,
                contact_work: stream.zeros(n)?,
                damping_losses: stream.zeros(n)?,
                gravity_work: stream.zeros(n)?,
                displacement_sums: stream.zeros(n)?,
                normal_force_sums: stream.zeros(s)?,
                friction_sums: stream.zeros(s)?,
                kinetic_terms: stream.zeros(n)?,
                element_terms: stream.zeros(e)?,
                node_terms: stream.zeros(n)?,
                normal_forces: stream.zeros(s)?,
                scratch_dilations: stream.zeros(e)?,
                scratch_volume_changes: stream.zeros(n)?,
                step_start_displacements: stream.zeros(n)?,
                scratch_pressures: stream.zeros(n)?,
                scratch_element_forces: stream.zeros(e)?,
                start_vector: stream.upload(&start_vector)?,
                vector: stream.zeros(n)?,
                measured: stream.zeros(n)?,
                shifted: stream.zeros(n)?,
                base_forces: stream.zeros(n)?,
                shifted_forces: stream.zeros(n)?,
                stiffness: stream.zeros(n)?,
                viscous_at: stream.zeros(n)?,
                damping: stream.zeros(n)?,
                operator: stream.zeros(n)?,
                next: stream.zeros(n)?,
                quotient_terms: stream.zeros(n)?,
                quotient_scratch: stream.zeros(n)?,
                scaled: stream.zeros(n)?,
                estimate_values: stream.zeros(hand::ESTIMATE_VALUES)?,
                estimate_flags: stream.zeros(hand::ESTIMATE_FLAGS)?,
                largest_partials: stream.zeros(blocks(3 * nodes) as usize)?,
            })
        };
        let buffers = up(&stream)?;
        stream.synchronize()?;
        Ok(Self {
            stream,
            kernels,
            buffers,
            host,
            tracks,
            step_poses: None,
            counts: Counts {
                nodes,
                elements,
                surface: surface_count,
            },
            grids: Grids {
                grid: narrow_layout(obstacle.grid),
                fine: obstacle
                    .fine
                    .as_ref()
                    .map_or(NO_GRID, |f| narrow_layout(f.grid)),
                has_fine: obstacle.fine.is_some(),
                friction: narrow(obstacle.friction),
            },
            shortest_edge: model.shortest_edge(),
            viscous: model.materials().iter().any(|m| m.viscosity > 0.0),
            pending: Pending::default(),
            graphs: [None, None, None, None, None],
            estimate_graphs: [None, None],
            since_read_steps: 0,
            last_step: 0.0,
            accumulated_steps: 0,
        })
    }

    /// Queue `phase`, which reads `values` if any, launching what is queued
    /// first when it must.
    fn append(&mut self, phase: Phase, values: Option<Values>) {
        if self.pending.must_launch_before(phase, values.as_ref()) {
            self.launch_pending();
        }
        // The first phase that carries values sets the batch's. A held
        // mass or a contact phase is always that first one (only phases 1–5,
        // which carry none, can be queued before either, and a held mass is
        // read, so launched, before its step's contact phase), and the phases
        // after it carry only a step and damping that `must_launch_before`
        // has checked match.
        if self.pending.values.is_none() {
            self.pending.values = values;
        }
        self.pending.phases.push(phase);
    }

    /// Launch what is queued: a whole step, or a coupled step's part, as
    /// its graph ([`graph_slot`]), anything else kernel by kernel, after the
    /// step's values.
    fn launch_pending(&mut self) {
        let pending = std::mem::take(&mut self.pending);
        if pending.phases.is_empty() {
            return;
        }
        if let Some(values) = pending.values {
            self.write_values(&values);
        }
        if let Some(slot) = graph_slot(&pending.phases) {
            if self.graphs[slot].is_none() {
                self.graphs[slot] = Some(ok(self.capture(&pending.phases)));
            }
            if let Some(graph) = &self.graphs[slot] {
                ok(self.stream.launch_graph(graph));
            }
            return;
        }
        let (kernels, buffers) = (&self.kernels, &mut self.buffers);
        let mut queue = &self.stream;
        for &phase in &pending.phases {
            ok(record_phase(
                &mut queue,
                kernels,
                buffers,
                self.counts,
                self.grids,
                self.viscous,
                phase,
            ));
        }
    }

    /// The values of a step `dt` from `time` with mass damping `damping`:
    /// the poses as the CPU executor at f32 takes them, the step's own
    /// narrowed or the track's interpolated at f32, and the obstacle's
    /// motion over the step at f64.
    fn step_values(&self, time: f64, dt: f64, damping: f64) -> Values {
        let ([pose, next], [from, to]) = match self.step_poses {
            Some((now, next)) => ([narrow_pose(now), narrow_pose(next)], [now, next]),
            None => (
                [self.tracks.at(time), self.tracks.at(time + dt)],
                [self.tracks.exact.at(time), self.tracks.exact.at(time + dt)],
            ),
        };
        let (moved, turn) = rigid_motion(from, to);
        Values {
            pose,
            next,
            step: narrow(dt),
            alpha: narrow(damping),
            origin: [from.tx, from.ty, from.tz],
            moved,
            turn,
        }
    }

    /// Write the step's values, before the kernels that read them.
    fn write_values(&self, values: &Values) {
        let mut args = vec![self.buffers.values.arg()];
        args.extend(values.args());
        // SAFETY: `step_values` writes its 16 f32 and 9 f64 parameters, 136
        // bytes, into its output, which is `values`, of `VALUES_BYTES`.
        ok(unsafe {
            self.stream
                .launch(&self.kernels.step_values, Grid::items(1, 1), &args)
        });
    }

    /// Capture `phases` as a graph.
    fn capture(&mut self, phases: &[Phase]) -> Result<Graph, Error> {
        let (kernels, buffers, counts, grids, viscous) = (
            &self.kernels,
            &mut self.buffers,
            self.counts,
            self.grids,
            self.viscous,
        );
        let mut capture = self.stream.capture()?;
        for &phase in phases {
            record_phase(
                &mut capture,
                kernels,
                buffers,
                counts,
                grids,
                viscous,
                phase,
            )?;
        }
        let graph = capture.finish()?;
        self.stream.upload_graph(&graph)?;
        Ok(graph)
    }

    /// Launch the elastic forces of the state on the scratch arrays, into
    /// `base_forces`: phases 1–5, uncounted, as the CPU executor's
    /// `Elastic::forces`. The power iteration's shifted forces are part of its
    /// graph (`record_iteration`).
    fn base_forces(&self) {
        let b = &self.buffers;
        let (displacements, out) = (&b.displacements, &b.base_forces);
        let mut queue = &self.stream;
        // SAFETY: as `record_phase`'s; the scratch arrays are sized as the
        // step's.
        ok(unsafe {
            record_scratch_forces(
                &mut queue,
                &self.kernels,
                b,
                self.counts,
                displacements,
                out,
            )
        });
    }

    /// Launch `C v` for the vector `v` into `damping`: the viscous forces at
    /// velocities `v`, gathered, and minus them in the free directions.
    fn damping_at(&self, v: &DeviceBuffer<[f32; 3]>) {
        let mut queue = &self.stream;
        // SAFETY: as `record_phase`'s; `v` is a node vector.
        ok(unsafe { record_damping(&mut queue, &self.kernels, &self.buffers, self.counts, v) });
    }

    /// Capture one iteration of the power iteration, with the viscous term if
    /// `weighted`, as a graph.
    fn capture_iteration(&mut self, weighted: bool) -> Result<Graph, Error> {
        let (kernels, buffers, counts) = (&self.kernels, &self.buffers, self.counts);
        let mut capture = self.stream.capture()?;
        // SAFETY: as `record_phase`'s launches.
        unsafe { record_iteration(&mut capture, kernels, buffers, counts, weighted)? };
        let graph = capture.finish()?;
        self.stream.upload_graph(&graph)?;
        Ok(graph)
    }

    /// Launch `quotient_terms` of `v` against `w`.
    fn quotient_terms(&self, v: &DeviceBuffer<[f32; 3]>, w: &DeviceBuffer<[f32; 3]>) {
        let (kernels, b, nodes) = (&self.kernels, &self.buffers, self.counts.nodes);
        // SAFETY: `quotient_terms` reads node `a`'s rows of `v`, `w` and the
        // masses, and writes its two terms.
        ok(unsafe {
            self.stream.launch(
                &kernels.quotient_terms,
                items(nodes),
                &[
                    v.arg(),
                    w.arg(),
                    b.masses.arg(),
                    b.quotient_terms.arg(),
                    nodes.into(),
                ],
            )
        });
    }

    /// The quotient `Σ v·w / Σ m v·v` of the terms `quotient_terms` holds,
    /// summed as the CPU executor sums them.
    fn quotient(&self) -> f64 {
        let terms = ok(self.stream.read(&self.buffers.quotient_terms));
        let (numerator, denominator) = terms.iter().fold((0.0, 0.0), |(n, d), &[along, mass]| {
            (n + f64::from(along), d + f64::from(mass))
        });
        numerator / denominator
    }

    /// The internal energy of the terms `record_energy` left, summed as the
    /// CPU executor sums them.
    fn energy_terms(&self) -> f64 {
        let elements: f64 = ok(self.stream.read(&self.buffers.element_terms))
            .iter()
            .map(|&x| f64::from(x))
            .sum();
        let nodes: f64 = ok(self.stream.read(&self.buffers.node_terms))
            .iter()
            .map(|&x| f64::from(x))
            .sum();
        elements + nodes
    }
}

/// Queue phases 1–5's elastic part on `displacements`, on the scratch
/// arrays, into `forces`.
///
/// # Safety
///
/// As [`record_phase`]'s launches; `displacements` and `forces` are node
/// vectors.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn record_scratch_forces(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &Buffers,
    c: Counts,
    displacements: &DeviceBuffer<[f32; 3]>,
    forces: &DeviceBuffer<[f32; 3]>,
) -> Result<(), Error> {
    // SAFETY: the caller's.
    unsafe {
        queue.launch(
            &k.element_dilation,
            items(c.elements),
            &[
                displacements.arg(),
                b.elements.arg(),
                b.rest_edge_inverses.arg(),
                b.scratch_dilations.arg(),
                c.elements.into(),
            ],
        )?;
        queue.launch(
            &k.node_volume_change,
            items(c.nodes),
            &[
                b.offsets.arg(),
                b.entries.arg(),
                b.rest_volumes.arg(),
                b.scratch_dilations.arg(),
                b.scratch_volume_changes.arg(),
                c.nodes.into(),
            ],
        )?;
        queue.launch(
            &k.node_pressure,
            items(c.nodes),
            &[
                b.scratch_volume_changes.arg(),
                b.node_rest_volumes.arg(),
                b.averaged_lambdas.arg(),
                b.scratch_pressures.arg(),
                c.nodes.into(),
            ],
        )?;
        queue.launch(
            &k.element_elastic_forces,
            items(c.elements),
            &[
                displacements.arg(),
                b.elements.arg(),
                b.rest_edge_inverses.arg(),
                b.rest_volumes.arg(),
                b.materials.arg(),
                b.element_stabilizations.arg(),
                b.scratch_dilations.arg(),
                b.scratch_pressures.arg(),
                b.scratch_element_forces.arg(),
                c.elements.into(),
            ],
        )?;
        queue.launch(
            &k.node_force,
            items(c.nodes),
            &[
                b.offsets.arg(),
                b.entries.arg(),
                b.scratch_element_forces.arg(),
                forces.arg(),
                c.nodes.into(),
            ],
        )
    }
}

/// Queue `C v` for the node vector `v` into `damping`.
///
/// # Safety
///
/// As [`record_phase`]'s launches; `v` is a node vector.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn record_damping(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &Buffers,
    c: Counts,
    v: &DeviceBuffer<[f32; 3]>,
) -> Result<(), Error> {
    // SAFETY: the caller's.
    unsafe {
        queue.launch(
            &k.element_viscous_forces,
            items(c.elements),
            &[
                b.displacements.arg(),
                v.arg(),
                b.elements.arg(),
                b.rest_edge_inverses.arg(),
                b.rest_volumes.arg(),
                b.materials.arg(),
                b.scratch_element_forces.arg(),
                c.elements.into(),
            ],
        )?;
        queue.launch(
            &k.node_force,
            items(c.nodes),
            &[
                b.offsets.arg(),
                b.entries.arg(),
                b.scratch_element_forces.arg(),
                b.viscous_at.arg(),
                c.nodes.into(),
            ],
        )?;
        queue.launch(
            &k.estimate_damping,
            items(c.nodes),
            &[
                b.viscous_at.arg(),
                b.inverse_masses.arg(),
                b.constraints.arg(),
                b.damping.arg(),
                c.nodes.into(),
            ],
        )
    }
}

/// Queue one iteration of the power iteration, as the CPU executor's
/// `top_mode_and_vector` takes one, with its scalars formed on the device:
/// `estimate_begin` takes the iterate's largest component and the shift from
/// it, `estimate_end` the next iterate's and the factor. Where an iteration
/// stops, the flags' guard keeps the copies that hold the result from running:
/// the quotient's terms and the vector returned. The iterate's copy is guarded
/// too, though nothing reads the iterate once the iteration has stopped.
///
/// # Safety
///
/// As [`record_phase`]'s launches.
// One iteration's launches, each with its arguments in its kernel's order.
#[allow(clippy::too_many_lines)]
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn record_iteration(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &Buffers,
    c: Counts,
    weighted: bool,
) -> Result<(), Error> {
    let components = 3 * c.nodes;
    let partials = blocks(components);
    let one = Grid::items(1, 1);
    // SAFETY: the caller's; the control kernels read `partials` partials, as
    // many as `largest_partials` writes and holds.
    unsafe {
        queue.launch(
            &k.largest_partials,
            trees(components),
            &[b.vector.arg(), b.largest_partials.arg(), components.into()],
        )?;
        queue.launch(
            &k.estimate_begin,
            one,
            &[
                b.estimate_values.arg(),
                b.estimate_flags.arg(),
                b.largest_partials.arg(),
                partials.into(),
            ],
        )?;
        queue.launch(
            &k.estimate_shift,
            items(c.nodes),
            &[
                b.estimate_values.arg(),
                b.displacements.arg(),
                b.vector.arg(),
                b.shifted.arg(),
                c.nodes.into(),
            ],
        )?;
        record_scratch_forces(queue, k, b, c, &b.shifted, &b.shifted_forces)?;
        queue.launch(
            &k.estimate_stiffness,
            items(c.nodes),
            &[
                b.estimate_values.arg(),
                b.shifted_forces.arg(),
                b.base_forces.arg(),
                b.inverse_masses.arg(),
                b.constraints.arg(),
                b.stiffness.arg(),
                c.nodes.into(),
            ],
        )?;
        queue.launch(
            &k.quotient_terms,
            items(c.nodes),
            &[
                b.vector.arg(),
                b.stiffness.arg(),
                b.masses.arg(),
                b.quotient_scratch.arg(),
                c.nodes.into(),
            ],
        )?;
        copy_words(
            queue,
            k,
            &b.estimate_flags,
            (&b.quotient_scratch, 2, 0),
            (&b.quotient_terms, 2),
            2,
            c.nodes,
        )?;
        let operator = if weighted {
            record_damping(queue, k, b, c, &b.vector)?;
            queue.launch(
                &k.estimate_operator,
                items(c.nodes),
                &[
                    b.estimate_values.arg(),
                    b.stiffness.arg(),
                    b.damping.arg(),
                    b.operator.arg(),
                    c.nodes.into(),
                ],
            )?;
            &b.operator
        } else {
            &b.stiffness
        };
        queue.launch(
            &k.estimate_next,
            items(c.nodes),
            &[
                operator.arg(),
                b.inverse_masses.arg(),
                b.next.arg(),
                c.nodes.into(),
            ],
        )?;
        queue.launch(
            &k.largest_partials,
            trees(components),
            &[b.next.arg(), b.largest_partials.arg(), components.into()],
        )?;
        // The quotient was taken of the iterate: it is the vector returned,
        // whether or not the iteration goes on.
        copy_words(
            queue,
            k,
            &b.estimate_flags,
            (&b.vector, 3, 0),
            (&b.measured, 3),
            3,
            c.nodes,
        )?;
        queue.launch(
            &k.estimate_end,
            one,
            &[
                b.estimate_values.arg(),
                b.estimate_flags.arg(),
                b.largest_partials.arg(),
                partials.into(),
            ],
        )?;
        queue.launch(
            &k.estimate_scaled,
            items(c.nodes),
            &[
                b.estimate_values.arg(),
                b.next.arg(),
                b.scaled.arg(),
                c.nodes.into(),
            ],
        )?;
        copy_words(
            queue,
            k,
            &b.estimate_flags,
            (&b.scaled, 3, 0),
            (&b.vector, 3),
            3,
            c.nodes,
        )
    }
}

/// Queue a monitor read's terms: each node's kinetic energy, phases 1–2 on
/// the scratch arrays and the energies from them, and each surface node's
/// normal force, word 6 of its contact.
///
/// # Safety
///
/// As [`record_phase`]'s launches.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn record_read(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &Buffers,
    c: Counts,
) -> Result<(), Error> {
    // SAFETY: the caller's.
    unsafe {
        queue.launch(
            &k.node_kinetic_energy,
            items(c.nodes),
            &[
                b.masses.arg(),
                b.velocities.arg(),
                b.kinetic_terms.arg(),
                c.nodes.into(),
            ],
        )?;
        record_energy(queue, k, b, c, &b.displacements)?;
        copy_words(
            queue,
            k,
            &b.always,
            (&b.contacts, CONTACT_WORDS, 6),
            (&b.normal_forces, 1),
            1,
            c.surface,
        )
    }
}

/// Queue `phase`'s kernels, in the CPU executor's order.
// One phase's launches, each with its arguments listed in its kernel's
// parameter order.
#[allow(clippy::too_many_lines)]
fn record_phase(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &mut Buffers,
    c: Counts,
    grids: Grids,
    viscous: bool,
    phase: Phase,
) -> Result<(), Error> {
    // SAFETY: every launch below keeps the launch contract as the module's
    // "Launches" section argues: the counts its buffers were laid out for, the
    // buffers of its parameters, and indices the checked model gives.
    unsafe {
        match phase {
            Phase::Dilations => {
                queue.launch(
                    &k.element_dilation,
                    items(c.elements),
                    &[
                        b.displacements.arg(),
                        b.elements.arg(),
                        b.rest_edge_inverses.arg(),
                        b.dilations.arg(),
                        c.elements.into(),
                    ],
                )?;
                queue.launch(
                    &k.element_inverted,
                    items(c.elements),
                    &[b.dilations.arg(), b.inverted_flags.arg(), c.elements.into()],
                )?;
                queue.launch(
                    &k.count_flags,
                    trees(c.elements),
                    &[
                        b.inverted_flags.arg(),
                        b.inverted_count.arg(),
                        c.elements.into(),
                    ],
                )?;
            }
            Phase::VolumeChanges => queue.launch(
                &k.node_volume_change,
                items(c.nodes),
                &[
                    b.offsets.arg(),
                    b.entries.arg(),
                    b.rest_volumes.arg(),
                    b.dilations.arg(),
                    b.volume_changes.arg(),
                    c.nodes.into(),
                ],
            )?,
            Phase::Pressures => queue.launch(
                &k.node_pressure,
                items(c.nodes),
                &[
                    b.volume_changes.arg(),
                    b.node_rest_volumes.arg(),
                    b.averaged_lambdas.arg(),
                    b.pressures.arg(),
                    c.nodes.into(),
                ],
            )?,
            Phase::ElementForces => {
                queue.launch(
                    &k.element_elastic_forces,
                    items(c.elements),
                    &[
                        b.displacements.arg(),
                        b.elements.arg(),
                        b.rest_edge_inverses.arg(),
                        b.rest_volumes.arg(),
                        b.materials.arg(),
                        b.element_stabilizations.arg(),
                        b.dilations.arg(),
                        b.pressures.arg(),
                        b.element_forces.arg(),
                        c.elements.into(),
                    ],
                )?;
                if viscous {
                    queue.launch(
                        &k.element_viscous_forces,
                        items(c.elements),
                        &[
                            b.displacements.arg(),
                            b.velocities.arg(),
                            b.elements.arg(),
                            b.rest_edge_inverses.arg(),
                            b.rest_volumes.arg(),
                            b.materials.arg(),
                            b.element_viscous_forces.arg(),
                            c.elements.into(),
                        ],
                    )?;
                }
            }
            Phase::GatherForces => {
                queue.launch(
                    &k.node_force,
                    items(c.nodes),
                    &[
                        b.offsets.arg(),
                        b.entries.arg(),
                        b.element_forces.arg(),
                        b.elastic_forces.arg(),
                        c.nodes.into(),
                    ],
                )?;
                if viscous {
                    queue.launch(
                        &k.node_force,
                        items(c.nodes),
                        &[
                            b.offsets.arg(),
                            b.entries.arg(),
                            b.element_viscous_forces.arg(),
                            b.viscous_forces.arg(),
                            c.nodes.into(),
                        ],
                    )?;
                }
            }
            Phase::HeldMass => record_held_mass(queue, k, b, c, grids)?,
            Phase::Contact => record_contact(queue, k, b, c, grids)?,
            Phase::Integrate => {
                queue.copy(&b.velocities, &mut b.previous_velocities)?;
                queue.launch(
                    &k.node_advance,
                    items(c.nodes),
                    &[
                        b.values.arg(),
                        b.velocities.arg(),
                        b.displacements.arg(),
                        b.elastic_forces.arg(),
                        b.viscous_forces.arg(),
                        b.gravity_forces.arg(),
                        b.inverse_masses.arg(),
                        b.surface_index.arg(),
                        b.contacts.arg(),
                        b.advances.arg(),
                        c.nodes.into(),
                    ],
                )?;
                copy_words(
                    queue,
                    k,
                    &b.always,
                    (&b.advances, ADVANCE_WORDS, 0),
                    (&b.velocities, 3),
                    3,
                    c.nodes,
                )?;
                copy_words(
                    queue,
                    k,
                    &b.always,
                    (&b.advances, ADVANCE_WORDS, 3),
                    (&b.displacements, 3),
                    3,
                    c.nodes,
                )?;
            }
            Phase::BoundaryConditions => {
                queue.launch(
                    &k.node_boundary,
                    items(c.nodes),
                    &[
                        b.values.arg(),
                        b.velocities.arg(),
                        b.displacements.arg(),
                        b.previous_velocities.arg(),
                        b.viscous_forces.arg(),
                        b.gravity_forces.arg(),
                        b.masses.arg(),
                        b.inverse_masses.arg(),
                        b.constraints.arg(),
                        b.surface_index.arg(),
                        b.contacts.arg(),
                        b.boundaries.arg(),
                        c.nodes.into(),
                    ],
                )?;
                let boundaries = (&b.boundaries, BOUNDARY_WORDS);
                copy_words(
                    queue,
                    k,
                    &b.always,
                    (&b.boundaries, BOUNDARY_WORDS, 0),
                    (&b.velocities, 3),
                    3,
                    c.nodes,
                )?;
                copy_words(
                    queue,
                    k,
                    &b.always,
                    (&b.boundaries, BOUNDARY_WORDS, 3),
                    (&b.displacements, 3),
                    3,
                    c.nodes,
                )?;
                // `contact_work[a] + w`, `gravity_work[a] + w`, then
                // `loss + damping_loss − viscous_work`.
                accumulate(
                    queue,
                    k,
                    (boundaries.0, boundaries.1, 6),
                    &b.contact_work,
                    1,
                    false,
                    c.nodes,
                )?;
                accumulate(
                    queue,
                    k,
                    (boundaries.0, boundaries.1, 9),
                    &b.gravity_work,
                    1,
                    false,
                    c.nodes,
                )?;
                accumulate(
                    queue,
                    k,
                    (boundaries.0, boundaries.1, 7),
                    &b.damping_losses,
                    1,
                    false,
                    c.nodes,
                )?;
                accumulate(
                    queue,
                    k,
                    (boundaries.0, boundaries.1, 8),
                    &b.damping_losses,
                    1,
                    true,
                    c.nodes,
                )?;
            }
            Phase::Accumulate => {
                accumulate(
                    queue,
                    k,
                    (&b.displacements, 3, 0),
                    &b.displacement_sums,
                    3,
                    false,
                    c.nodes,
                )?;
                accumulate(
                    queue,
                    k,
                    (&b.contacts, CONTACT_WORDS, 6),
                    &b.normal_force_sums,
                    1,
                    false,
                    c.surface,
                )?;
                accumulate(
                    queue,
                    k,
                    (&b.contacts, CONTACT_WORDS, 7),
                    &b.friction_sums,
                    3,
                    false,
                    c.surface,
                )?;
            }
        }
    }
    Ok(())
}

/// Queue the contact phase: each surface node's contact, its record copied
/// to the contacts and the anchors, the maxima and the coarse count taken,
/// and the step's sums added to those since the last read.
///
/// # Safety
///
/// As [`record_phase`]'s launches.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn record_contact(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &Buffers,
    c: Counts,
    grids: Grids,
) -> Result<(), Error> {
    let mut args = vec![
        b.values.arg(),
        b.surface_nodes.arg(),
        b.rest.arg(),
        b.displacements.arg(),
        b.velocities.arg(),
        b.elastic_forces.arg(),
        b.viscous_forces.arg(),
        b.gravity_forces.arg(),
        b.masses.arg(),
        b.inverse_masses.arg(),
        b.constraints.arg(),
        b.anchors.arg(),
        grids.friction.into(),
    ];
    args.extend(layout_args(grids.grid));
    args.push(b.grid_values.arg());
    args.extend(layout_args(grids.fine));
    args.extend([
        u32::from(grids.has_fine).into(),
        b.fine_map.arg(),
        b.fine_values.arg(),
        b.steps.arg(),
        c.surface.into(),
    ]);
    // SAFETY: the caller's; the contact kernel's lookups stay in the grids
    // `check_obstacle` passed, at the indices the CPU executor's take.
    unsafe {
        queue.launch(&k.surface_contact, items(c.surface), &args)?;
        copy_words(
            queue,
            k,
            &b.always,
            (&b.steps, STEP_WORDS, 0),
            (&b.contacts, CONTACT_WORDS),
            CONTACT_WORDS,
            c.surface,
        )?;
        copy_words(
            queue,
            k,
            &b.always,
            (&b.steps, STEP_WORDS, 3),
            (&b.anchors, 3),
            3,
            c.surface,
        )?;
        // In place: each item reads its own maxima, then writes them.
        queue.launch(
            &k.surface_maxima,
            items(c.surface),
            &[
                b.steps.arg(),
                b.maxima.arg(),
                b.maxima.arg(),
                c.surface.into(),
            ],
        )?;
        queue.launch(
            &k.coarse_correction,
            items(c.surface),
            &[b.steps.arg(), b.coarse_flags.arg(), c.surface.into()],
        )?;
        queue.launch(
            &k.count_flags,
            trees(c.surface),
            &[b.coarse_flags.arg(), b.coarse_count.arg(), c.surface.into()],
        )?;
        queue.launch(
            &k.contact_partials,
            trees(c.surface),
            &[
                b.values.arg(),
                b.contacts.arg(),
                b.surface_nodes.arg(),
                b.rest.arg(),
                b.displacements.arg(),
                b.contact_partials.arg(),
                c.surface.into(),
            ],
        )?;
        queue.launch(
            &k.contact_row,
            Grid {
                blocks: [1, 1, 1],
                threads: [hand::TREE, 1, 1],
                shared_bytes: 0,
            },
            &[
                b.values.arg(),
                b.contact_partials.arg(),
                b.since_read.arg(),
                b.obstacle_work.arg(),
                b.step_contact.arg(),
                c.surface.into(),
            ],
        )
    }
}

/// Queue the held mass: each surface node's share (`kernels::held_mass`),
/// then its sums by `tree_sum`'s tree, into `held_sums`.
///
/// # Safety
///
/// As [`record_contact`]'s.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn record_held_mass(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &Buffers,
    c: Counts,
    grids: Grids,
) -> Result<(), Error> {
    let mut args = vec![
        b.values.arg(),
        b.surface_nodes.arg(),
        b.rest.arg(),
        b.displacements.arg(),
        b.velocities.arg(),
        b.elastic_forces.arg(),
        b.viscous_forces.arg(),
        b.gravity_forces.arg(),
        b.masses.arg(),
        b.inverse_masses.arg(),
        b.constraints.arg(),
        b.anchors.arg(),
        grids.friction.into(),
    ];
    args.extend(layout_args(grids.grid));
    args.push(b.grid_values.arg());
    args.extend(layout_args(grids.fine));
    args.extend([
        u32::from(grids.has_fine).into(),
        b.fine_map.arg(),
        b.fine_values.arg(),
        b.held.arg(),
        c.surface.into(),
    ]);
    // SAFETY: the caller's; the kernel's lookups are the contact kernel's, and each
    // tree reads `HELD_WORDS` words of each of `surface` records and writes as many
    // of each block's partials, which `held` and `held_partials` were laid out for.
    unsafe {
        queue.launch(&k.held_mass, items(c.surface), &args)?;
        queue.launch(
            &k.terms_partials,
            trees(c.surface),
            &[
                b.held.arg(),
                b.held_partials.arg(),
                c.surface.into(),
                HELD_WORDS.into(),
            ],
        )?;
        queue.launch(
            &k.terms_row,
            Grid {
                blocks: [1, 1, 1],
                threads: [hand::TREE, 1, 1],
                shared_bytes: 0,
            },
            &[
                b.held_partials.arg(),
                b.held_sums.arg(),
                c.surface.into(),
                HELD_WORDS.into(),
            ],
        )
    }
}

/// Queue `copy_words`: `words` words of each of `n` records of `src`'s
/// stride from its word `first`, to `dst`'s records of its stride, unless
/// the `u32` in `guard` is 0 (`always` holds 1).
///
/// # Safety
///
/// `n` records of both strides lie in `src` and `dst`, `first + words`
/// is within `src`'s stride, and `guard` holds a `u32`.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn copy_words<S: Pod, D: Pod>(
    queue: &mut impl Queue,
    k: &Kernels,
    guard: &DeviceBuffer<u32>,
    (src, src_stride, first): (&DeviceBuffer<S>, u32, u32),
    (dst, dst_stride): (&DeviceBuffer<D>, u32),
    words: u32,
    n: u32,
) -> Result<(), Error> {
    // SAFETY: the caller's.
    unsafe {
        queue.launch(
            &k.copy_words,
            items(n),
            &[
                src.arg(),
                dst.arg(),
                guard.arg(),
                src_stride.into(),
                first.into(),
                dst_stride.into(),
                words.into(),
                n.into(),
            ],
        )
    }
}

/// Queue `accumulate_words`: `words` f32s of each of `n` records of `src`'s
/// stride from its word `first`, widened and added to (or, `subtract`,
/// taken from) `sums`, `words` f64s a record.
///
/// # Safety
///
/// `n` records of `src`'s stride lie in `src`, `first + words` is within
/// it, and `sums` holds `n × words` f64s.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn accumulate<S: Pod, D: Pod>(
    queue: &mut impl Queue,
    k: &Kernels,
    (src, src_stride, first): (&DeviceBuffer<S>, u32, u32),
    sums: &DeviceBuffer<D>,
    words: u32,
    subtract: bool,
    n: u32,
) -> Result<(), Error> {
    // SAFETY: the caller's.
    unsafe {
        queue.launch(
            &k.accumulate_words,
            items(n),
            &[
                src.arg(),
                sums.arg(),
                src_stride.into(),
                first.into(),
                words.into(),
                u32::from(subtract).into(),
                n.into(),
            ],
        )
    }
}

impl Executor for CudaExecutor {
    fn node_count(&self) -> usize {
        self.counts.nodes as usize
    }

    fn shortest_edge(&self) -> f64 {
        self.shortest_edge
    }

    fn epsilon(&self) -> f64 {
        f64::from(f32::EPSILON)
    }

    fn set_state(
        &mut self,
        time: f64,
        displacements: &[[f64; 3]],
        velocities: &[[f64; 3]],
        anchors: Option<&[[f64; 3]]>,
    ) {
        let nodes = self.node_count();
        assert_eq!(displacements.len(), nodes, "one displacement per node");
        assert_eq!(velocities.len(), nodes, "one velocity per node");
        self.last_step = 0.0;
        let host = &self.host;
        let projected = |values: &[[f64; 3]]| -> Vec<[f32; 3]> {
            (0..nodes)
                .map(|a| host.free_part(a, narrow3(values[a])))
                .collect()
        };
        let displacements = projected(displacements);
        let velocities = projected(velocities);
        let anchors: Vec<[f32; 3]> = if let Some(given) = anchors {
            assert_eq!(given.len(), nodes, "one anchor per node");
            host.surface_nodes
                .iter()
                .map(|&a| narrow3(given[a as usize]))
                .collect()
        } else {
            let pose = self
                .step_poses
                .map_or_else(|| self.tracks.at(time), |(now, _)| narrow_pose(now));
            host.surface_nodes
                .iter()
                .map(|&a| {
                    let a = a as usize;
                    shared::pose_to_body(pose, shared::vec3_add(host.rest[a], displacements[a]))
                })
                .collect()
        };
        self.launch_pending();
        let b = &mut self.buffers;
        ok(self.stream.write(&mut b.displacements, &displacements));
        ok(self.stream.write(&mut b.velocities, &velocities));
        ok(self.stream.write(&mut b.anchors, &anchors));
        // The state starts a run: no node touched the body the step before.
        ok(self.stream.zero(&mut b.contacts));
    }

    fn set_poses(
        &mut self,
        start: f64,
        interval: f64,
        poses: &[sim_soft_explicit::f64::Pose],
    ) -> Result<(), ObstacleError> {
        check_poses(start, interval, poses)?;
        self.tracks = Tracks::of(start, interval, poses);
        self.step_poses = None;
        Ok(())
    }

    fn set_step_poses(
        &mut self,
        now: sim_soft_explicit::f64::Pose,
        next: sim_soft_explicit::f64::Pose,
    ) -> Result<(), ObstacleError> {
        check_step_poses(now, next)?;
        self.step_poses = Some((now, next));
        Ok(())
    }

    fn step_contact(&mut self) -> Option<StepContact> {
        self.launch_pending();
        let sums = ok(self.stream.read(&self.buffers.step_contact))[0];
        Some(StepContact {
            force: [sums[0], sums[1], sums[2]],
            moment: [sums[3], sums[4], sums[5]],
            normal_force: sums[6],
        })
    }

    fn element_dilations(&mut self) {
        self.append(Phase::Dilations, None);
    }

    fn gather_volume_changes(&mut self) {
        self.append(Phase::VolumeChanges, None);
    }

    fn nodal_pressures(&mut self) {
        self.append(Phase::Pressures, None);
    }

    fn element_forces(&mut self) {
        self.append(Phase::ElementForces, None);
    }

    fn gather_forces(&mut self) {
        self.append(Phase::GatherForces, None);
    }

    fn held_mass(&mut self, time: f64, dt: f64, damping: f64) -> Option<HeldMass> {
        let values = self.step_values(time, dt, damping);
        self.append(Phase::HeldMass, Some(values));
        self.launch_pending();
        let sums = ok(self.stream.read(&self.buffers.held_sums));
        let mut terms = [0.0; HeldMass::TERMS];
        terms.copy_from_slice(&sums);
        Some(HeldMass::from_terms(terms))
    }

    fn contact(&mut self, time: f64, dt: f64, damping: f64) {
        let values = self.step_values(time, dt, damping);
        self.append(Phase::Contact, Some(values));
        self.since_read_steps += 1;
    }

    fn integrate(&mut self, dt: f64, damping: f64) {
        self.last_step = narrow(dt);
        self.append(
            Phase::Integrate,
            Some(Values::timing(narrow(dt), narrow(damping))),
        );
    }

    fn boundary_conditions(&mut self, dt: f64, damping: f64) {
        self.append(
            Phase::BoundaryConditions,
            Some(Values::timing(narrow(dt), narrow(damping))),
        );
    }

    fn accumulate(&mut self) {
        self.append(Phase::Accumulate, None);
        self.accumulated_steps += 1;
    }

    fn clear_accumulators(&mut self) {
        self.launch_pending();
        let b = &mut self.buffers;
        ok(self.stream.zero(&mut b.displacement_sums));
        ok(self.stream.zero(&mut b.normal_force_sums));
        ok(self.stream.zero(&mut b.friction_sums));
        self.accumulated_steps = 0;
    }

    // Step counts stay far below 2^52, where u64 → f64 starts to round.
    #[allow(clippy::cast_precision_loss, clippy::too_many_lines)]
    fn monitors(&mut self) -> Monitors {
        self.launch_pending();
        // The internal energy at the last step's start, `u − Δt v`, less half
        // the step times the elastic forces' power, each taken as the CPU
        // executor takes it.
        let step = self.last_step;
        let displacements = ok(self.stream.read(&self.buffers.displacements));
        let velocities = ok(self.stream.read(&self.buffers.velocities));
        let start: Vec<[f32; 3]> = displacements
            .iter()
            .zip(&velocities)
            .map(|(u, v)| [u[0] - step * v[0], u[1] - step * v[1], u[2] - step * v[2]])
            .collect();
        ok(self
            .stream
            .write(&mut self.buffers.step_start_displacements, &start));
        let mut queue = &self.stream;
        let b = &self.buffers;
        // SAFETY: as `record_phase`'s.
        ok(unsafe {
            record_energy(
                &mut queue,
                &self.kernels,
                b,
                self.counts,
                &b.step_start_displacements,
            )
        });
        let start_energy = self.energy_terms();
        self.quotient_terms(&self.buffers.velocities, &self.buffers.elastic_forces);
        let power: f64 = ok(self.stream.read(&self.buffers.quotient_terms))
            .iter()
            .map(|&[along, _]| f64::from(along))
            .sum();
        let half_step_internal_energy = start_energy - 0.5 * f64::from(step) * power;
        let (b, c) = (&self.buffers, self.counts);
        let stream = &self.stream;
        let mut queue = stream;
        // SAFETY: as `record_phase`'s.
        ok(unsafe { record_read(&mut queue, &self.kernels, b, c) });
        let kinetic = ok(stream.read(&b.kinetic_terms));
        let element_terms = ok(stream.read(&b.element_terms));
        let node_terms = ok(stream.read(&b.node_terms));
        let normal_forces = ok(stream.read(&b.normal_forces));
        let contact_work = ok(stream.read(&b.contact_work));
        let gravity_work = ok(stream.read(&b.gravity_work));
        let damping_losses = ok(stream.read(&b.damping_losses));
        let maxima = ok(stream.read(&b.maxima));
        // Each is a buffer of one.
        let inverted = ok(stream.read(&b.inverted_count))[0];
        let coarse = ok(stream.read(&b.coarse_count))[0];
        let sums = ok(stream.read(&b.since_read))[0];
        let obstacle_work = ok(stream.read(&b.obstacle_work))[0];
        ok(self.stream.zero(&mut self.buffers.since_read));
        // The CPU executor's sums, in its order.
        let kinetic_energy = |a: usize| f64::from(kinetic[a]);
        let steps = self.since_read_steps;
        self.since_read_steps = 0;
        let mean = if steps == 0 { 0.0 } else { 1.0 / steps as f64 };
        let elements: f64 = element_terms.iter().map(|&x| f64::from(x)).sum();
        let nodes: f64 = node_terms.iter().map(|&x| f64::from(x)).sum();
        Monitors {
            kinetic_energy: (0..self.node_count()).map(kinetic_energy).sum(),
            internal_energy: elements + nodes,
            half_step_internal_energy,
            contact_kinetic_energy: self
                .host
                .surface_nodes
                .iter()
                .zip(&normal_forces)
                .filter(|(_, normal)| **normal > 0.0)
                .map(|(&a, _)| kinetic_energy(a as usize))
                .sum(),
            contact_force: [sums[0], sums[1], sums[2]].map(|f| f * mean),
            contact_moment: [sums[3], sums[4], sums[5]].map(|m| m * mean),
            normal_force: sums[6] * mean,
            steps,
            inverted_element_steps: inverted,
            contact_work: contact_work.iter().sum(),
            gravity_work: gravity_work.iter().sum(),
            obstacle_work,
            damping_loss: damping_losses.iter().sum(),
            max_penetration: maxima
                .iter()
                .fold(0.0, |m: f64, p| max_or_nan(m, f64::from(p[0]))),
            deepest_prediction: maxima
                .iter()
                .fold(0.0, |m: f64, p| max_or_nan(m, f64::from(p[1]))),
            coarse_corrections: coarse,
        }
    }

    fn snapshot(&mut self) -> Snapshot {
        self.launch_pending();
        let (b, stream) = (&self.buffers, &self.stream);
        let nodes = self.node_count();
        let surface_anchors = ok(stream.read(&b.anchors));
        let normal_sums = ok(stream.read(&b.normal_force_sums));
        let friction = ok(stream.read(&b.friction_sums));
        let mut anchors = vec![[0.0; 3]; nodes];
        let mut normal_force_sums = vec![0.0; nodes];
        let mut friction_sums = vec![[0.0; 3]; nodes];
        for (i, &a) in self.host.surface_nodes.iter().enumerate() {
            anchors[a as usize] = widen3(surface_anchors[i]);
            normal_force_sums[a as usize] = normal_sums[i];
            friction_sums[a as usize] = friction[i];
        }
        Snapshot {
            displacements: ok(stream.read(&b.displacements))
                .into_iter()
                .map(widen3)
                .collect(),
            velocities: ok(stream.read(&b.velocities))
                .into_iter()
                .map(widen3)
                .collect(),
            anchors,
            displacement_sums: ok(stream.read(&b.displacement_sums)),
            normal_force_sums,
            friction_sums,
            accumulated_steps: self.accumulated_steps,
        }
    }

    fn phase_outputs(&mut self) -> PhaseOutputs {
        self.launch_pending();
        let (b, stream) = (&self.buffers, &self.stream);
        let nodes = self.node_count();
        let scalars = |data: Vec<f32>| data.into_iter().map(f64::from).collect();
        let vectors = |data: Vec<[f32; 3]>| data.into_iter().map(widen3).collect();
        let twelves = |data: Vec<[f32; 12]>| data.into_iter().map(|f| f.map(f64::from)).collect();
        let mut contact_forces = vec![[0.0; 3]; nodes];
        let mut normal_forces = vec![0.0; nodes];
        for (i, contact) in ok(stream.read(&b.contacts)).into_iter().enumerate() {
            let a = self.host.surface_nodes[i] as usize;
            contact_forces[a] = widen3([contact[0], contact[1], contact[2]]);
            normal_forces[a] = f64::from(contact[6]);
        }
        PhaseOutputs {
            dilations: scalars(ok(stream.read(&b.dilations))),
            volume_changes: scalars(ok(stream.read(&b.volume_changes))),
            pressures: scalars(ok(stream.read(&b.pressures))),
            element_forces: twelves(ok(stream.read(&b.element_forces))),
            element_viscous_forces: twelves(ok(stream.read(&b.element_viscous_forces))),
            elastic_forces: vectors(ok(stream.read(&b.elastic_forces))),
            viscous_forces: vectors(ok(stream.read(&b.viscous_forces))),
            contact_forces,
            normal_forces,
        }
    }

    fn estimate_top_mode(
        &mut self,
        iterations: usize,
        perturbation: f64,
        viscous_weight: f64,
    ) -> TopMode {
        self.launch_pending();
        let weight = if self.viscous {
            narrow(viscous_weight)
        } else {
            0.0
        };
        {
            let b = &mut self.buffers;
            ok(self.stream.copy(&b.start_vector, &mut b.vector));
            ok(self.stream.copy(&b.start_vector, &mut b.measured));
        }
        {
            let (k, b) = (&self.kernels, &self.buffers);
            // SAFETY: `estimate_set` writes the iteration's values and flags,
            // which hold `ESTIMATE_VALUES` and `ESTIMATE_FLAGS` words.
            ok(unsafe {
                self.stream.launch(
                    &k.estimate_set,
                    Grid::items(1, 1),
                    &[
                        b.estimate_values.arg(),
                        b.estimate_flags.arg(),
                        narrow(perturbation).into(),
                        weight.into(),
                    ],
                )
            });
        }
        self.base_forces();
        if iterations > 0 {
            let weighted = weight > 0.0;
            let slot = usize::from(weighted);
            if self.estimate_graphs[slot].is_none() {
                self.estimate_graphs[slot] = Some(ok(self.capture_iteration(weighted)));
            }
            if let Some(graph) = &self.estimate_graphs[slot] {
                // The device runs on past a stop doing nothing that is kept;
                // the flags, read after iterations 1, 2, 4, 8, …, end the
                // launches within twice the stop's count, as the CPU breaks.
                let mut check = 1;
                for launched in 1..=iterations {
                    ok(self.stream.launch_graph(graph));
                    if launched == check {
                        if ok(self.stream.read(&self.buffers.estimate_flags))[0] == 0 {
                            break;
                        }
                        check = check.saturating_mul(2);
                    }
                }
            }
        }
        // Whether an iteration took the quotient, so that `quotient_terms`
        // holds the last one's terms.
        let taken = ok(self.stream.read(&self.buffers.estimate_flags))[1] != 0;
        let omega_squared = if taken { self.quotient() } else { 0.0 };
        let damping_quotient = if self.viscous {
            let b = &self.buffers;
            self.damping_at(&b.measured);
            self.quotient_terms(&b.measured, &b.damping);
            self.quotient()
        } else {
            0.0
        };
        TopMode {
            omega_squared,
            damping_quotient,
        }
    }
}

/// Queue the internal energy's terms at `displacements`: phases 1–2 on the
/// scratch arrays, and the element and node terms from them.
///
/// # Safety
///
/// As [`record_phase`]'s launches.
// SAFETY: its callers keep the contract under `# Safety`.
unsafe fn record_energy(
    queue: &mut impl Queue,
    k: &Kernels,
    b: &Buffers,
    c: Counts,
    displacements: &DeviceBuffer<[f32; 3]>,
) -> Result<(), Error> {
    // SAFETY: the caller's.
    unsafe {
        queue.launch(
            &k.element_dilation,
            items(c.elements),
            &[
                displacements.arg(),
                b.elements.arg(),
                b.rest_edge_inverses.arg(),
                b.scratch_dilations.arg(),
                c.elements.into(),
            ],
        )?;
        queue.launch(
            &k.node_volume_change,
            items(c.nodes),
            &[
                b.offsets.arg(),
                b.entries.arg(),
                b.rest_volumes.arg(),
                b.scratch_dilations.arg(),
                b.scratch_volume_changes.arg(),
                c.nodes.into(),
            ],
        )?;
        queue.launch(
            &k.element_energy,
            items(c.elements),
            &[
                displacements.arg(),
                b.elements.arg(),
                b.rest_edge_inverses.arg(),
                b.rest_volumes.arg(),
                b.materials.arg(),
                b.element_stabilizations.arg(),
                b.scratch_dilations.arg(),
                b.element_terms.arg(),
                c.elements.into(),
            ],
        )?;
        queue.launch(
            &k.node_energy,
            items(c.nodes),
            &[
                b.scratch_volume_changes.arg(),
                b.node_rest_volumes.arg(),
                b.averaged_lambdas.arg(),
                b.node_terms.arg(),
                c.nodes.into(),
            ],
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn values(step: f32, alpha: f32) -> Values {
        Values::timing(step, alpha)
    }

    #[test]
    fn a_phase_waits_for_the_queue_only_out_of_order_or_at_a_new_step() {
        let mut pending = Pending::default();
        assert!(!pending.must_launch_before(Phase::Dilations, None));
        pending.phases.push(Phase::Dilations);
        assert!(!pending.must_launch_before(Phase::VolumeChanges, None));
        // The next step's first phase, or the same phase again.
        assert!(pending.must_launch_before(Phase::Dilations, None));
        pending.phases.push(Phase::Contact);
        pending.values = Some(values(1e-5, 30.0));
        assert!(!pending.must_launch_before(Phase::Integrate, Some(&values(1e-5, 30.0))));
        // A different step or damping, to the bit.
        assert!(pending.must_launch_before(Phase::Integrate, Some(&values(2e-5, 30.0))));
        assert!(pending.must_launch_before(Phase::Integrate, Some(&values(1e-5, 29.0))));
    }

    #[test]
    fn the_step_values_are_sixteen_f32s_then_nine_f64s() {
        let args = Values {
            pose: NO_POSE,
            next: NO_POSE,
            step: 1e-5,
            alpha: 30.0,
            origin: [1.0, 2.0, 3.0],
            moved: [0.0; 3],
            turn: [0.0; 3],
        }
        .args();
        assert_eq!(args.len(), 25);
        let bytes: usize = args.iter().map(Arg::size).sum();
        assert_eq!(bytes, hand::VALUES_BYTES);
        assert!(args[..16].iter().all(|a| a.size() == 4));
        assert!(args[16..].iter().all(|a| a.size() == 8));
        assert_eq!(format!("{:?}", args[14]), "F32(0.00001)");
        assert_eq!(format!("{:?}", args[16]), "F64(1)");
    }

    #[test]
    fn the_records_the_kernels_read_sit_where_the_hand_written_ptx_writes_them() {
        use std::mem::{offset_of, size_of};
        // `step_values` writes the pose, the next pose, the step and the
        // damping as 16 f32s in that order; the generated kernels read them
        // as `StepValues`.
        assert_eq!(offset_of!(shared::StepValues, pose), 0);
        assert_eq!(offset_of!(shared::StepValues, next), 7 * 4);
        assert_eq!(offset_of!(shared::StepValues, step), 14 * 4);
        assert_eq!(offset_of!(shared::StepValues, alpha), 15 * 4);
        assert_eq!(size_of::<shared::StepValues>(), 16 * 4);
        // `estimate_set`, `estimate_begin` and `estimate_end` write the scale
        // at +0, its negative inverse at +4, the weight at +8 and the factor at
        // +12, then the perturbation at +16, past the record the kernels read.
        assert_eq!(offset_of!(shared::EstimateValues, scale), 0);
        assert_eq!(offset_of!(shared::EstimateValues, negative_inverse), 4);
        assert_eq!(offset_of!(shared::EstimateValues, weight), 8);
        assert_eq!(offset_of!(shared::EstimateValues, factor), 12);
        assert_eq!(size_of::<shared::EstimateValues>(), 16);
        assert_eq!(hand::ESTIMATE_VALUES, 16 / 4 + 1);
    }

    #[test]
    fn a_tree_has_a_partial_for_every_block_and_one_at_least() {
        assert_eq!(blocks(0), 1);
        assert_eq!(blocks(1), 1);
        assert_eq!(blocks(256), 1);
        assert_eq!(blocks(257), 2);
        assert_eq!(blocks(145_082), 567);
        assert_eq!(trees(257).blocks, [2, 1, 1]);
        assert_eq!(items(257).threads, [THREADS, 1, 1]);
    }

    #[test]
    fn the_module_is_the_generated_kernels_then_the_hand_written() {
        let module = module_text();
        assert!(module.starts_with(GENERATED));
        assert!(module.ends_with(&hand::text()));
        assert_eq!(
            [STEP_WORDS, CONTACT_WORDS, ADVANCE_WORDS, BOUNDARY_WORDS],
            [14, 10, 6, 10]
        );
    }

    #[test]
    fn max_or_nan_propagates_nan() {
        assert_eq!(
            max_or_nan(0.0, 2.5).to_bits(),
            2.5_f64.to_bits(),
            "max_or_nan should return larger finite operand"
        );
        assert_eq!(
            max_or_nan(3.0, 1.0).to_bits(),
            3.0_f64.to_bits(),
            "max_or_nan should return larger finite operand"
        );
        assert!(
            max_or_nan(0.0, f64::NAN).is_nan(),
            "max_or_nan must propagate NaN in second operand"
        );
        assert!(
            max_or_nan(f64::NAN, 1.0).is_nan(),
            "max_or_nan must propagate NaN in first operand"
        );
    }
}
