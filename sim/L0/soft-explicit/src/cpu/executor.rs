// The CPU executor at one precision. `src/cpu.rs` includes this file twice,
// with `R` as `f32` and as `f64` and `shared` as the matching shared math, so
// the two precisions run the same code and K3 compares them (plan §15a).
//
// Per-element and per-node work goes through `fill` and `update`, which run
// under rayon on native and in order on wasm32. A gather sums each node's
// incidence list in its fixed order, so no two threads add into one place
// and the result does not depend on how the work is split. Reductions for
// the monitors run in node order, in f64, except each step's contact sums:
// those are `crate::reduce::tree_sum`'s fixed tree, which a GPU forms too,
// and the sums since the last read add each step's total, in step order.

/// A contact before the first contact phase.
const NO_CONTACT: shared::ContactResponse = shared::ContactResponse {
    force: [0.0; 3],
    anchor: [0.0; 3],
    normal_force: 0.0,
    friction: [0.0; 3],
};

/// A surface node's contact step before the first contact phase.
const NO_STEP: shared::ContactStep = shared::ContactStep {
    response: NO_CONTACT,
    distance: 0.0,
    depth: 0.0,
    fine: 1,
    stiffness: 0.0,
};

/// A surface node's share of a coupled body's added mass before the first.
const NO_HELD: shared::HeldMass = shared::HeldMass {
    mass: [0.0; 21],
    gap: [0.0; 6],
};

/// A node's update before the first step.
const NO_ADVANCE: shared::Advance = shared::Advance {
    velocity: [0.0; 3],
    displacement: [0.0; 3],
};

/// A node's constraints and energy terms before the first step.
const NO_BOUNDARY: shared::Boundary = shared::Boundary {
    velocity: [0.0; 3],
    displacement: [0.0; 3],
    contact_work: 0.0,
    damping_loss: 0.0,
    viscous_work: 0.0,
    gravity_work: 0.0,
};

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

/// A pose that is never read: the step values of the phases that read only
/// the step and the damping.
const NO_POSE: shared::Pose = shared::Pose {
    qw: 1.0,
    qx: 0.0,
    qy: 0.0,
    qz: 0.0,
    tx: 0.0,
    ty: 0.0,
    tz: 0.0,
};

/// The step values of phases 7 and 8, which read only the step `dt` and the
/// mass damping `damping`.
const fn timing(dt: f64, damping: f64) -> shared::StepValues {
    shared::StepValues {
        pose: NO_POSE,
        next: NO_POSE,
        step: narrow(dt),
        alpha: narrow(damping),
    }
}

/// A boundary value at this executor's precision.
// f64 → f32 rounds, which is the point; at f64 it is the identity.
#[allow(clippy::cast_possible_truncation, clippy::unnecessary_cast)]
const fn narrow(x: f64) -> R {
    x as R
}

/// A value at this executor's precision, widened for the boundary.
// At f64 the conversion is the identity; at f32 it widens.
#[allow(clippy::useless_conversion)]
fn widen(x: R) -> f64 {
    f64::from(x)
}

const fn narrow3(v: [f64; 3]) -> [R; 3] {
    [narrow(v[0]), narrow(v[1]), narrow(v[2])]
}

fn widen3(v: [R; 3]) -> [f64; 3] {
    [widen(v[0]), widen(v[1]), widen(v[2])]
}

/// Each node's `λ_a − κ_a`, the λ its averaged term uses (plan §16y), formed
/// at `f64` and then narrowed.
fn averaged_lambdas(model: &ExplicitModel) -> Vec<R> {
    model
        .node_lambdas()
        .iter()
        .zip(model.node_stabilizations())
        .map(|(&lambda, &stabilization)| narrow(lambda - stabilization))
        .collect()
}
/// A grid layout at this executor's precision.
const fn narrow_layout(grid: crate::f64::SdfGridLayout) -> shared::SdfGridLayout {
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

const fn narrow_material(m: crate::f64::Material) -> shared::Material {
    shared::Material {
        mu: narrow(m.mu),
        lambda: narrow(m.lambda),
        c2: narrow(m.c2),
        viscosity: narrow(m.viscosity),
        density: narrow(m.density),
    }
}

const fn narrow_pose(p: crate::f64::Pose) -> shared::Pose {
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

/// An element's, node's or surface node's index as a kernel takes it.
// `ExplicitModel::new` refuses a model whose elements, nodes or slots do not
// fit a u32 (`ModelError::TooLarge`), so no index truncates.
#[allow(clippy::cast_possible_truncation)]
const fn item(index: usize) -> u32 {
    index as u32
}

/// The per-element arrays phases 1–5 read, borrowed together so the force
/// evaluation can run on any displacement field. Each phase is its kernel
/// (`src/kernels/explicit.rs`), item by item.
struct Elastic<'a> {
    elements: &'a [[u32; 4]],
    materials: &'a [shared::Material],
    rest_edge_inverses: &'a [[R; 9]],
    rest_volumes: &'a [R],
    node_rest_volumes: &'a [R],
    averaged_lambdas: &'a [R],
    element_stabilizations: &'a [R],
    offsets: &'a [u32],
    entries: &'a [u32],
}

impl Elastic<'_> {
    /// Phase 1 into `dilations`.
    fn dilations(&self, displacements: &[[R; 3]], dilations: &mut [R]) {
        fill(dilations, |e| {
            shared::element_dilation(item(e), displacements, self.elements, self.rest_edge_inverses)
        });
    }

    /// Phase 2 into `volume_changes`: `Δv_a = Σ V_e (J_e − 1) / 4`.
    fn volume_changes(&self, dilations: &[R], volume_changes: &mut [R]) {
        fill(volume_changes, |a| {
            shared::node_volume_change(item(a), self.offsets, self.entries, self.rest_volumes, dilations)
        });
    }

    /// Phase 3 into `pressures`.
    fn pressures(&self, volume_changes: &[R], pressures: &mut [R]) {
        fill(pressures, |a| {
            shared::node_pressure(
                item(a),
                volume_changes,
                self.node_rest_volumes,
                self.averaged_lambdas,
            )
        });
    }

    /// Phase 4 into `element_forces`, from phase 1's `dilations` and phase
    /// 3's `pressures`.
    fn element_forces(
        &self,
        displacements: &[[R; 3]],
        dilations: &[R],
        pressures: &[R],
        element_forces: &mut [[R; 12]],
    ) {
        fill(element_forces, |e| {
            shared::element_elastic_forces(
                item(e),
                displacements,
                self.elements,
                self.rest_edge_inverses,
                self.rest_volumes,
                self.materials,
                self.element_stabilizations,
                dilations,
                pressures,
            )
        });
    }

    /// Phase 5 into `forces`.
    fn gather_forces(&self, element_forces: &[[R; 12]], forces: &mut [[R; 3]]) {
        let rows = element_forces.as_flattened();
        fill(forces, |a| shared::node_force(item(a), self.offsets, self.entries, rows));
    }

    /// Phase 4's viscous part into `element_viscous_forces`, at `velocities`.
    fn viscous_forces(
        &self,
        displacements: &[[R; 3]],
        velocities: &[[R; 3]],
        element_viscous_forces: &mut [[R; 12]],
    ) {
        fill(element_viscous_forces, |e| {
            shared::element_viscous_forces(
                item(e),
                displacements,
                velocities,
                self.elements,
                self.rest_edge_inverses,
                self.rest_volumes,
                self.materials,
            )
        });
    }

    /// Phases 1–5 on `displacements`, into fresh arrays.
    fn forces(&self, displacements: &[[R; 3]]) -> Vec<[R; 3]> {
        let nodes = self.node_rest_volumes.len();
        let mut dilations = vec![0.0; self.elements.len()];
        let mut volume_changes = vec![0.0; nodes];
        let mut pressures = vec![0.0; nodes];
        let mut element_forces = vec![[0.0; 12]; self.elements.len()];
        let mut forces = vec![[0.0; 3]; nodes];
        self.dilations(displacements, &mut dilations);
        self.volume_changes(&dilations, &mut volume_changes);
        self.pressures(&volume_changes, &mut pressures);
        self.element_forces(displacements, &dilations, &pressures, &mut element_forces);
        self.gather_forces(&element_forces, &mut forces);
        forces
    }

    /// The internal energy of `displacements`: the μ terms and the sampled
    /// part of the λ term per element, and the rest of the λ term averaged
    /// per node, `Σ_e V_e (Ψ_μ + κ_e/2 (ln J_e)²) + Σ_a V_a (λ_a − κ_a)/2
    /// (ln J_a)²`.
    fn energy(&self, displacements: &[[R; 3]]) -> f64 {
        let nodes = self.node_rest_volumes.len();
        let mut dilations = vec![0.0; self.elements.len()];
        let mut volume_changes = vec![0.0; nodes];
        self.dilations(displacements, &mut dilations);
        self.volume_changes(&dilations, &mut volume_changes);
        let elements: f64 = (0..self.elements.len())
            .map(|e| {
                widen(shared::element_energy(
                    item(e),
                    displacements,
                    self.elements,
                    self.rest_edge_inverses,
                    self.rest_volumes,
                    self.materials,
                    self.element_stabilizations,
                    &dilations,
                ))
            })
            .sum();
        let nodes: f64 = (0..nodes)
            .map(|a| {
                widen(shared::node_energy(
                    item(a),
                    &volume_changes,
                    self.node_rest_volumes,
                    self.averaged_lambdas,
                ))
            })
            .sum();
        elements + nodes
    }
}

/// The explicit solver's state on the CPU, at this module's precision.
///
/// Built from a lowered [`ExplicitModel`] and an [`Obstacle`]; stepped by
/// [`crate::stepping::Stepper`] through the [`Executor`] phases.
#[derive(Clone, Debug)]
pub struct CpuExecutor {
    rest: Vec<[R; 3]>,
    elements: Vec<[u32; 4]>,
    materials: Vec<shared::Material>,
    rest_edge_inverses: Vec<[R; 9]>,
    rest_volumes: Vec<R>,
    masses: Vec<R>,
    inverse_masses: Vec<R>,
    /// Each node's weight, `m_a g`, `−0` along an axis without gravity
    /// (`ExplicitModel::node_gravity_forces`).
    gravity_forces: Vec<[R; 3]>,
    node_rest_volumes: Vec<R>,
    /// Each node's `λ_a − κ_a` ([`averaged_lambdas`]).
    averaged_lambdas: Vec<R>,
    element_stabilizations: Vec<R>,
    constraints: Vec<[[R; 3]; 2]>,
    offsets: Vec<u32>,
    entries: Vec<u32>,
    shortest_edge: f64,
    /// Whether any material has a viscosity. Without one the viscous forces
    /// are zero, and the phases and the step's estimate skip them.
    viscous: bool,

    /// The nodes on the boundary surface, the only ones that can touch the
    /// obstacle; the contact arrays are indexed by position in this list.
    surface_nodes: Vec<u32>,
    /// For each node, its position in `surface_nodes`, or `u32::MAX`.
    surface_index: Vec<u32>,

    grid: shared::SdfGridLayout,
    grid_values: Vec<R>,
    /// The obstacle's fine grid near its surface, if it has one: its layout,
    /// its brick map and its bricks' values.
    fine: Option<(shared::SdfGridLayout, Vec<u32>, Vec<R>)>,
    pose_start: R,
    pose_interval: R,
    poses: Vec<shared::Pose>,
    /// The pose track as given, at f64: the obstacle's move over a step, for
    /// its work, is read from it at both precisions.
    track: Track,
    /// The step's two poses at f64, given in place of the track
    /// (`Executor::set_step_poses`); `None` on the track.
    step_poses: Option<(crate::f64::Pose, crate::f64::Pose)>,
    /// The last contact phase's totals.
    step_contact: StepContact,
    friction: R,

    displacements: Vec<[R; 3]>,
    velocities: Vec<[R; 3]>,
    previous_velocities: Vec<[R; 3]>,
    dilations: Vec<R>,
    volume_changes: Vec<R>,
    pressures: Vec<R>,
    element_forces: Vec<[R; 12]>,
    elastic_forces: Vec<[R; 3]>,
    element_viscous_forces: Vec<[R; 12]>,
    viscous_forces: Vec<[R; 3]>,
    contacts: Vec<shared::ContactResponse>,
    anchors: Vec<[R; 3]>,
    /// Each surface node's contact this step, as its kernel gave it: the
    /// response, G2's depths and the stiffness.
    steps: Vec<shared::ContactStep>,
    /// Each surface node's share of a coupled body's added mass, as its
    /// kernel gave it this step.
    held: Vec<shared::HeldMass>,
    /// Each node's update this step (phase 7), and its constraints and energy
    /// terms (phase 8), as their kernels gave them.
    advances: Vec<shared::Advance>,
    boundaries: Vec<shared::Boundary>,

    /// Each surface node's deepest penetration and deepest predicted depth
    /// so far (`shared::surface_maxima`).
    maxima: Vec<[R; 2]>,
    coarse_corrections: u64,
    contact_work: Vec<f64>,
    damping_losses: Vec<f64>,
    gravity_work: Vec<f64>,
    /// The last `integrate`'s step, zero before one and after `set_state`:
    /// the read takes the step's start from it.
    last_step: R,
    inverted_element_steps: u64,
    displacement_sums: Vec<[f64; 3]>,
    normal_force_sums: Vec<f64>,
    friction_sums: Vec<[f64; 3]>,
    accumulated_steps: u64,
    since_read: SinceRead,
    obstacle_work: f64,
}

/// The monitors' sums over the steps since the last read, in f64.
#[derive(Clone, Copy, Debug, Default)]
struct SinceRead {
    resultant: [f64; 3],
    moment: [f64; 3],
    normal: f64,
    steps: u64,
}

/// A pose track at f64: samples every `interval` from `start`.
#[derive(Clone, Debug)]
struct Track {
    start: f64,
    interval: f64,
    poses: Vec<crate::f64::Pose>,
}

impl Track {
    /// The track of `poses`, samples every `interval` from `start`.
    fn of(start: f64, interval: f64, poses: &[crate::f64::Pose]) -> Self {
        Self {
            start,
            interval,
            poses: poses.to_vec(),
        }
    }

    /// The pose at `time`, interpolated as the executor interpolates it.
    // `poses.len()` fits a u32: a pose track is a few thousand samples.
    #[allow(clippy::cast_possible_truncation)]
    fn at(&self, time: f64) -> crate::f64::Pose {
        let span = crate::f64::pose_sample_span(
            time,
            self.start,
            self.interval,
            self.poses.len() as u32,
        );
        crate::f64::pose_interpolate(
            self.poses[span.lower as usize],
            self.poses[span.upper as usize],
            span.fraction,
        )
    }
}

impl CpuExecutor {
    /// An executor for `model` against `obstacle`, at rest.
    ///
    /// # Errors
    /// An [`ObstacleError`] naming the first problem with `obstacle`.
    // One constructor lays out every array, as the CUDA executor's does;
    // split, each piece would take most of the others as arguments.
    #[allow(clippy::too_many_lines)]
    pub fn new(model: &ExplicitModel, obstacle: &Obstacle) -> Result<Self, ObstacleError> {
        check_obstacle(obstacle)?;
        let nodes = model.node_count();
        let surface = model.surface_incidence();
        // Every node is in some element, and elements index nodes by `u32`, so
        // node indices fit; zipping with a `u32` counter keeps them exact.
        let surface_nodes: Vec<u32> = (0_u32..)
            .zip(0..nodes)
            .filter(|&(_, a)| !surface.of(a).is_empty())
            .map(|(index, _)| index)
            .collect();
        let mut surface_index = vec![u32::MAX; nodes];
        for (i, &a) in (0_u32..).zip(&surface_nodes) {
            surface_index[a as usize] = i;
        }
        let incidence = model.element_incidence();
        let grid = obstacle.grid;
        let rest: Vec<[R; 3]> = model.rest_positions().iter().map(|&p| narrow3(p)).collect();
        // Each surface node starts anchored where it sits against the track's
        // first pose, in the obstacle's body frame, as the contact law reads
        // anchors: a node that starts in contact starts sticking there.
        let first = narrow_pose(obstacle.poses[0]);
        let anchors = surface_nodes
            .iter()
            .map(|&a| shared::pose_to_body(first, rest[a as usize]))
            .collect();
        let surface_count = surface_nodes.len();
        Ok(Self {
            elements: model.elements().to_vec(),
            materials: model.materials().iter().map(|&m| narrow_material(m)).collect(),
            rest_edge_inverses: model
                .rest_edge_inverses()
                .iter()
                .map(|m| m.map(narrow))
                .collect(),
            rest_volumes: model.rest_volumes().iter().map(|&v| narrow(v)).collect(),
            masses: model.node_masses().iter().map(|&m| narrow(m)).collect(),
            inverse_masses: model
                .node_masses()
                .iter()
                .zip(model.held())
                .map(|(&m, &held)| shared::inverse_mass(narrow(m), held))
                .collect(),
            gravity_forces: model
                .node_gravity_forces()
                .iter()
                .map(|&f| narrow3(f))
                .collect(),
            node_rest_volumes: model.node_rest_volumes().iter().map(|&v| narrow(v)).collect(),
            averaged_lambdas: averaged_lambdas(model),
            element_stabilizations: model.element_stabilizations().iter().map(|&k| narrow(k)).collect(),
            constraints: model
                .constraints()
                .iter()
                .map(|[a, b]| [narrow3(*a), narrow3(*b)])
                .collect(),
            offsets: incidence.offsets().to_vec(),
            entries: incidence.entries().to_vec(),
            shortest_edge: model.shortest_edge(),
            viscous: model.materials().iter().any(|m| m.viscosity > 0.0),
            surface_nodes,
            surface_index,
            grid: narrow_layout(grid),
            grid_values: obstacle.values.iter().map(|&v| narrow(v)).collect(),
            fine: obstacle.fine.as_ref().map(|fine| {
                (
                    narrow_layout(fine.grid),
                    fine.map.clone(),
                    fine.values.iter().map(|&v| narrow(v)).collect(),
                )
            }),
            pose_start: narrow(obstacle.start),
            pose_interval: narrow(obstacle.interval),
            poses: obstacle.poses.iter().map(|&p| narrow_pose(p)).collect(),
            track: Track::of(obstacle.start, obstacle.interval, &obstacle.poses),
            step_poses: None,
            step_contact: StepContact::default(),
            friction: narrow(obstacle.friction),
            displacements: vec![[0.0; 3]; nodes],
            velocities: vec![[0.0; 3]; nodes],
            previous_velocities: vec![[0.0; 3]; nodes],
            dilations: vec![0.0; model.element_count()],
            volume_changes: vec![0.0; nodes],
            pressures: vec![0.0; nodes],
            element_forces: vec![[0.0; 12]; model.element_count()],
            elastic_forces: vec![[0.0; 3]; nodes],
            element_viscous_forces: vec![[0.0; 12]; model.element_count()],
            viscous_forces: vec![[0.0; 3]; nodes],
            contacts: vec![NO_CONTACT; surface_count],
            anchors,
            steps: vec![NO_STEP; surface_count],
            held: vec![NO_HELD; surface_count],
            advances: vec![NO_ADVANCE; nodes],
            boundaries: vec![NO_BOUNDARY; nodes],
            maxima: vec![[0.0; 2]; surface_count],
            coarse_corrections: 0,
            contact_work: vec![0.0; nodes],
            damping_losses: vec![0.0; nodes],
            gravity_work: vec![0.0; nodes],
            last_step: 0.0,
            inverted_element_steps: 0,
            displacement_sums: vec![[0.0; 3]; nodes],
            normal_force_sums: vec![0.0; surface_count],
            friction_sums: vec![[0.0; 3]; surface_count],
            accumulated_steps: 0,
            since_read: SinceRead::default(),
            obstacle_work: 0.0,
            rest,
        })
    }

    /// `Monitors::half_step_internal_energy`: the energy at the last step's
    /// start, `u − Δt v`, less half the step times the elastic forces'
    /// power. The CUDA executor takes each the same way.
    fn half_step_internal_energy(&self) -> f64 {
        let step = self.last_step;
        let start: Vec<[R; 3]> = self
            .displacements
            .iter()
            .zip(&self.velocities)
            .map(|(u, v)| [u[0] - step * v[0], u[1] - step * v[1], u[2] - step * v[2]])
            .collect();
        let power: f64 = (0..self.node_count())
            .map(|a| {
                let [along, _] =
                    shared::quotient_terms(item(a), &self.velocities, &self.elastic_forces, &self.masses);
                widen(along)
            })
            .sum();
        self.elastic().energy(&start) - 0.5 * widen(step) * power
    }

    fn elastic(&self) -> Elastic<'_> {
        Elastic {
            elements: &self.elements,
            materials: &self.materials,
            rest_edge_inverses: &self.rest_edge_inverses,
            rest_volumes: &self.rest_volumes,
            node_rest_volumes: &self.node_rest_volumes,
            averaged_lambdas: &self.averaged_lambdas,
            element_stabilizations: &self.element_stabilizations,
            offsets: &self.offsets,
            entries: &self.entries,
        }
    }

    /// The obstacle's pose at `time`, interpolated between its samples.
    // `poses.len()` fits a u32: a pose track is a few thousand samples.
    #[allow(clippy::cast_possible_truncation)]
    fn pose_at(&self, time: f64) -> shared::Pose {
        let span = shared::pose_sample_span(
            narrow(time),
            self.pose_start,
            self.pose_interval,
            self.poses.len() as u32,
        );
        shared::pose_interpolate(
            self.poses[span.lower as usize],
            self.poses[span.upper as usize],
            span.fraction,
        )
    }

    /// The obstacle's pose at a step's start, `time`: the step's `now` where
    /// it is posed step by step, the track's otherwise.
    fn pose_now(&self, time: f64) -> shared::Pose {
        self.step_poses
            .map_or_else(|| self.pose_at(time), |(now, _)| narrow_pose(now))
    }

    /// A step's two poses from `time` to `time + dt`: at this precision, as
    /// the contact phase reads them, and at f64, as the obstacle's motion is
    /// read from them.
    fn step_poses(
        &self,
        time: f64,
        dt: f64,
    ) -> ([shared::Pose; 2], [crate::f64::Pose; 2]) {
        match self.step_poses {
            Some((now, next)) => ([narrow_pose(now), narrow_pose(next)], [now, next]),
            None => (
                [self.pose_at(time), self.pose_at(time + dt)],
                [self.track.at(time), self.track.at(time + dt)],
            ),
        }
    }

    /// Remove a node's held and constrained directions from `v`.
    fn free_part(&self, node: usize, v: [R; 3]) -> [R; 3] {
        shared::free_part(self.inverse_masses[node], self.constraints[node], v)
    }

    /// The fine grid, as the lookup kernel takes it: its layout, whether
    /// there is one, its brick map and its bricks' values.
    fn fine_grid(&self) -> (shared::SdfGridLayout, bool, &[u32], &[R]) {
        self.fine.as_ref().map_or((NO_GRID, false, &[][..], &[][..]), |(grid, map, bricks)| {
            (*grid, true, map.as_slice(), bricks.as_slice())
        })
    }

    /// The power iteration of [`Executor::estimate_top_mode`], and the
    /// vector its quotients were taken of: where the mode that sets the step
    /// sits (plan §16y). A diagnostic; the stepping loop never reads it.
    // Node indices feed a deterministic starting vector; precision loss in
    // `usize → R` only changes which starting vector it is.
    #[allow(clippy::cast_precision_loss)]
    #[must_use]
    pub fn top_mode_and_vector(
        &self,
        iterations: usize,
        perturbation: f64,
        viscous_weight: f64,
    ) -> (TopMode, Vec<[f64; 3]>) {
        let nodes = self.node_count();
        let mut v: Vec<[R; 3]> = (0..nodes)
            .map(|a| {
                let x = a as R;
                self.free_part(a, [(1.1 * x).sin(), (0.7 * x).cos(), (0.3 * x + 1.0).sin()])
            })
            .collect();
        let elastic = self.elastic();
        let base = elastic.forces(&self.displacements);
        // Each node's row of a vector the kernel `row` gives.
        let rows = |row: &(dyn Fn(u32) -> [R; 3] + Sync)| -> Vec<[R; 3]> {
            let mut out = vec![[0.0; 3]; nodes];
            fill(&mut out, |a| row(item(a)));
            out
        };
        // C v: minus the viscous forces at velocities v, in the free directions.
        let damping = |v: &[[R; 3]]| -> Vec<[R; 3]> {
            let mut element_viscous = vec![[0.0; 12]; self.elements.len()];
            elastic.viscous_forces(&self.displacements, v, &mut element_viscous);
            let mut viscous = vec![[0.0; 3]; nodes];
            elastic.gather_forces(&element_viscous, &mut viscous);
            rows(&|a| {
                shared::estimate_damping(a, &viscous, &self.inverse_masses, &self.constraints)
            })
        };
        let weight = if self.viscous {
            narrow(viscous_weight)
        } else {
            0.0
        };
        let quotient = |v: &[[R; 3]], w: &[[R; 3]]| -> f64 {
            let (numerator, denominator) = (0..nodes).fold((0.0, 0.0), |(n, d), a| {
                let [along, mass] = shared::quotient_terms(item(a), v, w, &self.masses);
                (n + widen(along), d + widen(mass))
            });
            numerator / denominator
        };
        // The largest magnitude among a vector's components.
        let largest_component = |v: &[[R; 3]]| {
            v.iter()
                .flat_map(|x| x.iter())
                .fold(0.0, |m: R, &c| m.max(c.abs()))
        };
        // The vector the latest quotient was taken of, and that quotient.
        let (mut measured, mut stiffness_quotient) = (v.clone(), 0.0);
        for _ in 0..iterations {
            let largest = largest_component(&v);
            if largest == 0.0 {
                break;
            }
            let scale = narrow(perturbation) / largest;
            // The iteration's values, as the kernels read them; the factor comes
            // once the next iterate is formed.
            let mut values = [shared::EstimateValues {
                scale,
                negative_inverse: -1.0 / scale,
                weight,
                factor: 0.0,
            }];
            let shifted = rows(&|a| shared::estimate_shift(a, &values, &self.displacements, &v));
            let shifted_forces = elastic.forces(&shifted);
            // K v = −(f(u + s v) − f(u)) / s, restricted to the free directions.
            let stiffness = rows(&|a| {
                shared::estimate_stiffness(
                    a,
                    &values,
                    &shifted_forces,
                    &base,
                    &self.inverse_masses,
                    &self.constraints,
                )
            });
            stiffness_quotient = quotient(&v, &stiffness);
            let operator = if weight > 0.0 {
                let c = damping(&v);
                rows(&|a| shared::estimate_operator(a, &values, &stiffness, &c))
            } else {
                stiffness
            };
            // The next iterate, M⁻¹ (K + βC) v, scaled back to a largest
            // component of 1: unscaled it grows by about ω² per iteration and
            // overflows.
            let next = rows(&|a| shared::estimate_next(a, &operator, &self.inverse_masses));
            let size = largest_component(&next);
            if size == 0.0 {
                // The quotients were taken of `v`; it is the vector returned.
                measured = std::mem::take(&mut v);
                break;
            }
            values[0].factor = 1.0 / size;
            let scaled = rows(&|a| shared::estimate_scaled(a, &values, &next));
            measured = std::mem::replace(&mut v, scaled);
        }
        let mode = TopMode {
            omega_squared: stiffness_quotient,
            damping_quotient: if self.viscous {
                quotient(&measured, &damping(&measured))
            } else {
                0.0
            },
        };
        (mode, measured.iter().map(|&x| widen3(x)).collect())
    }
}

impl Executor for CpuExecutor {
    fn node_count(&self) -> usize {
        self.rest.len()
    }

    fn shortest_edge(&self) -> f64 {
        self.shortest_edge
    }

    fn epsilon(&self) -> f64 {
        widen(R::EPSILON)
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
        // The state starts a run: no node touched the body the step before.
        self.contacts.fill(NO_CONTACT);
        self.displacements = (0..nodes)
            .map(|a| self.free_part(a, narrow3(displacements[a])))
            .collect();
        self.velocities = (0..nodes)
            .map(|a| self.free_part(a, narrow3(velocities[a])))
            .collect();
        self.anchors = if let Some(given) = anchors {
            assert_eq!(given.len(), nodes, "one anchor per node");
            self.surface_nodes
                .iter()
                .map(|&a| narrow3(given[a as usize]))
                .collect()
        } else {
            let pose = self.pose_now(time);
            self.surface_nodes
                .iter()
                .map(|&a| {
                    let a = a as usize;
                    shared::pose_to_body(pose, shared::vec3_add(self.rest[a], self.displacements[a]))
                })
                .collect()
        };
    }

    fn set_poses(
        &mut self,
        start: f64,
        interval: f64,
        poses: &[crate::f64::Pose],
    ) -> Result<(), ObstacleError> {
        check_poses(start, interval, poses)?;
        self.pose_start = narrow(start);
        self.pose_interval = narrow(interval);
        self.poses = poses.iter().map(|&p| narrow_pose(p)).collect();
        self.track = Track::of(start, interval, poses);
        self.step_poses = None;
        Ok(())
    }

    fn set_step_poses(
        &mut self,
        now: crate::f64::Pose,
        next: crate::f64::Pose,
    ) -> Result<(), ObstacleError> {
        check_step_poses(now, next)?;
        self.step_poses = Some((now, next));
        Ok(())
    }

    fn step_contact(&mut self) -> Option<StepContact> {
        Some(self.step_contact)
    }

    fn held_mass(&mut self, time: f64, dt: f64, damping: f64) -> Option<HeldMass> {
        let ([pose, next], _) = self.step_poses(time, dt);
        let values = [shared::StepValues {
            pose,
            next,
            step: narrow(dt),
            alpha: narrow(damping),
        }];
        let mut held = std::mem::take(&mut self.held);
        let (fine, has_fine, fine_map, fine_values) = self.fine_grid();
        fill(&mut held, |i| {
            shared::held_mass(
                item(i),
                &values,
                &self.surface_nodes,
                &self.rest,
                &self.displacements,
                &self.velocities,
                &self.elastic_forces,
                &self.viscous_forces,
                &self.gravity_forces,
                &self.masses,
                &self.inverse_masses,
                &self.constraints,
                &self.anchors,
                self.friction,
                self.grid,
                &self.grid_values,
                fine,
                has_fine,
                fine_map,
                fine_values,
            )
        });
        // Each node's terms widened, summed in the tree the contact sums are.
        let sums = crate::reduce::tree_sum(held.len(), |i| {
            let mut terms = [0.0; HeldMass::TERMS];
            for (term, &x) in terms.iter_mut().zip(held[i].mass.iter().chain(&held[i].gap)) {
                *term = widen(x);
            }
            terms
        });
        self.held = held;
        Some(HeldMass::from_terms(sums))
    }

    fn element_dilations(&mut self) {
        let mut dilations = std::mem::take(&mut self.dilations);
        self.elastic().dilations(&self.displacements, &mut dilations);
        let inverted: u64 = (0..dilations.len())
            .map(|e| u64::from(shared::element_inverted(item(e), &dilations)))
            .sum();
        self.inverted_element_steps += inverted;
        self.dilations = dilations;
    }

    fn gather_volume_changes(&mut self) {
        let mut volume_changes = std::mem::take(&mut self.volume_changes);
        self.elastic().volume_changes(&self.dilations, &mut volume_changes);
        self.volume_changes = volume_changes;
    }

    fn nodal_pressures(&mut self) {
        let mut pressures = std::mem::take(&mut self.pressures);
        self.elastic().pressures(&self.volume_changes, &mut pressures);
        self.pressures = pressures;
    }

    fn element_forces(&mut self) {
        let mut element_forces = std::mem::take(&mut self.element_forces);
        self.elastic().element_forces(
            &self.displacements,
            &self.dilations,
            &self.pressures,
            &mut element_forces,
        );
        self.element_forces = element_forces;
        if self.viscous {
            let mut viscous = std::mem::take(&mut self.element_viscous_forces);
            self.elastic()
                .viscous_forces(&self.displacements, &self.velocities, &mut viscous);
            self.element_viscous_forces = viscous;
        }
    }

    fn gather_forces(&mut self) {
        let mut forces = std::mem::take(&mut self.elastic_forces);
        self.elastic().gather_forces(&self.element_forces, &mut forces);
        self.elastic_forces = forces;
        if self.viscous {
            let mut viscous = std::mem::take(&mut self.viscous_forces);
            self.elastic()
                .gather_forces(&self.element_viscous_forces, &mut viscous);
            self.viscous_forces = viscous;
        }
    }

    fn contact(&mut self, time: f64, dt: f64, damping: f64) {
        let ([pose, next], [from, to]) = self.step_poses(time, dt);
        let values = [shared::StepValues {
            pose,
            next,
            step: narrow(dt),
            alpha: narrow(damping),
        }];
        let mut steps = std::mem::take(&mut self.steps);
        let (fine, has_fine, fine_map, fine_values) = self.fine_grid();
        fill(&mut steps, |i| {
            shared::surface_contact(
                item(i),
                &values,
                &self.surface_nodes,
                &self.rest,
                &self.displacements,
                &self.velocities,
                &self.elastic_forces,
                &self.viscous_forces,
                &self.gravity_forces,
                &self.masses,
                &self.inverse_masses,
                &self.constraints,
                &self.anchors,
                self.friction,
                self.grid,
                &self.grid_values,
                fine,
                has_fine,
                fine_map,
                fine_values,
            )
        });
        let mut contacts = std::mem::take(&mut self.contacts);
        for (contact, step) in contacts.iter_mut().zip(&steps) {
            *contact = step.response;
        }
        // The step's resultant, its moment about the obstacle's body origin, where each node is at the start of
        // the step, and its normal force, each summed in the tree every executor sums them in
        // (`crate::reduce::tree_sum`); and the work the obstacle's move over the step does against them.
        let origin = [from.tx, from.ty, from.tz];
        let sums = crate::reduce::tree_sum(contacts.len(), |i| {
            let a = self.surface_nodes[i] as usize;
            let force = widen3(contacts[i].force);
            let at = crate::f64::vec3_add(widen3(self.rest[a]), widen3(self.displacements[a]));
            let moment = crate::f64::vec3_cross(crate::f64::vec3_sub(at, origin), force);
            [
                force[0],
                force[1],
                force[2],
                moment[0],
                moment[1],
                moment[2],
                widen(contacts[i].normal_force),
            ]
        });
        let resultant = [sums[0], sums[1], sums[2]];
        let moment = [sums[3], sums[4], sums[5]];
        self.step_contact = StepContact {
            force: resultant,
            moment,
            normal_force: sums[6],
        };
        let (moved, turn) = rigid_motion(from, to);
        self.obstacle_work +=
            crate::f64::vec3_dot(resultant, moved) + crate::f64::vec3_dot(moment, turn);
        self.since_read.resultant = crate::f64::vec3_add(self.since_read.resultant, resultant);
        self.since_read.moment = crate::f64::vec3_add(self.since_read.moment, moment);
        self.since_read.normal += sums[6];
        let previous = std::mem::take(&mut self.maxima);
        self.maxima = vec![[0.0; 2]; previous.len()];
        fill(&mut self.maxima, |i| shared::surface_maxima(item(i), &steps, &previous));
        let coarse: u64 = (0..steps.len())
            .map(|i| u64::from(shared::coarse_correction(item(i), &steps)))
            .sum();
        self.coarse_corrections += coarse;
        for (anchor, contact) in self.anchors.iter_mut().zip(&contacts) {
            *anchor = contact.anchor;
        }
        self.since_read.steps += 1;
        self.contacts = contacts;
        self.steps = steps;
    }

    fn integrate(&mut self, dt: f64, damping: f64) {
        let values = [timing(dt, damping)];
        self.previous_velocities.copy_from_slice(&self.velocities);
        self.last_step = values[0].step;
        let mut advances = std::mem::take(&mut self.advances);
        fill(&mut advances, |a| {
            shared::node_advance(
                item(a),
                &values,
                &self.velocities,
                &self.displacements,
                &self.elastic_forces,
                &self.viscous_forces,
                &self.gravity_forces,
                &self.inverse_masses,
                &self.surface_index,
                &self.contacts,
            )
        });
        update(&mut self.velocities, |a, _| advances[a].velocity);
        update(&mut self.displacements, |a, _| advances[a].displacement);
        self.advances = advances;
    }

    fn boundary_conditions(&mut self, dt: f64, damping: f64) {
        let values = [timing(dt, damping)];
        let mut boundaries = std::mem::take(&mut self.boundaries);
        fill(&mut boundaries, |a| {
            shared::node_boundary(
                item(a),
                &values,
                &self.velocities,
                &self.displacements,
                &self.previous_velocities,
                &self.viscous_forces,
                &self.gravity_forces,
                &self.masses,
                &self.inverse_masses,
                &self.constraints,
                &self.surface_index,
                &self.contacts,
            )
        });
        update(&mut self.velocities, |a, _| boundaries[a].velocity);
        update(&mut self.displacements, |a, _| boundaries[a].displacement);
        update(&mut self.contact_work, |a, w| w + widen(boundaries[a].contact_work));
        update(&mut self.gravity_work, |a, w| w + widen(boundaries[a].gravity_work));
        update(&mut self.damping_losses, |a, loss| {
            loss + widen(boundaries[a].damping_loss) - widen(boundaries[a].viscous_work)
        });
        self.boundaries = boundaries;
    }

    fn accumulate(&mut self) {
        for (sum, u) in self.displacement_sums.iter_mut().zip(&self.displacements) {
            for d in 0..3 {
                sum[d] += widen(u[d]);
            }
        }
        for (i, contact) in self.contacts.iter().enumerate() {
            self.normal_force_sums[i] += widen(contact.normal_force);
            for d in 0..3 {
                self.friction_sums[i][d] += widen(contact.friction[d]);
            }
        }
        self.accumulated_steps += 1;
    }

    fn clear_accumulators(&mut self) {
        self.displacement_sums.fill([0.0; 3]);
        self.normal_force_sums.fill(0.0);
        self.friction_sums.fill([0.0; 3]);
        self.accumulated_steps = 0;
    }

    // Step counts stay far below 2^52, where u64 → f64 starts to round.
    #[allow(clippy::cast_precision_loss)]
    fn monitors(&mut self) -> Monitors {
        let kinetic =
            |a: usize| widen(shared::node_kinetic_energy(item(a), &self.masses, &self.velocities));
        let steps = self.since_read.steps;
        let mean = if steps == 0 { 0.0 } else { 1.0 / steps as f64 };
        let monitors = Monitors {
            kinetic_energy: (0..self.node_count()).map(kinetic).sum(),
            internal_energy: self.elastic().energy(&self.displacements),
            half_step_internal_energy: self.half_step_internal_energy(),
            contact_kinetic_energy: self
                .surface_nodes
                .iter()
                .zip(&self.contacts)
                .filter(|(_, contact)| contact.normal_force > 0.0)
                .map(|(&a, _)| kinetic(a as usize))
                .sum(),
            contact_force: self.since_read.resultant.map(|f| f * mean),
            contact_moment: self.since_read.moment.map(|m| m * mean),
            normal_force: self.since_read.normal * mean,
            steps,
            inverted_element_steps: self.inverted_element_steps,
            contact_work: self.contact_work.iter().sum(),
            gravity_work: self.gravity_work.iter().sum(),
            obstacle_work: self.obstacle_work,
            damping_loss: self.damping_losses.iter().sum(),
            max_penetration: self
                .maxima
                .iter()
                .fold(0.0, |m: f64, p| max_or_nan(m, widen(p[0]))),
            deepest_prediction: self
                .maxima
                .iter()
                .fold(0.0, |m: f64, p| max_or_nan(m, widen(p[1]))),
            coarse_corrections: self.coarse_corrections,
        };
        self.since_read = SinceRead::default();
        monitors
    }

    fn snapshot(&mut self) -> Snapshot {
        let nodes = self.node_count();
        let mut anchors = vec![[0.0; 3]; nodes];
        let mut normal_force_sums = vec![0.0; nodes];
        let mut friction_sums = vec![[0.0; 3]; nodes];
        for (i, &a) in self.surface_nodes.iter().enumerate() {
            anchors[a as usize] = widen3(self.anchors[i]);
            normal_force_sums[a as usize] = self.normal_force_sums[i];
            friction_sums[a as usize] = self.friction_sums[i];
        }
        Snapshot {
            displacements: self.displacements.iter().map(|&u| widen3(u)).collect(),
            velocities: self.velocities.iter().map(|&v| widen3(v)).collect(),
            anchors,
            displacement_sums: self.displacement_sums.clone(),
            normal_force_sums,
            friction_sums,
            accumulated_steps: self.accumulated_steps,
        }
    }

    fn phase_outputs(&mut self) -> PhaseOutputs {
        let nodes = self.node_count();
        let mut contact_forces = vec![[0.0; 3]; nodes];
        let mut normal_forces = vec![0.0; nodes];
        for (i, &a) in self.surface_nodes.iter().enumerate() {
            contact_forces[a as usize] = widen3(self.contacts[i].force);
            normal_forces[a as usize] = widen(self.contacts[i].normal_force);
        }
        PhaseOutputs {
            dilations: self.dilations.iter().map(|&d| widen(d)).collect(),
            volume_changes: self.volume_changes.iter().map(|&v| widen(v)).collect(),
            pressures: self.pressures.iter().map(|&p| widen(p)).collect(),
            element_forces: self.element_forces.iter().map(|f| f.map(widen)).collect(),
            element_viscous_forces: self
                .element_viscous_forces
                .iter()
                .map(|f| f.map(widen))
                .collect(),
            elastic_forces: self.elastic_forces.iter().map(|&f| widen3(f)).collect(),
            viscous_forces: self.viscous_forces.iter().map(|&f| widen3(f)).collect(),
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
        self.top_mode_and_vector(iterations, perturbation, viscous_weight)
            .0
    }
}
