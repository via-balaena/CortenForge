// The explicit executor's per-item kernels, in `sim-wgsl-gen`'s kernel
// dialect (docs/SOFT_CUDA_EXECUTOR_PLAN.md §3): plain Rust over read-only
// slices. `src/lib.rs` compiles this file into `f32` and `f64` beside the
// shared math, the CPU executor calls each kernel item by item, and
// `sim_wgsl_gen::ptx::kernel` makes a PTX entry of each. A kernel takes its
// item, a `u32`, first.
//
// A slice is read only where the item's data says it exists: in a kernel's
// body or an `if` statement, never in an `if` expression's arm, which the GPU
// runs whichever way the condition goes (the dialect refuses it).

/// The value marking a node that is not on the surface.
pub const NOT_SURFACE: u32 = 4_294_967_295;

/// What a step gives the kernels that take it: the obstacle's pose at the
/// step's start and at its end, the step, and the mass damping.
///
/// Those kernels read it from a slice of one record, as a GPU reads it from
/// memory: a step recorded once can then be replayed with each step's values
/// written before it (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M5).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepValues {
    /// The obstacle's pose at the step's start.
    pub pose: Pose,
    /// Its pose at the step's end.
    pub next: Pose,
    /// The step `Δt`.
    pub step: R,
    /// The mass damping `α`.
    pub alpha: R,
}

/// One element's nodal vectors, as the shared math takes them.
#[must_use]
pub fn gather12(values: &[[R; 3]], element: [u32; 4]) -> [R; 12] {
    let a = values[element[0] as usize];
    let b = values[element[1] as usize];
    let c = values[element[2] as usize];
    let d = values[element[3] as usize];
    [
        a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], d[0], d[1], d[2],
    ]
}

/// `v` without a node's held and constrained directions: zero where the node
/// is held whole, its free part otherwise.
#[must_use]
pub fn free_part(inverse_mass: R, constraints: [[R; 3]; 2], v: [R; 3]) -> [R; 3] {
    let constrained = constrain(v, constraints[0], constraints[1]);
    if inverse_mass == 0.0 { [0.0, 0.0, 0.0] } else { constrained }
}

/// Phase 1: element `e`'s dilation `J − 1`.
#[must_use]
pub fn element_dilation(
    e: u32,
    displacements: &[[R; 3]],
    elements: &[[u32; 4]],
    rest_edge_inverses: &[[R; 9]],
) -> R {
    tet4_dilation(
        gather12(displacements, elements[e as usize]),
        rest_edge_inverses[e as usize],
    )
}

/// Phase 2: node `a`'s volume change, `Σ V_e (J_e − 1) / 4` over its
/// incidence list, in its order.
#[must_use]
pub fn node_volume_change(
    a: u32,
    offsets: &[u32],
    entries: &[u32],
    rest_volumes: &[R],
    dilations: &[R],
) -> R {
    let mut sum: R = 0.0;
    for slot in offsets[a as usize]..offsets[(a + 1) as usize] {
        let e = entries[slot as usize] / 4;
        sum += 0.25 * rest_volumes[e as usize] * dilations[e as usize];
    }
    sum
}

/// Phase 3: node `a`'s averaged pressure.
#[must_use]
pub fn node_pressure(
    a: u32,
    volume_changes: &[R],
    node_rest_volumes: &[R],
    averaged_lambdas: &[R],
) -> R {
    pressure_lambda_term(
        nodal_dilation(volume_changes[a as usize], node_rest_volumes[a as usize]),
        averaged_lambdas[a as usize],
    )
}

/// Phase 4: element `e`'s elastic forces, its λ term's pressure from its
/// nodes' (phase 3) and its own volume's (phase 1).
// A kernel takes each array it reads as a slice of its own, as a GPU binds it.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn element_elastic_forces(
    e: u32,
    displacements: &[[R; 3]],
    elements: &[[u32; 4]],
    rest_edge_inverses: &[[R; 9]],
    rest_volumes: &[R],
    materials: &[Material],
    element_stabilizations: &[R],
    dilations: &[R],
    pressures: &[R],
) -> [R; 12] {
    let element = elements[e as usize];
    let nodal = [
        pressures[element[0] as usize],
        pressures[element[1] as usize],
        pressures[element[2] as usize],
        pressures[element[3] as usize],
    ];
    tet4_elastic_forces(
        gather12(displacements, element),
        rest_edge_inverses[e as usize],
        rest_volumes[e as usize],
        materials[e as usize],
        sampled_element_pressure(
            nodal,
            dilations[e as usize],
            element_stabilizations[e as usize],
        ),
    )
}

/// Phase 4: element `e`'s viscous forces at `velocities`.
#[must_use]
pub fn element_viscous_forces(
    e: u32,
    displacements: &[[R; 3]],
    velocities: &[[R; 3]],
    elements: &[[u32; 4]],
    rest_edge_inverses: &[[R; 9]],
    rest_volumes: &[R],
    materials: &[Material],
) -> [R; 12] {
    let element = elements[e as usize];
    tet4_viscous_forces(
        gather12(displacements, element),
        gather12(velocities, element),
        rest_edge_inverses[e as usize],
        rest_volumes[e as usize],
        materials[e as usize],
    )
}

/// Phase 5: node `a`'s force, its elements' slots summed over its incidence
/// list, in its order. `element_forces` is the elements' 12-value rows,
/// flattened.
#[must_use]
pub fn node_force(a: u32, offsets: &[u32], entries: &[u32], element_forces: &[R]) -> [R; 3] {
    let mut sum: [R; 3] = [0.0; 3];
    for slot in offsets[a as usize]..offsets[(a + 1) as usize] {
        let entry = entries[slot as usize];
        let first = 12 * (entry / 4) + 3 * (entry % 4);
        sum = [
            sum[0] + element_forces[first as usize],
            sum[1] + element_forces[(first + 1) as usize],
            sum[2] + element_forces[(first + 2) as usize],
        ];
    }
    sum
}

/// Element `e`'s internal energy: its μ terms and the part of its λ term
/// taken at its own volume.
// A kernel takes each array it reads as a slice of its own, as a GPU binds it.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn element_energy(
    e: u32,
    displacements: &[[R; 3]],
    elements: &[[u32; 4]],
    rest_edge_inverses: &[[R; 9]],
    rest_volumes: &[R],
    materials: &[Material],
    element_stabilizations: &[R],
    dilations: &[R],
) -> R {
    tet4_energy_mu_terms(
        gather12(displacements, elements[e as usize]),
        rest_edge_inverses[e as usize],
        rest_volumes[e as usize],
        materials[e as usize],
    ) + rest_volumes[e as usize]
        * energy_density_lambda_term(dilations[e as usize], element_stabilizations[e as usize])
}

/// Node `a`'s averaged part of the λ term's energy.
#[must_use]
pub fn node_energy(
    a: u32,
    volume_changes: &[R],
    node_rest_volumes: &[R],
    averaged_lambdas: &[R],
) -> R {
    node_rest_volumes[a as usize]
        * energy_density_lambda_term(
            nodal_dilation(volume_changes[a as usize], node_rest_volumes[a as usize]),
            averaged_lambdas[a as usize],
        )
}

/// Node `a`'s kinetic energy.
#[must_use]
pub fn node_kinetic_energy(a: u32, masses: &[R], velocities: &[[R; 3]]) -> R {
    kinetic_energy(masses[a as usize], velocities[a as usize])
}

/// Node `a`'s contact force this step: zero off the surface.
#[must_use]
pub fn contact_force(a: u32, surface_index: &[u32], contacts: &[ContactResponse]) -> [R; 3] {
    let mut force: [R; 3] = [0.0; 3];
    let i = surface_index[a as usize];
    if i != NOT_SURFACE {
        force = contacts[i as usize].force;
    }
    force
}

/// A lookup in the obstacle's grids, and whether the fine grid answered it.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lookup {
    /// The distance and normal.
    pub sample: SdfSample,
    /// Whether the fine grid answered.
    pub fine: bool,
}

/// The obstacle's distance and normal at a body-frame point: the tricubic
/// lookup over the 64 values it names, in the fine grid where `has_fine` and
/// that grid has all 64, else in the coarse grid.
// A kernel takes each array it reads as a slice of its own, as a GPU binds it.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn sample_obstacle(
    point: [R; 3],
    grid: SdfGridLayout,
    grid_values: &[R],
    fine: SdfGridLayout,
    has_fine: bool,
    fine_map: &[u32],
    fine_values: &[R],
) -> Lookup {
    let mut lookup = Lookup {
        sample: SdfSample {
            distance: 0.0,
            normal: [0.0, 0.0, 0.0],
        },
        fine: false,
    };
    if has_fine && sdf_on_grid(point, fine) {
        let coordinate = sdf_grid_coordinate(point, fine);
        let columns = sdf_tricubic_axis(coordinate[0], fine.size_x);
        let rows = sdf_tricubic_axis(coordinate[1], fine.size_y);
        let layers = sdf_tricubic_axis(coordinate[2], fine.size_z);
        let stencil = sdf_stencil_bricks(columns, rows, layers, fine);
        let slots = [
            fine_map[stencil[0] as usize],
            fine_map[stencil[1] as usize],
            fine_map[stencil[2] as usize],
            fine_map[stencil[3] as usize],
            fine_map[stencil[4] as usize],
            fine_map[stencil[5] as usize],
            fine_map[stencil[6] as usize],
            fine_map[stencil[7] as usize],
        ];
        if sdf_fine_present(slots) {
            let mut values: [R; 64] = [0.0; 64];
            for index in 0..64 {
                values[index] = fine_values[sdf_fine_index(
                    columns[index % 4],
                    rows[index / 4 % 4],
                    layers[index / 16],
                    columns[0],
                    rows[0],
                    layers[0],
                    slots,
                ) as usize];
            }
            lookup = Lookup {
                sample: sdf_tricubic(coordinate, values, fine),
                fine: true,
            };
        }
    }
    if !lookup.fine {
        let coordinate = sdf_grid_coordinate(point, grid);
        let columns = sdf_tricubic_axis(coordinate[0], grid.size_x);
        let rows = sdf_tricubic_axis(coordinate[1], grid.size_y);
        let layers = sdf_tricubic_axis(coordinate[2], grid.size_z);
        let mut values: [R; 64] = [0.0; 64];
        for k in 0..4 {
            for j in 0..4 {
                let start = sdf_grid_index(columns[0], rows[j], layers[k], grid);
                for i in 0..4 {
                    values[(k * 4 + j) * 4 + i] =
                        grid_values[(start + (columns[i] - columns[0])) as usize];
                }
            }
        }
        lookup = Lookup {
            sample: sdf_tricubic(coordinate, values, grid),
            fine: false,
        };
    }
    lookup
}

/// A surface node's contact this step, and what the monitors read of it.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactStep {
    /// The kinematic law's response.
    pub response: ContactResponse,
    /// The obstacle's distance where the node sits at the step's start.
    pub distance: R,
    /// The obstacle's distance where the node lands without contact.
    pub depth: R,
    /// 1 where the fine grid gave that depth, else 0: a `u32`, so the record
    /// is stored and read back in a slice as it is.
    pub fine: u32,
    /// The kinematic law's stiffness for the node: zero where the law cannot
    /// move it.
    pub stiffness: R,
}

/// Phase 6: surface node `i`'s contact with the obstacle.
///
/// The step's values give the obstacle's pose at the step's start and at its
/// end, the step, and the mass damping. The kinematic law predicts where the
/// node lands without contact, so it reads the node's internal force and its
/// weight (`ExplicitModel::node_gravity_forces`).
// A kernel takes each array it reads as a slice of its own, as a GPU binds it.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn surface_contact(
    i: u32,
    values: &[StepValues],
    surface_nodes: &[u32],
    rest: &[[R; 3]],
    displacements: &[[R; 3]],
    velocities: &[[R; 3]],
    elastic_forces: &[[R; 3]],
    viscous_forces: &[[R; 3]],
    gravity_forces: &[[R; 3]],
    masses: &[R],
    inverse_masses: &[R],
    constraints: &[[[R; 3]; 2]],
    anchors: &[[R; 3]],
    friction: R,
    grid: SdfGridLayout,
    grid_values: &[R],
    fine: SdfGridLayout,
    has_fine: bool,
    fine_map: &[u32],
    fine_values: &[R],
) -> ContactStep {
    let step_values = values[0_u32 as usize];
    let pose = step_values.pose;
    let next = step_values.next;
    let step = step_values.step;
    let alpha = step_values.alpha;
    let a = surface_nodes[i as usize];
    let inverse_mass = inverse_masses[a as usize];
    let held = constraints[a as usize];
    let here = sample_obstacle(
        pose_to_body(pose, vec3_add(rest[a as usize], displacements[a as usize])),
        grid,
        grid_values,
        fine,
        has_fine,
        fine_map,
        fine_values,
    );
    let stiffness = kinematic_stiffness(masses[a as usize], inverse_mass, alpha, step);
    // Where the node lands without contact, its constraints applied. Its
    // weight is `−0` along an axis without gravity, which adds nothing.
    let velocity = free_part(
        inverse_mass,
        held,
        advance_velocity(
            velocities[a as usize],
            vec3_add(
                vec3_add(elastic_forces[a as usize], viscous_forces[a as usize]),
                gravity_forces[a as usize],
            ),
            inverse_mass,
            alpha,
            step,
        ),
    );
    let displacement = advance_displacement(displacements[a as usize], velocity, step);
    let point = vec3_add(rest[a as usize], free_part(inverse_mass, held, displacement));
    let predicted = sample_obstacle(
        pose_to_body(next, point),
        grid,
        grid_values,
        fine,
        has_fine,
        fine_map,
        fine_values,
    );
    // The normal where the node is now, carried into the step's end frame.
    let normal = pose_unrotate(next, pose_rotate(pose, here.sample.normal));
    let response = kinematic_contact(
        next,
        point,
        SdfSample {
            distance: predicted.sample.distance,
            normal,
        },
        anchors[i as usize],
        stiffness,
        friction,
        held,
    );
    // The kernel dialect has no `u32::from`; it emits the `if` as a select.
    #[allow(clippy::bool_to_int_with_if)]
    let from_fine: u32 = if predicted.fine { 1 } else { 0 };
    ContactStep {
        response,
        distance: here.sample.distance,
        depth: predicted.sample.distance,
        fine: from_fine,
        stiffness,
    }
}

/// Surface node `i`'s deepest penetration and deepest predicted depth so far,
/// `maxima[i]` taken with this step's contact: G2's depths (plan §16u, §16w).
#[must_use]
pub fn surface_maxima(i: u32, steps: &[ContactStep], maxima: &[[R; 2]]) -> [R; 2] {
    let contact = steps[i as usize];
    let deepest = maxima[i as usize];
    // Every depth is `+0` or more and never `NaN`, so the deeper is a plain
    // comparison: no zeros of two signs for a `max` to choose between.
    let penetration = penetration_depth(contact.distance);
    let prediction = penetration_depth(contact.depth);
    let penetrated = if penetration > deepest[0] { penetration } else { deepest[0] };
    // A node the law cannot move, held whole, takes no correction, so its
    // depth is not read.
    let predicted = if contact.stiffness > 0.0 && prediction > deepest[1] {
        prediction
    } else {
        deepest[1]
    };
    [penetrated, predicted]
}

/// 1 where surface node `i`'s correction this step took its depth from the
/// obstacle's coarse grid, where the fine one did not reach; else 0.
// The kernel dialect has no `u32::from`; it emits the `if` as a select.
#[allow(clippy::bool_to_int_with_if)]
#[must_use]
pub fn coarse_correction(i: u32, steps: &[ContactStep]) -> u32 {
    let contact = steps[i as usize];
    if contact.response.normal_force > 0.0 && contact.fine == 0 { 1 } else { 0 }
}

/// 1 where element `e` is inverted, `J ≤ 0` (K4); else 0.
// The kernel dialect has no `u32::from`; it emits the `if` as a select.
#[allow(clippy::bool_to_int_with_if)]
#[must_use]
pub fn element_inverted(e: u32, dilations: &[R]) -> u32 {
    let dilation = dilations[e as usize];
    if is_inverted(dilation) { 1 } else { 0 }
}

/// A node's step: its new velocity and displacement.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Advance {
    /// The half-step velocity.
    pub velocity: [R; 3],
    /// The displacement it carries the node to.
    pub displacement: [R; 3],
}

/// Phase 7: node `a`'s central-difference update, with the step's mass
/// damping, under its internal and contact forces and its weight.
// A kernel takes each array it reads as a slice of its own, as a GPU binds it.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn node_advance(
    a: u32,
    values: &[StepValues],
    velocities: &[[R; 3]],
    displacements: &[[R; 3]],
    elastic_forces: &[[R; 3]],
    viscous_forces: &[[R; 3]],
    gravity_forces: &[[R; 3]],
    inverse_masses: &[R],
    surface_index: &[u32],
    contacts: &[ContactResponse],
) -> Advance {
    let step_values = values[0_u32 as usize];
    let step = step_values.step;
    let alpha = step_values.alpha;
    // The weight last: `−0` along an axis without gravity, which adds nothing.
    let force = vec3_add(
        vec3_add(
            vec3_add(elastic_forces[a as usize], viscous_forces[a as usize]),
            contact_force(a, surface_index, contacts),
        ),
        gravity_forces[a as usize],
    );
    let velocity = advance_velocity(
        velocities[a as usize],
        force,
        inverse_masses[a as usize],
        alpha,
        step,
    );
    Advance {
        velocity,
        displacement: advance_displacement(displacements[a as usize], velocity, step),
    }
}

/// A node's constraints applied, and its terms for the step's energy:
/// contact work, mass damping's loss, the viscous forces' work and gravity's.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Boundary {
    /// The velocity in the node's free directions.
    pub velocity: [R; 3],
    /// The displacement in them.
    pub displacement: [R; 3],
    /// The contact force's work over the step.
    pub contact_work: R,
    /// The energy mass damping removed.
    pub damping_loss: R,
    /// The viscous forces' work over the step.
    pub viscous_work: R,
    /// The node's weight's work over the step.
    pub gravity_work: R,
}

/// Phase 8: node `a`'s constraints, and its energy terms for the step.
// A kernel takes each array it reads as a slice of its own, as a GPU binds it.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn node_boundary(
    a: u32,
    values: &[StepValues],
    velocities: &[[R; 3]],
    displacements: &[[R; 3]],
    previous_velocities: &[[R; 3]],
    viscous_forces: &[[R; 3]],
    gravity_forces: &[[R; 3]],
    masses: &[R],
    inverse_masses: &[R],
    constraints: &[[[R; 3]; 2]],
    surface_index: &[u32],
    contacts: &[ContactResponse],
) -> Boundary {
    let step_values = values[0_u32 as usize];
    let step = step_values.step;
    let alpha = step_values.alpha;
    let inverse_mass = inverse_masses[a as usize];
    let held = constraints[a as usize];
    let velocity = free_part(inverse_mass, held, velocities[a as usize]);
    let previous = previous_velocities[a as usize];
    Boundary {
        velocity,
        displacement: free_part(inverse_mass, held, displacements[a as usize]),
        contact_work: step_work(contact_force(a, surface_index, contacts), previous, velocity, step),
        damping_loss: damping_loss(masses[a as usize], alpha, previous, velocity, step),
        viscous_work: step_work(viscous_forces[a as usize], previous, velocity, step),
        gravity_work: step_work(gravity_forces[a as usize], previous, velocity, step),
    }
}

// The power iteration's per-node steps (`Executor::estimate_top_mode`): the
// executors' loops call these between their sums and maxima over nodes.

/// What an iteration of the power iteration gives the kernels that take it:
/// the finite difference's step `scale`, `−1 / scale`, the viscous weight,
/// and the factor that scales the next iterate back.
///
/// Those kernels read it from a slice of one record, as a GPU reads it from
/// memory: an iteration recorded once then replays with each iteration's
/// values formed on the device (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M6b).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EstimateValues {
    /// The shift along the iterate: the perturbation over its largest
    /// component.
    pub scale: R,
    /// `−1 / scale`.
    pub negative_inverse: R,
    /// The viscous weight `β`.
    pub weight: R,
    /// `1 / size`, with `size` the next iterate's largest component.
    pub factor: R,
}

/// Node `a`'s displacement moved along the iterate `vector` by the values'
/// `scale`.
#[must_use]
pub fn estimate_shift(
    a: u32,
    values: &[EstimateValues],
    displacements: &[[R; 3]],
    vector: &[[R; 3]],
) -> [R; 3] {
    let scale = values[0_u32 as usize].scale;
    vec3_add(displacements[a as usize], vec3_scale(vector[a as usize], scale))
}

/// Node `a`'s row of `K v`: the change in its elastic force over the shift,
/// times the values' `negative_inverse` (`−1 / scale`), in its free directions.
#[must_use]
pub fn estimate_stiffness(
    a: u32,
    values: &[EstimateValues],
    shifted_forces: &[[R; 3]],
    base_forces: &[[R; 3]],
    inverse_masses: &[R],
    constraints: &[[[R; 3]; 2]],
) -> [R; 3] {
    let negative_inverse = values[0_u32 as usize].negative_inverse;
    let difference = vec3_sub(shifted_forces[a as usize], base_forces[a as usize]);
    free_part(
        inverse_masses[a as usize],
        constraints[a as usize],
        vec3_scale(difference, negative_inverse),
    )
}

/// Node `a`'s row of `C v`: minus its viscous force at velocities `v`, in its
/// free directions.
#[must_use]
pub fn estimate_damping(
    a: u32,
    viscous_forces: &[[R; 3]],
    inverse_masses: &[R],
    constraints: &[[[R; 3]; 2]],
) -> [R; 3] {
    free_part(
        inverse_masses[a as usize],
        constraints[a as usize],
        vec3_scale(viscous_forces[a as usize], -1.0),
    )
}

/// Node `a`'s row of `(K + βC) v`, at the values' viscous weight.
#[must_use]
pub fn estimate_operator(
    a: u32,
    values: &[EstimateValues],
    stiffness: &[[R; 3]],
    damping: &[[R; 3]],
) -> [R; 3] {
    let weight = values[0_u32 as usize].weight;
    vec3_add(stiffness[a as usize], vec3_scale(damping[a as usize], weight))
}

/// Node `a`'s row of the next iterate, `M⁻¹ (K + βC) v`.
#[must_use]
pub fn estimate_next(a: u32, operator: &[[R; 3]], inverse_masses: &[R]) -> [R; 3] {
    vec3_scale(operator[a as usize], inverse_masses[a as usize])
}

/// Node `a`'s row of `vector` times the values' `factor`: the next iterate
/// scaled back to a largest component of 1.
#[must_use]
pub fn estimate_scaled(a: u32, values: &[EstimateValues], vector: &[[R; 3]]) -> [R; 3] {
    let factor = values[0_u32 as usize].factor;
    vec3_scale(vector[a as usize], factor)
}

/// Node `a`'s terms of a quotient `vᵀ w / vᵀ M v`: `v · w` and `m v · v`.
#[must_use]
pub fn quotient_terms(a: u32, v: &[[R; 3]], w: &[[R; 3]], masses: &[R]) -> [R; 2] {
    let x = v[a as usize];
    [vec3_dot(x, w[a as usize]), masses[a as usize] * vec3_dot(x, x)]
}
