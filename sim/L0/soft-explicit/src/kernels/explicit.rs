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
    /// Whether the fine grid gave that depth.
    pub fine: bool,
    /// The kinematic law's stiffness for the node: zero where the law cannot
    /// move it.
    pub stiffness: R,
}

/// Phase 6: surface node `i`'s contact with the obstacle.
///
/// The obstacle is at `pose` at the step's start and at `next` at its end,
/// for a step `step` with mass damping `alpha`. The kinematic law predicts
/// where the node lands without contact, so it reads the node's internal
/// force.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn surface_contact(
    i: u32,
    surface_nodes: &[u32],
    rest: &[[R; 3]],
    displacements: &[[R; 3]],
    velocities: &[[R; 3]],
    elastic_forces: &[[R; 3]],
    viscous_forces: &[[R; 3]],
    masses: &[R],
    inverse_masses: &[R],
    constraints: &[[[R; 3]; 2]],
    anchors: &[[R; 3]],
    pose: Pose,
    next: Pose,
    step: R,
    alpha: R,
    friction: R,
    grid: SdfGridLayout,
    grid_values: &[R],
    fine: SdfGridLayout,
    has_fine: bool,
    fine_map: &[u32],
    fine_values: &[R],
) -> ContactStep {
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
    // Where the node lands without contact, its constraints applied.
    let velocity = free_part(
        inverse_mass,
        held,
        advance_velocity(
            velocities[a as usize],
            vec3_add(elastic_forces[a as usize], viscous_forces[a as usize]),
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
    ContactStep {
        response,
        distance: here.sample.distance,
        depth: predicted.sample.distance,
        fine: predicted.fine,
        stiffness,
    }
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

/// Phase 7: node `a`'s central-difference update with mass damping `alpha`,
/// under its internal and contact forces.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn node_advance(
    a: u32,
    step: R,
    alpha: R,
    velocities: &[[R; 3]],
    displacements: &[[R; 3]],
    elastic_forces: &[[R; 3]],
    viscous_forces: &[[R; 3]],
    inverse_masses: &[R],
    surface_index: &[u32],
    contacts: &[ContactResponse],
) -> Advance {
    let force = vec3_add(
        vec3_add(elastic_forces[a as usize], viscous_forces[a as usize]),
        contact_force(a, surface_index, contacts),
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
/// contact work, mass damping's loss and the viscous forces' work.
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
}

/// Phase 8: node `a`'s constraints, and its energy terms for the step.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn node_boundary(
    a: u32,
    step: R,
    alpha: R,
    velocities: &[[R; 3]],
    displacements: &[[R; 3]],
    previous_velocities: &[[R; 3]],
    viscous_forces: &[[R; 3]],
    masses: &[R],
    inverse_masses: &[R],
    constraints: &[[[R; 3]; 2]],
    surface_index: &[u32],
    contacts: &[ContactResponse],
) -> Boundary {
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
    }
}
