//! Small meshes and the executor-side steps (gathers) the tests need.

#![allow(
    dead_code,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss
)]

use sim_soft_explicit::f64 as shared;
use sim_soft_explicit::{ExplicitModel, f64::Material};

/// Silicone-like: μ 23 kPa, ν 0.49, ρ 1070 kg/m³ (plan §15b's material).
pub const SILICONE: Material = Material {
    mu: 23.0e3,
    lambda: 23.0e3 * 2.0 * 0.49 / (1.0 - 2.0 * 0.49),
    c2: 0.0,
    viscosity: 0.0,
    density: 1070.0,
};

/// A block of `n.0 × n.1 × n.2` cubes of side `side`, each split into six
/// tetrahedra around the same body diagonal (Kuhn), so neighbouring cubes'
/// faces match. Returns node positions and positively oriented elements.
pub fn block(n: (usize, usize, usize), side: f64) -> (Vec<[f64; 3]>, Vec<[u32; 4]>) {
    let node = |i: usize, j: usize, k: usize| ((k * (n.1 + 1) + j) * (n.0 + 1) + i) as u32;
    let mut positions = Vec::new();
    for k in 0..=n.2 {
        for j in 0..=n.1 {
            for i in 0..=n.0 {
                positions.push([i as f64 * side, j as f64 * side, k as f64 * side]);
            }
        }
    }
    let mut elements = Vec::new();
    let axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    let orders = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];
    for k in 0..n.2 {
        for j in 0..n.1 {
            for i in 0..n.0 {
                for order in orders {
                    let mut corner = [0, 0, 0];
                    let mut tet = [node(i, j, k); 4];
                    for (slot, &axis) in order.iter().enumerate() {
                        for d in 0..3 {
                            corner[d] += axes[axis][d];
                        }
                        tet[slot + 1] = node(i + corner[0], j + corner[1], k + corner[2]);
                    }
                    if shared::tet4_volume(gather(&positions, tet)) < 0.0 {
                        tet.swap(1, 2);
                    }
                    elements.push(tet);
                }
            }
        }
    }
    (positions, elements)
}

/// One element's nodal values (positions or displacements), as the shared
/// math takes them.
pub fn gather(positions: &[[f64; 3]], element: [u32; 4]) -> [f64; 12] {
    let mut x = [0.0; 12];
    for (slot, &node) in element.iter().enumerate() {
        x[3 * slot..3 * slot + 3].copy_from_slice(&positions[node as usize]);
    }
    x
}

/// A smooth, non-uniform deformation of `positions` (stretch, shear, twist
/// and a ripple), keeping every element positively oriented for the small
/// meshes here.
pub fn deform(positions: &[[f64; 3]], amount: f64) -> Vec<[f64; 3]> {
    positions
        .iter()
        .map(|&[x, y, z]| {
            [
                x + amount * (0.3 * x + 0.2 * y * z + 0.05 * (7.0 * y).sin()),
                y + amount * (-0.25 * y + 0.15 * x + 0.04 * (5.0 * z).cos()),
                z + amount * (0.1 * z - 0.2 * x * y + 0.06 * (6.0 * x).sin()),
            ]
        })
        .collect()
}

/// Each node's displacement from its rest position.
pub fn displacements(model: &ExplicitModel, positions: &[[f64; 3]]) -> Vec<[f64; 3]> {
    positions
        .iter()
        .zip(model.rest_positions())
        .map(|(x, rest)| [x[0] - rest[0], x[1] - rest[1], x[2] - rest[2]])
        .collect()
}

/// The forces of the whole elastic pipeline (plan §15f phases 1–5) at
/// `positions`, at f64: the averaged term at each node with `λ_a − κ_a`, and
/// each element's own `κ_e ln J_e / J_e` beside its nodes' mean.
pub fn elastic_forces(model: &ExplicitModel, positions: &[[f64; 3]]) -> Vec<[f64; 3]> {
    let u = displacements(model, positions);
    let pressures: Vec<f64> = nodal_dilations(model, positions)
        .iter()
        .zip(model.node_lambdas())
        .zip(model.node_stabilizations())
        .map(|((&d, &lambda), &kappa)| shared::pressure_lambda_term(d, lambda - kappa))
        .collect();
    let mut forces = vec![[0.0; 3]; model.node_count()];
    for (e, element) in model.elements().iter().enumerate() {
        let own = shared::tet4_dilation(gather(&u, *element), model.rest_edge_inverses()[e]);
        let pressure = shared::element_pressure(element.map(|n| pressures[n as usize]))
            + shared::pressure_lambda_term(own, model.element_stabilizations()[e]);
        let f = shared::tet4_elastic_forces(
            gather(&u, *element),
            model.rest_edge_inverses()[e],
            model.rest_volumes()[e],
            model.materials()[e],
            pressure,
        );
        for (slot, &node) in element.iter().enumerate() {
            for d in 0..3 {
                forces[node as usize][d] += f[3 * slot + d];
            }
        }
    }
    forces
}

/// Each node's dilation `J_a − 1` (phases 1–3): the gathered volume change
/// over the rest volume.
pub fn nodal_dilations(model: &ExplicitModel, positions: &[[f64; 3]]) -> Vec<f64> {
    let u = displacements(model, positions);
    let mut change = vec![0.0; model.node_count()];
    for (e, element) in model.elements().iter().enumerate() {
        let d = shared::tet4_dilation(gather(&u, *element), model.rest_edge_inverses()[e]);
        for &node in element {
            change[node as usize] += 0.25 * model.rest_volumes()[e] * d;
        }
    }
    change
        .iter()
        .zip(model.node_rest_volumes())
        .map(|(&dv, &rest)| shared::nodal_dilation(dv, rest))
        .collect()
}

/// The energy whose gradient the pipeline's forces are:
/// `Σ_e V_e (Ψ_μ(F_e) + κ_e/2 (ln J_e)²) + Σ_a V_a (λ_a − κ_a)/2 (ln J_a)²`.
pub fn elastic_energy(model: &ExplicitModel, positions: &[[f64; 3]]) -> f64 {
    let u = displacements(model, positions);
    let element_terms: f64 = model
        .elements()
        .iter()
        .enumerate()
        .map(|(e, element)| {
            let own = shared::tet4_dilation(gather(&u, *element), model.rest_edge_inverses()[e]);
            shared::tet4_energy_mu_terms(
                gather(&u, *element),
                model.rest_edge_inverses()[e],
                model.rest_volumes()[e],
                model.materials()[e],
            ) + model.rest_volumes()[e]
                * shared::energy_density_lambda_term(own, model.element_stabilizations()[e])
        })
        .sum();
    let lambda_term: f64 = nodal_dilations(model, positions)
        .iter()
        .zip(model.node_rest_volumes())
        .zip(model.node_lambdas())
        .zip(model.node_stabilizations())
        .map(|(((&d, &rest), &lambda), &kappa)| {
            rest * shared::energy_density_lambda_term(d, lambda - kappa)
        })
        .sum();
    element_terms + lambda_term
}

/// IEEE-NaN-propagating maximum (unlike `f64::max`, which drops `NaN`).
pub const fn max_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a >= b {
        a
    } else {
        b
    }
}

/// IEEE-NaN-propagating minimum (unlike `f64::min`, which drops `NaN`).
pub const fn min_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a <= b {
        a
    } else {
        b
    }
}

/// The largest deviation of `forces` from `−∂E/∂x` by central differences
/// with step `h`, and the largest force.
pub fn gradient_error(model: &ExplicitModel, positions: &[[f64; 3]], h: f64) -> (f64, f64) {
    let forces = elastic_forces(model, positions);
    let largest = forces
        .iter()
        .flatten()
        .fold(0.0_f64, |m, v| max_or_nan(m, v.abs()));
    let mut worst: f64 = 0.0;
    for node in 0..model.node_count() {
        for d in 0..3 {
            let mut plus = positions.to_vec();
            let mut minus = positions.to_vec();
            plus[node][d] += h;
            minus[node][d] -= h;
            let gradient =
                (elastic_energy(model, &plus) - elastic_energy(model, &minus)) / (2.0 * h);
            worst = max_or_nan(worst, (forces[node][d] + gradient).abs());
        }
    }
    (worst, largest)
}

/// A model of `block(n, side)` in one material, nothing held.
pub fn block_model(n: (usize, usize, usize), side: f64, material: Material) -> ExplicitModel {
    let (positions, elements) = block(n, side);
    let count = elements.len();
    let nodes = positions.len();
    ExplicitModel::new(
        positions,
        elements,
        vec![material; count],
        vec![false; nodes],
    )
    .unwrap_or_else(|e| unreachable!("the block mesh is valid: {e}"))
}
