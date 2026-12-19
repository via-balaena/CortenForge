//! R3's gates (`docs/SOFT_ROCKET_CATCH_PLAN.md` §7): the booster's field, the
//! pocket's mesh built from a bore profile, gravity with the coupling, and
//! the pocket settling under its own weight.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::float_cmp
)]

mod common;

use common::max_or_nan;
use sim_soft_explicit::cpu;
use sim_soft_explicit::executor::Executor;
use sim_soft_explicit::fixtures::catch::{
    Band, Booster, GRAVITY, Pit, Pocket, PocketError, PocketMesh, Profile, settle, settle_damping,
    starting_liner,
};
use sim_soft_explicit::fixtures::conformance;
use sim_soft_explicit::fixtures::coupling::{PAD, PAD_AREA, PAD_CELL, PAD_HEIGHT, flat_base};
use sim_soft_explicit::rigid::RigidBody;
use sim_soft_explicit::stepping::{Stepper, StepperConfig, gates};
use sim_soft_explicit::{ExplicitModel, f64::Pose};

/// A small deterministic generator of numbers in `[0, 1)`.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }
}

#[test]
fn the_boosters_baked_field_is_exact_at_its_grid_points_and_within_a_millimetre_between() {
    let booster = Booster::PLAN;
    let obstacle = booster.obstacle(conformance::IDENTITY, 0.5).unwrap();
    let grid = obstacle.grid;
    let cell = grid.cell_size;
    assert!((cell - booster.radius / 20.0).abs() < 1e-15);
    // The grid covers the lowest 8 m and the margin.
    let top = grid.origin_z + cell * f64::from(grid.size_z - 1);
    assert!(grid.origin_z <= -booster.base - 0.6 && top >= -booster.base + 8.6);
    assert!(-grid.origin_x >= booster.radius + 0.6);

    // At its grid points, the exact distance.
    let mut index = 0;
    for k in 0..grid.size_z {
        for j in 0..grid.size_y {
            for i in 0..grid.size_x {
                let p = [
                    grid.origin_x + f64::from(i) * cell,
                    grid.origin_y + f64::from(j) * cell,
                    grid.origin_z + f64::from(k) * cell,
                ];
                assert_eq!(obstacle.values[index], booster.distance(p));
                index += 1;
            }
        }
    }

    // Between them, near the surface: the side, the rounded edge, the base,
    // and the side above the grid, where the lookup reads its top face. By
    // depth: outside; inside to half a cell, past where contact leaves a
    // node; and deeper, toward the rounded edge's centre of curvature, where
    // the distance has a kink no interpolant follows.
    let bands = [
        (0.0, f64::INFINITY),
        (-0.5 * cell, 0.0),
        (-2.0 * cell, -0.5 * cell),
    ];
    let mut worst = [(0.0_f64, [0.0; 3], 0.0_f64); 3];
    let mut random = Lcg(7);
    let mut points = 0;
    while points < 200_000 {
        let p = [
            (2.0 * random.next() - 1.0) * (booster.radius + 0.4),
            (2.0 * random.next() - 1.0) * (booster.radius + 0.4),
            -booster.base - 0.4 + random.next() * 10.0,
        ];
        let exact = booster.distance(p);
        if exact.abs() > 2.0 * cell {
            continue;
        }
        points += 1;
        let sample = obstacle.sample(p);
        let error = (sample.distance - exact).abs();
        let band = bands
            .iter()
            .position(|b| exact >= b.0 && exact < b.1)
            .unwrap();
        // The exact normal, by central differences of the exact distance.
        let h = 1e-6;
        let mut normal = [0.0; 3];
        for (axis, n) in normal.iter_mut().enumerate() {
            let (mut up, mut down) = (p, p);
            up[axis] += h;
            down[axis] -= h;
            *n = (booster.distance(up) - booster.distance(down)) / (2.0 * h);
        }
        let dot: f64 = (0..3).map(|a| normal[a] * sample.normal[a]).sum();
        let length = normal.iter().map(|n| n * n).sum::<f64>().sqrt();
        let angle = (dot / length).clamp(-1.0, 1.0).acos().to_degrees();
        let entry = &mut worst[band];
        assert!(
            error.is_finite(),
            "booster lookup error is non-finite at {p:?}"
        );
        if error > entry.0 {
            (entry.0, entry.1) = (error, p);
        }
        entry.2 = max_or_nan(entry.2, angle);
    }
    for (label, (error, at, angle)) in ["outside", "to half a cell in", "deeper"].iter().zip(worst)
    {
        println!(
            "the booster's lookup, {label}: worst {error:.3e} m ({:.2e} of a cell) at {at:?}; \
             normals within {angle:.3}°",
            error / cell
        );
    }
    // Contact leaves nodes on the surface, so the gate is where it reads.
    for (error, at, _) in &worst[..2] {
        assert!(*error < 1e-3, "the lookup is {error:.3e} m off at {at:?}");
    }
}

#[test]
fn the_plans_band_runs_from_the_mouth_down_the_funnel_band_and_relief_to_the_pad() {
    let pit = Pit::PLAN;
    let band = Band::PLAN;
    let profile = band.profile(pit).unwrap();
    let funnel = 0.75 / band.half_angle.tan();
    let top = 7.0 - funnel;
    assert!((band.top(pit) - top).abs() < 1e-12);
    let expected = [
        [7.0, 2.5],
        [top, 1.75],
        [top - 2.0, 1.75],
        [top - 2.3, 2.0],
        [0.8, 2.0],
    ];
    assert_eq!(profile.points().len(), expected.len());
    for (point, want) in profile.points().iter().zip(expected) {
        assert!((point[0] - want[0]).abs() < 1e-12 && (point[1] - want[1]).abs() < 1e-12);
    }
    println!(
        "the plan's band: funnel {funnel:.3} m, band from {top:.3} m to {:.3} m",
        top - 2.0
    );
    assert!((profile.radius_at(7.0 - 0.5 * funnel) - 2.125).abs() < 1e-12);
    assert!((profile.radius_at(top - 1.0) - 1.75).abs() < 1e-12);
    assert!((profile.radius_at(top - 2.15) - 1.875).abs() < 1e-12);
    assert_eq!(profile.radius_at(0.3), 2.0);
    assert_eq!(profile.radius_at(9.0), 2.5);

    // A band reaching the pad has no relief.
    let long = Band {
        length: 10.0,
        ..band
    }
    .profile(pit)
    .unwrap();
    assert_eq!(long.points().last().unwrap(), &[0.8, 1.75]);
    // A funnel too shallow to reach the band inside the pit does not fit.
    let shallow = Band {
        half_angle: 5.0_f64.to_radians(),
        ..band
    };
    assert!(matches!(
        shallow.profile(pit),
        Err(PocketError::DoesNotFit { .. })
    ));
    // A profile must run from the mouth to the pad, falling, inside the
    // liner.
    assert!(matches!(
        Profile::new(pit, vec![[7.0, 2.5], [1.0, 2.0]]),
        Err(PocketError::Heights { .. })
    ));
    assert!(matches!(
        Profile::new(pit, vec![[7.0, 2.5], [5.0, 2.0], [5.0, 2.0], [0.8, 2.0]]),
        Err(PocketError::Heights { .. })
    ));
    assert!(matches!(
        Profile::new(pit, vec![[7.0, 2.5], [0.8, 3.3]]),
        Err(PocketError::Radius { .. })
    ));
}

/// The plan's pocket: its band in its pit, on `mesh`.
fn plan_pocket(mesh: PocketMesh) -> (Pocket, Profile) {
    let profile = Band::PLAN.profile(Pit::PLAN).unwrap();
    (Pocket::new(Pit::PLAN, &profile, mesh).unwrap(), profile)
}

#[test]
fn the_pockets_meshes_are_conforming_positive_and_held_on_the_pit_and_the_vents_collar() {
    for (mesh, elements, cells) in [
        (PocketMesh::TenK, 9_984, (32, 3, 14, 2, 2)),
        (PocketMesh::FiftyK, 50_112, (48, 5, 30, 3, 3)),
        (PocketMesh::HundredK, 102_912, (64, 6, 38, 4, 4)),
        (PocketMesh::TwoHundredK, 215_520, (80, 8, 48, 5, 5)),
    ] {
        let (pocket, _) = plan_pocket(mesh);
        assert_eq!(pocket.element_count(), elements);
        let model = pocket.model(starting_liner(), GRAVITY).unwrap();
        assert_eq!(model.element_count(), elements);

        // Conforming: every boundary triangle is on the section's boundary,
        // two to each of its edges' cells around. A face the blocks or the
        // wrap failed to share would be two more.
        let (around, radial, wall, pad, inner) = cells;
        let edges = 2 * wall + radial + (inner + radial) + 2 * pad + inner;
        assert_eq!(model.surface_triangles().len(), 2 * around * edges);

        let quality = pocket.quality();
        assert!(quality.smallest_volume > 0.0);
        println!(
            "{mesh:?}: {} nodes, {elements} elements; dihedrals {:.1}°–{:.1}°, aspect up to {:.2}, \
             shortest edge {:.3} m",
            pocket.node_count(),
            quality.smallest_dihedral,
            quality.largest_dihedral,
            quality.largest_aspect,
            quality.shortest_edge,
        );

        // Held: exactly the nodes on the pit's wall and floor, and on the
        // vent's collar, through the floor pad.
        for (p, &held) in model.rest_positions().iter().zip(model.held()) {
            let r = p[0].hypot(p[1]);
            let on_pit = (r - 3.2).abs() < 1e-12 || p[2] == 0.0;
            let on_collar = (r - 0.8).abs() < 1e-12 && p[2] <= 0.8;
            assert_eq!(held, on_pit || on_collar, "node at {p:?}");
        }
        // Nodes on circles: the bore's at the profile's radius.
        let profile = Band::PLAN.profile(Pit::PLAN).unwrap();
        for (node, height) in pocket.bore_nodes() {
            let p = model.rest_positions()[node as usize];
            assert!((p[0].hypot(p[1]) - profile.radius_at(height)).abs() < 1e-12);
            assert_eq!(p[2], height);
        }
    }
}

/// The pad of R2's bounce under gravity: 2 × 2 × 8 cubes of 0.05 m, its foot
/// held, every node moving only along z.
fn heavy_pad() -> ExplicitModel {
    let (positions, elements) = conformance::block((2, 2, 8), PAD_CELL);
    let held = positions.iter().map(|p| p[2] == 0.0).collect();
    let nodes = positions.len();
    let count = elements.len();
    ExplicitModel::new(positions, elements, vec![PAD; count], held)
        .unwrap()
        .with_constraints(vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]; nodes])
        .unwrap()
        .with_gravity([0.0, 0.0, -GRAVITY])
        .unwrap()
}

/// A body of `mass`, with inertias `transverse` and `axial`, set on the
/// pad's top under gravity, its centre 0.03 m above its base, and left
/// 0.3 s: how much of its weight the pad holds up, how far the pad's top and
/// the body sank against the oracle, the strain at the pad's foot, and
/// whether an element inverted.
fn rest_on_the_pad(mass: f64, transverse: f64, axial: f64) -> (f64, f64, f64, f64, bool) {
    let model = heavy_pad();
    let base = 0.03;
    let pose = Pose {
        tx: PAD_CELL,
        ty: PAD_CELL,
        tz: PAD_HEIGHT + base,
        ..conformance::IDENTITY
    };
    let obstacle = flat_base(-base, (0.2, 0.05, 0.05), pose, 0.0).unwrap();
    let body = RigidBody::new(mass, transverse, axial, [0.0, 0.0, -GRAVITY]).unwrap();
    // The pad and a body of its own mass on it rock at about 255 rad/s, a
    // quarter of whose kinetic energy is the pad's: mass damping of
    // 1000 s⁻¹ on the pad damps it at about half of critical.
    let executor = cpu::f64::CpuExecutor::new(&model, &obstacle).unwrap();
    let mut stepper = Stepper::new(executor, StepperConfig::new(1000.0), 0.0);
    let state = body.start_state(pose, [0.0; 3], [0.0; 3], stepper.dt());
    stepper.couple(body, state).unwrap();
    stepper.run_until(0.3).unwrap();

    let weight = mass * GRAVITY;
    let held_up = stepper.body_samples().last().unwrap().force[2];
    let stiffness = PAD.lambda + 2.0 * PAD.mu;
    let oracle =
        (weight / PAD_AREA + PAD.density * GRAVITY * PAD_HEIGHT / 2.0) * PAD_HEIGHT / stiffness;
    let snapshot = stepper.executor_mut().snapshot();
    let tops: Vec<f64> = model
        .rest_positions()
        .iter()
        .zip(&snapshot.displacements)
        .filter(|(p, _)| p[2] == PAD_HEIGHT)
        .map(|(_, u)| u[2])
        .collect();
    assert_eq!(tops.len(), 9, "pad top face should have 9 vertices");
    let top = tops.iter().sum::<f64>() / 9.0;
    let (_, state) = stepper.body().unwrap();
    let body_drop = PAD_HEIGHT + base - state.pose.tz;
    let strain = (weight / PAD_AREA + PAD.density * GRAVITY * PAD_HEIGHT) / stiffness;
    println!(
        "a body of {mass:.4} kg on the pad: held up by {:.6} of its weight; the pad's top sank \
         {:.4e} m, the body {body_drop:.4e} m, the oracle {oracle:.4e} m ({:+.3e}, {:+.3e}); \
         strain at the foot {:.3} %",
        held_up / weight,
        -top,
        -top / oracle - 1.0,
        body_drop / oracle - 1.0,
        100.0 * strain,
    );
    (
        held_up / weight,
        -top / oracle - 1.0,
        body_drop / oracle - 1.0,
        strain,
        gates::inverted(stepper.samples()),
    )
}

/// The pad's top nodes' mass, and their turning inertia about the body's
/// centre: they move only along z, at arms of 0 to `PAD_CELL` √2.
fn top_nodes() -> (f64, f64) {
    let model = heavy_pad();
    let masses = model.node_masses();
    let (mut mass, mut inertia) = (0.0, 0.0);
    for (p, m) in model.rest_positions().iter().zip(masses) {
        if p[2] == PAD_HEIGHT {
            mass += m;
            inertia += m * ((p[0] - PAD_CELL).powi(2) + (p[1] - PAD_CELL).powi(2)) / 2.0;
        }
    }
    (mass, inertia)
}

#[test]
fn a_light_body_comes_to_rest_on_a_pad_which_carries_its_weight_and_sags_as_the_oracle_says() {
    // A body of the pad's own mass, a solid cylinder 0.1 m in radius and
    // 0.1 m long.
    let mass = PAD.density * PAD_AREA * PAD_HEIGHT;
    let (radius, length) = (0.1_f64, 0.1_f64);
    let transverse = mass * (3.0 * radius * radius + length * length) / 12.0;
    let axial = mass * radius * radius / 2.0;
    let (held_up, top, body, strain, inverted) = rest_on_the_pad(mass, transverse, axial);
    assert!(strain <= 0.01);
    assert!((held_up - 1.0).abs() < 1e-3);
    assert!(top.abs() < 0.01);
    assert!(body.abs() < 0.01);
    assert!(!inverted);
}

#[test]
fn a_body_far_lighter_than_the_nodes_it_rests_on_comes_to_rest_on_them_all_the_same() {
    // Predicted from the last step's force alone, a body under about four
    // times the mass or the turning inertia of the nodes it holds chatters
    // (R3). Predicted moving with them, it rests: here a body of a tenth of
    // the pad's top nodes' mass, and a hundredth of their turning inertia.
    let (nodes, inertia) = top_nodes();
    let (held_up, top, body, strain, inverted) =
        rest_on_the_pad(0.1 * nodes, 0.01 * inertia, 0.01 * inertia);
    println!("the top nodes: {nodes:.4} kg, turning inertia {inertia:.3e} kg m²");
    assert!(strain <= 0.01);
    assert!((held_up - 1.0).abs() < 1e-3);
    assert!(top.abs() < 0.01);
    assert!(body.abs() < 0.01);
    assert!(!inverted);
}

/// The plan's 10k pocket settled on the CPU at `damping`, the booster held
/// out of reach 5 m above the mouth: the displacements, the step, the time
/// it took and whether it settled.
fn settled_pocket(damping: f64) -> (Vec<[f64; 3]>, f64, f64, bool, bool) {
    let (pocket, _) = plan_pocket(PocketMesh::TenK);
    let model = pocket.model(starting_liner(), GRAVITY).unwrap();
    let booster = Booster::PLAN;
    let obstacle = booster
        .obstacle(booster.upright(0.0, 0.0, Pit::PLAN.depth + 5.0), 0.5)
        .unwrap();
    let executor = cpu::f64::CpuExecutor::new(&model, &obstacle).unwrap();
    let mut stepper = Stepper::new(executor, StepperConfig::new(damping), 0.0);
    let calm = settle(&mut stepper, 10.0).unwrap();
    let inverted = gates::inverted(stepper.samples());
    let (dt, time) = (stepper.dt(), stepper.time());
    (
        stepper.executor_mut().snapshot().displacements,
        dt,
        time,
        calm,
        inverted,
    )
}

#[test]
fn the_10k_pocket_settles_under_its_weight_to_the_same_shape_at_two_dampings() {
    let (pocket, profile) = plan_pocket(PocketMesh::TenK);
    let critical = settle_damping(&pocket, &profile, starting_liner());
    let mut shapes = Vec::new();
    for damping in [critical, 0.5 * critical] {
        let (u, dt, time, calm, inverted) = settled_pocket(damping);
        let sag = u.iter().map(|d| -d[2]).fold(0.0, max_or_nan);
        println!(
            "settled at {damping:.1} s⁻¹: {calm} after {time:.3} s, step {dt:.3e} s; \
             the largest sag {sag:.4} m"
        );
        assert!(calm, "the pocket did not settle at {damping} s⁻¹");
        assert!(!inverted);
        shapes.push(u);
    }
    let largest = shapes[0]
        .iter()
        .map(|d| d.iter().map(|c| c * c).sum::<f64>().sqrt())
        .fold(0.0, max_or_nan);
    let apart = shapes[0]
        .iter()
        .zip(&shapes[1])
        .map(|(a, b)| (0..3).map(|c| (a[c] - b[c]).powi(2)).sum::<f64>().sqrt())
        .fold(0.0, max_or_nan);
    // The band's face, against a long liner's sag under its own weight,
    // `(ρ g / μ) ((b² − a²) / 4 − (a² / 2) ln (b / a))` for a bore `a` and a
    // wall `b`.
    let (a, b) = (1.75_f64, 3.2_f64);
    let liner = starting_liner();
    let long =
        liner.density * GRAVITY / liner.mu * ((b * b - a * a) / 4.0 - a * a / 2.0 * (b / a).ln());
    let top = Band::PLAN.top(Pit::PLAN);
    let band: Vec<f64> = pocket
        .bore_nodes()
        .iter()
        .filter(|(_, z)| *z < top - 0.5 && *z > top - 1.5)
        .map(|(n, _)| -shapes[0][*n as usize][2])
        .collect();
    let band_sag = band.iter().sum::<f64>() / band.len() as f64;
    println!(
        "the two shapes differ by {:.3e} of the largest displacement ({largest:.4} m); the band's \
         face sags {band_sag:.4} m, a long liner {long:.4} m",
        apart / largest
    );
    assert!(apart < 0.01 * largest);
}
