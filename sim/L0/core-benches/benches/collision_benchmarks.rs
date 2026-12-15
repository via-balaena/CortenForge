//! Benchmarks for collision detection, MuJoCo stepping, and BVH spatial queries.
//!
//! Run with: `cargo bench -p sim-core-benches`

#![allow(
    missing_docs,
    clippy::wildcard_imports,
    clippy::similar_names,
    clippy::cast_precision_loss,
    clippy::cast_lossless,
    clippy::ignored_unit_patterns,
    clippy::unnecessary_cast,
    clippy::expect_used
)]

use std::fmt::Write as _;
use std::hint::black_box;

use cf_geometry::{Aabb, Bvh, BvhPrimitive, closest_point_on_triangle};
use criterion::{BenchmarkId, Criterion, Throughput, criterion_group, criterion_main};
use nalgebra::{Point3, Vector3};
use rand::Rng;

// =============================================================================
// MuJoCo Physics Step & Contact Pipeline Benchmarks
// =============================================================================

/// Build an MJCF scene with `n_spheres` stacked spheres colliding on a plane.
fn stacked_spheres_xml(n_spheres: usize) -> String {
    let mut xml = String::from(
        r#"<mujoco model="stacked_spheres">
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="ground" type="plane" size="10 10 0.1"/>
"#,
    );
    for i in 0..n_spheres {
        let z = 0.1 + 0.195 * (i as f64);
        writeln!(
            xml,
            r#"    <body name="s{i}" pos="0 0 {z:.4}"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body>"#
        )
        .expect("write to String is infallible");
    }
    xml.push_str("  </worldbody>\n</mujoco>\n");
    xml
}

/// Build an MJCF scene with two overlapping box geoms on free bodies.
const BOX_BOX_XML: &str = r#"
<mujoco model="box_box">
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="ground" type="plane" size="10 10 0.1"/>
    <body name="a" pos="0 0 0.5">
      <freejoint/>
      <geom type="box" size="0.5 0.5 0.5" mass="1"/>
    </body>
    <body name="b" pos="0.3 0 0.5">
      <freejoint/>
      <geom type="box" size="0.5 0.5 0.5" mass="1"/>
    </body>
  </worldbody>
</mujoco>
"#;

/// Benchmark `mujoco::step` on contact-heavy stacked sphere scenes.
fn bench_mujoco_contact_step(c: &mut Criterion) {
    let mut group = c.benchmark_group("mujoco_contact_step");

    for n_spheres in [1, 4, 8, 16] {
        let xml = stacked_spheres_xml(n_spheres);
        let model = sim_bridge::load_xml(&xml).expect("stacked spheres XML compiles");
        let mut data = mujoco::make_data(&model);
        mujoco::forward(&model, &mut data);

        group.bench_with_input(
            BenchmarkId::new("stacked_spheres", n_spheres),
            &n_spheres,
            |b, _| {
                b.iter(|| {
                    mujoco::step(&model, &mut data);
                    black_box(data.ncon)
                });
            },
        );
    }

    let box_model = sim_bridge::load_xml(BOX_BOX_XML).expect("box-box XML compiles");
    let mut box_data = mujoco::make_data(&box_model);
    mujoco::forward(&box_model, &mut box_data);
    group.bench_function("box_box_forward_collision", |b| {
        b.iter(|| {
            mujoco::forward(&box_model, &mut box_data);
            black_box(box_data.ncon)
        });
    });

    group.finish();
}

// =============================================================================
// Geometry Primitive & BVH Benchmarks (`cf-geometry`)
// =============================================================================

/// Benchmark closest point on triangle computation.
fn bench_closest_point_on_triangle(c: &mut Criterion) {
    let mut group = c.benchmark_group("closest_point_triangle");

    let v0 = Point3::new(0.0, 0.0, 0.0);
    let v1 = Point3::new(1.0, 0.0, 0.0);
    let v2 = Point3::new(0.5, 1.0, 0.0);

    let test_cases = [
        ("inside_face", Point3::new(0.5, 0.3, 1.0)),
        ("vertex_v0", Point3::new(-1.0, -1.0, 0.0)),
        ("vertex_v1", Point3::new(2.0, -1.0, 0.0)),
        ("vertex_v2", Point3::new(0.5, 2.0, 0.0)),
        ("edge_v0v1", Point3::new(0.5, -1.0, 0.0)),
        ("edge_v1v2", Point3::new(1.0, 0.5, 0.0)),
        ("edge_v2v0", Point3::new(-0.5, 0.5, 0.0)),
    ];

    for (name, point) in test_cases {
        group.bench_with_input(BenchmarkId::new("region", name), &(), |b, _| {
            b.iter(|| black_box(closest_point_on_triangle(v0, v1, v2, point)));
        });
    }

    group.finish();
}

/// Generate BVH primitives for testing.
fn generate_bvh_primitives(count: usize) -> Vec<BvhPrimitive> {
    let mut rng = rand::rng();
    (0..count)
        .map(|idx| {
            let base = Point3::new(
                rng.random_range(-10.0..10.0),
                rng.random_range(-10.0..10.0),
                rng.random_range(-10.0..10.0),
            );
            let v0 = base;
            let v1 = base + Vector3::new(rng.random_range(0.1..0.5), 0.0, 0.0);
            let v2 = base + Vector3::new(0.0, rng.random_range(0.1..0.5), 0.0);
            BvhPrimitive::from_triangle(v0, v1, v2, idx)
        })
        .collect()
}

/// Benchmark BVH construction.
fn bench_bvh_construction(c: &mut Criterion) {
    let mut group = c.benchmark_group("bvh_construction");

    for count in [100, 500, 1000, 5000] {
        let primitives = generate_bvh_primitives(count);

        group.throughput(Throughput::Elements(count as u64));
        group.bench_with_input(
            BenchmarkId::new("build", format!("{count}_primitives")),
            &primitives,
            |b, primitives| {
                b.iter(|| black_box(Bvh::build(primitives.clone())));
            },
        );
    }

    group.finish();
}

/// Benchmark BVH queries.
fn bench_bvh_query(c: &mut Criterion) {
    let mut group = c.benchmark_group("bvh_query");

    let primitives = generate_bvh_primitives(1000);
    let bvh = Bvh::build(primitives);

    let query_sizes = [
        ("small", Vector3::new(0.5, 0.5, 0.5)),
        ("medium", Vector3::new(2.0, 2.0, 2.0)),
        ("large", Vector3::new(5.0, 5.0, 5.0)),
    ];

    for (name, half_extents) in query_sizes {
        let query_aabb = Aabb::from_center(Point3::new(0.0, 0.0, 0.0), half_extents);

        group.bench_with_input(BenchmarkId::new("aabb", name), &query_aabb, |b, aabb| {
            b.iter(|| black_box(bvh.query(aabb)));
        });
    }

    group.bench_function("batch_100_queries", |b| {
        let mut rng = rand::rng();
        let queries: Vec<_> = (0..100)
            .map(|_| {
                Aabb::from_center(
                    Point3::new(
                        rng.random_range(-5.0..5.0),
                        rng.random_range(-5.0..5.0),
                        rng.random_range(-5.0..5.0),
                    ),
                    Vector3::new(1.0, 1.0, 1.0),
                )
            })
            .collect();

        b.iter(|| {
            let mut total = 0;
            for query in &queries {
                total += bvh.query(query).len();
            }
            black_box(total)
        });
    });

    group.finish();
}

criterion_group!(
    benches,
    bench_mujoco_contact_step,
    bench_closest_point_on_triangle,
    bench_bvh_construction,
    bench_bvh_query,
);
criterion_main!(benches);
