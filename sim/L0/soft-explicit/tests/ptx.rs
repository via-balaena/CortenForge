//! The shared math emits as PTX: every shared file passes the PTX backend's
//! front end, and the element's stress and forces inline into kernels with
//! every f32 operation rounded as the CPU rounds it. Running them against the
//! CPU needs NVIDIA's driver (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M5).

#![allow(clippy::unwrap_used)]

use sim_wgsl_gen::Source;
use sim_wgsl_gen::ptx::{Entry, Options, Shared, Value};

/// The shared sources, in translation order (`tests/freshness.rs`).
const SOURCES: [&str; 8] = [
    "src/shared/linalg.rs",
    "src/shared/material.rs",
    "src/shared/element.rs",
    "src/shared/anp.rs",
    "src/shared/integrate.rs",
    "src/shared/pose.rs",
    "src/shared/sdf.rs",
    "src/shared/contact.rs",
];

fn shared() -> Shared {
    let texts: Vec<String> = SOURCES
        .iter()
        .map(|s| std::fs::read_to_string(format!("{}/{s}", env!("CARGO_MANIFEST_DIR"))).unwrap())
        .collect();
    let sources: Vec<Source<'_>> = SOURCES
        .iter()
        .zip(&texts)
        .map(|(path, text)| Source { path, text })
        .collect();
    Shared::new(&sources).unwrap()
}

#[test]
fn the_element_inlines_into_a_kernel_rounded_as_the_cpu_rounds() {
    let shared = shared();
    for options in [
        Options::default(),
        Options {
            value_numbering: true,
            maxnreg: Some(40),
        },
    ] {
        let mut e = Entry::new(&shared, "forces", &["input", "material", "output"], options);
        let u = e.load("input", 23, 0, 12, true).unwrap();
        let inverse = e.load("input", 23, 12, 9, true).unwrap();
        let volume = e.load("input", 23, 21, 1, true).unwrap();
        let pressure = e.load("input", 23, 22, 1, true).unwrap();
        let leaves = e.load("material", 5, 0, 5, false).unwrap();
        let material = e.structure("Material", leaves).unwrap();
        let forces = e
            .call(
                "tet4_elastic_forces",
                vec![
                    Value::Array(u.clone()),
                    Value::Array(inverse.clone()),
                    volume[0].clone(),
                    material.clone(),
                    pressure[0].clone(),
                ],
            )
            .unwrap();
        // The stress at the element's own displacement gradient.
        let gradient = e
            .call(
                "tet4_displacement_gradient",
                vec![Value::Array(u), Value::Array(inverse)],
            )
            .unwrap();
        let stress = e.call("first_piola", vec![gradient, material]).unwrap();
        let mut leaves = forces.leaves();
        leaves.extend(stress.leaves());
        e.store("output", 21, &leaves).unwrap();
        let text = e.finish();
        for line in text.lines().map(str::trim) {
            let op = line.split_whitespace().next().unwrap_or("");
            assert!(!op.starts_with("fma") && !op.contains(".ftz") && !op.contains(".approx"), "{line}");
            if (op.starts_with("add.") || op.starts_with("sub.") || op.starts_with("mul."))
                && op.rsplit('.').next() == Some("f32")
            {
                assert!(op.contains(".rn."), "{line}");
            }
        }
    }
}
