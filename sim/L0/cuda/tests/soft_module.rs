//! The committed generated kernels (`src/soft/explicit.ptx.txt`) must be what
//! `sim-wgsl-gen` emits now from `sim-soft-explicit`'s shared math and
//! per-item kernels: a change to either reaches the CUDA executor, or this
//! fails, naming the command that regenerates them.
//!
//! No device needed: this compares text.

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_cuda::soft::{GENERATED, GENERATED_KERNELS};
use sim_wgsl_gen::Source;
use sim_wgsl_gen::ptx::{self, Options, Shared};

/// `sim-soft-explicit`'s shared sources, in translation order (its
/// `tests/freshness.rs`), then its kernel file.
const SHARED: [&str; 8] = [
    "src/shared/linalg.rs",
    "src/shared/material.rs",
    "src/shared/element.rs",
    "src/shared/anp.rs",
    "src/shared/integrate.rs",
    "src/shared/pose.rs",
    "src/shared/sdf.rs",
    "src/shared/contact.rs",
];
const KERNELS: &str = "src/kernels/explicit.rs";

/// The environment variable that has the test write the module.
const WRITE: &str = "CF_WRITE_SOFT_PTX";

fn soft_explicit(relative: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../soft-explicit/{relative}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

/// The module the generator emits now: its header, then each kernel's entry
/// in [`GENERATED_KERNELS`]'s order, plain (no value numbering, no register
/// cap).
fn generated() -> String {
    let texts: Vec<String> = SHARED
        .iter()
        .chain(&[KERNELS])
        .map(|path| soft_explicit(path))
        .collect();
    let sources: Vec<Source<'_>> = SHARED
        .iter()
        .chain(&[KERNELS])
        .zip(&texts)
        .map(|(path, text)| Source { path, text })
        .collect();
    let (shared, kernels) = sources.split_at(SHARED.len());
    let all = Shared::with_kernels(shared, kernels).unwrap_or_else(|e| panic!("{e}"));
    let mut module = String::from(ptx::HEADER);
    for name in GENERATED_KERNELS {
        let kernel =
            ptx::kernel(&all, name, Options::default()).unwrap_or_else(|e| panic!("{name}: {e}"));
        module.push('\n');
        module.push_str(&kernel.text);
    }
    module
}

#[test]
fn the_committed_kernels_are_what_the_generator_emits() {
    let generated = generated();
    let Some(difference) = sim_wgsl_gen::first_difference(GENERATED, &generated) else {
        return;
    };
    let path = format!("{}/src/soft/explicit.ptx.txt", env!("CARGO_MANIFEST_DIR"));
    if std::env::var(WRITE).is_ok_and(|v| v == "1") {
        std::fs::write(&path, &generated).unwrap();
        println!("wrote {path}; build again to embed it");
        return;
    }
    panic!(
        "sim/L0/cuda/src/soft/explicit.ptx.txt is stale ({difference}).\n\
         Regenerate it from the workspace root:\n    {WRITE}=1 cargo test -p sim-cuda --test soft_module"
    );
}

#[test]
fn every_kernel_the_executor_launches_is_generated_or_written_by_hand() {
    let module = sim_cuda::soft::module_text();
    let entries: Vec<&str> = module
        .lines()
        .filter_map(|line| line.strip_prefix(".visible .entry "))
        .map(|rest| rest.trim_end_matches('('))
        .collect();
    assert_eq!(&entries[..GENERATED_KERNELS.len()], &GENERATED_KERNELS[..]);
    assert_eq!(
        &entries[GENERATED_KERNELS.len()..],
        &[
            "step_values",
            "copy_words",
            "count_flags",
            "accumulate_words",
            "largest_partials",
            "estimate_set",
            "estimate_begin",
            "estimate_end",
            "contact_partials",
            "contact_row",
            "terms_partials",
            "terms_row"
        ]
    );
    assert!(module.starts_with(ptx::HEADER));
    assert_eq!(module.matches(".version").count(), 1);
}
