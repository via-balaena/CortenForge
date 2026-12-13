//! The kernel dialect (`docs/SOFT_CUDA_EXECUTOR_PLAN.md` §3, M3): what a
//! kernel file may hold beyond the shared subset, what it refuses, and the
//! PTX a kernel becomes, checked without a GPU. Running kernels against the
//! CPU is the CUDA executor's test.

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_wgsl_gen::ptx::{Options, Param, Shared, kernel};
use sim_wgsl_gen::{Error, Source};

const SHARED: &str = "
pub fn twice(x: R) -> R {
    x + x
}
";

const KERNELS: &str = "
/// Each node's sum over its incidence list, in order.
pub fn gather(a: u32, offsets: &[u32], entries: &[u32], values: &[R]) -> R {
    let mut sum: R = 0.0;
    for slot in offsets[a as usize]..offsets[(a + 1) as usize] {
        sum += values[entries[slot as usize] as usize];
    }
    twice(sum)
}

/// Eight values gathered by unrolled loops into a scratch array.
pub fn table(i: u32, grid: &[R]) -> [R; 8] {
    let mut values: [R; 8] = [0.0; 8];
    for k in 0..2 {
        for j in 0..4 {
            values[k * 4 + j] = grid[(i * 8 + (k * 4 + j) as u32) as usize];
        }
    }
    values
}

/// A branch that assigns one binding either way.
pub fn choose(i: u32, xs: &[R], scale: R) -> R {
    let mut best: R = xs[i as usize];
    if best < 0.0 {
        best = -best;
    } else {
        best *= scale;
    }
    best
}
";

fn shared() -> Shared {
    Shared::with_kernels(
        &[Source {
            path: "shared/test.rs",
            text: SHARED,
        }],
        &[Source {
            path: "kernels/test.rs",
            text: KERNELS,
        }],
    )
    .unwrap()
}

fn refused(kernel_text: &str) -> (usize, String) {
    match Shared::with_kernels(
        &[Source {
            path: "shared/test.rs",
            text: SHARED,
        }],
        &[Source {
            path: "kernels/test.rs",
            text: kernel_text,
        }],
    ) {
        Err(Error::Refused { line, message, .. }) => (line, message),
        Err(other) => panic!("expected a refusal, got {other:?}"),
        Ok(_) => panic!("expected a refusal of {kernel_text:?}"),
    }
}

fn instructions(text: &str) -> Vec<&str> {
    text.lines()
        .map(str::trim)
        .filter(|l| l.ends_with(';') && !l.starts_with(".reg"))
        .collect()
}

#[test]
fn a_gather_is_a_loop_over_the_incidence_list() {
    let shared = shared();
    let k = kernel(&shared, "gather", Options::default()).unwrap();
    assert_eq!(
        k.params,
        vec![
            Param::Pointer("offsets".into()),
            Param::Pointer("entries".into()),
            Param::Pointer("values".into()),
            Param::Pointer("out".into()),
            Param::Count,
        ]
    );
    assert_eq!(k.output_words, 1);
    let text = &k.text;
    // A loop: its top, its test, its counter's step and its jump back.
    assert!(text.contains("$L_gather_top"), "{text}");
    assert!(text.contains("bra $L_gather_done"), "{text}");
    let ops = instructions(text);
    assert!(
        ops.iter()
            .any(|o| o.starts_with("add.u32") && o.ends_with(", 1;")),
        "{text}"
    );
    // The sum lives in one register the loop moves each new sum into.
    assert!(ops.iter().any(|o| o.starts_with("mov.f32")), "{text}");
    assert!(ops.iter().any(|o| o.starts_with("ld.global.u32")), "{text}");
    assert!(ops.iter().any(|o| o.starts_with("ld.global.f32")), "{text}");
    assert!(text.contains("st.global.f32"), "{text}");
}

#[test]
fn value_numbering_reuses_nothing_across_a_loops_iterations() {
    let shared = shared();
    let text = kernel(
        &shared,
        "gather",
        Options {
            value_numbering: true,
            maxnreg: None,
        },
    )
    .unwrap()
    .text;
    // The sum's add must be inside the loop, between its top and its jump back.
    let top = text.find("$L_gather_top").unwrap();
    let back = text.rfind("bra $L_gather_top").unwrap();
    let add = text.find("add.rn.f32").unwrap();
    assert!(top < add && add < back, "{text}");
}

#[test]
fn unrolled_loops_make_indices_literals_and_no_branch() {
    let shared = shared();
    let k = kernel(&shared, "table", Options::default()).unwrap();
    assert_eq!(k.output_words, 8);
    let ops = instructions(&k.text);
    assert_eq!(
        ops.iter()
            .filter(|o| o.starts_with("ld.global.f32"))
            .count(),
        8,
        "{}",
        k.text
    );
    // The only branch is the entry's guard.
    assert_eq!(
        ops.iter().filter(|o| o.contains("bra ")).count(),
        1,
        "{}",
        k.text
    );
}

#[test]
fn a_statement_if_branches_and_moves_into_its_binding() {
    let shared = shared();
    let k = kernel(&shared, "choose", Options::default()).unwrap();
    assert_eq!(
        k.params,
        vec![
            Param::Pointer("xs".into()),
            Param::F32("scale".into()),
            Param::Pointer("out".into()),
            Param::Count,
        ]
    );
    let text = &k.text;
    assert!(text.contains("bra $L_choose_else"), "{text}");
    assert!(text.contains("$L_choose_endif"), "{text}");
    let ops = instructions(text);
    // One move to pin the binding, and one in each arm.
    assert!(
        ops.iter().filter(|o| o.starts_with("mov.f32")).count() >= 3,
        "{text}"
    );
}

#[test]
fn the_dialect_refuses_what_it_cannot_make_one_meaning_of() {
    for (source, expected, line) in [
        (
            "pub fn f(i: u32, xs: &[R]) -> R {\n    let s: R = 0.0;\n    s = xs[i as usize];\n    s\n}",
            "is not `let mut`",
            3,
        ),
        (
            "pub fn f(i: u32, xs: &[R]) -> R {\n    xs[i]\n}",
            "`index as usize`",
            2,
        ),
        (
            "pub fn f(i: u32, a: [R; 4]) -> R {\n    a[i as usize]\n}",
            "constant once the loops are unrolled",
            2,
        ),
        (
            "pub fn f(i: u32, xs: &mut [R]) -> R {\n    xs[i as usize]\n}",
            "read-only",
            1,
        ),
        (
            "pub fn f(i: u32, x: R) -> R {\n    let mut s: R = 0.0;\n    for k in 0.0..x {\n        s += x;\n    }\n    s\n}",
            "loop's bounds",
            3,
        ),
        (
            "pub fn f(i: u32) -> R {\n    let mut s: R = 0.0;\n    for k in 0..5000 {\n        s += 1.0;\n    }\n    s\n}",
            "at most 4096",
            3,
        ),
        (
            "pub fn f(i: u32) -> R {\n    let mut s: R = 0.0;\n    for k in 0..4 {\n        s += 1.0;\n    }\n}",
            "must end in an expression",
            3,
        ),
        // Both arms of an `if` expression run on the GPU: a read in one is refused.
        (
            "pub fn f(i: u32, xs: &[R], n: u32) -> R {\n    if i < n { xs[i as usize] } else { 0.0 }\n}",
            "runs both as one select",
            2,
        ),
        (
            "pub fn g(xs: &[R]) -> R {\n    0.0\n}\npub fn f(i: u32, xs: &[R]) -> R {\n    if i > 0 { g(xs) } else { 0.0 }\n}",
            "runs both as one select",
            5,
        ),
    ] {
        let (at, message) = refused(source);
        assert!(message.contains(expected), "for {source:?}: {message}");
        assert_eq!(at, line, "for {source:?}: {message}");
    }
}

#[test]
fn shared_math_keeps_the_subset() {
    // In a shared file, a slice parameter and mutation are still refused.
    let slice = Shared::new(&[Source {
        path: "shared/test.rs",
        text: "pub fn f(xs: &[R]) -> R {\n    0.0\n}",
    }]);
    assert!(
        matches!(slice, Err(Error::Refused { line: 1, .. })),
        "{:?}",
        slice.err()
    );
    let mutation = Shared::new(&[Source {
        path: "shared/test.rs",
        text: "pub fn f(x: R) -> R {\n    let mut y = x;\n    y\n}",
    }]);
    assert!(
        matches!(mutation, Err(Error::Refused { line: 2, .. })),
        "{:?}",
        mutation.err()
    );
}
