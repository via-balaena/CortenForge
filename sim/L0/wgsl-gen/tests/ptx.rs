//! The PTX backend's text: what makes its f32 the CPU's bit for bit, and its
//! integers Rust's, checked without a GPU. Running the kernels against the
//! CPU needs NVIDIA's driver, and is the CUDA executor's test
//! (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M5); the spike ran it on the shared
//! math (`docs/SOFT_GPU_PTX_SPIKE_PLAN.md` §10d).

#![allow(clippy::unwrap_used, clippy::panic)]

use sim_wgsl_gen::ptx::{Entry, HEADER, Options, Shared, Value};
use sim_wgsl_gen::{Error, Source};

const SHARED: &str = r"
/// A parameter block.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Block {
    pub scale: R,
    pub offset: R,
}

/// A struct with an array and an integer field.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Layout {
    pub origin: [R; 3],
    pub cell: R,
    pub size: u32,
}

pub const TENTH: R = 0.1;
pub const BACK: i32 = -5;

fn twice(x: R) -> R {
    x + x
}

pub fn everything(a: R, b: R, block: Block) -> [R; 6] {
    let product = a * b + block.offset;
    let quotient = a / b;
    let root = (a * a).sqrt();
    let chosen = if a != b { twice(a) } else { -b };
    let clamped = a.clamp(0.0, 1.0);
    let repeated = a * b + block.offset;
    [product * TENTH, quotient, root, chosen, clamped, repeated * block.scale]
}

pub fn extremes(a: R, b: R) -> [R; 2] {
    [a.min(b), a.max(b)]
}

pub fn signed(x: R, w: i32) -> R {
    let n = 2;
    let m: i32 = n - 3;
    let a: i32 = 0 - 5;
    x + m as R + (a / 2) as R + (w - n) as R
}

pub fn integers(x: i32, u: u32, k: u32) -> [R; 4] {
    let bounded = x.max(0).clamp(-3, 7).abs();
    let small = u.min(8);
    let shifted = (u << k) >> 33;
    let back = x + -BACK;
    [bounded as R, small as R, shifted as R, back as R]
}

pub fn spot(layout: Layout) -> R {
    layout.origin[2] + layout.cell + layout.size as R
}

pub fn forever(x: R) -> R {
    if x > 1.0 { again(x - 1.0) } else { x }
}

pub fn again(x: R) -> R {
    forever(x)
}
";

fn shared() -> Shared {
    Shared::new(&[Source {
        path: "shared/test.rs",
        text: SHARED,
    }])
    .unwrap()
}

/// The kernel calling `everything` on each item's `(a, b)` and the block.
fn kernel(options: Options) -> String {
    let shared = shared();
    let mut e = Entry::new(&shared, "k", &["input", "block", "output"], options);
    let input = e.load("input", 2, 0, 2, true).unwrap();
    let leaves = e.load("block", 2, 0, 2, false).unwrap();
    let block = e.structure("Block", leaves).unwrap();
    let result = e
        .call(
            "everything",
            vec![input[0].clone(), input[1].clone(), block],
        )
        .unwrap();
    e.store("output", 6, &result.leaves()).unwrap();
    e.finish()
}

/// A kernel calling `name` on the loads `inputs` gives, storing its leaves.
fn call_kernel(name: &str, inputs: impl FnOnce(&mut Entry<'_>) -> Vec<Value>) -> String {
    let shared = shared();
    let mut e = Entry::new(&shared, "k", &["input", "output"], Options::default());
    let args = inputs(&mut e);
    let result = e.call(name, args).unwrap();
    let leaves = result.leaves();
    e.store("output", u32::try_from(leaves.len()).unwrap(), &leaves)
        .unwrap();
    e.finish()
}

fn instructions(text: &str) -> Vec<&str> {
    text.lines()
        .map(str::trim)
        .filter(|l| l.ends_with(';') && !l.starts_with(".reg"))
        .collect()
}

#[test]
fn every_f32_operation_is_rounded_as_the_cpu_rounds_it() {
    let text = kernel(Options::default());
    let ops = instructions(&text);
    for op in &ops {
        let name = op.split_whitespace().next().unwrap();
        // An add, sub or mul without `.rn` may be fused into an FMA by the JIT.
        if ["add", "sub", "mul"]
            .iter()
            .any(|o| name.starts_with(&format!("{o}.")))
            && name.rsplit('.').next() == Some("f32")
        {
            assert!(name.contains(".rn."), "unrounded: {op}");
        }
        assert!(!name.starts_with("fma"), "a fused multiply-add: {op}");
        assert!(!name.contains(".ftz"), "subnormals flushed: {op}");
        assert!(!name.contains(".approx"), "an approximation: {op}");
    }
    assert!(ops.iter().any(|o| o.starts_with("div.rn.f32")), "{text}");
    assert!(ops.iter().any(|o| o.starts_with("sqrt.rn.f32")), "{text}");
}

#[test]
fn literals_are_rusts_f32_values_exactly() {
    let text = kernel(Options::default());
    // 0.1 rounds to 0x3DCCCCCD at f32; 1.0 is 0x3F800000.
    assert!(text.contains("0f3DCCCCCD"), "{text}");
    assert!(text.contains("0f3F800000"), "{text}");
}

#[test]
fn rusts_not_equal_holds_for_nan_and_clamp_keeps_it() {
    let text = kernel(Options::default());
    assert!(text.contains("setp.neu.f32"), "{text}");
    // `clamp` is Rust's two comparisons and selects, in that order.
    let ops = instructions(&text);
    let at = ops
        .iter()
        .position(|o| o.starts_with("setp.lt.f32") && o.ends_with(", 0f00000000;"))
        .unwrap();
    assert!(
        ops[at + 1].starts_with("selp.f32"),
        "{:?}",
        &ops[at..at + 4]
    );
    assert!(
        ops[at + 2].starts_with("setp.gt.f32"),
        "{:?}",
        &ops[at..at + 4]
    );
    assert!(
        ops[at + 3].starts_with("selp.f32"),
        "{:?}",
        &ops[at..at + 4]
    );
}

#[test]
fn min_and_max_take_the_second_operand_unless_it_is_nan_as_x86_does() {
    let text = call_kernel("extremes", |e| e.load("input", 2, 0, 2, true).unwrap());
    let ops = instructions(&text);
    // Each: a strict comparison, a NaN test on the second operand, an `or`
    // and a select; never PTX's own `min.f32`, which orders −0 below +0.
    assert!(
        !ops.iter()
            .any(|o| o.starts_with("min.f32") || o.starts_with("max.f32")),
        "{text}"
    );
    assert_eq!(
        ops.iter().filter(|o| o.starts_with("setp.nan.f32")).count(),
        2,
        "{text}"
    );
    assert!(ops.iter().any(|o| o.starts_with("setp.lt.f32")), "{text}");
    assert!(ops.iter().any(|o| o.starts_with("setp.gt.f32")), "{text}");
}

#[test]
fn an_unsuffixed_integer_literal_is_an_i32_as_in_rust() {
    let text = call_kernel("signed", |e| {
        let mut args = e.load("input", 2, 0, 1, true).unwrap();
        args.extend(e.load_u32("input", 2, 1, 1, true).unwrap());
        args
    });
    // `n - 3` with `n = 2` folds to −1 as an i32, and `(0 - 5) / 2` to −2
    // (Rust divides toward zero): signed constants, converted signed. `w - n`
    // is a signed subtraction at run time. Never the unsigned forms. (The
    // subset refuses a cast of an unannotated literal `let`, so `m` is typed.)
    assert!(text.contains(", -1;"), "{text}");
    assert!(text.contains(", -2;"), "{text}");
    assert!(text.contains("sub.s32"), "{text}");
    assert!(text.contains("cvt.rn.f32.s32"), "{text}");
    for unsigned in ["sub.u32", "div.u32", "cvt.rn.f32.u32"] {
        assert!(!text.contains(unsigned), "{unsigned}: {text}");
    }
}

#[test]
fn integer_methods_shifts_and_negated_constants_are_rusts() {
    let text = call_kernel("integers", |e| {
        let mut args = e.load_u32("input", 3, 0, 3, true).unwrap();
        // `x` is an i32 parameter; the call relabels the loaded bits.
        args.truncate(3);
        args
    });
    let ops = instructions(&text);
    for want in [
        "max.s32", "min.s32", "abs.s32", "min.u32", "shl.b32", "shr.u32",
    ] {
        assert!(ops.iter().any(|o| o.starts_with(want)), "no {want}: {text}");
    }
    // The runtime shift amount is masked to five bits, and `>> 33` is `>> 1`.
    assert!(
        ops.iter()
            .any(|o| o.starts_with("and.b32") && o.ends_with(", 31;")),
        "{text}"
    );
    assert!(
        ops.iter()
            .any(|o| o.starts_with("shr.u32") && o.ends_with(", 1;")),
        "{text}"
    );
    // `-BACK`, with `BACK = -5`, is the literal 5, not `--5`.
    assert!(!text.contains("--"), "{text}");
}

#[test]
fn a_struct_is_built_from_its_fields_types() {
    let shared = shared();
    let mut e = Entry::new(&shared, "k", &["input", "output"], Options::default());
    let mut leaves = e.load("input", 5, 0, 4, true).unwrap();
    leaves.extend(e.load_u32("input", 5, 4, 1, true).unwrap());
    let layout = e.structure("Layout", leaves.clone()).unwrap();
    let Value::Struct(_, fields) = &layout else {
        panic!("{layout:?}")
    };
    assert!(
        matches!(&fields[0].1, Value::Array(items) if items.len() == 3),
        "{layout:?}"
    );
    assert!(matches!(&fields[2].1, Value::U(_)), "{layout:?}");
    let spot = e.call("spot", vec![layout]).unwrap();
    e.store("output", 1, &[spot]).unwrap();
    // A u32 field given an f32, and the wrong number of scalars, are refused.
    let mut wrong = leaves.clone();
    wrong[4] = leaves[0].clone();
    assert!(matches!(
        e.structure("Layout", wrong),
        Err(Error::Ptx { .. })
    ));
    assert!(matches!(
        e.structure("Layout", leaves[..4].to_vec()),
        Err(Error::Ptx { .. })
    ));
    let mut more = leaves.clone();
    more.push(leaves[0].clone());
    assert!(matches!(
        e.structure("Layout", more),
        Err(Error::Ptx { .. })
    ));
}

#[test]
fn recursion_is_an_error_not_a_stack_overflow() {
    let shared = shared();
    let mut e = Entry::new(&shared, "k", &["input"], Options::default());
    let x = e.load("input", 1, 0, 1, true).unwrap();
    let Err(Error::Ptx { message }) = e.call("forever", x) else {
        panic!("recursion was inlined")
    };
    assert!(message.contains("forever → again"), "{message}");
}

#[test]
fn a_load_or_store_past_its_record_is_an_error() {
    let shared = shared();
    let mut e = Entry::new(&shared, "k", &["input", "output"], Options::default());
    assert!(matches!(
        e.load("input", 2, 1, 2, true),
        Err(Error::Ptx { .. })
    ));
    assert!(matches!(
        e.load_u32("input", 3, 4, 0, true),
        Err(Error::Ptx { .. })
    ));
    let x = e.load("input", 2, 0, 2, true).unwrap();
    assert!(matches!(e.store("output", 1, &x), Err(Error::Ptx { .. })));
}

#[test]
fn value_numbering_emits_a_repeated_expression_once() {
    let plain = kernel(Options::default());
    let numbered = kernel(Options {
        value_numbering: true,
        ..Options::default()
    });
    let count = |text: &str, prefix: &str| {
        instructions(text)
            .iter()
            .filter(|o| o.starts_with(prefix))
            .count()
    };
    // `a * b + block.offset` is written twice.
    assert_eq!(
        count(&plain, "mul.rn.f32"),
        count(&numbered, "mul.rn.f32") + 1
    );
    assert!(instructions(&numbered).len() < instructions(&plain).len());
}

#[test]
fn a_register_cap_is_a_directive_on_the_entry() {
    let text = kernel(Options {
        maxnreg: Some(40),
        ..Options::default()
    });
    assert!(text.contains(") .maxnreg 40\n{"), "{text}");
    assert!(!kernel(Options::default()).contains(".maxnreg"));
}

#[test]
fn an_entry_guards_its_index_and_stores_each_leaf() {
    let text = kernel(Options::default());
    assert!(text.starts_with(".visible .entry k("), "{text}");
    assert!(text.contains("\t.param .u64 k_p_input,\n"), "{text}");
    assert!(text.contains("\t.param .u32 k_n\n"), "{text}");
    assert!(text.contains("bra $L_k_done;"), "{text}");
    assert_eq!(text.matches("st.global.f32").count(), 6, "{text}");
    assert!(HEADER.contains(".target sm_89"));
}

#[test]
fn a_pointer_named_n_does_not_clash_with_the_count() {
    let shared = shared();
    let text = Entry::new(&shared, "k", &["n"], Options::default()).finish();
    assert!(text.contains(".param .u64 k_p_n,\n"), "{text}");
    assert!(text.contains(".param .u32 k_n\n"), "{text}");
}

#[test]
fn a_call_to_nothing_is_an_error() {
    let shared = shared();
    let mut e = Entry::new(&shared, "k", &["input"], Options::default());
    let x = e.load("input", 1, 0, 1, true).unwrap();
    assert!(matches!(e.call("missing", x), Err(Error::Ptx { .. })));
    assert!(matches!(e.call("twice", vec![]), Err(Error::Ptx { .. })));
    assert!(matches!(
        e.store("input", 1, &[Value::B("%p1".into())]),
        Err(Error::Ptx { .. })
    ));
}

#[test]
fn the_subset_is_checked_before_anything_is_emitted() {
    let refused = Shared::new(&[Source {
        path: "shared/test.rs",
        text: "fn f(a: R) -> R {\n    a.ln()\n}",
    }]);
    assert!(matches!(refused, Err(Error::Refused { line: 2, .. })));
}
