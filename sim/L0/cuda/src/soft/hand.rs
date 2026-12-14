//! The executor's hand-written kernels (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`,
//! decision 1): the work the kernel dialect has no words for. That is f64
//! sums, shared-memory trees, warp votes and atomics, and the copies between
//! a kernel's record and the arrays the next kernel reads.
//!
//! Each one mirrors a line of the CPU executor (`sim-soft-explicit`,
//! `src/cpu/executor.rs`) operation for operation, so it computes the CPU's
//! bits:
//!
//! - `f64` arithmetic is `add.rn`, `sub.rn` and `mul.rn`, never fused, in the
//!   CPU's order; `f32` becomes `f64` exactly (`cvt.f64.f32`).
//! - Counts are integers, added in any order.
//! - The largest magnitude is a `max` over values that are not `NaN` and not
//!   below `+0`, which any order gives exactly.
//! - The step's contact sums are `sim_soft_explicit::reduce::tree_sum`'s
//!   tree, which the CPU sums in too.
//!
//! The step's values sit in one buffer of [`VALUES_BYTES`]: the kernels'
//! `StepValues` record in its first 64 bytes, then the obstacle's origin,
//! move and turn over the step, each three `f64`s.

/// Bytes of the step's values: 16 `f32`s, then 9 `f64`s.
pub const VALUES_BYTES: usize = 16 * 4 + 9 * 8;

/// Byte offsets in the step's values of the obstacle's body origin at the
/// step's start, its move over the step, and its turn's rotation vector.
const ORIGIN: usize = 64;
const MOVED: usize = 88;
const TURN: usize = 112;

/// Items a block of a tree covers, and lanes in the last level.
pub const TREE: u32 = 256;

/// Words of a contact sum's item: the force, its moment, the normal force.
pub const CONTACT_TERMS: u32 = 7;

/// PTX built in parts, joined once.
#[derive(Default)]
struct Text(Vec<String>);

impl Text {
    fn add(&mut self, part: impl Into<String>) {
        self.0.push(part.into());
    }

    fn finish(self) -> String {
        self.0.concat()
    }
}

/// The hand-written kernels' PTX, entries only: it follows the generated
/// module, whose header it shares.
#[must_use]
pub fn text() -> String {
    let mut ptx = Text::default();
    ptx.add(step_values());
    for entry in [
        COPY_WORDS,
        COUNT_FLAGS,
        ACCUMULATE_WORDS,
        LARGEST_PARTIALS,
        ESTIMATE_SET,
        ESTIMATE_BEGIN,
        ESTIMATE_END,
    ] {
        ptx.add(entry);
    }
    ptx.add(contact_partials());
    ptx.add(contact_row());
    ptx.add(terms_partials());
    ptx.add(terms_row());
    ptx.finish()
}

/// `step_values`: one thread writes its parameters into the step's values,
/// 16 `f32`s then 9 `f64`s, bit for bit.
fn step_values() -> String {
    let mut params = vec!["\t.param .u64 step_values_out".to_string()];
    params.extend((0..16).map(|k| format!("\t.param .f32 step_values_f{k}")));
    params.extend((0..9).map(|k| format!("\t.param .f64 step_values_d{k}")));
    let mut body = Text::default();
    body.add(
        "\t.reg .b32 %r<2>;\n\t.reg .b64 %rd<4>;\n\
         \tld.param.u64 %rd1, [step_values_out];\n\
         \tcvta.to.global.u64 %rd2, %rd1;\n",
    );
    for k in 0..16 {
        body.add(format!(
            "\tld.param.b32 %r1, [step_values_f{k}];\n\tst.global.b32 [%rd2+{}], %r1;\n",
            4 * k
        ));
    }
    for k in 0..9 {
        body.add(format!(
            "\tld.param.b64 %rd3, [step_values_d{k}];\n\tst.global.b64 [%rd2+{}], %rd3;\n",
            64 + 8 * k
        ));
    }
    format!(
        ".visible .entry step_values(\n{}\n)\n{{\n{}\tret;\n}}\n",
        params.join(",\n"),
        body.finish()
    )
}

/// The thread's item, `%r4`, from `%r1`–`%r3`; and `%r5`, the count `n`.
const ITEM: &str = "\tmov.u32 %r1, %ctaid.x;\n\
                    \tmov.u32 %r2, %ntid.x;\n\
                    \tmov.u32 %r3, %tid.x;\n\
                    \tmad.lo.u32 %r4, %r1, %r2, %r3;\n";

/// `copy_words`: for each item below `n`, `words` 4-byte words from word
/// `src_first` of its record of `src_stride` words, to its record of
/// `dst_stride` words, unless the `u32` at `guard` is 0. A kernel's record
/// becomes the arrays the next one reads; the guard lets a stopped power
/// iteration leave what it has kept alone.
const COPY_WORDS: &str = "\
.visible .entry copy_words(
\t.param .u64 copy_words_src,
\t.param .u64 copy_words_dst,
\t.param .u64 copy_words_guard,
\t.param .u32 copy_words_src_stride,
\t.param .u32 copy_words_src_first,
\t.param .u32 copy_words_dst_stride,
\t.param .u32 copy_words_words,
\t.param .u32 copy_words_n
)
{
\t.reg .pred %p<3>;
\t.reg .b32 %r<12>;
\t.reg .b64 %rd<8>;
\tmov.u32 %r1, %ctaid.x;
\tmov.u32 %r2, %ntid.x;
\tmov.u32 %r3, %tid.x;
\tmad.lo.u32 %r4, %r1, %r2, %r3;
\tld.param.u32 %r5, [copy_words_n];
\tsetp.ge.u32 %p1, %r4, %r5;
\t@%p1 bra $L_copy_words_done;
\tld.param.u64 %rd6, [copy_words_guard];
\tcvta.to.global.u64 %rd6, %rd6;
\tld.global.u32 %r11, [%rd6];
\tsetp.eq.u32 %p1, %r11, 0;
\t@%p1 bra $L_copy_words_done;
\tld.param.u64 %rd1, [copy_words_src];
\tcvta.to.global.u64 %rd1, %rd1;
\tld.param.u64 %rd2, [copy_words_dst];
\tcvta.to.global.u64 %rd2, %rd2;
\tld.param.u32 %r6, [copy_words_src_stride];
\tld.param.u32 %r7, [copy_words_src_first];
\tld.param.u32 %r8, [copy_words_dst_stride];
\tld.param.u32 %r9, [copy_words_words];
\tmul.wide.u32 %rd3, %r4, %r6;
\tcvt.u64.u32 %rd4, %r7;
\tadd.s64 %rd3, %rd3, %rd4;
\tshl.b64 %rd3, %rd3, 2;
\tadd.s64 %rd3, %rd1, %rd3;
\tmul.wide.u32 %rd5, %r4, %r8;
\tshl.b64 %rd5, %rd5, 2;
\tadd.s64 %rd5, %rd2, %rd5;
\tmov.u32 %r10, 0;
$L_copy_words_next:
\tsetp.ge.u32 %p2, %r10, %r9;
\t@%p2 bra $L_copy_words_done;
\tld.global.b32 %r11, [%rd3];
\tst.global.b32 [%rd5], %r11;
\tadd.s64 %rd3, %rd3, 4;
\tadd.s64 %rd5, %rd5, 4;
\tadd.u32 %r10, %r10, 1;
\tbra $L_copy_words_next;
$L_copy_words_done:
\tret;
}
";

/// `count_flags`: the flags (`u32`s, 0 or 1) of the items below `n` added to
/// the `u64` at `counter`, a warp's at once.
const COUNT_FLAGS: &str = "\
.visible .entry count_flags(
\t.param .u64 count_flags_flags,
\t.param .u64 count_flags_counter,
\t.param .u32 count_flags_n
)
{
\t.reg .pred %p<4>;
\t.reg .b32 %r<10>;
\t.reg .b64 %rd<5>;
\tmov.u32 %r1, %ctaid.x;
\tmov.u32 %r2, %ntid.x;
\tmov.u32 %r3, %tid.x;
\tmad.lo.u32 %r4, %r1, %r2, %r3;
\tld.param.u32 %r5, [count_flags_n];
\tmov.u32 %r6, 0;
\tsetp.ge.u32 %p1, %r4, %r5;
\t@%p1 bra $L_count_flags_vote;
\tld.param.u64 %rd1, [count_flags_flags];
\tcvta.to.global.u64 %rd1, %rd1;
\tmul.wide.u32 %rd2, %r4, 4;
\tadd.s64 %rd2, %rd1, %rd2;
\tld.global.u32 %r6, [%rd2];
$L_count_flags_vote:
\tsetp.ne.u32 %p2, %r6, 0;
\tvote.sync.ballot.b32 %r7, %p2, 0xffffffff;
\tpopc.b32 %r8, %r7;
\tand.b32 %r9, %r3, 31;
\tsetp.eq.u32 %p3, %r9, 0;
\tsetp.ne.and.u32 %p3, %r8, 0, %p3;
\t@!%p3 bra $L_count_flags_done;
\tld.param.u64 %rd3, [count_flags_counter];
\tcvta.to.global.u64 %rd3, %rd3;
\tcvt.u64.u32 %rd4, %r8;
\tred.global.add.u64 [%rd3], %rd4;
$L_count_flags_done:
\tret;
}
";

/// `accumulate_words`: for each item below `n`, `words` `f32`s from word
/// `src_first` of its record of `src_stride` words, each widened to `f64`
/// and added to (or, `subtract` nonzero, taken from) its own `f64` in
/// `sums`, `words` of them an item.
const ACCUMULATE_WORDS: &str = "\
.visible .entry accumulate_words(
\t.param .u64 accumulate_words_src,
\t.param .u64 accumulate_words_sums,
\t.param .u32 accumulate_words_src_stride,
\t.param .u32 accumulate_words_src_first,
\t.param .u32 accumulate_words_words,
\t.param .u32 accumulate_words_subtract,
\t.param .u32 accumulate_words_n
)
{
\t.reg .pred %p<4>;
\t.reg .b32 %r<12>;
\t.reg .f32 %f<2>;
\t.reg .f64 %fd<4>;
\t.reg .b64 %rd<7>;
\tmov.u32 %r1, %ctaid.x;
\tmov.u32 %r2, %ntid.x;
\tmov.u32 %r3, %tid.x;
\tmad.lo.u32 %r4, %r1, %r2, %r3;
\tld.param.u32 %r5, [accumulate_words_n];
\tsetp.ge.u32 %p1, %r4, %r5;
\t@%p1 bra $L_accumulate_words_done;
\tld.param.u64 %rd1, [accumulate_words_src];
\tcvta.to.global.u64 %rd1, %rd1;
\tld.param.u64 %rd2, [accumulate_words_sums];
\tcvta.to.global.u64 %rd2, %rd2;
\tld.param.u32 %r6, [accumulate_words_src_stride];
\tld.param.u32 %r7, [accumulate_words_src_first];
\tld.param.u32 %r8, [accumulate_words_words];
\tld.param.u32 %r9, [accumulate_words_subtract];
\tsetp.ne.u32 %p3, %r9, 0;
\tmul.wide.u32 %rd3, %r4, %r6;
\tcvt.u64.u32 %rd4, %r7;
\tadd.s64 %rd3, %rd3, %rd4;
\tshl.b64 %rd3, %rd3, 2;
\tadd.s64 %rd3, %rd1, %rd3;
\tmul.wide.u32 %rd5, %r4, %r8;
\tshl.b64 %rd5, %rd5, 3;
\tadd.s64 %rd5, %rd2, %rd5;
\tmov.u32 %r10, 0;
$L_accumulate_words_next:
\tsetp.ge.u32 %p2, %r10, %r8;
\t@%p2 bra $L_accumulate_words_done;
\tld.global.f32 %f1, [%rd3];
\tcvt.f64.f32 %fd1, %f1;
\tld.global.f64 %fd2, [%rd5];
\t@%p3 sub.rn.f64 %fd3, %fd2, %fd1;
\t@!%p3 add.rn.f64 %fd3, %fd2, %fd1;
\tst.global.f64 [%rd5], %fd3;
\tadd.s64 %rd3, %rd3, 4;
\tadd.s64 %rd5, %rd5, 8;
\tadd.u32 %r10, %r10, 1;
\tbra $L_accumulate_words_next;
$L_accumulate_words_done:
\tret;
}
";

/// `largest_partials`: for each block of 256 `f32`s below `n`, the largest
/// of `max(0, |x|)` over them, by a fixed tree, at `partials[block]`. A
/// lane past `n` holds 0. Launched 256 threads a block.
const LARGEST_PARTIALS: &str = "\
.visible .entry largest_partials(
\t.param .u64 largest_partials_values,
\t.param .u64 largest_partials_partials,
\t.param .u32 largest_partials_n
)
{
\t.reg .pred %p<4>;
\t.reg .b32 %r<12>;
\t.reg .f32 %f<4>;
\t.reg .b64 %rd<4>;
\t.shared .align 4 .f32 largest_tree[256];
\tmov.u32 %r1, %ctaid.x;
\tmov.u32 %r2, %ntid.x;
\tmov.u32 %r3, %tid.x;
\tmad.lo.u32 %r4, %r1, %r2, %r3;
\tld.param.u32 %r5, [largest_partials_n];
\tmov.f32 %f1, 0f00000000;
\tsetp.ge.u32 %p1, %r4, %r5;
\t@%p1 bra $L_largest_partials_store;
\tld.param.u64 %rd1, [largest_partials_values];
\tcvta.to.global.u64 %rd1, %rd1;
\tmul.wide.u32 %rd2, %r4, 4;
\tadd.s64 %rd2, %rd1, %rd2;
\tld.global.f32 %f2, [%rd2];
\tabs.f32 %f2, %f2;
\tmax.f32 %f1, %f1, %f2;
$L_largest_partials_store:
\tmov.u32 %r6, largest_tree;
\tshl.b32 %r7, %r3, 2;
\tadd.u32 %r8, %r6, %r7;
\tst.shared.f32 [%r8], %f1;
\tbar.sync 0;
\tmov.u32 %r9, 128;
$L_largest_partials_level:
\tsetp.ge.u32 %p2, %r3, %r9;
\t@%p2 bra $L_largest_partials_wait;
\tshl.b32 %r10, %r9, 2;
\tadd.u32 %r11, %r8, %r10;
\tld.shared.f32 %f2, [%r8];
\tld.shared.f32 %f3, [%r11];
\tmax.f32 %f2, %f2, %f3;
\tst.shared.f32 [%r8], %f2;
$L_largest_partials_wait:
\tbar.sync 0;
\tshr.u32 %r9, %r9, 1;
\tsetp.ne.u32 %p3, %r9, 0;
\t@%p3 bra $L_largest_partials_level;
\tsetp.ne.u32 %p2, %r3, 0;
\t@%p2 bra $L_largest_partials_done;
\tld.shared.f32 %f2, [%r6];
\tld.param.u64 %rd1, [largest_partials_partials];
\tcvta.to.global.u64 %rd1, %rd1;
\tmul.wide.u32 %rd3, %r1, 4;
\tadd.s64 %rd3, %rd1, %rd3;
\tst.global.f32 [%rd3], %f2;
$L_largest_partials_done:
\tret;
}
";

/// Words of the power iteration's values: `EstimateValues` (the scale, its
/// negative inverse, the viscous weight, the factor), then the perturbation,
/// all `f32`.
pub const ESTIMATE_VALUES: usize = 5;

/// Words of the power iteration's flags, `u32`s: whether it is running (a
/// copy's guard), and whether any iteration took the quotient.
pub const ESTIMATE_FLAGS: usize = 2;

/// `estimate_set`: one thread. An estimate's start: the viscous weight and
/// the perturbation written, the scale, its inverse and the factor zeroed,
/// running set and no quotient taken.
const ESTIMATE_SET: &str = "\
.visible .entry estimate_set(
\t.param .u64 estimate_set_values,
\t.param .u64 estimate_set_flags,
\t.param .f32 estimate_set_perturbation,
\t.param .f32 estimate_set_weight
)
{
\t.reg .b32 %r<3>;
\t.reg .f32 %f<3>;
\t.reg .b64 %rd<3>;
\tld.param.u64 %rd1, [estimate_set_values];
\tcvta.to.global.u64 %rd1, %rd1;
\tld.param.u64 %rd2, [estimate_set_flags];
\tcvta.to.global.u64 %rd2, %rd2;
\tld.param.f32 %f1, [estimate_set_perturbation];
\tld.param.f32 %f2, [estimate_set_weight];
\tmov.u32 %r1, 0;
\tmov.u32 %r2, 1;
\tst.global.u32 [%rd1], %r1;
\tst.global.u32 [%rd1+4], %r1;
\tst.global.f32 [%rd1+8], %f2;
\tst.global.u32 [%rd1+12], %r1;
\tst.global.f32 [%rd1+16], %f1;
\tst.global.u32 [%rd2], %r2;
\tst.global.u32 [%rd2+4], %r1;
\tret;
}
";

/// `estimate_begin`: one thread. An iteration's start, as the CPU executor
/// begins it: `largest`, the largest of the `blocks` partials of the
/// iterate's magnitudes, folded from 0. At 0 the iteration stops; else the
/// scale is the perturbation over it, and its negative inverse `−1 / scale`,
/// each one `div.rn.f32` as the CPU divides, and the quotient is taken. A
/// stopped iteration does nothing.
const ESTIMATE_BEGIN: &str = "\
.visible .entry estimate_begin(
\t.param .u64 estimate_begin_values,
\t.param .u64 estimate_begin_flags,
\t.param .u64 estimate_begin_partials,
\t.param .u32 estimate_begin_blocks
)
{
\t.reg .pred %p<4>;
\t.reg .b32 %r<6>;
\t.reg .f32 %f<8>;
\t.reg .b64 %rd<6>;
\tld.param.u64 %rd1, [estimate_begin_values];
\tcvta.to.global.u64 %rd1, %rd1;
\tld.param.u64 %rd5, [estimate_begin_flags];
\tcvta.to.global.u64 %rd5, %rd5;
\tld.global.u32 %r1, [%rd5];
\tsetp.eq.u32 %p1, %r1, 0;
\t@%p1 bra $L_estimate_begin_done;
\tld.param.u64 %rd2, [estimate_begin_partials];
\tcvta.to.global.u64 %rd2, %rd2;
\tld.param.u32 %r2, [estimate_begin_blocks];
\tmov.f32 %f1, 0f00000000;
\tmov.u32 %r3, 0;
$L_estimate_begin_next:
\tsetp.ge.u32 %p2, %r3, %r2;
\t@%p2 bra $L_estimate_begin_folded;
\tmul.wide.u32 %rd3, %r3, 4;
\tadd.s64 %rd4, %rd2, %rd3;
\tld.global.f32 %f2, [%rd4];
\tmax.f32 %f1, %f1, %f2;
\tadd.u32 %r3, %r3, 1;
\tbra $L_estimate_begin_next;
$L_estimate_begin_folded:
\tsetp.eq.f32 %p3, %f1, 0f00000000;
\t@!%p3 bra $L_estimate_begin_scale;
\tmov.u32 %r4, 0;
\tst.global.u32 [%rd5], %r4;
\tbra $L_estimate_begin_done;
$L_estimate_begin_scale:
\tld.global.f32 %f3, [%rd1+16];
\tdiv.rn.f32 %f4, %f3, %f1;
\tmov.f32 %f6, 0fBF800000;
\tdiv.rn.f32 %f5, %f6, %f4;
\tst.global.f32 [%rd1], %f4;
\tst.global.f32 [%rd1+4], %f5;
\tmov.u32 %r5, 1;
\tst.global.u32 [%rd5+4], %r5;
$L_estimate_begin_done:
\tret;
}
";

/// `estimate_end`: one thread. An iteration's end, as the CPU executor ends
/// it: `size`, the largest of the `blocks` partials of the next iterate's
/// magnitudes, folded from 0. At 0 the iteration stops; else the factor is
/// `1 / size`, one `div.rn.f32`. A stopped iteration does nothing.
const ESTIMATE_END: &str = "\
.visible .entry estimate_end(
\t.param .u64 estimate_end_values,
\t.param .u64 estimate_end_flags,
\t.param .u64 estimate_end_partials,
\t.param .u32 estimate_end_blocks
)
{
\t.reg .pred %p<4>;
\t.reg .b32 %r<5>;
\t.reg .f32 %f<5>;
\t.reg .b64 %rd<6>;
\tld.param.u64 %rd1, [estimate_end_values];
\tcvta.to.global.u64 %rd1, %rd1;
\tld.param.u64 %rd5, [estimate_end_flags];
\tcvta.to.global.u64 %rd5, %rd5;
\tld.global.u32 %r1, [%rd5];
\tsetp.eq.u32 %p1, %r1, 0;
\t@%p1 bra $L_estimate_end_done;
\tld.param.u64 %rd2, [estimate_end_partials];
\tcvta.to.global.u64 %rd2, %rd2;
\tld.param.u32 %r2, [estimate_end_blocks];
\tmov.f32 %f1, 0f00000000;
\tmov.u32 %r3, 0;
$L_estimate_end_next:
\tsetp.ge.u32 %p2, %r3, %r2;
\t@%p2 bra $L_estimate_end_folded;
\tmul.wide.u32 %rd3, %r3, 4;
\tadd.s64 %rd4, %rd2, %rd3;
\tld.global.f32 %f2, [%rd4];
\tmax.f32 %f1, %f1, %f2;
\tadd.u32 %r3, %r3, 1;
\tbra $L_estimate_end_next;
$L_estimate_end_folded:
\tsetp.eq.f32 %p3, %f1, 0f00000000;
\t@!%p3 bra $L_estimate_end_factor;
\tmov.u32 %r4, 0;
\tst.global.u32 [%rd5], %r4;
\tbra $L_estimate_end_done;
$L_estimate_end_factor:
\tmov.f32 %f3, 0f3F800000;
\tdiv.rn.f32 %f4, %f3, %f1;
\tst.global.f32 [%rd1+12], %f4;
$L_estimate_end_done:
\tret;
}
";

/// The `CONTACT_TERMS` lanes' sums in the shared tree `name`, each lane's
/// own at `%r9` and component `c`'s at `c × 2048` bytes on, reduced by a
/// fixed tree into lane 0's. Called by every thread of a block of 256, with
/// `%r9` set; uses `%r10`–`%r12`, `%p2`–`%p3` and `%fd30`–`%fd31`.
fn tree_levels(name: &str) -> String {
    let mut text = Text::default();
    text.add(format!(
        "\tbar.sync 0;\n\tmov.u32 %r10, 128;\n$L_{name}_level:\n\
         \tsetp.ge.u32 %p2, %r3, %r10;\n\t@%p2 bra $L_{name}_wait;\n\
         \tshl.b32 %r11, %r10, 3;\n\tadd.u32 %r12, %r9, %r11;\n"
    ));
    for c in 0..CONTACT_TERMS {
        let at = c * 2048;
        text.add(format!(
            "\tld.shared.f64 %fd30, [%r9+{at}];\n\tld.shared.f64 %fd31, [%r12+{at}];\n\
             \tadd.rn.f64 %fd30, %fd30, %fd31;\n\tst.shared.f64 [%r9+{at}], %fd30;\n"
        ));
    }
    text.add(format!(
        "$L_{name}_wait:\n\tbar.sync 0;\n\tshr.u32 %r10, %r10, 1;\n\
         \tsetp.ne.u32 %p3, %r10, 0;\n\t@%p3 bra $L_{name}_level;\n"
    ));
    text.finish()
}

/// Store `%fd1`–`%fd7` as this lane's terms in the shared tree, at `%r9`.
fn store_terms() -> String {
    let mut text = Text::default();
    for c in 0..CONTACT_TERMS {
        text.add(format!(
            "\tst.shared.f64 [%r9+{}], %fd{};\n",
            c * 2048,
            c + 1
        ));
    }
    text.finish()
}

/// `%r13`: the blocks of 256 that `n`, in `%r5`, fills, without overflow.
const BLOCKS: &str = "\tshr.u32 %r13, %r5, 8;\n\
                      \tand.b32 %r14, %r5, 255;\n\
                      \tsetp.ne.u32 %p4, %r14, 0;\n\
                      \tselp.u32 %r14, 1, 0, %p4;\n\
                      \tadd.u32 %r13, %r13, %r14;\n";

/// `contact_partials`: for each block of 256 surface nodes below `n`, the
/// sums of their terms by a fixed tree, at `partials[block]` (7 `f64`s).
///
/// A node's terms are the CPU executor's: its contact force widened, the
/// moment `(x − o) × f` with `x = rest + displacement` at `f64` and `o` the
/// obstacle's origin, and its normal force widened. A lane past `n` holds
/// zeros. Launched 256 threads a block.
// One kernel's PTX, in the order it runs.
#[allow(clippy::too_many_lines)]
fn contact_partials() -> String {
    let mut text = Text::default();
    text.add(
        "\
.visible .entry contact_partials(
\t.param .u64 contact_partials_values,
\t.param .u64 contact_partials_contacts,
\t.param .u64 contact_partials_surface_nodes,
\t.param .u64 contact_partials_rest,
\t.param .u64 contact_partials_displacements,
\t.param .u64 contact_partials_partials,
\t.param .u32 contact_partials_n
)
{
\t.reg .pred %p<5>;
\t.reg .b32 %r<16>;
\t.reg .f32 %f<12>;
\t.reg .f64 %fd<32>;
\t.reg .b64 %rd<12>;
\t.shared .align 8 .f64 contact_partials_tree[1792];
",
    );
    text.add(ITEM);
    text.add(
        "\
\tld.param.u32 %r5, [contact_partials_n];
\tmov.f64 %fd1, 0d0000000000000000;
\tmov.f64 %fd2, 0d0000000000000000;
\tmov.f64 %fd3, 0d0000000000000000;
\tmov.f64 %fd4, 0d0000000000000000;
\tmov.f64 %fd5, 0d0000000000000000;
\tmov.f64 %fd6, 0d0000000000000000;
\tmov.f64 %fd7, 0d0000000000000000;
\tsetp.ge.u32 %p1, %r4, %r5;
\t@%p1 bra $L_contact_partials_store;
\tld.param.u64 %rd1, [contact_partials_values];
\tcvta.to.global.u64 %rd1, %rd1;
",
    );
    for (d, register) in [10, 11, 12].iter().enumerate() {
        text.add(format!(
            "\tld.global.f64 %fd{register}, [%rd1+{}];\n",
            ORIGIN + 8 * d
        ));
    }
    text.add(
        "\
\tld.param.u64 %rd2, [contact_partials_contacts];
\tcvta.to.global.u64 %rd2, %rd2;
\tmul.wide.u32 %rd3, %r4, 40;
\tadd.s64 %rd3, %rd2, %rd3;
\tld.global.f32 %f1, [%rd3];
\tld.global.f32 %f2, [%rd3+4];
\tld.global.f32 %f3, [%rd3+8];
\tld.global.f32 %f4, [%rd3+24];
\tld.param.u64 %rd4, [contact_partials_surface_nodes];
\tcvta.to.global.u64 %rd4, %rd4;
\tmul.wide.u32 %rd5, %r4, 4;
\tadd.s64 %rd5, %rd4, %rd5;
\tld.global.u32 %r6, [%rd5];
\tld.param.u64 %rd6, [contact_partials_rest];
\tcvta.to.global.u64 %rd6, %rd6;
\tmul.wide.u32 %rd7, %r6, 12;
\tadd.s64 %rd8, %rd6, %rd7;
\tld.global.f32 %f5, [%rd8];
\tld.global.f32 %f6, [%rd8+4];
\tld.global.f32 %f7, [%rd8+8];
\tld.param.u64 %rd9, [contact_partials_displacements];
\tcvta.to.global.u64 %rd9, %rd9;
\tadd.s64 %rd10, %rd9, %rd7;
\tld.global.f32 %f8, [%rd10];
\tld.global.f32 %f9, [%rd10+4];
\tld.global.f32 %f10, [%rd10+8];
\tcvt.f64.f32 %fd1, %f1;
\tcvt.f64.f32 %fd2, %f2;
\tcvt.f64.f32 %fd3, %f3;
\tcvt.f64.f32 %fd7, %f4;
\tcvt.f64.f32 %fd13, %f5;
\tcvt.f64.f32 %fd14, %f6;
\tcvt.f64.f32 %fd15, %f7;
\tcvt.f64.f32 %fd16, %f8;
\tcvt.f64.f32 %fd17, %f9;
\tcvt.f64.f32 %fd18, %f10;
\tadd.rn.f64 %fd19, %fd13, %fd16;
\tadd.rn.f64 %fd20, %fd14, %fd17;
\tadd.rn.f64 %fd21, %fd15, %fd18;
\tsub.rn.f64 %fd22, %fd19, %fd10;
\tsub.rn.f64 %fd23, %fd20, %fd11;
\tsub.rn.f64 %fd24, %fd21, %fd12;
\tmul.rn.f64 %fd25, %fd23, %fd3;
\tmul.rn.f64 %fd26, %fd24, %fd2;
\tsub.rn.f64 %fd4, %fd25, %fd26;
\tmul.rn.f64 %fd25, %fd24, %fd1;
\tmul.rn.f64 %fd26, %fd22, %fd3;
\tsub.rn.f64 %fd5, %fd25, %fd26;
\tmul.rn.f64 %fd25, %fd22, %fd2;
\tmul.rn.f64 %fd26, %fd23, %fd1;
\tsub.rn.f64 %fd6, %fd25, %fd26;
$L_contact_partials_store:
\tmov.u32 %r7, contact_partials_tree;
\tshl.b32 %r8, %r3, 3;
\tadd.u32 %r9, %r7, %r8;
",
    );
    text.add(store_terms());
    text.add(tree_levels("contact_partials"));
    text.add(BLOCKS);
    text.add(
        "\
\tsetp.ne.u32 %p2, %r3, 0;
\t@%p2 bra $L_contact_partials_done;
\tsetp.ge.u32 %p2, %r1, %r13;
\t@%p2 bra $L_contact_partials_done;
\tld.param.u64 %rd1, [contact_partials_partials];
\tcvta.to.global.u64 %rd1, %rd1;
\tmul.wide.u32 %rd2, %r1, 56;
\tadd.s64 %rd2, %rd1, %rd2;
",
    );
    for c in 0..CONTACT_TERMS {
        text.add(format!(
            "\tld.shared.f64 %fd30, [%r7+{}];\n\tst.global.f64 [%rd2+{}], %fd30;\n",
            c * 2048,
            c * 8
        ));
    }
    text.add("$L_contact_partials_done:\n\tret;\n}\n");
    text.finish()
}

/// `contact_row`: one block of 256. Each lane sums every 256th of the
/// partials of `n` surface nodes in order from 0, then a fixed tree sums the
/// lanes: the step's resultant, moment and normal force. Lane 0 writes them
/// as the step's own, adds them to the sums since the last read, and adds
/// the obstacle's work over the step, `F · Δp + M · φ`, to its total.
// One kernel's PTX, in the order it runs.
#[allow(clippy::too_many_lines)]
fn contact_row() -> String {
    let mut text = Text::default();
    text.add(
        "\
.visible .entry contact_row(
\t.param .u64 contact_row_values,
\t.param .u64 contact_row_partials,
\t.param .u64 contact_row_since_read,
\t.param .u64 contact_row_obstacle_work,
\t.param .u64 contact_row_step,
\t.param .u32 contact_row_n
)
{
\t.reg .pred %p<5>;
\t.reg .b32 %r<16>;
\t.reg .f64 %fd<32>;
\t.reg .b64 %rd<8>;
\t.shared .align 8 .f64 contact_row_tree[1792];
\tmov.u32 %r3, %tid.x;
\tld.param.u32 %r5, [contact_row_n];
",
    );
    text.add(BLOCKS);
    text.add(
        "\
\tmov.f64 %fd1, 0d0000000000000000;
\tmov.f64 %fd2, 0d0000000000000000;
\tmov.f64 %fd3, 0d0000000000000000;
\tmov.f64 %fd4, 0d0000000000000000;
\tmov.f64 %fd5, 0d0000000000000000;
\tmov.f64 %fd6, 0d0000000000000000;
\tmov.f64 %fd7, 0d0000000000000000;
\tld.param.u64 %rd1, [contact_row_partials];
\tcvta.to.global.u64 %rd1, %rd1;
\tmov.u32 %r6, %r3;
$L_contact_row_partial:
\tsetp.ge.u32 %p1, %r6, %r13;
\t@%p1 bra $L_contact_row_store;
\tmul.wide.u32 %rd2, %r6, 56;
\tadd.s64 %rd2, %rd1, %rd2;
",
    );
    for c in 0..CONTACT_TERMS {
        text.add(format!(
            "\tld.global.f64 %fd30, [%rd2+{}];\n\tadd.rn.f64 %fd{r}, %fd{r}, %fd30;\n",
            c * 8,
            r = c + 1
        ));
    }
    text.add(
        "\
\tadd.u32 %r6, %r6, 256;
\tbra $L_contact_row_partial;
$L_contact_row_store:
\tmov.u32 %r7, contact_row_tree;
\tshl.b32 %r8, %r3, 3;
\tadd.u32 %r9, %r7, %r8;
",
    );
    text.add(store_terms());
    text.add(tree_levels("contact_row"));
    text.add(
        "\
\tsetp.ne.u32 %p2, %r3, 0;
\t@%p2 bra $L_contact_row_done;
\tld.param.u64 %rd3, [contact_row_since_read];
\tcvta.to.global.u64 %rd3, %rd3;
",
    );
    // The sums since the last read: each its own plus the step's.
    for c in 0..CONTACT_TERMS {
        text.add(format!(
            "\tld.shared.f64 %fd{r}, [%r7+{}];\n\tld.global.f64 %fd30, [%rd3+{at}];\n\
             \tadd.rn.f64 %fd30, %fd30, %fd{r};\n\tst.global.f64 [%rd3+{at}], %fd30;\n",
            c * 2048,
            r = c + 1,
            at = c * 8
        ));
    }
    // The step's own: what a free body coupled to the soft body reads.
    text.add("\tld.param.u64 %rd6, [contact_row_step];\n\tcvta.to.global.u64 %rd6, %rd6;\n");
    for c in 0..CONTACT_TERMS {
        text.add(format!("\tst.global.f64 [%rd6+{}], %fd{};\n", c * 8, c + 1));
    }
    // `vec3_dot(resultant, moved) + vec3_dot(moment, turn)`, as written.
    text.add("\tld.param.u64 %rd4, [contact_row_values];\n\tcvta.to.global.u64 %rd4, %rd4;\n");
    for (d, register) in [10, 11, 12].iter().enumerate() {
        text.add(format!(
            "\tld.global.f64 %fd{register}, [%rd4+{}];\n",
            MOVED + 8 * d
        ));
    }
    for (d, register) in [13, 14, 15].iter().enumerate() {
        text.add(format!(
            "\tld.global.f64 %fd{register}, [%rd4+{}];\n",
            TURN + 8 * d
        ));
    }
    text.add(
        "\
\tmul.rn.f64 %fd16, %fd1, %fd10;
\tmul.rn.f64 %fd17, %fd2, %fd11;
\tadd.rn.f64 %fd16, %fd16, %fd17;
\tmul.rn.f64 %fd17, %fd3, %fd12;
\tadd.rn.f64 %fd16, %fd16, %fd17;
\tmul.rn.f64 %fd18, %fd4, %fd13;
\tmul.rn.f64 %fd19, %fd5, %fd14;
\tadd.rn.f64 %fd18, %fd18, %fd19;
\tmul.rn.f64 %fd19, %fd6, %fd15;
\tadd.rn.f64 %fd18, %fd18, %fd19;
\tadd.rn.f64 %fd16, %fd16, %fd18;
\tld.param.u64 %rd5, [contact_row_obstacle_work];
\tcvta.to.global.u64 %rd5, %rd5;
\tld.global.f64 %fd20, [%rd5];
\tadd.rn.f64 %fd20, %fd20, %fd16;
\tst.global.f64 [%rd5], %fd20;
$L_contact_row_done:
\tret;
}
",
    );
    text.finish()
}

/// One tree level after another over the `f64`s at `%r9`, this lane's
/// place in a tree of [`TREE`] from `%r7`: for `s` = 128, 64, …, 1, lane
/// `l < s` adds lane `l + s`'s to its own. Every lane waits at each level.
fn one_tree(name: &str) -> String {
    format!(
        "\tbar.sync 0;\n\tmov.u32 %r10, 128;\n$L_{name}_level:\n\
         \tsetp.ge.u32 %p3, %r3, %r10;\n\t@%p3 bra $L_{name}_wait;\n\
         \tshl.b32 %r11, %r10, 3;\n\tadd.u32 %r12, %r9, %r11;\n\
         \tld.shared.f64 %fd2, [%r9];\n\tld.shared.f64 %fd3, [%r12];\n\
         \tadd.rn.f64 %fd2, %fd2, %fd3;\n\tst.shared.f64 [%r9], %fd2;\n\
         $L_{name}_wait:\n\tbar.sync 0;\n\tshr.u32 %r10, %r10, 1;\n\
         \tsetp.ne.u32 %p3, %r10, 0;\n\t@%p3 bra $L_{name}_level;\n"
    )
}

/// `terms_partials`: for each block of 256 items below `n`, the sums of
/// their `words` `f32` terms widened, each by the fixed tree, at
/// `partials[block · words + t]` (`f64`s). An item's terms are a record of
/// `words` `f32`s; a lane past `n` holds zeros. The terms are summed one
/// after another through one tree of 256, so any number fits in its shared
/// memory. Launched 256 threads a block.
fn terms_partials() -> String {
    let mut text = Text::default();
    text.add(
        "\
.visible .entry terms_partials(
\t.param .u64 terms_partials_terms,
\t.param .u64 terms_partials_partials,
\t.param .u32 terms_partials_n,
\t.param .u32 terms_partials_words
)
{
\t.reg .pred %p<5>;
\t.reg .b32 %r<20>;
\t.reg .f32 %f<2>;
\t.reg .f64 %fd<4>;
\t.reg .b64 %rd<8>;
\t.shared .align 8 .f64 terms_partials_tree[256];
",
    );
    text.add(ITEM);
    text.add(
        "\
\tld.param.u32 %r5, [terms_partials_n];
\tld.param.u32 %r15, [terms_partials_words];
",
    );
    text.add(BLOCKS);
    text.add(
        "\
\tld.param.u64 %rd1, [terms_partials_terms];
\tcvta.to.global.u64 %rd1, %rd1;
\tld.param.u64 %rd2, [terms_partials_partials];
\tcvta.to.global.u64 %rd2, %rd2;
\tmov.u32 %r7, terms_partials_tree;
\tshl.b32 %r8, %r3, 3;
\tadd.u32 %r9, %r7, %r8;
\tmul.wide.u32 %rd3, %r4, %r15;
\tshl.b64 %rd3, %rd3, 2;
\tadd.s64 %rd3, %rd1, %rd3;
\tmul.wide.u32 %rd4, %r1, %r15;
\tshl.b64 %rd4, %rd4, 3;
\tadd.s64 %rd4, %rd2, %rd4;
\tsetp.ge.u32 %p1, %r4, %r5;
\tmov.u32 %r16, 0;
$L_terms_partials_term:
\tsetp.ge.u32 %p2, %r16, %r15;
\t@%p2 bra $L_terms_partials_done;
\tmov.f64 %fd1, 0d0000000000000000;
\t@%p1 bra $L_terms_partials_store;
\tmul.wide.u32 %rd5, %r16, 4;
\tadd.s64 %rd5, %rd3, %rd5;
\tld.global.f32 %f1, [%rd5];
\tcvt.f64.f32 %fd1, %f1;
$L_terms_partials_store:
\tst.shared.f64 [%r9], %fd1;
",
    );
    text.add(one_tree("terms_partials"));
    text.add(
        "\
\tsetp.ne.u32 %p3, %r3, 0;
\t@%p3 bra $L_terms_partials_next;
\tsetp.ge.u32 %p3, %r1, %r13;
\t@%p3 bra $L_terms_partials_next;
\tld.shared.f64 %fd2, [%r7];
\tmul.wide.u32 %rd6, %r16, 8;
\tadd.s64 %rd6, %rd4, %rd6;
\tst.global.f64 [%rd6], %fd2;
$L_terms_partials_next:
\tadd.u32 %r16, %r16, 1;
\tbra $L_terms_partials_term;
$L_terms_partials_done:
\tret;
}
",
    );
    text.finish()
}

/// `terms_row`: one block of 256. For each of `words` terms, each lane sums
/// every 256th of the partials of `n` items in order from 0, then a fixed
/// tree sums the lanes; lane 0 writes the total at `sums[t]`. With
/// `terms_partials`, `sim_soft_explicit::reduce::tree_sum` of the terms.
fn terms_row() -> String {
    let mut text = Text::default();
    text.add(
        "\
.visible .entry terms_row(
\t.param .u64 terms_row_partials,
\t.param .u64 terms_row_sums,
\t.param .u32 terms_row_n,
\t.param .u32 terms_row_words
)
{
\t.reg .pred %p<5>;
\t.reg .b32 %r<20>;
\t.reg .f64 %fd<4>;
\t.reg .b64 %rd<8>;
\t.shared .align 8 .f64 terms_row_tree[256];
\tmov.u32 %r3, %tid.x;
\tld.param.u32 %r5, [terms_row_n];
\tld.param.u32 %r15, [terms_row_words];
",
    );
    text.add(BLOCKS);
    text.add(
        "\
\tld.param.u64 %rd1, [terms_row_partials];
\tcvta.to.global.u64 %rd1, %rd1;
\tld.param.u64 %rd2, [terms_row_sums];
\tcvta.to.global.u64 %rd2, %rd2;
\tmov.u32 %r7, terms_row_tree;
\tshl.b32 %r8, %r3, 3;
\tadd.u32 %r9, %r7, %r8;
\tmov.u32 %r16, 0;
$L_terms_row_term:
\tsetp.ge.u32 %p2, %r16, %r15;
\t@%p2 bra $L_terms_row_done;
\tmov.f64 %fd1, 0d0000000000000000;
\tmov.u32 %r6, %r3;
$L_terms_row_partial:
\tsetp.ge.u32 %p1, %r6, %r13;
\t@%p1 bra $L_terms_row_store;
\tmul.wide.u32 %rd3, %r6, %r15;
\tcvt.u64.u32 %rd4, %r16;
\tadd.s64 %rd3, %rd3, %rd4;
\tshl.b64 %rd3, %rd3, 3;
\tadd.s64 %rd3, %rd1, %rd3;
\tld.global.f64 %fd2, [%rd3];
\tadd.rn.f64 %fd1, %fd1, %fd2;
\tadd.u32 %r6, %r6, 256;
\tbra $L_terms_row_partial;
$L_terms_row_store:
\tst.shared.f64 [%r9], %fd1;
",
    );
    text.add(one_tree("terms_row"));
    text.add(
        "\
\tsetp.ne.u32 %p3, %r3, 0;
\t@%p3 bra $L_terms_row_next;
\tld.shared.f64 %fd2, [%r7];
\tmul.wide.u32 %rd6, %r16, 8;
\tadd.s64 %rd6, %rd2, %rd6;
\tst.global.f64 [%rd6], %fd2;
$L_terms_row_next:
\tadd.u32 %r16, %r16, 1;
\tbra $L_terms_row_term;
$L_terms_row_done:
\tret;
}
",
    );
    text.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_values_hold_the_kernels_record_then_the_motion() {
        assert_eq!(VALUES_BYTES, 136);
        assert_eq!(ORIGIN, 16 * 4);
        assert_eq!((MOVED, TURN), (ORIGIN + 24, ORIGIN + 48));
        assert_eq!(TURN + 24, VALUES_BYTES);
    }

    #[test]
    fn every_entry_is_named_and_closed() {
        let text = text();
        let entries: Vec<&str> = text
            .lines()
            .filter_map(|line| line.strip_prefix(".visible .entry "))
            .map(|rest| rest.trim_end_matches('('))
            .collect();
        assert_eq!(
            entries,
            [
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
        assert_eq!(text.matches("\tret;\n}\n").count(), entries.len());
        // Nothing fused, nothing flushed to zero, nothing approximate.
        for line in text.lines() {
            let op = line.split_whitespace().next().unwrap_or("");
            assert!(!op.starts_with("fma") && !op.starts_with("mad.f"), "{line}");
            assert!(!op.contains(".ftz") && !op.contains(".approx"), "{line}");
            if (op.starts_with("add.") || op.starts_with("sub.") || op.starts_with("mul."))
                && matches!(op.rsplit('.').next(), Some("f64" | "f32"))
            {
                assert!(op.contains(".rn."), "{line}");
            }
        }
    }
}
