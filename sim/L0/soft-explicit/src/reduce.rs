//! A sum over nodes that every executor forms in one order, so that a GPU's
//! matches the CPU's bit for bit (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M5).
//!
//! A sum in node order, term after term, is what a CPU does naturally, and
//! a GPU cannot do it in parallel: matching its rounding takes one thread,
//! 0.1–1 ms a step. Each step's contact sums (the resultant, its moment and
//! the normal force) are therefore [`tree_sum`]'s fixed tree in f64, which a
//! GPU forms a block of items at a time and the CPU executor forms in the
//! same order (Jon, 2026-12-12). The sums the monitors read only every
//! hundred steps stay in node order: a GPU executor can read back their
//! terms and sum them on the host.

/// Items a block of the tree covers, and lanes in its last level.
pub const TREE: usize = 256;

/// The sums of `count` items' `N` terms each, `term(i)` for item `i`, by the
/// fixed tree every executor sums a step's contact terms in:
///
/// 1. The items in blocks of [`TREE`]. Each block's terms, a missing item's
///    zero, are summed pairwise: for `s` = 128, 64, …, 1, lane `l < s` adds
///    lane `l + s`'s to its own. Lane 0 holds the block's partial.
/// 2. [`TREE`] lanes, lane `l` summing from zero the partials of blocks `l`,
///    `l + 256`, … in order.
/// 3. Those lanes summed pairwise, as in 1.
///
/// Every addition is an f64 `a + b`, the running value first.
#[must_use]
pub fn tree_sum<const N: usize>(count: usize, term: impl Fn(usize) -> [f64; N]) -> [f64; N] {
    let mut lanes = [[0.0; N]; TREE];
    for block in 0..count.div_ceil(TREE) {
        let mut values = [[0.0; N]; TREE];
        for (lane, value) in values.iter_mut().enumerate() {
            let item = block * TREE + lane;
            if item < count {
                *value = term(item);
            }
        }
        let partial = pairwise(&mut values);
        for (sum, &x) in lanes[block % TREE].iter_mut().zip(&partial) {
            *sum += x;
        }
    }
    pairwise(&mut lanes)
}

/// `values` summed pairwise into lane 0: for `s` = 128, 64, …, 1, lane
/// `l < s` adds lane `l + s`'s.
fn pairwise<const N: usize>(values: &mut [[f64; N]; TREE]) -> [f64; N] {
    let mut stride = TREE / 2;
    while stride > 0 {
        for lane in 0..stride {
            let above = values[lane + stride];
            for (sum, x) in values[lane].iter_mut().zip(above) {
                *sum += x;
            }
        }
        stride /= 2;
    }
    values[0]
}

#[cfg(test)]
// Counts below 2^53, and sums compared for their exact bits.
#[allow(clippy::cast_precision_loss, clippy::float_cmp)]
mod tests {
    use super::*;

    #[test]
    fn integers_sum_exactly_at_every_count() {
        for count in [0, 1, 2, 255, 256, 257, 511, 65_536, 65_537, 70_000] {
            let sum = tree_sum(count, |i| [i as f64, 1.0]);
            let n = count as f64;
            assert_eq!(sum, [n * (n - 1.0) / 2.0, n], "{count}");
        }
    }

    #[test]
    fn the_tree_is_its_own_order_and_not_node_order() {
        // 2⁻⁵³, 1, 2⁻⁵³: in node order each small term rounds away against the
        // 1. In the tree, lanes 0 and 2 meet first, at stride 2, and their 2⁻⁵²
        // then joins the 1 exactly.
        let tiny = f64::EPSILON / 2.0;
        let terms = [tiny, 1.0, tiny];
        let sequential: f64 = terms.iter().sum();
        let [tree] = tree_sum(3, |i| [terms[i]]);
        assert_eq!(sequential, 1.0);
        assert_eq!(tree, 1.0 + f64::EPSILON);
    }
}
