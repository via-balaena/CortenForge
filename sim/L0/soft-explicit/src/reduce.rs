//! A sum over nodes that every executor forms in one order, so that a GPU's
//! matches the CPU's bit for bit (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M5).
//!
//! A sum in node order, term after term, is what a CPU does naturally, and
//! a GPU cannot do it in parallel: matching its rounding takes one thread,
//! 0.1–1 ms a step. Each step's contact sums (the resultant, its moment and
//! the normal force) are therefore [`tree_sum`]'s fixed tree in f64, which a
//! GPU forms a block of items at a time and the CPU executor forms in the
//! same order (Jon, 2026-12-12). The sums since the last read then add each
//! step's tree total, in step order, where the CPU executor once added each
//! node's term: a GPU executor must group them the same way. The sums the
//! monitors take only at a read (every `StepperConfig::monitor_every` steps)
//! stay in node order: a GPU executor can read back their terms and sum them
//! on the host.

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

    // Terms `1` and two `2⁻⁵³`s, each the first item of its own block: the tree
    // gives 1 + 2⁻⁵² only if the two small ones meet before either meets the 1.
    // Any other grouping rounds each against the 1 and gives 1.
    fn grouped(items: [(usize, f64); 3], count: usize) -> f64 {
        let [sum] = tree_sum(count, |i| {
            [items
                .iter()
                .find(|&&(at, _)| at == i)
                .map_or(0.0, |&(_, x)| x)]
        });
        sum
    }

    #[test]
    fn the_lanes_are_summed_pairwise_not_in_order() {
        // Blocks 0, 1 and 3 hold 1, 2⁻⁵³, 2⁻⁵³, so lanes 0, 1 and 3 do. Pairwise,
        // lane 1 takes lane 3's at stride 2, then joins lane 0. In lane order,
        // or with every block in one lane, each 2⁻⁵³ meets the 1 alone.
        let tiny = f64::EPSILON / 2.0;
        let sum = grouped([(0, 1.0), (TREE, tiny), (3 * TREE, tiny)], 4 * TREE);
        assert_eq!(sum, 1.0 + f64::EPSILON);
    }

    #[test]
    fn a_block_past_the_256th_joins_its_lane_after_that_lanes_earlier_blocks() {
        // Block 256 wraps onto lane 0, beside block 0: their 2⁻⁵³s meet there,
        // and then the 1 of block 1, in lane 1. A block put in any other lane
        // meets the 1 on its own.
        let tiny = f64::EPSILON / 2.0;
        let sum = grouped([(0, tiny), (TREE, 1.0), (256 * TREE, tiny)], 257 * TREE);
        assert_eq!(sum, 1.0 + f64::EPSILON);
    }
}
