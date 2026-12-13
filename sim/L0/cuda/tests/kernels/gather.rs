// A kernel in sim-wgsl-gen's kernel dialect, compiled into `tests/driver.rs`
// with `R = f32` and emitted as PTX there, so the GPU's result can be checked
// against the CPU's.

/// Node `a`'s values summed over its incidence list, in order, and scaled.
pub fn gather(a: u32, offsets: &[u32], entries: &[u32], values: &[R], scale: R) -> R {
    let mut sum: R = 0.0;
    for slot in offsets[a as usize]..offsets[(a + 1) as usize] {
        sum += values[entries[slot as usize] as usize];
    }
    sum * scale
}
