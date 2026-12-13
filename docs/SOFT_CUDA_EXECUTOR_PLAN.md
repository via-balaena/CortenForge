# The CUDA executor: step 2 of the PTX plan

2026-12-12. A plan, written before the code. Step 1, the spike, is `SOFT_GPU_PTX_SPIKE_PLAN.md` (§10).

## 1. What it is

- **A third executor** for `sim-soft-explicit`'s `Executor` trait, beside the CPU and wgpu ones. It runs the same model,
  obstacle and stepping loop.
- **On NVIDIA's driver API, from PTX the repo generates.** At run time it needs only the driver.
- **First target:** the Tet4 tube against the mandrel, the fixture with the thick-tube oracle (§15b), checked bit for
  bit against the CPU executor's f32 run.
- **Then:** the rocket landing in a vented pocket (two-way coupling), then Tet10.

## 2. Decisions (Jon, 2026-12-12)

1. **Kernels are written in a Rust kernel dialect,** not in PTX by hand. Per-item kernels are plain Rust functions
   with loops and read-only slice indexing. rustc compiles them for the CPU executor, and the translator emits them as
   PTX, so the orchestration is written once. Only the GPU-only kernels are hand-written PTX: the reduction trees and
   the counters, about 150 lines.
2. **Bindings are our own:** about 25 driver functions, loaded at run time from `nvcuda.dll` or `libcuda.so`, with the
   `unsafe` code in one module and a `SAFETY` comment on each block.
3. **GPU tests run locally.** Code that never touches the driver (PTX generation, layouts, graph planning) is tested in
   CI. GPU tests skip when no driver is present, as `sim-gpu`'s do without an adapter, and run on the development
   machine (RTX 4070 Ti). Coverage may grade below A until a GPU runner exists.
- **Carried from the spike:**
  - one CUDA Graph per step (Q4);
  - `.rn` on every f32 operation, value numbering, and `.maxnreg` where it pays (§10b);
  - `ln` in the shared math (§10d);
  - `.version 7.8`, `.target sm_89`.

## 3. The translator: one front end, two backends

`sim-wgsl-gen` today goes from `syn` straight to WGSL text, checking the subset and tracking types as it goes. The
change:

- **Front end** (`lower`): the same checks and refusals, producing a typed IR. That is a module of functions, structs
  and constants, where each expression carries its type, and the positions where WGSL drops parentheses are already
  resolved.
- **WGSL backend:** the IR printed. Its output must be byte-identical to today's: the committed `shared.wgsl` and the
  translator's tests pin it.
- **PTX backend:** the spike's emitter, over the IR. Every call is inlined, every `let` is a virtual register, and
  every f32 add, sub and mul carries `.rn`. Identical pure instructions are emitted once. Shared structs are
  flattened to registers.
- **Kernel dialect** (later, the same front end extended):
  - `let mut` accumulators;
  - loops: a `for` over a range with literal bounds is unrolled, so its indices become literals; one with runtime
    bounds is a real loop;
  - indexing into read-only slice parameters with a runtime index;
  - entry points generated around a per-item function.
  The shared math keeps its loop-free rule; the dialect is for kernel files only.

The crate keeps its name for now. A rename (it will emit more than WGSL) is cosmetic and can come later.

## 4. The crate: `sim-cuda`

`sim/L0/cuda`, tier L0-io, beside `sim-gpu`.

- **`driver`:** the bindings, a context, modules, device memory, streams, events, graphs and the JIT's logs.
- **`soft`:** the executor. Buffers laid out from `ExplicitModel` as `sim-gpu`'s are, each step captured once as a
  graph, and the step's values written before each launch. Reads follow the `Executor` trait.
- **The generated module** (`soft.ptx`) is committed, with a freshness test, as `shared.wgsl` is.

## 5. Milestones and their gates

| | Milestone | Gate |
|---|---|---|
| M1 | The translator's IR, with the WGSL backend | `shared.wgsl` regenerates byte-identical; the translator's tests pass unchanged |
| M2 | The PTX backend | The spike's K1–K3 through the in-repo backend: 0 differing outputs against the CPU f32, as in §10d |
| M3 | The kernel dialect, and the CPU executor on it | The CPU executor's runs bit for bit as before (`tube_release`, `executor`) |
| M4 | `sim-cuda`'s driver module | Context, module, memory and graph tests pass on the 4070 Ti, and skip cleanly with no driver |
| M5 | The executor | Every phase bit for bit against the CPU f32 on every `sim-gpu` conformance fixture; the tube's run identical |
| M6 | Measured | The tube at 10k, 50k and 100k against Leg 0 (§10a): wall time a step, GPU time a step |

### Status (2026-12-12)

- **M1 done.**
  - `sim-wgsl-gen` is now `front.rs`, which holds the checks and lowers to the IR, `ir.rs`, and `wgsl.rs`, which
    prints it.
  - The regenerated `shared.wgsl` is byte-identical to the one before: same SHA-256.
  - The translator's 16 tests pass unchanged.
- **M2 done.**
  - `sim_wgsl_gen::ptx` holds `Shared`, `Entry` and `Options`, with value numbering and `.maxnreg`.
  - The spike's K0–K3, built through it, match the CPU bit for bit, exact and tuned alike:
    - K1: 0 of 9 000 000 random outputs and 0 of 828 edge outputs differ;
    - K2: 0 of 2 147 483 649 values differ;
    - K3: 0 of 12 000 000 random outputs and 0 of 1 128 edge outputs differ.
  - K0's `x * y + y` matches on all 512 pairs, so nothing is fused.
  - A cold review then found five defects in the backend, each on a path the shared math does not take yet:
    - recursion overflowed the stack;
    - unsuffixed integer literals were unsigned;
    - `Entry::structure` paired fields with scalars wrongly where a field is an array or a `u32`;
    - negating a negative constant emitted `--5`;
    - loads and stores did not check their stride.
    All five are fixed, each with its own test, as are the review's smaller points: integer `min`, `max`,
    `clamp` and `abs`, shift amounts masked to five bits, and parameter names.
  - `min` and `max` are now emitted as rustc's x86-64 code computes them. With that, K0 matches on all 4 608
    outputs, the 4 pairs of `+0` and `−0` among them, and K1–K3 still match on every input.
  - The `ptx` tests check the emitted text in CI: 15 in `sim-wgsl-gen`, 1 in `sim-soft-explicit`.
- **M3a and M3b done: the kernel dialect, in the front end and the PTX backend.**
  - The front end lowers kernel files (`lower_with_kernels`, `ptx::Shared::with_kernels`) in a dialect of the
    subset:
    - `let mut` and assignments (`=`, `+=` and the like);
    - `for` over a range: unrolled where both bounds are integer literals, so an array's index becomes a literal,
      and otherwise a loop over `u32` bounds known at run time;
    - `if` as a statement;
    - read-only slice parameters `&[T]`, read at `index as usize`;
    - `[value; N]` scratch arrays.
    Shared files keep the subset: a slice or `mut` there is refused as before, and `shared.wgsl` regenerates
    unchanged.
  - The PTX backend:
    - folds integer constants;
    - unrolls literal loops;
    - emits run-time loops and statement `if`s as branches, holding each binding they assign in fixed registers
      that an assignment moves into, with value numbering cleared wherever those can change;
    - reads a slice's element by its `#[repr(C)]` layout.
    `ptx::kernel` makes a whole entry from a kernel function: its first parameter, a `u32`, is the item; slices
    are pointers; scalars, structs and arrays are passed by value; the result goes to `out[item]`; and it
    returns the parameters in launch order.
  - On the RTX 4070 Ti, through the spike's harness, three kernels in the dialect match the same Rust run on the
    CPU, bit for bit, plain and with value numbering and `.maxnreg 40`:
    - a gather over 20 000 random incidence lists: 0 of 20 000 outputs differ;
    - unrolled loops into a scratch array: 0 of 160 000 differ;
    - a branch inside a run-time loop: 0 of 20 000 differ.
  - 6 new tests (`tests/kernel.rs`) check what the dialect accepts and refuses, and the PTX it becomes.
- **M3c done: the CPU executor on the kernels.**
  - `src/kernels/explicit.rs` holds the executor's per-item work in the dialect, compiled into `f32` and `f64`
    after the shared math:
    - phases 1–5: `element_dilation`, `node_volume_change`, `node_pressure`, `element_elastic_forces`,
      `element_viscous_forces` and `node_force`;
    - the contact phase: `surface_contact`, with `sample_obstacle`, the fine-then-coarse tricubic lookup;
    - phases 7 and 8: `node_advance` and `node_boundary`;
    - the energies: `element_energy`, `node_energy` and `node_kinetic_energy`.
  - The CPU executor calls each one item by item. Its sums over nodes stay its own, in f64. So do the pose
    interpolation and the power iteration's vector steps.
  - **The gate held.** The baseline recorded at `fc65179b` is reproduced word for word: 683 034 words of
    monitors, final state and phase outputs. They come from the small frictional tube and the 10k tube, each at
    f32 and f64.
  - The full suite passes in release, the long runs included. The CPU executor is no slower: `tube_release` took
    38.0 s, against 39.7 s before.
  - **A rule the dialect gained for it.** A slice may not be read inside an `if` expression's arm. Rust evaluates
    one arm, the GPU evaluates both as a select, so the read would happen where the condition is false, perhaps
    out of bounds. The executor's `contact_force` read `contacts[u32::MAX]` in exactly that way for a node off
    the surface. It is now an `if` statement.
  - All 12 kernels pass the dialect and emit PTX entries (`tests/ptx.rs`). The freshness test now requires every
    compiled file to reach the GPU: shared files as WGSL, kernel files as PTX.

## 6. Not decided here

- Whether the wgpu executor's hand-written WGSL kernels move onto the dialect too, which would make all three executors
  single-sourced.
- The rocket's coupling design: §1's "then".
