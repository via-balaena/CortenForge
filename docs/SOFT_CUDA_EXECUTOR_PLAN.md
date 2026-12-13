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
2. **Bindings are our own:** about 25 driver functions (40 as built, M4), loaded at run time from `nvcuda.dll` or
   `libcuda.so`, with the `unsafe` code in one module and a `SAFETY` comment on each block.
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

- **`driver`:** the bindings, a context, modules, device memory, streams, events, graphs and the JIT's error log.
- **`soft`:** the executor. Buffers laid out from `ExplicitModel` as `sim-gpu`'s are, each step captured once as a
  graph, and the step's values written before each launch. Reads follow the `Executor` trait.
- **The generated module** is committed, with a freshness test, as `shared.wgsl` is. It cannot be named `soft.ptx`:
  `*.ptx` is also a scan format (Leica's point clouds), so `.gitignore` and the pre-commit scan guard both refuse
  it (found at M4). M5 chooses the name, for example `soft.ptx.txt`, or the text as a Rust constant.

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
- **M4 done: `sim-cuda`'s driver module** (`sim/L0/cuda`, L0-io).
  - **The bindings.** 39 driver functions at M4's commit (40 after its review), in a table in `driver/sys.rs`.
    - Each is named by the versioned symbol `cuda.h` maps it to, and resolved by `libloading` from `nvcuda.dll`
      (System32 only) or `libcuda.so.1`.
    - The newest is `cuFuncGetParamInfo`, so the oldest driver the crate loads is CUDA 12.4's.
    - The crate denies `unsafe` outside `driver`. Inside it, all 46 unsafe sites carry a `SAFETY` comment.
  - **The safe layer.**
    - `Device` and `Context`: a primary context, retained, made current before every call, so any handle works
      from any thread.
    - `Module` and `Function`: the JIT's error log on refusal, and registers, spills and parameter sizes.
    - `DeviceBuffer<T: Pod>`, with `Stream` copies checked for length. A read is complete before it returns.
    - `Event`.
    - `Capture` and `Graph`: a graph holds every buffer and module its launches use.
  - **What is unsafe.** One operation: a kernel launch. Before the driver sees it, it is checked against the
    kernel's parameters, in number and in size, as `cuFuncGetParamInfo` reports them. What the kernel then
    accesses is the caller's to vouch for.
  - **What the driver does, measured on the 4070 Ti** (driver 621.47, CUDA 13.5) by a probe in the spike's
    workspace (`ptx/src/bin/capture_probe.rs`):
    - **Free and unload wait.** `cuMemFree` called under a kernel still writing the memory returned when the
      kernel did, after 142 ms, and the kernel finished cleanly. `cuModuleUnload` waited the same way (135 ms).
      The free matches the programming guide: `cudaFree` "causes GPU to synchronize across all executing CUDA
      streams". So drops free directly, with no synchronize first.
    - **Only one call breaks a capture.** While a `THREAD_LOCAL` capture was open, another thread made each of
      these calls: allocate and free, a legacy-stream read, another stream's copies and syncs, module load and
      unload, events, and destroying another graph. None disturbed the capture. One call did: a context-wide
      `cuCtxSynchronize` invalidated it (`CUDA_ERROR_STREAM_CAPTURE_INVALIDATED`). The first draft synchronized
      the context on every drop, and the suite's two graph tests failed run in parallel. Nothing calls it now,
      and a test captures while another thread does all of the above.
    - **No info log.** The JIT writes no info log for PTX, even on a cold load, as the spike also found. Registers
      and spills come from the function's attributes.
  - **The gate held.**
    - 12 tests pass on the 4070 Ti, five runs in a row with tests in parallel: the device and its context, buffers
      bit for bit, the JIT's refusals, a launch against the CPU, refused launches, graphs (replay, lifetimes,
      abandonment, beside other threads), events, and threads.
    - A kernel that `sim-wgsl-gen` emits from the dialect runs on the GPU: 0 of 50 000 outputs differ from the
      same Rust on the CPU, plain and with value numbering and `.maxnreg 40`. The generator's parameter list
      matches the driver's, in order and in size.
    - With the device hidden (`CUDA_VISIBLE_DEVICES=-1`, so `cuInit` finds none), all 12 GPU tests skip and name
      the reason; with `CF_REQUIRE_CUDA=1` as well, all 12 fail on it. 12 unit tests run anywhere, without the
      driver: the skip policy, the loader's report of a missing library, the launch checks and the grid.
  - **The grader** (`cargo xtask grade sim-cuda`) grades the automated criteria A: documentation, clippy, safety,
    dependencies and layer integrity. WASM does not apply at L0-io. xtask did not build on Windows until the commit
    before this one, which also made the pre-commit hook pass on a Windows checkout.
  - **Coverage**, measured after M4's commit, once the grader found the toolchain's `llvm-cov.exe` on Windows:
    - 91.0% (624 of 685 lines) on the 4070 Ti;
    - 21.7% (149 of 685) with the device hidden, which is what CI's runners, with no GPU, will measure.
    The weekly coverage sweep would fail on the second, so the grader enforces `sim-cuda`'s threshold only in a run
    that declares a CUDA device (`CF_REQUIRE_CUDA=1`, under which its GPU tests fail rather than skip), and defers
    it, report-only, elsewhere (decision 3). That is `COVERAGE_NEEDS_HARDWARE` in `xtask/src/grade.rs`. It first
    went on the `COVERAGE_REPORT_ONLY` to-do list, which the review of the xtask changes rightly said was for
    something else. Graded with `CF_REQUIRE_CUDA=1` on the 4070 Ti: A+, 91.7%. Declared without the device: F.
  - **Not yet run:** the Linux path. WSL2 has the driver's `libcuda.so.1` but no Rust toolchain yet.
  - **The review.** A cold review of the M4 commit checked the FFI table against cudarc's bindgen of `cuda.h`,
    and every symbol, signature and constant matched. It confirmed by experiment that free and unload wait for
    queued work, from any thread. It found one hole in the safety design, two bugs, two doc errors and three
    test gaps. All are fixed, each with a test:
    - **Unsound: `Stream::write`.** It queued an asynchronous copy from the caller's slice and then waited. If
      the wait failed, `write` returned while the copy could still read the slice, and with page-locked memory it
      did: the device took what the caller wrote into the slice after the `Err`. The copy now reads a copy the
      call owns, which is leaked if the copy cannot be confirmed done.
    - **A drop on a thread with a capture open lost its memory for good.** The driver refused the free, and the
      refusal broke the capture.
      - The crate now counts its open captures a thread. On such a thread it refuses, before the driver sees
        them, the calls the driver forbids there: allocating, waiting, host copies, reading free memory, and
        loading a module.
      - Measured on the capture's own thread: a module load *succeeds* and still breaks the capture; creating
        streams and events, recording, and launching on another stream do not break it.
      - Destructions are put off until the capture ends. A test drops 512 MiB inside a capture and finds it
        freed after.
    - **A refused recording no longer leaves a graph missing work.** A launch or copy this crate refused never
      reached the driver, so `finish` made a graph without it. Now `finish` fails, with the first error.
    - **Load errors no longer blame the PTX.** A failed load counts as the JIT's refusal only when the JIT wrote a
      log. A load on a context a fault has broken is a driver error.
    - **Doc errors:** `cuEventElapsedTime` is the one symbol not taken by its 13.x name (`_v2`, new in 12.8), so
      that 12.4 stays the oldest driver; and the capture docs said a refusal fails the capture, which was untrue
      until the fix above.
    - **Test gaps:**
      - The graph-lifetime test passed with graphs holding nothing, since freed memory stays mapped. A decoy
        allocated after the drop now catches it.
      - Free and unload waiting had no test in the crate. One now launches a kernel that spins for 109 ms: a free
        under it waited 108 ms, and the next allocation took its address untouched.
      - Each new test was checked by breaking what it guards (a graph holding nothing, a drop attempted inside a
        capture, a refused recording forgotten), and each failed.
    - After the fixes: 44 unsafe sites with `SAFETY` comments. 40 functions, with `cuMemGetInfo_v2` added for
      `Context::free_memory`. 16 GPU tests and 13 unit tests, all passing five runs in a row with tests in parallel.
      Coverage is 91.7% (700 of 763 lines) with the GPU and 20.8% (159 of 763) without.
    - Not changed: `Graph` is `Sync`, so threads may launch one executable graph at once. CUDA does not document
      that as safe, but the review's 8 threads × 20 000 launches found nothing wrong.

## 6. Not decided here

- Whether the wgpu executor's hand-written WGSL kernels move onto the dialect too, which would make all three executors
  single-sourced.
- The rocket's coupling design: §1's "then".
