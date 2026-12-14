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
4. **A step's contact sums are a fixed f64 tree** (added at M5). Each step, the CPU executor summed the contact
   terms node by node: the resultant, its moment and the normal force. A GPU cannot match an in-order sum's rounding
   except on one thread, at 0.1–1 ms a step. So those sums are `sim_soft_explicit::reduce::tree_sum`'s tree, which the
   CPU executor forms too, and the sums since the last read add each step's total in step order. The sums taken
   only at a read (every `monitor_every` steps, 100 by default), and the estimate's quotients, stay in node order;
   a GPU sums their terms on the host. NaN bit patterns are outside the bit-for-bit claim: a NaN's payload depends
   on the order a sum meets it, so with a NaN the executors agree that a value is not finite, not on its bits.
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
- **The generated module** is committed, with a freshness test, as `shared.wgsl` is: `src/soft/explicit.ptx.txt`.
  It cannot be named `*.ptx`, which is also a scan format (Leica's point clouds), so `.gitignore` and the pre-commit
  scan guard both refuse it (found at M4).

## 5. Milestones and their gates

| | Milestone | Gate |
|---|---|---|
| M1 | The translator's IR, with the WGSL backend | `shared.wgsl` regenerates byte-identical; the translator's tests pass unchanged |
| M2 | The PTX backend | The spike's K1–K3 through the in-repo backend: 0 differing outputs against the CPU f32, as in §10d |
| M3 | The kernel dialect, and the CPU executor on it | The CPU executor's runs bit for bit as before (`tube_release`, `executor`) |
| M4 | `sim-cuda`'s driver module | Context, module, memory and graph tests pass on the 4070 Ti, and skip cleanly with no driver |
| M5 | The executor | Every phase bit for bit against the CPU f32 on every `sim-gpu` conformance fixture; the tube's run identical |
| M6 | Measured, then real time, then drawn | The tube at 10k, 50k and 100k against Leg 0 (§10a); the overheads removed, bit for bit; Leg 0's 10k run drawn live at real time (see "M6, extended") |

### Status (2026-12-13)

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
- **M5 done: the executor**, `sim_cuda::soft::CudaExecutor`.
  - **Its kernels.**
    - 22 come from the dialect: phases 1–8, the energies, the contact's maxima and counts, and the power
      iteration's per-node steps.
    - They are committed as `src/soft/explicit.ptx.txt` (12 012 lines, plain: no value numbering, no
      `.maxnreg`), with `.gitattributes` pinning LF. A freshness test regenerates it
      (`CF_WRITE_SOFT_PTX=1 cargo test -p sim-cuda --test soft_module` writes it).
    - Seven are hand-written (`src/soft/hand.rs`):
      - the step's values;
      - a copy of words between records, so a kernel's record becomes the arrays the next one reads;
      - a count of flags, a warp's at once, into a `u64`;
      - f64 accumulation, for contact work, damping loss and the window;
      - the largest magnitude, as a `max` tree;
      - the step's contact sums, in two kernels (partials, then the row).
    - Each mirrors a line of the CPU executor, operation for operation: f64 `add.rn`, `sub.rn` and `mul.rn` in its
      order, nothing fused.
  - **What `sim-soft-explicit` gained for it**, three commits, the first two bit for bit:
    - the conformance fixtures moved out of sim-gpu's tests into `fixtures::conformance`;
    - `StepValues` read from a one-record slice, so a captured graph replays unchanged;
    - `ContactStep::fine` as a `u32`;
    - the contact's maxima and counts, and the power iteration's per-node steps, as kernels the CPU executor calls;
    - decision 4's tree.
    The M3 baseline (`cpubase`, 683 034 words) held word for word through the first two. With the tree, only the
    four contact monitors moved, and only on the small frictional tube. They moved by at most 9e-15 of themselves
    where they are not zero by symmetry; the obstacle's work by 3e-16.
  - **Sums.**
    - A step's contact sums are the tree on both executors.
    - The energies, contact work, damping loss, the maxima and the estimate's quotients come back as per-item
      terms, and the host sums them in the CPU's order. Per-node f64 accumulators are added on the device as the
      CPU adds them.
    - The largest-magnitude tree's values are never `NaN` or below `+0`, so any order gives the same.
    - Counts are integers.
  - **A graph a step.** Phases queue until the next does not follow, the step or damping changes, or something is
    read. A whole step, with or without the window's sums, runs as a graph captured at its first launch, after one
    small kernel writes the step's values. Anything less runs kernel by kernel.
  - **The gate held.**
    - **Every phase, bit for bit, on every fixture.** All nine `sim-gpu` conformance fixtures, 93 852 values in
      all: every phase's outputs, the state after phases 7 and 8, the anchors, the window's sums, every
      monitor, and the step estimate.
    - **Beyond the fixtures, also bit for bit:**
      - inverted elements, counted;
      - a slab whose 145 082 surface nodes span 567 blocks of the contact tree, past its 256 lanes;
      - runs through the stepping loop (the frictional tube 1200 steps, a viscous block 600), with re-estimates, a
        window, and the obstacle's track replaced mid-run;
      - a NaN in the state stops the loop at the same read as the CPU's, with no fault on the device.
    - **The tube's run, identical.** K2's run on the 10k tube (`TubeRun`, as `tube_release` makes it): 19 252
      steps, 40 estimates, 194 monitor reads, the final state, window and band reading, bit for bit
      (`tests/soft_tube.rs`, release only).
    - **Mutation checks.** Each of these was made to break a test:
      - a cross product's terms swapped;
      - the damping loss added where it is taken away;
      - the graph without the window's sums;
      - `min` for `max` in the largest-magnitude tree;
      - warps counted for flags;
      - the tree's lane stride doubled, which only the slab caught.
    - With the device hidden the GPU tests skip and name the reason; with `CF_REQUIRE_CUDA=1` they fail. The
      crate's suite passed three runs in a row with tests in parallel.
  - **The grader**, with `CF_REQUIRE_CUDA=1` on the 4070 Ti: every automated criterion A, coverage A+ at 94.6%
    (2 120 of 2 239 lines; `soft_tube` is kept out of the coverage sweep).
  - **The review.** Two cold reviews, of the executor and of the three `sim-soft-explicit` commits, each checked by
    experiment. They found no soundness hole, no race and no wrong result.
    - Confirmed sound:
      - every grid read stays in bounds for any float, by integer clamps that saturate alike on both sides;
      - the hand-written PTX's barriers, warp vote and 64-bit addressing;
      - the queue and the graph under random legal call orders;
      - both bit-for-bit refactors, on paths the tube baseline never ran.
    - Fixed, each with a test:
      - **`NaN`s are not bit for bit.** x86 and PTX make different `NaN`s; no kernel reads a `NaN`'s bits, so only a
        `NaN`'s own bits differ. The contract now says so (decision 4), and `tests/soft_extremes.rs` holds every
        read equal, `NaN` bits aside, under `NaN`, infinite, huge and subnormal states, steps, damping and obstacles.
      - **The sign of a zero from `max` was rustc's to choose.** Rust leaves `max(+0, −0)` unspecified, and rustc
        returned either operand depending on the code around the call. The penetration depth and G2's maxima, the
        two places a `max` met zeros of both signs, are now comparisons (`penetration_depth`). The CPU's runs are
        unchanged (`cpubase` against the post-tree baseline). The PTX backend's docs no longer claim rustc's choice is
        fixed.
      - **The tree's unit tests pinned one block.** Two more set terms whose rounding depends on which blocks meet in
        which lane, and catch the three mutants the review wrote.
      - **Call orders.** `tests/soft_orders.rs`, the review's probe, drives random legal call orders against the CPU,
        bit for bit at every read. With the step's check dropped from `must_launch_before`, it fails.
      - Smaller: an unreachable arm in `append` removed; the "Launches" docs cite the clamps, the real reason reads
        stay in bounds; the since-read sums' grouping documented.
  - **Left for M6:**
    - The estimate is driven from the host, reading two maxima back each iteration.
    - Each step launches one kernel before its graph.
    - The kernels are emitted plain.
    - Nothing is measured yet. One sign, from the test that checks the tube's run: K2's 19 252 steps took 2.2 s on
      CUDA and 19.5 s on the CPU executor at f32, each with its model and executor built, the JIT included.

### M6, extended: measured, then real time, then drawn (Jon, 2026-12-13)

M6 was the measurement alone. Jon extended it: its end is the tube on its mandrel drawn live, in real time.

- **What real time is here.** Leg 0's run (§10a; plan §15b's case 0, the tube example's defaults) simulates 1.235 s.
  The 10k tube takes 14 433 steps over it, so real time is at most 85.6 µs a step, wall, every step included. Leg 0's
  wgpu executor took 120–127 µs: 1.40–1.48 times real time. The 100k tube's 37 993 steps leave 32.5 µs a step, against
  Leg 0's 209 µs.
- **M6a, measured.** The CUDA executor on Leg 0's runs at 10k, 50k and 100k:
  - wall a step;
  - GPU a step, by events around the step's graph;
  - each kernel's share, launched kernel by kernel;
  - the estimate's cost, and what the host does a step.
  These go beside Leg 0's table, and so do the first two at 10k for the CPU executor here.
- **M6b, the overheads removed.** Each change below keeps M5's suite bit for bit, and each is measured against M6a.
  The candidates, in the order M6a ranks them:
  - The step's values written inside the graph, or several steps as one graph over a ring of values, so the host
    launches once for many steps. Q4: one graph of 50 steps cost 9.9 µs a step against 11.1.
  - The estimate run on the device, with no reads until its quotients.
  - Fewer kernels a step: the copies between records folded into the kernels that write them, and the flags into
    their counts.
  - The spike's tuning, value numbering and `.maxnreg`, kernel by kernel; B3′'s bar (§10c of the spike plan) applies.
  - Why `contact` costs about 20 µs at every size (Leg 0, not measured there).
- **M6c, drawn live.** A Bevy app (L1; `sim-bevy-soft` replays recorded runs, and keeps its solver out of the frame
  loop by design, so this is its own):
  - The CUDA executor steps Leg 0's 10k run on a thread of its own, paced to the wall clock.
  - Each frame takes the latest snapshot and draws the tube's surface (`ExplicitModel::surface_triangles`), coloured
    by contact pressure, and the mandrel at its pose.
  - On screen: simulated time over wall time. Below 1 it runs in slow motion, and says so.
- **M6a, the first measurement** (2026-12-13; `cargo run --release -p sim-cuda --example tube_timing`). Leg 0's runs
  as Leg 0 timed them: from the stepping loop's start to the final snapshot, estimates and reads included. The
  host's time is split by kind: the step estimates, the reads, and queuing and launching the phases. Three runs each:

  | Mesh | Steps | Estimates | Wall a step | Simulated over wall | Host: estimates, reads, phases (µs a step) | Leg 0 (wgpu), wall a step |
  |---|---|---|---|---|---|---|
  | 10k | 14 433 | 30 | 91.5–116.9 µs | 0.73–0.94 | 33–57, 44–48, 10–15 | 120.1–126.7 µs |
  | 50k | 26 053 | 54 | 125.0–142.1 µs | 0.33–0.38 | 34–45, 78–85, 10–12 | 163.9–167.1 µs |
  | 100k | 37 993 | 77 | 166.0–177.2 µs | 0.18–0.20 | 40–51, 114–123, 10–12 | 209.0–209.6 µs |
  | 10k, CPU at f32 | 14 433 | 30 | 1 051 µs | 0.08 | 165, 16, 870 | |

  - **Already faster than Leg 0** at every size: 0.72–0.97 of its wall time a step at 10k, 0.75–0.87 at 50k,
    0.79–0.85 at 100k.
  - **The estimate is the largest overhead and the noisiest.** It costs 33–57 µs a step at 10k, about 20 ms for each
    of 30 estimates. It reads two maxima back each of its 100 iterations, so it waits on the host 200 times; its spread
    across runs is most of the 10k run's.
  - **The reads are the GPU's step.** A monitor read waits for the steps queued since the last, so the reads' time
    is close to the GPU's time a step: about 45 µs at 10k, 80 at 50k, 120 at 100k. Leg 0's GPU time was 58, 88 and
    125 µs.
  - **Launching costs 10–15 µs a step**, the step's values kernel and graph launch.
  - **Real time at 10k** needs 85.6 µs. Without the estimate's round trips the step is about 60 µs, so the device-side
    estimate comes first in M6b. At 100k the GPU alone takes about 120 µs against 32.5, so real time there needs
    faster kernels, not fewer overheads.
- **M6b, first: the estimate on the device** (2026-12-13).
  - **What changed.**
    - The power iteration's scalars live in device memory: the shift, its negative inverse, the viscous weight, the
      factor, and a running flag.
    - Two one-thread kernels, `estimate_begin` and `estimate_end`, form them from the maxima's partials with the
      CPU's f32 divisions (`div.rn`).
    - The four estimate kernels that took a scalar by value read it from a one-record slice (`EstimateValues`), as
      the step's kernels read `StepValues`; the CPU executor calls them the same way.
    - `copy_words` takes a guard, so that once an iteration stops, nothing it has kept changes: the quotient's
      terms, the vector returned, and the iterate.
    - One iteration is captured as a graph, with and without the viscous term, and launched once an iteration. The
      host reads only at the end.
  - **Bit for bit, still.**
    - The CPU's runs are unchanged (`cpubase`, word for word).
    - The whole CUDA suite passes, K2's tube run and its 40 estimates included.
    - A new test, a block with every node held, stops at the first iteration and takes no quotient, at 0, 1 and
      100 iterations, as the CPU does. It fails if the stop at a zero iterate is broken.
  - **Measured**, three runs each:

    | Mesh | Wall a step | Simulated over wall | Host: estimates, reads, phases (µs a step) |
    |---|---|---|---|
    | 10k | 66.9–68.1 µs | **1.26–1.28** | 7.6–7.8, 47–50, 10–12 |
    | 50k | 103.5–104.0 µs | 0.46 | 14.0, 79, 10–11 |
    | 100k | 147.9–148.3 µs | 0.22 | 21.2, 117, 10 |

    The 10k run is faster than real time, by about a quarter, and its spread is gone. The estimate costs a fifth of
    what it did, 14 % at 50k: what is left is its GPU time.
  - **The review** (a cold one, with experiments on the GPU) found no wrong output. The device iteration matched the
    CPU in every path, including stops after the first iteration, which it reached two ways:
    - a perturbation of 1e-12 stops at a zero next iterate;
    - the viscous block at a weight of 1e38 stops at a zero or `NaN` iterate.
    Its findings, fixed:
    - **No test saw the guards.** With either guard removed, the whole suite passed. A new test,
      `an_estimate_that_stops_partway_matches_the_cpu`, runs those stops on every fixture and asserts that some
      stop at the second iteration. It fails with either guard removed.
    - **The iterate's guard keeps nothing the result reads.** The docs no longer say it does.
    - **The device ran on past a stop.** The host now reads the flags after iterations 1, 2, 4, 8, …, so launches end
      within twice the stop's count, as the CPU breaks. The timing is unchanged: 67.4 µs a step at 10k.
    - **Nothing pinned `EstimateValues` and `StepValues`** against the offsets the hand-written PTX writes them at. A
      unit test does now.
- **M6c, drawn live** (2026-12-13): `examples/sim-soft-explicit/tube-live`
  (`cargo run --release -p example-sim-soft-explicit-tube-live`).
  - **The app.**
    - A simulation thread builds the device, the model and the mandrel once, then runs Leg 0's run from rest on a
      fresh CUDA executor each time the window asks.
    - Each run is paced to the wall clock, or unpaced with `--max`.
    - About 60 times a second it reads a snapshot and hands the window each node's position and hoop stretch.
    - The window colours the tube's surface by hoop stretch (blue at rest to red at 5 %; the outer wall reaches
      about 3 %, the hidden bore the mandrel's 10 %). It poses the mandrel at its tip, and shows simulated time,
      wall time and their ratio, with "slow motion" below 1 and "behind" short of the pace asked for.
    - The first run waits until the window has drawn 90 frames: started with the program, it ran while Bevy compiled
      its shaders, and the window drew 9 frames a second of it. R runs it again.
  - **Measured** on the RTX 4070 Ti, the window drawing as the GPU steps (after the review below):

    | Mesh | Paced | Simulated over wall | New states drawn a second | Window frames a second |
    |---|---|---|---|---|
    | 10k | 1× | 1.00: 1.235 s in 1.236 s | 61 | 224 |
    | 10k | unpaced | **1.11** | 61 | 219 |
    | 50k | 1× | 0.39, slow motion | 60 | 220 |

  - **The gate holds**: Leg 0's 10k run, from rest to the end of the hold, keeps real time with a margin of about a
    tenth, a new state drawn 60 times a second. Sharing the GPU with the window and its 60 reads a second costs about
    an eighth of the headless 1.26–1.28.
  - **The review** of the app found no fault in its pacing, geometry, axes or threading. It found:
    - a panic on the simulation thread left the window frozen;
    - `--speed 0` or a negative speed busy-looped forever;
    - with no device, "press R" was offered to no avail;
    - the colours were sRGB values given as linear ones, and so washed out;
    - the pace was read against 1, not the speed asked for;
    - "frames a second" counted redraws, not new states;
    - the README called a 10 mm radius a 10 mm bore;
    - unknown arguments were ignored.
    All are fixed, with three unit tests: the command line, the pace's words, and the colour scale.
- **The gate.**
  - M6a's table, measured.
  - Every M6b change bit for bit, M5's suite and the tube's run included.
  - The app shows Leg 0's 10k run from rest to the end of the hold at simulated over wall time of at least 1, on
    the 4070 Ti, with the frame rate kept. 50k and 100k are reported, not gated.
- **M6 is done; the gate held** (2026-12-13):
  - M6a measured, against Leg 0, at every size;
  - M6b's first change bit for bit and measured;
  - M6c's view keeps real time on the 10k run.

  Left from M6b's list, not needed for the gate:
  - several steps a graph;
  - fewer kernels a step;
  - the spike's tuning;
  - `contact`'s fixed cost.

  Real time at 50k (0.46 headless) and 100k (0.22) needs those and faster kernels: at 100k the GPU alone takes about
  120 µs of the 32.5 a step allows.
- **Risks.**
  - The window and CUDA share the GPU. Windows time-slices graphics and compute, so a frame may delay steps; M6c
    measures it.
  - Real time may need several steps a graph, and then the drawn state lags the newest step by up to that many
    steps. At 10k that is under a millisecond of simulated time.

## 6. Not decided here

- Whether the wgpu executor's hand-written WGSL kernels move onto the dialect too, which would make all three executors
  single-sourced.
- The rocket's coupling design: §1's "then". Its plan is `SOFT_ROCKET_CATCH_PLAN.md` (2026-12-13).
