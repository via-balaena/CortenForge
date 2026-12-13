# The PTX spike: the shared soft-body math on CUDA's driver API

2026-12-12. A plan, written before any code or run. The spike is throwaway and lives outside the repo, as the
single-source spike did (`SOFT_CONTACT_ARCHITECTURE_RECON.md` §13); its results, and the choices taken before it, are
recorded here.

## 1. Why

- **The decision.** Jon, 2026-12-12: the explicit soft executor's GPU work targets *"cuda or the level below cuda"*,
  in place of Metal. Beyond it is Tet10 on the GPU; the executor is Tet4 today (`sim/L0/soft-explicit/src/shared/element.rs`,
  `ExplicitModel`'s `[u32; 4]` elements).
- **The level below CUDA C is PTX**, NVIDIA's virtual instruction set: what nvcc and NVRTC emit, and what the driver
  compiles for the card it runs on (`cuModuleLoadDataEx`). SASS, the level below that, is out: NVIDIA publishes no
  assembler for it, it changes with every architecture, and the driver's compiler already allocates registers and
  schedules from PTX.
- **What it would give** that wgpu does not: control of every rounding (no FMA the source did not write), so the GPU's
  f32 can equal the CPU's bit for bit; CUDA Graphs, a step's dispatches as one launch; and no runtime dependency but the
  driver, if the PTX is generated and committed as `shared.wgsl` is.
- **What it reverses.** The character spec's decision 4, *"GPU work goes through wgpu with no vendor API"*
  (`SOFT_BODY_CHARACTER_SIM_SPEC.md:326`). It is amended after the spike, on its results.
- **The machine.** Windows 11; RTX 4070 Ti (Ada, sm_89, 12 GiB; 504 GB/s by specification); driver 621.47, CUDA 13.5
  driver API; `nvcuda.dll` present; no CUDA toolkit (no `nvcc`, no `CUDA_PATH`). wgpu takes Vulkan here
  (`sim/L0/gpu/src/context.rs:84` asks for Metal or Vulkan).
- **What already runs here.** `cargo test --release -p sim-gpu --lib soft`: 15 passed on Vulkan (2026-12-12), among
  them `every_phase_matches_the_cpu_at_f32_on_every_fixture`. `three_runs_on_metal_repeat_bit_for_bit` returned early:
  it runs only on Metal (`sim/L0/gpu/src/soft/tests/gates.rs`). Every timing in the recon is the M4 Pro's; §17e's
  "not measured" list ends with "the 4070 Ti".

## 2. The questions

- **Q1, toolchain.** Can `sim-wgsl-gen`'s subset be emitted as PTX that the driver loads, on stable Rust, with no CUDA
  toolkit and no C compiler?
- **Q2, speed.** Does that PTX run as fast as the translator's WGSL run through Vulkan, on the same card?
- **Q3, bits.** Does the PTX's f32 equal the CPU's (`sim_soft_explicit::f32`) bit for bit?
- **Q4, launches.** What does a step's chain of dispatches cost as one Vulkan pass, as a pass a dispatch, as CUDA
  launches on a stream, and as one CUDA Graph?
- **Leg 0, the baseline** (no new code): the wgpu executor as it is, on this card (§8).

**Not answered here:** the executor's orchestration in PTX (gathers, contact, reductions and the power iteration:
`soft.wgsl`'s 21 entry points, 792 lines), which is the larger part of step 2; the bindings the repo ships; a whole step's
speed on CUDA; Tet10.

## 3. The PTX emitter (prototype)

A second emitter over the same checked syntax tree as the WGSL one (`sim/L0/wgsl-gen/src/emit.rs`): the same subset,
refusals and type tracking. Its rules, set now:

- **Header:** `.version 7.8`, `.target sm_89`, `.address_size 64`. 7.8 is taken to be the first ISA version with
  sm_89 (unchecked; the PTX ISA's target table decides, and the JIT's error log would say).
- **Bindings to registers.** Each `let` is a fresh virtual register. PTX's registers are unlimited and the subset has no
  mutation, so the source is already in single-assignment form. Arrays (indexed only by literals) and structs are
  flattened to one register per scalar.
- **Arithmetic on `R`:** `add.rn.f32`, `sub.rn.f32`, `mul.rn.f32`. The explicit `.rn` is what keeps the JIT from fusing a
  multiply and an add (PTX ISA, `add` and `mul`: without a rounding modifier they may be contracted to an FMA; with one
  they are treated conservatively). Rust fuses neither; the workspace's `suboptimal_flops = "allow"` exists for that.
- **Exact functions:** `/` as `div.rn.f32` and `sqrt` as `sqrt.rn.f32`, both correctly rounded as on the CPU; `floor`
  as `cvt.rmi.f32.f32`; `abs` as `abs.f32`. No `.ftz` anywhere: subnormals are kept, as on x86-64.
- **`min`, `max`, `clamp`** are emitted to Rust's semantics. Rust's `clamp` returns NaN for a NaN input, which
  `max.NaN.f32` then `min.NaN.f32` (sm_80+) give; `min` and `max` return the operand that is not NaN, as PTX's plain
  forms do. Rust leaves `min`/`max` of `+0` and `−0` unspecified; Q3's edge inputs report what each side gives.
- **`ln`:** PTX has no correctly rounded logarithm. The prototype emits `lg2.approx.f32` times ln 2. The CPU's `ln` is
  the platform's `logf` (the UCRT's here), so a bit-for-bit `ln` is not the case across CPUs today either. Today `ln`
  runs only in `ln_1p`'s direct arm, `|x| > 0.25` (`material.rs:80`).
- **`if`/`else`:** `setp` and `selp`, both arms evaluated, as the WGSL `select` is.
- **Casts:** `cvt.rn.f32.u32` and `cvt.rn.f32.s32`; `R` to an integer as the WGSL emitter defines it.
- **Calls, two arms (measured in Q2):** (i) each shared function as a `.func`, called; (ii) every call inlined by the
  translator. Whether the JIT inlines a `.func` is not known; the two arms measure it.
- **Entry points are hand-written**, as the WGSL ones are: load the item's inputs from global memory, call, store.
- **Loading:** `cuModuleLoadDataEx` with the JIT's info and error logs captured, the info log verbose. That log gives
  each kernel's registers and spills, which needs no toolkit.
- **Bindings:** choice 1 (§9).

The §13 translator was 148 lines in its spike. The PTX emitter's size is reported; no bar is set on it.

## 4. The kernels and inputs

| Kernel | Shared function | In → out | Why |
|---|---|---|---|
| K1 | `first_piola` (`material.rs:171`): the compressible Yeoh P(F), with `ln_1p` | H (9) and a material (5) → P (9) | §13's kernel, as the tree has it now |
| K2 | `ln_1p` (`material.rs:80`) | x → ln(1 + x) | isolates the one function in the shared math that is not exact in IEEE |
| K3 | `tet4_elastic_forces` (`element.rs:82`) | u (12), edge inverse (9), rest volume, material, pressure → forces (12) | the executor's per-element body |

- **Material:** Ecoflex 00-30 as the tube runs it (μ = 23 kPa, ρ = 1070 kg/m³, `sim/L0/soft-explicit/examples/tube.rs`)
  at ν = 0.495, with C₂ = 0 and, chosen here, C₂ = μ/10 so the Yeoh term runs.
- **Timed inputs,** seeded, at 100k, 300k and 1M items (§13's sizes): H's entries uniform in [−0.3, 0.3]; for K3,
  random Tet4s of positive volume and their rest data computed in f64 by `ExplicitModel`'s rule, displacements uniform
  in ±0.3 of the shortest edge, and the pressure from K1's λ term.
- **Edge inputs** (Q3 only, not timed): H = 0; J − 1 on and either side of ±0.25 (`ln_1p`'s switch); J → 0⁺; J ≤ 0
  (`guarded_dilation`); subnormal entries; signed zeros; one NaN in each input field.
- **K2 runs exhaustively:** every f32 in (−1, 4], about 2.1 billion values, in chunks, CPU against GPU.

## 5. The instrument

- **GPU time on both APIs:** wgpu timestamps around a pass of 50 back-to-back dispatches (§13's instrument); CUDA
  events around 50 back-to-back launches on one stream. A kernel's time is a batch's over 50.
- **Fairness:** one process and one card, both APIs live. The same array-of-structs layout and buffer contents on both;
  64 threads a workgroup and a block (the executor's). The WGSL keeps naga's bounds checks, which cost nothing
  measurable on Metal (§13a) and are not measured here.
- **Rounds:** a warm-up, then 10 rounds, each running every arm once, the order reversed on alternate rounds so a
  drift falls on every arm alike (§17e's rule). Two runs on separate days, each its own baseline (§13a's).
- **Clocks** are not locked: that needs an administrator. `nvidia-smi` logs the SM and memory clocks, temperature and
  power before and after each run. A run counts only if every arm's spread (slowest round over fastest) is under 5 %;
  otherwise it is repeated with locked clocks (`nvidia-smi -lgc`, Jon at an administrator prompt).
- **The JIT's cache:** the first load runs with `CUDA_CACHE_DISABLE=1`; the cold and warm load times are reported.
- **Q4's instrument:** a chain of N kernels, N being the dispatches a step records in `sim/L0/gpu/src/soft.rs`. N is
  counted from the code before the run and written here. Each kernel loads and stores one value per node of the 10k tube.
  - Arms: (a) wgpu, the chain in one pass; (b) wgpu, a pass a dispatch; (c) CUDA, N launches on one stream;
    (d) a CUDA Graph of the N nodes, instantiated once and launched once a step.
  - Each arm runs 1000 steps, with the host's wall time taken around them and one wait at the end, plus the GPU's own time.
  - Reported: µs a step, and µs a dispatch.
  - For comparison, the Metal figure: 12–22 µs a pass beyond its dispatches (`soft.rs:13`).

## 6. The bars, set before the run

| | Bar | Read as |
|---|---|---|
| B1 | Builds on the workspace's stable Rust with no CUDA toolkit on the machine and no build script that compiles C; runs with only the driver | pass / fail |
| B2 | The JIT loads every kernel with an empty error log, and the info log shows no spills | pass / fail |
| B3 | PTX time ≤ 1.10 × the WGSL-on-Vulkan time, for K1 and K3, at every size, in both runs (§13's bar) | ratio |
| B4 | K1 and K3's PTX outputs equal the CPU f32's bit for bit on every input, timed and edge; two NaNs count as equal | differing outputs, 0 to pass |
| B5 | K2 equals the CPU f32 bit for bit on its series arm, `|x| ≤ 0.25`, exhaustively | differing outputs, 0 to pass |

**Reported, with no bar:**
- K2's direct arm: its error in ulps against the CPU's `ln`, and against f64 rounded to f32.
- The WGSL-on-Vulkan outputs against the CPU f32, as a control: what wgpu gives with no say over fusion.
- The `.func` arm against the inlined arm.
- Registers per kernel.
- Q4's table.
- The emitter's size.

## 7. What each outcome decides

- **B1–B5 pass:**
  - Step 2, the CUDA executor on the Tet4 tube, is built on translator-emitted PTX.
  - The emitter lands in `sim-wgsl-gen` with its tests, and the generated PTX gets a freshness check as `shared.wgsl` has.
  - The spec's decision 4 is amended.
  - Bit for bit against the CPU becomes the CUDA executor's conformance gate; it stays a tolerance for the wgpu one.
  - CUDA's tests run only on a machine with an NVIDIA driver: CI has none, and runs the GPU path on lavapipe.
- **B3 fails:** first the registers, the spills and the `.func` against inlined arms. If the PTX is still slower,
  choice 2's arm, the same kernels as CUDA C through NVRTC, says whether the gap is in our PTX or in the driver path. If
  NVRTC's is fast, the level becomes CUDA C, and the recon's "no C toolchain" rule is relaxed for NVRTC's library:
  Jon's call.
- **B4 fails on arithmetic:** a defect in the emitter, or a fusion the JIT made despite `.rn`. It is found before step
  2, or bit for bit falls back to a tolerance.
- **B5's direct arm:** if Jon wants bit for bit through `ln` as well, `ln` is written in the shared math. That needs
  `to_bits`/`from_bits` in the subset (WGSL's `bitcast`, PTX's `mov.b32`). Otherwise the direct arm keeps a tolerance.
  Decided after the run, on its ulps.
- **Q4:** if one CUDA Graph a step beats one Vulkan pass a step by more than both arms' spread, the CUDA executor
  records one graph a step. "One pass a step" was Metal's rule, and is re-read here.
- **B1 or B2 fails:** the level is CUDA C with a toolkit installed: Jon's call.

## 8. Leg 0: the wgpu executor on this card

Run before the spike, with no new physics code:
- **Repeatability on Vulkan.** The repeat gate's body, three runs of 1000 steps of the tube fixture, run on Vulkan by a
  local patch that is not committed. The CUDA executor will be held to whatever wgpu gives here.
- **Step time** on the tube at 10k, 50k and 100k (`fixtures::tube::Mesh`): 1000 steps after 100, at one pass a step
  and at a pass a dispatch, with the kernels' shares read as §17e reads them.
- **A streaming copy's rate** (§17e's copy: 64 MiB, the median of 50) against the card's 504 GB/s.
- §17e's probe (`step7_gpu_kernels`) runs on the product scan, which is not on this machine
  (`~/scans/base_mold.cleaned.stl`): choice 3.

## 9. Choices for Jon before the run

**Decided (Jon, 2026-12-12):** cudarc for the spike (1); the toolkit installed for development only (2); Leg 0 on
generated objects, the tube fixture first, with scans later (3); the spike outside the repo (4).

1. **Bindings for the spike:** cudarc's driver API, loaded at run time, its CUDA version pinned because no toolkit is
   here to detect one; or bindings of our own over `nvcuda.dll`, about 25 functions. Recommended: cudarc for the
   throwaway spike; the repo's bindings are chosen at step 2.
2. **A reference arm:** install the CUDA toolkit on this machine, for development only and never a repo dependency. It
   gives (a) the same kernels as CUDA C through NVRTC, B3's fallback reading, and (b) `cuobjdump -sass`, to read what
   the JIT made. Recommended: yes. Without it, B3 has no CUDA C reading and the machine code goes unread.
3. **The product scan:** copy it from the Mac so §17e's probe runs here, or run Leg 0 on the tube fixture only.
4. **Where the spike lives:** outside the repo (recommended, §13's precedent) or on a branch.

## 10. Results

### 10a. Leg 0: the wgpu executor on Vulkan, RTX 4070 Ti (2026-12-12)

The probe is outside the repo (`cf-spikes/ptx-spike/leg0`, path dependencies on `sim-gpu` and `sim-soft-explicit` at
`dad7c470`). Its logs are kept locally. Each run is plan §15b's case 0, the tube example's defaults: frictionless, the
grid at A/20, a hold of 0.2 s, loading over 10 T_s, Ecoflex 00-30 with its viscosity, and selective ANP. The whole run
is from rest to the end of the hold. Runs went in the order wall, one pass, split, split, one pass, wall. The GPU was
at P0, 2835 MHz SM and 10501 MHz memory, after the runs.

- **Repeatability.** The repeat gate's body, three runs of 1000 tube steps, run on Vulkan by a local patch (reverted):
  bit for bit. It holds here as on Metal.
- **The copy:** 428 GB/s read and written, 0.85 of the card's 504 GB/s. Host-timed, the median of 10 batches of 50
  copies of 64 MiB. The M4 Pro read 0.86–0.88 of its specification (§17e).

| Mesh | Nodes / elements | Steps | Wall a step (wall runs) | GPU step passes a step (one pass) | GPU over wall | Split: passes a step, GPU a step |
|---|---|---|---|---|---|---|
| 10k | 2 304 / 9 792 | 14 433 | 120.1–126.7 µs | 58.2 µs | 0.54–0.56 | 14.08, 67.1 µs |
| 50k | 10 368 / 50 400 | 26 053 | 163.9–167.1 µs | 88.1 µs | 0.59–0.61 | 14.08, 98.3 µs |
| 100k | 19 712 / 99 072 | 37 993 | 209.0–209.6 µs | 124.5 µs | 0.69 | 14.08, 133.3 µs |

- **The host holds the step.** The GPU is busy 0.54–0.69 of the wall time. The rest, 62–85 µs a step, is the host's
  work, and it barely grows with the mesh. That is the cost Q4 puts a number on, and the one a CUDA Graph would remove.
- **A pass costs little on the GPU here.** Split into a pass a dispatch, a step's GPU time grows by about 0.7 µs a pass
  (9 µs over 13 more passes at every size), against Metal's 12–22 µs (`soft.rs:13`). The host's time grows by about
  10–13 µs a pass.
- **The kernels, split, at 100k** (shares of the step passes): `elastic_element_forces` 0.21, `viscous_element_forces`
  0.19, `contact` 0.17, `gather_forces` (two dispatches) 0.15, `gather_volume_changes` 0.07, everything else under 0.05.
  At 10k, `contact` holds 0.30.
- **`contact` costs about 20 µs a dispatch at every size** (19.9, 20.2, 22.4 µs from 2 304 to 19 712 nodes): it is held
  by something other than its item count, which is not measured here. The four reductions cost 3–5 µs each at every
  size.
- **Real time:** the run is 1.235 s of simulated time. The 10k tube took 1.40–1.48 times that, the 100k 6.4 times.

Not measured: why `contact` does not scale with its items; where the host's time a step goes; the CPU executor here.

### 10b. The spike's runs (2026-12-12, run 1 of 2)

The code is in `cf-spikes/ptx-spike/ptx`, outside the repo; the logs are in its `logs/`. The emitter is 697 lines of
Rust (`emit.rs`, with the entry-point builder and the diagnostic switches), written against `syn`, separate from
`sim-wgsl-gen`. It reads
`linalg.rs`, `material.rs` and `element.rs` as they are at `dad7c470`. It inlines every call (arm ii); arm (i),
`.func` calls, was not built.

**B1, toolchain: pass.** It builds on stable Rust 1.96 with cudarc 0.19.10 (`driver`, `nvrtc` for its `Ptx` type
only, `dynamic-loading`, pinned to `cuda-13040`). No toolkit, no build script that compiles C. It runs with only the
driver.

**B2, loading: pass.** The JIT loads every kernel at `.version 7.8`, `.target sm_89` with no error. That settles the
ISA version for sm_89. Its info log came back empty, so registers and local memory were read from the function
attributes instead:

| Kernel | Calls inlined | PTX lines | Registers | Local bytes |
|---|---|---|---|---|
| K1 | 33 | 337 | 41 | 0 |
| K2 | 1 | 66 | 16 | 0 |
| K3 | 34 | 423 | 48 | 0 |

The first load took 285 ms with `CUDA_CACHE_DISABLE=1`, and 0.4 ms from the cache. Creating the context took 82–130 ms.

**B4, bits: pass for K3, fail as written for K1, and the cause is `ln`.**
- **K3** (`tet4_elastic_forces`): 0 of 12 000 000 random outputs and 0 of 1 128 edge outputs differ from the CPU f32,
  at C₂ = 0 and at C₂ = μ/10.
- **K1** (`first_piola`) differs on about 30 % of its outputs, at both materials. Every differing record has its
  dilation past ±0.25, in `ln_1p`'s direct arm, which calls `ln`. Records in the series arm match: 0 of 569 716
  random, 0 of 73 edge.
- **The WGSL on Vulkan, the control,** differs from the CPU on 61–70 % of K1's and K3's outputs. It also gives a
  number where the CPU gives NaN, or the reverse, on 3 of K3's edge outputs. That is wgpu with no say over fusion.

**B5, `ln_1p`'s series arm, exhaustive: pass.** 0 of 2 097 152 002 values with `|x| ≤ 0.25` differ.

**Reported with no bar.**
- **`ln_1p`'s direct arm.** It is `lg2.approx.f32` times ln 2. Over all 50 331 647 values in (−1, 4] with
  `|x| > 0.25`, 59 % differ from the CPU, by at most 6 ulps (histogram 0: 20.4M, 1: 21.1M, 2: 6.7M, 3–4: 2.0M,
  5–8: 63k). Against f64 `ln_1p` rounded to f32, the CPU's f32 (`(1 + x).ln()`, the UCRT's `logf`) is off on 16.1M
  values by up to 4 ulps, the PTX on 31.7M by up to 9.
- **K0, the methods.** `abs`, `sqrt`, `floor`, `clamp`, `/` and `!=` match Rust on every pair of 16 edge values,
  NaN, infinities and subnormals among them. `min` and `max` of `+0` and `−0` give opposite signs on x86 and on the
  GPU. Rust leaves that case unspecified, and ARM's `fmaxnm` agrees with the GPU, so the CPU is not consistent there
  either.

**B3, speed: fail as written, and the runs are void by the spread rule.** Results are in ns an item, the median of
10 rounds of 50 back-to-back dispatches, CUDA launched on a stream.

| | 100k | 300k | 1M |
|---|---|---|---|
| K1, PTX over WGSL (run 1 / run 2) | 1.16 / 1.14 | 1.43 / 1.40 | 1.01 / 1.00 |
| K3, PTX over WGSL | 1.29 / 1.27 | 1.26 / 1.26 | 0.99 / 0.99 |

Several arms' spreads were over 5 %, up to 1.50. The first run's 3-batch warm-up started from P8; run 2 added 1 s of
warm-up and rotated the arms' order. Where the data does not fit in L2 (1M, 72 MB), both arms run at the copy's rate.
At 300k (21.6 MB), the data fits in the 48 MB L2, and the PTX is slower.

**What the gap is.** These are diagnostics, run after B3 failed and not pre-registered.
- **Not the exact rule.** Arms with fusion allowed (`add.f32`/`mul.f32` with no `.rn`), and with fusion plus
  `div.full`, ran within the spread of the exact arm. Read-only loads (`ld.global.nc`) changed nothing.
- **Launch gaps.** A copy kernel in both APIs ran the same through Vulkan's pass and through a CUDA Graph at every
  size: 0.0079, 0.0109–0.0110 and 0.0183 ns an item. Launched on a stream, it was 0.0112 at the smallest size, about
  3 µs a launch of gap under Windows' WDDM. Having a Vulkan context alive or not changed nothing.
- **Occupancy.** At 64 threads a block, an SM holds at most 24 blocks, and K1's 41 registers allow 21.
  `.maxnreg 40` with value numbering in the emitter (identical pure instructions emitted once) moved the PTX, run as
  graphs, against Vulkan's pass:

| | 100k | 300k | 1M |
|---|---|---|---|
| K1: exact / `.maxnreg 40` + value numbering | 1.00 / **0.65** | 1.32 / **0.88** | 0.99 / 1.01 |
| K3 | 1.19 / **0.82** | 1.15 / **0.79** | 0.99 / 1.04 |

  The tuned kernels spill 24 bytes (K1) and 64 bytes (K3) to local memory, which B2 as written would refuse. They are
  bit for bit the same as the exact ones on every input in B4 and B5, as they must be: neither change alters an
  instruction's arithmetic. Value numbering alone raised the registers (K1 41 → 48) and did not help; `.maxnreg 40`
  alone helped K1 and not K3.
- **Not measured:** what Vulkan's compiler chose, since there is no tool here to read it; NVRTC's code (choice 2,
  the toolkit, is not installed yet).

**Q4, a step's dispatches.** A step is 14 dependent dispatches (Leg 0: 14.08) of a kernel that loads and stores one
value a node, ping-ponging between two buffers. Each arm ran 1000 steps, and the second of two runs is reported. Wall
is the host's time with one wait at the end; GPU is the span from the first dispatch to the last.

| µs a step, wall (GPU) | 10k (2 304 nodes) | 50k (10 368) | 100k (19 712) |
|---|---|---|---|
| wgpu, one pass a step, a submit a step | 42.9 (41.9) | 42.8 (41.9) | 41.0 (40.0) |
| wgpu, one pass a step, 64 steps a submit | 23.8 (20.5) | 23.6 (20.8) | 24.8 (21.0) |
| wgpu, a pass a dispatch, a submit a step | 83.3 (82.2) | 81.0 (79.9) | 81.2 (80.1) |
| CUDA, launches on a stream | 102.2 (102.2) | 98.9 (98.9) | 89.2 (89.1) |
| **CUDA, one graph a step** | **11.1 (11.1)** | **12.1 (12.1)** | **12.9 (12.9)** |
| CUDA, one graph of 50 steps | 9.9 (9.8) | 11.0 (10.8) | 11.7 (11.7) |

- **A graph a step costs about 0.8 µs a dependent dispatch,** against about 1.5 µs for wgpu's barriers inside one
  pass, and it takes the host off the step's critical path.
- **Plain CUDA launches are the worst arm here,** at 6–7 µs each under WDDM.
- **A projection, not a measurement:** Leg 0's 10k step is 120 µs wall over 58 µs of GPU. A whole step as one graph
  would put its wall near its GPU time, and its dispatch floor near 11 µs rather than about 20.

### 10c. What run 1 decides (§7), and what is left

- **B1, B2, B5 pass. B4 passes wherever `ln` does not run.** The `ln` arm is Jon's call (§7). Either `ln` is written
  in the shared math, which needs `to_bits`/`from_bits` in the subset, or the direct arm keeps a tolerance.
- **B3 fails as pre-registered.** The diagnosis found two changes, a graph per batch and `.maxnreg 40` with value
  numbering. With both, the PTX is 0.65–1.04 times Vulkan's pass. Found after the fact, it does not count until it is
  re-run under its own bar:
  - **B3′:** the tuned emitter, as graphs of 50 launches, ≤ 1.10 times the WGSL on Vulkan, for K1 and K3 at every
    size, in two runs on separate days, every arm's spread under 5 %. Clocks are locked if the spread rule fails again.
- **Q4 decides the executor's shape:** one CUDA Graph a step, or a graph of many steps. "One pass a step" was Metal's
  rule; on this card the graph is cheaper by about 2 times than wgpu's best, and by 8–9 times than launches.
- **Left for run 2:**
  - B3′, run 2;
  - the NVRTC reference arm and reading the SASS, once the toolkit is in (choice 2);
  - arm (i), `.func` calls;
  - the spread rule met throughout.

### 10d. `ln` in the shared math (decided, Jon, 2026-12-12)

- **Decided:** `ln` is written in the shared math (`material.rs`) and taken out of the translator's method table, so
  no backend's logarithm can come back.
- **It needed no change to the subset.** §7 expected `to_bits`/`from_bits`, but `to_bits` is `u32` at f32 and `u64`
  at f64, so one source cannot use it.
- **How `ln v` works.**
  - `v` is clamped to `[2⁻¹²⁶, 2¹²⁷]`.
  - It is brought to `m · 2ᵉ`, with `m` in `[√½, √2)`, by 14 conditional scalings by powers of two, which are exact.
  - The result is `e ln2_high − ((c − e ln2_low) − f)`, fdlibm's arrangement, with `f = m − 1` exact and
    `c = f − ln(1 + f)` from the same atanh series as before.
  - `ln_1p`'s series arm uses the same correction, `x − c(x)`.
- **Its accuracy, against the standard library** (`tests/elasticity.rs`):
  - `ln`: within 1 ulp of f64's `ln` rounded to f32, at every 997th f32 of its range; 1.0 ε relative at f64.
  - `ln_1p`: 2.0 ε at f64 and 1.9 f32 ε, within its existing bound of 4.
  - A first version, which summed the series as one term, read 3 ulps at f32, and was replaced.
- **The spike's bits, rerun on the new shared math** (exact emitter):
  - K1: 0 of 9 000 000 random and 0 of 828 edge outputs differ, at both materials. That includes the 430 284 random
    records through `ln`.
  - K2, every f32 in (−1, 4]: 0 differ on either arm.
  - K3: unchanged, 0.
  - **B4 and B5 now pass on every input.**
  - Against f64 `ln_1p` rounded to f32, CPU and PTX are off on the same 18 589 172 values, by at most 4 ulps. That is
    the rounding of `1 + x`.
  - The WGSL control on K2 now differs on 5 % of values, by at most 2 ulps.

## 11. Afterwards

The results are recorded here: the tables, each run's machine state, and the logs, kept locally. Then the spec
amendment, then step 2: the CUDA executor on the Tet4 tube, against the CPU executor and the wgpu one. Tet10 comes after
that, in the shared math, where every executor picks it up from the one source.
