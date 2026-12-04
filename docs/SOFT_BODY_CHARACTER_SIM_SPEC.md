# Soft-body character simulation — spec

> **Status: a corrected draft with its decisions taken; not scheduled.** Written
> 2026-12-03 from a draft prepared outside this repo — a four-layer real-time design over
> an offline FEM bake, on Godot 4, C++20, Eigen, Jolt, CUDA, fTetWild and PyTorch — and
> re-grounded on CortenForge at `a2238cb7`. The 0.10 release comes first.
>
> Each statement carries its kind: **in the tree** (a `path:line`, a test, or a pinned
> dependency shows it), **to build** (absent; the search is given where it matters),
> **target** (a figure nobody has measured), **measured** (when, where and how), or
> **decided** (a choice of 2026-12-03, with its reason and, where one applies, what would
> reverse it; §9 lists them). Anything else is **open** (§9).

## 1. What it is for

A real-time soft-body character: a skeleton-driven body whose tissue bulges, bends,
settles and dents under contact, at 90 Hz on a PC VR headset, its high-fidelity
simulation done offline and only precomputed models evaluated per frame. From the draft:

- **Goals.** Pose-dependent shape at near-FEM fidelity without hand-authored correctives;
  secondary motion (momentum, settling) that responds to any motion, not only trained
  clips; stable local contact deformation from hands, props and other bodies, two
  characters touching included; cloth and strands colliding with the deformed body; an
  open asset pipeline.
- **Non-goals (v1).** Tearing, cutting or fracture; fluids; network-only learned dynamics;
  mobile and standalone headsets.
- **Success criteria — targets.** Surface error against the full-order Tet10 solve under
  2 mm mean and 8 mm max on held-out poses; a full character (body, contact, cloth,
  strands) within 4 ms GPU and 1.5 ms CPU per frame at 90 Hz; zero blow-ups over a
  10-hour stress suite; a new character baked in under 24 hours of unattended compute.

**Terms.** *Tet4*, *Tet10*: linear and quadratic tetrahedral elements. *SDF*: signed
distance field. The *full-order* solve: sim-soft's implicit (backward-Euler Newton)
finite-element solve on the whole mesh. A *subspace*: a basis `U` of a region's
displacement, so the region's state is its mode coordinates `q`. *POD* (proper orthogonal
decomposition) builds `U` from recorded solves; *PCA* is the same construction on a
learned quantity. *Hyper-reduction* (the draft's "cubature"; ECSW, energy-conserving
sampling and weighting, in this repo's recon) evaluates forces on a weighted sample of
elements. *IPC*: incremental-potential contact. *XPBD*: extended position-based dynamics.
*Explicit*: the central-difference solver of `sim/L0/soft-explicit`. *MLP*: a multilayer
perceptron. *DOF*: degree of freedom.

## 2. The rules it is built under

- **In the tree:** `cargo xtask native-build` asserts that the crates.io release set —
  the `cortenforge` facade's closure — compiles and ships no C++
  (`xtask/src/native_build.rs:20-25`). **Decided:** this design's crates are held to the
  same rule whether or not they join that set.
- **Decided:** a non-Rust tool enters only as an outside oracle, producing reference data
  that Rust tests check, as `sim/L0/tests/scripts/gen_conformance_reference.py` does for
  MuJoCo.
- **Decided:** the runtime is a fast path graded against sim-soft, which stays the
  reference. It sits outside sim-soft's own ceiling, which excludes a skinning layer and
  a secondary-motion module
  (`docs/studies/soft_body_architecture/src/00-context/01-ceiling/00-definitions.md:24-26`).

| Draft | Here | Kind |
|---|---|---|
| Offline Tet10 Neo-Hookean FEM in C++/CUDA | sim-soft, CPU, `f64` (`CpuNewtonSolver`, `sim/L0/soft/src/solver/backward_euler/mod.rs:164`) | in the tree; decided (§9) |
| Eigen | `nalgebra`, `faer` (`sim/L0/soft/Cargo.toml:148`, `:176`) | in the tree |
| Jolt Physics | sim-core, MuJoCo-aligned (`sim/L0/core/src/lib.rs:3`); soft–rigid coupling (`StaggeredCoupling`, `sim/L1/coupling/src/lib.rs:89`) | in the tree |
| GLSL compute | wgpu (`sim/L0/gpu/Cargo.toml:19`) | in the tree |
| fTetWild | SDF → tetrahedra (§4.1) | decided |
| PyTorch → ONNX | sim-ml-chassis (§4.6) | decided |
| Godot 4 | Bevy | decided |
| Layers 1–4 in C++20 | §5 | to build |

## 3. Architecture

From the draft: an **offline bake** once per character; a **four-layer runtime** every
frame — skinning (1), a pose corrective (2), per-region reduced dynamics (3), a local
contact layer with cloth and strands (4). Only layer 4 feeds back, its contact forces
entering layer 3.

**Decided: composition in the bind frame, skinned once by Bevy.** Bevy 0.18.1 applies
morph targets and then skins, in its vertex shader (bevy_pbr 0.18.1, src/render/mesh.wgsl
lines 39 and 47). So:

```text
vertex = skin(bind + corrective + U·q + local offset)
```

with the corrective and `U·q` as morph targets (their weights the MLP's outputs and `q`),
and layer 4's offset pulled back into the bind frame through each vertex's skinning
transform and written into the mesh before Bevy morphs and skins it. The pull-back, and
the skinned surface that layers 3–4 and the cloth need as data (Bevy produces it only
inside the shader), are to build. Bevy takes at most 256 morph targets
(`MAX_MORPH_WEIGHTS`, bevy_mesh 0.18.1 src/morph.rs line 17), and their texture bounds
vertex count × components (lines 61–66); a body needing more splits into meshes.

## 4. Offline bake, on sim-soft

1. **Volumetric mesh — in the tree.** An SDF is meshed by isosurface stuffing
   (`SdfMeshedTetMesh::from_sdf`, `sim/L0/soft/src/sdf_bridge/sdf_meshed_tet_mesh.rs:528`)
   and enriched to Tet10 (`enrich_tet4_to_tet10`, `sim/L0/soft/src/mesh/enrich.rs:76`); a
   surface mesh goes through its SDF (`mesh/mesh-sdf/src/sdf_adapter.rs:42`). **Decided:**
   that route, because it exists; a direct tetrahedralizer is built only if a surface
   loses detail the accuracy target needs (none is in the workspace: searched tetgen,
   tetwild, delaunay, tetrahedraliz).
2. **Tissue layers — in the tree.** `MaterialField`
   (`sim/L0/soft/src/material/material_field.rs:84`) over a `LayeredScalarField`
   (`sim/L0/soft/src/field/layered.rs:64`), sampled per tet. Painted stiffness maps: to
   build.
3. **Near-incompressible tissue — in the tree, statically.** Pure-displacement Tet10 at
   `ν = 0.49` passes its pre-registered Lamé gate (`tet10_at_nu_0_49_decision_gate`,
   `sim/L0/soft/tests/tet10_lame_decision.rs:1617`) at 40,008 DOF (`:301-302`): 0.0314
   against a 0.10 bar (`:459`, `:524`); its two load rules are not independent evidence
   (`:464-468`). A probe test also reads 0.0191 at `ν = 0.499`, inside the bar
   (`oracle_locking_sensitivity_saturates_beyond_nu_0_49`, `:1835`), so the gate's own
   "`ν = 0.49`, not 0.499 … untested" (`:1609`) is stale. Its limits (`:1585-1604`): a sphere
   inflation — no contact, no distorted mesh — read in mean displacement, the pressure
   field unexamined. In bending Tet10 does not lock (0.8058 against 0.8725; Tet4 0.2341,
   `sim/L0/soft/tests/tet10_bending_locking.rs:57-58`). The materials take any `λ` through
   `from_lame` (`sim/L0/soft/src/material/neo_hookean.rs:44`,
   `sim/L0/soft/src/material/yeoh.rs:75`); only the `(E, ν)` constructors refuse
   `ν ≥ 0.45` (`sim/L0/soft/src/material/neo_hookean.rs:72-73`). **The gap is cost:** one
   static bending solve took 272 Newton iterations at `ν = 0.49`, 19 at 0.30
   (`sim/L0/soft/tests/tet10_bending_locking.rs:119`), and the `#[ignore]`d h/4 confirmation,
   284k DOF, peaked at 7.16 GB over 500 s
   (`sim/L0/soft/tests/tet10_lame_decision.rs:1759-1764`). The bake's cost at a body's
   size is unmeasured.
4. **Bones — in the tree for the full-order solve** (`BoundaryConditions`,
   `sim/L0/soft/src/readout/scene.rs:890`; pose-driven pins, `BondedSandwich`,
   `sim/L1/coupling/src/bonded.rs:140`); driving them from a skeleton is to build.
5. **Snapshots — in the tree for Tet4.** Dynamic solves, and quasi-static ones at zero
   density (`sim/L0/soft/src/solver/backward_euler/config.rs:206-209`); probes through
   IPC with friction (`IpcRigidContact`, `sim/L0/soft/src/contact/ipc.rs:72`); a snapshot
   set (`SnapshotSet`, `sim/L0/soft/src/solver/backward_euler/reduced/snapshot.rs:17`).
   **Tet10 with friction panics** (`sim/L0/soft/tests/tet10_face_contact.rs:395`): to
   build. The draft's counts (20k–50k quasi-static, 5k–10k dynamic frames a character) are
   targets.
6. **Pose-corrective training — decided: sim-ml-chassis.** It is the project's own ML
   crate, and it is intended to run on RISC-V for trusted computing in cooperative-AI
   simulations (planned 2026-12-03, not started); the one CortenForge port written down so
   far is sim-core in an seL4 partition on riscv64imac, in software floating point (the
   Tentzhen project's docs/riscv-computer.md, step 6). Today it has an autograd tape that
   is "CPU `f64` only" with "no graph optimizations — transparency over performance"
   (`sim/L0/ml-chassis/src/autograd/tape.rs:44-46`) and regression pieces, `linear_raw`
   and `mse_loss_batch` (`sim/L0/ml-chassis/src/autograd/mod.rs:22-25`); a training loop
   over them is to build. The draft's per-region MLP over a PCA basis of residuals is
   trained in the bind frame (§3), its PCA basis built with `PodBasis` (§4.7). **Checked
   by** PyTorch as the oracle and Burn, on a backend that compiles no C++, training the
   same network on the same data, to measure what the hand-written loop leaves; a
   shortfall is closed in sim-ml-chassis first. Whether training, or only inference, is
   practical in software floating point is unmeasured.
7. **Subspace bases — in the tree, with two limits.** POD (`PodBasis`,
   `sim/L0/soft/src/solver/backward_euler/reduced/pod.rs:25`) and a reduced Newton solve
   (`ReducedNewtonSolver`, `sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:145`)
   generic over the contact model (`:150`), which it projects
   (`sim/L0/soft/tests/reduced_contact.rs:20-24`; run on Tet4, frictionless, in-sample,
   without gravity, `:81-82`). **Driven constraints are ignored** — prescribed motion is
   "silently ignored" until an inhomogeneous-Dirichlet treatment exists
   (`sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:115-128`), and bones drive
   the tissue: to build. **The basis does not generalise across contact positions**
   (`docs/SIM_SOFT_REALTIME_RECON.md:2073`).
8. **Hyper-reduction — to build.** "R1.1" (the reduced solver's first rung) "has no
   hyper-reduction — every element is still swept"
   (`sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:95-96`). Measured in the
   recon: a reduced step at 5,202 free DOF and `r = 40`, first 72.07 ms
   (`docs/SIM_SOFT_REALTIME_RECON.md:1108-1116`), later a reduced frame of 35.72 ms
   (`:1687`). Its rung's validity-domain gate has no candidate left (`:2710`).
9. **Region coupling** — to build.

## 5. Runtime layers

- **Layer 1 — decided: Bevy's linear blend skinning** (`SkinnedMesh`, bevy_mesh 0.18.1
  src/skinning.rs line 9; `skinning.wgsl`, bevy_pbr 0.18.1), because the corrective is
  trained against the skinning that runs; dual-quaternion skinning is not in v1. No
  skeletal skinning is in the workspace's own code (searched "dual quat", dqs, "linear
  blend", lbs); its other "skinning" hits are K-nearest embeddings onto FEM nodes
  (`sim/L1/sim-bevy-soft/examples/real_disc_bonded.rs:122`) and MJCF `<skin>`, read and
  not drawn (`sim/L0/mjcf/src/types.rs:4636-4642`).
- **Layer 2 — decided: inference on the CPU, into morph weights** (§3), because Bevy
  already applies morph weights in its vertex shader. To build.
- **Layer 3.** The reduced solve, its contact projection and the inertial predictor
  (`InitialGuess::Inertial`, `sim/L0/soft/src/solver/backward_euler/config.rs:192`) are in
  the tree; driven constraints, hyper-reduction, inertial forces from the skinned frame,
  region coupling, damping (absent, `docs/SIM_SOFT_ROADMAP.md:40`) and saved state are to
  build. The draft's "e.g. 180 Hz" substeps and 1–3 Newton iterations are targets; the
  tree's finding is that "reduction cuts `ms/iteration`, never iteration count"
  (`sim/L0/soft/tests/stick_impact.rs:20-23`). **Decided: contact enters layer 3 as
  layer 4's forces**, as the draft has it. The in-tree alternative, IPC inside the reduced
  solve, has run: 181–185 ms a step on 18,750 DOF under the inertial predictor, its
  irreducible floor `I` 11.3–12.3 ms (`docs/SIM_SOFT_REALTIME_RECON.md:1925-1929`) — a
  margin judged against a 60 Hz frame (`:3018`), and over a 90 Hz one. Neither is measured
  against the other on accuracy; that is Phase 1's.
- **Layer 4, tissue — decided: the explicit solver on a surface band.** The *band* is the
  tissue within a fixed depth of the skin, meshed in Tet4; its inner nodes follow layer 3,
  its surface takes contact. It borrows the split of the recon's R4 — full DOF under contact, reduced
  bulk (`docs/SIM_SOFT_REALTIME_RECON.md:3019`) — with the full-DOF region fixed over the
  whole skin, so R5's moving patch (`:3020`) is not needed; not R4's assessment, which is
  of a patch of a few hundred DOF in one implicit solve, its coupling "open research"
  (`:2855-2865`). The *seam* is where the band meets layer 3. The explicit solver runs sim-soft's Yeoh and neo-Hookean law with averaged
  nodal pressure, an optional volumetric stabilisation and a Kelvin–Voigt viscosity
  (`sim/L0/soft-explicit/src/lib.rs:22-27`), in `f32` on the GPU (`:13`); against its
  thick-tube oracle its worst corner reads +5.29 % at `ν = 0.495`
  (`sim/L0/soft-explicit/tests/tube_release.rs:20-27`). No test grades it against the
  full-order solve: to build, at zero viscosity, since the full-order solve has none. It
  takes one obstacle (`GpuExecutor::new`, `sim/L0/gpu/src/soft.rs:550-553`); hands and
  props together are to build. The band runs elastic, as the full-order solve it is graded against does.
  Viscosity's cost to the step is measured at other sizes only: more than tenfold on
  K6's fine blocks (`sim/L0/soft-explicit/tests/k6_release.rs:66-70`), about twofold at
  rest in the tube runs (`docs/SOFT_CONTACT_ARCHITECTURE_RECON.md:5728`).
  **Measured** 2026-12-03 on the development machine (Apple M4 Pro, Metal) by a probe not
  kept in the tree — Tet4 slabs 2 cm deep, `μ = 3 kPa`, elastic, at rest, no contact,
  each frame its steps plus one state read back:

  | element | tets | steps a 90 Hz frame at `ν` 0.45 / 0.49 | ms a frame, p50 |
  |---|---:|---|---|
  | 10 mm | 1,200 | 9 / 20 | 1.66 / 3.37 |
  | 10 mm | 19,200 | 9 / 20 | 1.70 / 3.40 |
  | 10 mm | 120,000 | 9 / 20 | 4.98 / 9.62 |
  | 5 mm | 9,600 | 18 / 38 | 3.37 / 5.07 |

  At `μ = 30 kPa` the step count roughly triples (28 / 62 at 10 mm). Under a press the
  step falls: runs in the tree took 2.28–2.36 times the steps they would at their first
  size (`docs/SOFT_CONTACT_ARCHITECTURE_RECON.md:5662-5666`), and a collapsing element
  took it to 0.06–0.40 of its rest value, one run going non-finite (`:1379-1382`). The cost per step,
  ~0.17 ms, is the same at 1,200 and 19,200 tets: it is per-step overhead, and a fused
  step is untried. **Reverses** if, after a fused step, the band's GPU time at a body's
  size still exceeds its share of layer 4 (1.0 of the draft's 1.8 ms): the band is then
  XPBD with neo-Hookean constraints, graded the same way. **Decided:** the GPU executor
  keeps its own device and the renderer consumes its state, as the soft-contact recon
  decided (`docs/SOFT_CONTACT_ARCHITECTURE_RECON.md:692-694`).
- **Layer 4, cloth and strands — decided: sim-core's flex first.** An earlier XPBD crate,
  `sim-deformable`, was deleted for flex (`sim/docs/ARCHITECTURE.md:504-505`); flex has
  cables, shells and solids (`flex_dim`, `sim/L0/core/src/types/model.rs:440`) and
  collides with itself and other flexes (`sim/L0/core/src/collision/flex_flex.rs:1`).
  Colliding one way, from the body to the cloth, in v1. Flex runs on the CPU (sim-core
  has no wgpu; sim-gpu has no flex, `sim/L0/gpu/src/lib.rs:7-10`), where the draft gives
  layer 4 0.3 ms and strands none. **Reverses** to a new XPBD crate on the GPU — the use
  sim-soft's study names for XPBD, real-time cloth, hair and rope
  (`docs/studies/soft_body_architecture/src/50-time-integration/01-projective/01-xpbd.md:44-50`)
  — if flex does not fit that CPU share; the GPU shares (0.8 ms cloth, 1.0 ms strands)
  then apply. Cosserat rods are absent
  (searched cosserat, "discrete elastic rod").
- **Body against body** — absent from sim-soft (`sim/L0/soft/src/contact/mod.rs:41-42`;
  `docs/SIM_SOFT_ROADMAP.md:39`); to build after contact with kinematic shapes.
- **Display.** sim-bevy-soft only replays captured frames — "The solver is NEVER invoked
  from inside Bevy's update loop" (`sim/L1/sim-bevy-soft/src/lib.rs:9-10`). The live
  loop is to build.
- **VR** — to build. No OpenXR dependency is in any `Cargo.toml`; the VR hockey example
  plans `bevy_mod_openxr` behind a `vr` feature
  (`examples/sdf-physics/gpu/01-hockey/EXPECTED_BEHAVIOR.md:155-160`).

## 6. Budgets

The draft's per-frame budget for one character at 90 Hz (11.1 ms a frame), on its
reference hardware, an RTX 4070-class GPU and an 8-core CPU — every figure a **target**:

| Layer | GPU (ms) | CPU (ms) | Draft's note | This spec |
|---|---:|---:|---|---|
| 1. Skinning | 0.2 | — | DQS compute pass | Bevy's LBS, in the vertex shader |
| 2. Pose corrective | 0.3 | — | shader inference | CPU inference, which the draft gives no CPU share; morphs in the vertex shader |
| 3. Subspace dynamics | 0.2 | 1.0 | ~10 regions × 40 modes, CPU solve | |
| 4. Contact and cloth | 1.8 | 0.3 | surface layer, one outfit, body SDFs | tissue band 1.0, cloth 0.8 (§5) |
| 4. Strands | 1.0 | — | ~300 guide strands | flex first, on the CPU (§5) |
| Composition and normals | 0.5 | 0.2 | with upload and sync | |
| **Total** | **4.0** | **1.5** | | |

Tiers, also targets: **Hero**, every layer at full settings, up to two characters in VR
(two at 4.0 ms take 8.0 of the 11.1 ms); **Standard**, fewer cloth and strand substeps,
half the strands, 20 modes a region, up to four characters; **Background**, layers 1–2
only. A character being touched is promoted to Hero.

Full-order solves in the tree, each on one machine: a Tet10 stick of 360 free DOF reads
1.14 ms a frame at 60 Hz on a smooth ramp, and struck by a velocity impulse at 90 Hz,
~2.2 ms at p50 and 38–43 ms at p99 across runs
(`sim/L0/soft/tests/stick_impact.rs:898-904`, `:943`); a Neo-Hookean cantilever at
`ν = 0.4` (`docs/SIM_SOFT_REALTIME_RECON.md:122`) of 540 free DOF, 7.93 ms a frame at
60 Hz (`:191-195`), on a box that "was NOT idle" (`:92-93`).

**Decided:** each budget is judged on p99, as the draft has it, with the maximum reported
beside it, because a p99 can hide the frames that matter: one arm of the stick test reads
a p99 of 8.5–9.3 ms against a maximum of 365–395 ms
(`sim/L0/soft/tests/stick_impact.rs:59-69`).

## 7. Validation

The draft's four gates; each criterion is a **target**:

- **Accuracy.** Each runtime layer against the full-order sim-soft solve, on 10 % of poses
  held out and on probe tests: surface error under 2 mm mean and 8 mm max, volume change
  under 3 % a region. **Decided:** no outside FE code; the full-order solve is graded
  against the tree's analytic oracles (§4.3). They are static: a dynamic oracle for the
  bake is to build.
- **Stability.** A 10-hour randomized suite — extreme poses, violent motion, maximum-force
  contacts, two bodies piled up, frame-time spikes up to 100 ms: zero NaNs, zero blow-ups,
  energy never growing without input. To build.
- **Performance.** p99 and maximum, per tier, on the reference hardware (§9).
- **Determinism.** The draft asks for identical state on the same build and hardware. Not
  yet shown for the runtime: no test runs it end to end. What the tree shows: the
  explicit CPU executor's result does not depend on the thread count
  (`sim/L0/soft-explicit/tests/executor.rs:504`); the GPU executor repeats bit for bit on
  Metal, a test that returns early on other backends
  (`sim/L0/gpu/src/soft/tests/gates.rs:385-389`); the reduced solve factors with a
  dense Cholesky or LU (`sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:515-516`),
  not the bake's `faer` path. The bake's full-order solve is "Reproducible, not bit-identical across machines", its last
  bits tracking the host's core count (`sim/L0/soft/src/solver/mod.rs:234-243`).

## 8. Phases

**Decided**, in this order; durations are not estimated.

0. **The reference at a body's size**: Tet10 with friction (§4.5); the bake's cost
   measured.
1. **One region**, the draft's own first phase: layer 3 with driven constraints and
   hyper-reduction, and the tissue band (§5) — first a fused explicit step, re-measured —
   against the full-order solve on probe tests; the seam measured.
2. **Skinning and the pose corrective** in Bevy (layers 1–2), trained in sim-ml-chassis
   and checked against PyTorch and Burn.
3. **The full body**: coupled regions, cloth and strands, body against body, the live
   Bevy loop, OpenXR.
4. **Packaging, the asset pipeline, and the gates in CI.**

## 9. Decisions and what stays open

Taken 2026-12-03, the engine by the project's owner, the rest delegated:

1. **Engine: Bevy.** Its Bevy crates and VR plan are in the tree (§5).
2. **Layer 4: the explicit solver on a band for tissue, sim-core's flex for cloth and
   strands**, each with its reversal (§5); contact into layer 3 as forces (§5).
3. **Training: sim-ml-chassis** (§4.6).
4. **Reference hardware: not yet chosen.** Until it is, performance is measured on the
   development machine and reported as that machine's; no figure is carried to another.
   GPU work goes through wgpu with no vendor API; whether results match across vendors is
   unmeasured.
5. **Assets.** Render mesh, skeleton and skin weights as glTF 2.0 binary — loaded by
   Bevy's glTF loader and read in the bake by a Rust glTF reader; neither is in
   `Cargo.lock`, and both are held to §2's rule. No VRM in v1: one format to support
   first. Simulation data as flat little-endian `f32` arrays, 16-byte aligned, for layers 1, 2
   and 4, which run in `f32`; layer 3's reduced solve is `f64`
   (`sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:387`) until the recon's
   precision rung, still open (`docs/SIM_SOFT_REALTIME_RECON.md:3017`), decides. A JSON manifest carries a
   format version, content hashes and a required SPDX license identifier, with no
   default: that is a legal choice. A package is a directory; the bake's inputs are kept so
   it can be rebaked.
6. **The bake runs on the CPU** in sim-soft, because that is the reference solver in the
   tree; a GPU full-order solve is not planned.
7. **Surface meshes through an SDF** (§4.1); **composition in the bind frame** (§3);
   **p99 with the maximum** (§6); **no outside FE code** (§7); **the phase order** (§8).

Still open — the draft's own questions:

- Morphable body shapes: retrain per character, or condition the corrective and bases on
  shape parameters? The draft's contact-enriched modes, its mitigation for the seam, also
  wait on Phase 1.
- At four or more characters, layer 3 on the CPU or the GPU?
- How much of a character's bake one workstation runs in the 24-hour target?
- Shared scenes: one host simulating, or each client with periodic correction?

## 10. References

Cited from memory in the draft and not checked here.

- Barbič and James (2005), Real-Time Subspace Integration for St. Venant-Kirchhoff
  Deformable Models — layer 3.
- An, Kim and James (2008), Optimizing Cubature for Efficient Integration of Subspace
  Deformations — hyper-reduction.
- Macklin, Müller and Chentanez (2016), XPBD: Position-Based Simulation of Compliant
  Constrained Dynamics — layer 4's reversals.
- Macklin et al. (2019), Small Steps in Physics Simulation — XPBD's substepping.
- Holden et al. (2019), Subspace Neural Physics: Fast Data-Driven Interactive Simulation.
- Fulton et al. (2019), Latent-Space Dynamics for Reduced Deformable Simulation — the
  draft's v2 nonlinear subspace.
- Sharp et al. (2023), Data-Free Learning of Reduced-Order Kinematics — the draft's v2
  route to cheaper bakes.
