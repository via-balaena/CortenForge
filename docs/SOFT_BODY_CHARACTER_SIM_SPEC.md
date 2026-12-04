# Soft-body character simulation — spec

> **Status: a corrected draft with its decisions taken; not scheduled.** Written
> 2026-12-03 from a draft prepared outside this repo — a four-layer real-time design over
> an offline FEM bake, on Godot 4, C++20, Eigen, Jolt, CUDA, fTetWild and PyTorch — and
> re-grounded on what CortenForge holds at `a2238cb7`. The 0.10 release comes first.
>
> Each statement carries its kind:
>
> - **in the tree** — a `path:line`, a test name, or a pinned dependency that shows it;
> - **to build** — absent today, with the search that found it absent where it matters;
> - **target** — a figure nobody has measured;
> - **decided** — a choice taken 2026-12-03 (§9), with its reason;
> - **open** — not yet decided (§9).

## 1. What it is for

A real-time soft-body character: a skeleton-driven body whose tissue bulges, bends,
settles and dents under contact, at 90 Hz on a PC VR headset, with its expensive
high-fidelity simulation done offline and only precomputed models evaluated per frame.
From the source draft:

- **Goals.** Pose-dependent shape at near-FEM fidelity without hand-authored correctives;
  secondary motion (momentum, settling) that responds to arbitrary motion, not only
  trained clips; stable local contact deformation from hands, props and other bodies,
  including two characters touching; cloth and strands that collide with the deformed
  body; an open asset pipeline.
- **Non-goals (v1).** Tearing, cutting or fracture; fluids; network-only learned dynamics;
  mobile and standalone headsets.
- **Success criteria — targets.** Surface error against the full-order Tet10 solve under
  2 mm mean and 8 mm max on held-out poses; a full character (body, contact, cloth,
  strands) within 4 ms GPU and 1.5 ms CPU per frame at 90 Hz; zero blow-ups over a
  10-hour stress suite; a new character baked in under 24 hours of unattended compute.

Terms used below: the **full-order** solve is sim-soft's finite-element solve on the whole
mesh; a **subspace** is a basis `U` of a region's displacement, so the region's state is
its mode coordinates `q` and its displacement `U·q`; **POD** (proper orthogonal
decomposition) builds `U` from recorded solves; **hyper-reduction** (the draft's
"cubature"; ECSW, energy-conserving sampling and weighting, is the variant this repo's
recon picks) evaluates forces on a weighted sample of elements instead of all of them;
**IPC** is incremental-potential contact; **DOF** is a degree of freedom.

## 2. The rules it is built under

- **Decided: the shipped path is Rust**, graded by `cargo xtask grade`. The crates.io
  release set compiles and ships no C++, which `cargo xtask native-build` asserts
  (`xtask/src/native_build.rs:20-25`); this spec holds its crates to the same line.
- **Decided: a non-Rust tool enters only as an outside oracle** — a validated library run
  to produce reference data that Rust tests check, as
  `sim/L0/tests/scripts/gen_conformance_reference.py` does for MuJoCo.

The source draft's stack, mapped:

| Source draft | Here | Kind |
|---|---|---|
| Sim core in C++20 (layers 1–4) | Rust crates; the layers themselves §5 | to build |
| Offline Tet10 Neo-Hookean FEM, C++/CUDA | sim-soft on the CPU, `f64`, backward-Euler Newton (`CpuNewtonSolver`, `sim/L0/soft/src/solver/backward_euler/mod.rs:164`) | in the tree |
| Eigen | `faer` and `nalgebra` (`sim/L0/soft/Cargo.toml:148`, `:176`) | in the tree |
| Jolt Physics | sim-core, MuJoCo-aligned (`sim/L0/core/src/lib.rs:3`); soft–rigid coupling (`StaggeredCoupling`, `sim/L1/coupling/src/lib.rs:89`) | in the tree |
| GLSL compute | wgpu (`sim/L0/gpu/Cargo.toml:19`) | in the tree |
| fTetWild | SDF → tetrahedra (§4.1) | decided |
| PyTorch → ONNX | sim-ml-chassis in Rust; PyTorch as an oracle (§4.6) | decided |
| FEBio or SOFA cross-check | the tree's analytic oracles (§7) | decided |
| Godot 4 + GDExtension | Bevy | decided |
| CMake | Cargo | in the tree |

The bake moves from a GPU to the CPU, so the draft's 24-hour bake target and its question
about a consumer GPU (§9) are re-posed for a CPU bake.

## 3. Architecture

From the source draft. An **offline bake** runs once per character; a **four-layer
runtime** runs every frame. Each layer adds displacement to the one below; only layer 4
feeds back, its contact forces entering layer 3.

Per frame: read the pose → skin (layer 1) → add the pose corrective (layer 2) → step each
region's reduced dynamics (layer 3) → step the local contact layer (layer 4) → compose:

```text
vertex = skinned rest + corrective + U·q (in the skinned frame) + local surface offset
```

Layers 1 and 2 are functions of the pose; layers 3 and 4 carry state.

## 4. Offline bake, on sim-soft

1. **Volumetric mesh — in the tree.** An SDF is meshed into tetrahedra by isosurface
   stuffing (`SdfMeshedTetMesh::from_sdf`,
   `sim/L0/soft/src/sdf_bridge/sdf_meshed_tet_mesh.rs:528`); Tet4 is enriched to Tet10
   (`enrich_tet4_to_tet10`, `sim/L0/soft/src/mesh/enrich.rs:76`). A surface mesh is meshed
   through its SDF (`mesh/mesh-sdf/src/sdf_adapter.rs:42`). **Decided:** surface meshes
   go through that route; no direct tetrahedralizer is planned (none is in the workspace:
   searched tetgen, tetwild, delaunay, tetrahedraliz).
2. **Tissue layers — in the tree.** A material varying in space: `MaterialField`
   (`sim/L0/soft/src/material/material_field.rs:84`) over a `LayeredScalarField`
   (`sim/L0/soft/src/field/layered.rs:64`), sampled per tet. Stiffness maps painted in an
   authoring tool are to build.
3. **Near-incompressible tissue — in the tree, statically.** Pure-displacement Tet10 at
   `ν = 0.49` passes its pre-registered Lamé accuracy gate
   (`tet10_at_nu_0_49_decision_gate`, `sim/L0/soft/tests/tet10_lame_decision.rs:16-17`):
   relative error 0.0314 and 0.0148 under its two load rules, against a bar of 0.10
   (`:459`, `:473`, `:524`). The materials take any `λ` through `from_lame`
   (`sim/L0/soft/src/material/neo_hookean.rs:44`,
   `sim/L0/soft/src/material/yeoh.rs:75`); only the `(E, ν)` constructors refuse
   `ν ≥ 0.45` (`sim/L0/soft/src/material/neo_hookean.rs:72-73`, `sim/L0/soft/src/material/yeoh.rs:141-142`). The gate's own limits:
   static, so mass-blind, and `ν = 0.49`, not 0.499 (`sim/L0/soft/tests/tet10_lame_decision.rs:1605`,
   `:1609`). **The gap is cost**: Tet10 at `ν = 0.49` took 272 Newton iterations
   against Tet4's 7 in bending (`sim/L0/soft/tests/tet10_bending_locking.rs:62-63`), and
   the gate's two `ν = 0.49` solves at 284k DOF peaked at 7.16 GB over 500 s
   (`sim/L0/soft/tests/tet10_lame_decision.rs:303-304`). The bake's cost at a body's size is unmeasured.
4. **Bones as kinematic constraints.** Pinned and prescribed vertices in the full-order
   solve are in the tree (`BoundaryConditions`, `sim/L0/soft/src/readout/scene.rs:890`;
   pose-driven pins, `BondedSandwich`, `sim/L1/coupling/src/bonded.rs:140`). Driving
   them from a skeleton is to build.
5. **Snapshots — in the tree for Tet4.** Dynamic solves by backward-Euler Newton,
   quasi-static ones at zero density
   (`sim/L0/soft/src/solver/backward_euler/config.rs:206-209`); probes pressing rigid
   primitives through IPC contact with friction (`IpcRigidContact`,
   `sim/L0/soft/src/contact/ipc.rs:72`); a snapshot set (`SnapshotSet`,
   `sim/L0/soft/src/solver/backward_euler/reduced/snapshot.rs:17`). **Tet10 with
   friction panics** (`tet10_face_contact_with_friction_panics`,
   `sim/L0/soft/tests/tet10_face_contact.rs:395`) — to build. The draft's counts (mocap
   and randomized poses; 20k–50k quasi-static and 5k–10k dynamic frames per character)
   are targets; their cost is unmeasured.
6. **Pose-corrective training — decided: Rust.** The draft learns, per region, the
   residual between skinning and the full-order shape as an MLP over a PCA basis of
   residuals. sim-ml-chassis has an autograd tape (`Tape`,
   `sim/L0/ml-chassis/src/autograd/tape.rs:189`, with `affine`, `tanh`, `relu`, `square`
   and `mean`), Adam (`sim/L0/ml-chassis/src/optimizer.rs:157`) and an MLP
   (`MlpPolicy`, `sim/L0/ml-chassis/src/mlp.rs:70`), with no ML framework
   (`sim/L0/ml-chassis/src/lib.rs:6`); it is built for reinforcement-learning policies,
   and a regression loop over it is to build. PyTorch runs only as an oracle (§2): the
   same data and architecture, to show the Rust training is not what limits accuracy.
   **Decided:** the PCA basis is built with `PodBasis` (§4.7).
7. **Subspace bases — in the tree.** POD by the method of snapshots (`PodBasis`,
   `sim/L0/soft/src/solver/backward_euler/reduced/pod.rs:25`) and a reduced Galerkin
   Newton solve (`ReducedNewtonSolver`,
   `sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:145`), generic over the
   contact model (`:150`), which projects what the contact model emits
   (`sim/L0/soft/tests/reduced_contact.rs:20-24`). Two limits bear on a character:
   - **driven constraints are ignored**: constrained DOFs are taken from rest, so
     prescribed motion is "silently ignored"; supporting it "needs an
     inhomogeneous-Dirichlet treatment" (`sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:115-128`) — to build, since
     bones drive the tissue;
   - **the basis does not generalise across contact positions** (recon §2l,
     `docs/SIM_SOFT_REALTIME_RECON.md:2073`).
8. **Hyper-reduction — to build.** "R1.1 has no hyper-reduction — every element is still
   swept" (`sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:95-96`). A reduced step measured 72.07 ms at 5,202 free DOF
   and `r = 40` (recon §2i, `docs/SIM_SOFT_REALTIME_RECON.md:1108-1116`; first
   measurement, later work changed it, §2j). The recon's hyper-reduction rung has
   candidates but "there is no gate design" for its validity domain (`:3018`).
9. **Region coupling and surface proxies** (the draft's interfaces between regions, its
   collision shapes) — to build.
10. **Packaging and the gates** (§7, §9) — to build.

## 5. Runtime layers

- **Layer 1, skinning — decided: Bevy's linear blend skinning.** Bevy 0.18 (the
  workspace's, `Cargo.toml:679`) skins on the GPU (`SkinnedMesh`, bevy_mesh 0.18.1
  src/skinning.rs line 9; `skinning.wgsl`, bevy_pbr 0.18.1). The corrective is trained
  against the same skinning; dual-quaternion skinning is not in v1. No skeletal skinning
  is in the workspace's own code (searched: "dual quat", dqs, "linear blend", lbs,
  SkinnedMesh); its "skinning" hits are K-nearest surface embeddings onto FEM nodes
  (`sim/L1/sim-bevy-soft/examples/real_disc_bonded.rs:122`).
- **Layer 2, pose corrective — decided: CPU inference into Bevy morph weights.** The
  corrective's PCA basis is a set of morph targets and the MLP's outputs their weights;
  Bevy takes at most 256 morph targets (`MAX_MORPH_WEIGHTS`, bevy_mesh 0.18.1
  src/morph.rs line 17), so a body needing more splits into several meshes. The inference loop is to build.
- **Layer 3, subspace dynamics.** The reduced solve, its contact projection and the
  inertial predictor (`InitialGuess::Inertial`,
  `sim/L0/soft/src/solver/backward_euler/config.rs:192`) are in the tree. To build:
  driven constraints (§4.7), hyper-reduction (§4.8), forces from the skinned frame's
  acceleration, region coupling, damping (Rayleigh damping is absent,
  `docs/SIM_SOFT_ROADMAP.md:40`) and saving the state. The draft's 180 Hz fixed substeps
  and 1–3 Newton iterations a step are targets. **Decided: contact reaches layer 3 as
  forces from layer 4, not inside its Newton solve.** Contact arrives as a sudden load;
  under strikes the full-order solve's frame cost reached a p99 above 40 ms
  (`sim/L0/soft/tests/stick_impact.rs:898-904`), and the basis does not follow a contact
  to a new position (§4.7). Whether this keeps layer 3 accurate is Phase 1's question.
- **Layer 4, decided by job.** The draft uses XPBD for all of it. sim-soft's own study
  scopes its rejection of XPBD — "The rejection is scoped" — to material response it must
  match, and names real-time cloth, hair and rope and VR as where XPBD "remains the
  production answer"
  (`docs/studies/soft_body_architecture/src/50-time-integration/01-projective/01-xpbd.md:28`,
  `:44-50`). So:
  - **Tissue under contact: the explicit solver.** It runs sim-soft's compressible Yeoh
    and neo-Hookean law (`sim/L0/soft-explicit/src/lib.rs:22-27`), so it is graded
    against the full-order solve on the same material; it has been run at `ν = 0.49`
    and 0.495 against a thick-tube oracle
    (`sim/L0/soft-explicit/src/fixtures/golden.rs:17`, `:28`); it has kinematic contact
    with Coulomb friction, on the CPU (`CpuExecutor`,
    `sim/L0/soft-explicit/src/cpu/executor.rs:278`) and on wgpu (`GpuExecutor`,
    `sim/L0/gpu/src/soft.rs:449`). It has no Newton iteration count; its steps per frame
    follow its stable step (`sim/L0/soft-explicit/src/stepping.rs:42-59`), which near
    `ν = 0.49` and in a stiff skin layer is unmeasured. It is Tet4 only.
  - **Cloth and strands: XPBD**, in a new crate beside sim-soft — the uses the study
    names. Colliding one way, from the body to the cloth, in v1. sim-core's flex already
    collides with itself and with other flexes
    (`sim/L0/core/src/collision/flex_flex.rs:1`); Cosserat rods are absent (searched:
    cosserat, "discrete elastic rod"). To build.
  - **Body against body** (two characters, or self-contact) is absent from sim-soft
    (`sim/L0/soft/src/contact/mod.rs:41-42`; `docs/SIM_SOFT_ROADMAP.md:39`). Contact
    with kinematic shapes (hands, props) comes first; body against body is to build,
    in phase 3.
- **Composition and display.** `apply_soft_positions`
  (`sim/L1/sim-bevy-soft/src/mesh.rs:130`) writes positions and normals into a Bevy mesh,
  but sim-bevy-soft only replays captured frames: "The solver is NEVER invoked from inside
  Bevy's update loop" (`sim/L1/sim-bevy-soft/src/lib.rs:9-10`). The live loop, and the
  pass that adds layer 4's offsets after skinning, are to build.
- **VR** — to build. No OpenXR dependency is in any `Cargo.toml`; the VR hockey example
  plans `bevy_mod_openxr` behind a `vr` feature
  (`examples/sdf-physics/gpu/01-hockey/EXPECTED_BEHAVIOR.md:155-160`).

## 6. Budgets

The source draft's per-frame budget for one character at 90 Hz (11.1 ms a frame); every
figure is a **target**, on the reference hardware (§9):

| Layer | GPU (ms) | CPU (ms) | Draft's note |
|---|---:|---:|---|
| 1. Skinning | 0.2 | — | |
| 2. Pose corrective | 0.3 | — | all regions batched |
| 3. Subspace dynamics | 0.2 | 1.0 | about 10 regions × 40 modes |
| 4. Contact and cloth | 1.8 | 0.3 | one outfit |
| 4. Strands | 1.0 | — | about 300 guide strands |
| Composition and normals | 0.5 | 0.2 | with upload and sync |
| **Total** | **4.0** | **1.5** | |

Its scalability tiers, also targets: **Hero**, every layer at full settings, up to two
characters in VR; **Standard**, fewer substeps, half the strands, 20 modes a region, up
to four characters; **Background**, layers 1–2 only. A character being touched is
promoted to Hero.

What is measured in the tree, each on one machine. All are full-order solves — the
bake's kind of work, not a runtime layer's:

- A Tet10 stick of 360 free DOF reads 1.14 ms a frame at 60 Hz on a smooth ramp; struck
  at 90 Hz, ~2.2 ms at p50 and above 40 ms at p99, against that test's own ~2 ms
  physics budget (`sim/L0/soft/tests/stick_impact.rs:898-904`).
- A Neo-Hookean cantilever at `ν = 0.4` (`docs/SIM_SOFT_REALTIME_RECON.md:122`) of 540
  free DOF reads 0.57 ms a Newton iteration and 7.93 ms a frame at 60 Hz
  (`:159-161`, `:191-195`), on an Apple M4 Pro that "was NOT idle", so not comparable
  to uncontended figures (`:88`, `:92-93`).

**Decided:** each budget is judged on its p99, as the draft has it, and the maximum is
reported beside it. In one arm of the stick test the p99 reads 8.5–9.3 ms against a
maximum of 365–395 ms, one impact frame in three hundred
(`sim/L0/soft/tests/stick_impact.rs:59-69`; the file calls that arm's p99 not
comparable to the others', which is the point here).

## 7. Validation

The source draft's four gates; each pass criterion is a **target**:

- **Accuracy.** Each reduced layer against the full-order sim-soft solve, on 10 % of
  poses held out and on probe tests: surface error under 2 mm mean and 8 mm max; volume
  change under 3 % a region. **Decided:** the full-order solve is graded against the
  tree's analytic oracles (Lamé, `sim/L0/soft/tests/tet10_lame_decision.rs`; bending,
  `tet10_does_not_lock_in_bending_where_tet4_does`,
  `sim/L0/soft/tests/tet10_bending_locking.rs:303`); no outside FE code is planned.
- **Stability.** A 10-hour randomized suite — extreme poses, violent motion, maximum-force
  contacts, two bodies piled up, frame-time spikes up to 100 ms: zero NaNs, zero
  blow-ups, energy never growing without input. To build.
- **Performance.** p99, with the maximum beside it (§6), per tier, on the reference
  hardware.
- **Determinism.** The draft asks for identical state on the same build and hardware.
  sim-soft promises less: "Reproducible, not bit-identical across machines"; on one
  machine reproducibility is "a side-effect", and "the last bits additionally track the
  host's core count" (`sim/L0/soft/src/solver/mod.rs:234-243`). The explicit GPU solver
  repeats bit for bit on Metal (`three_runs_on_metal_repeat_bit_for_bit`,
  `sim/L0/gpu/src/soft/tests/gates.rs:385`), a test that returns early off Metal
  (`:386-389`). So the target holds only with the thread count fixed too.

## 8. Phases

**Decided**, in this order; durations are not estimated.

0. **The reference at a body's size**: Tet10 with friction (§4.5), and the bake's cost
   measured.
1. **One region**, the draft's own first phase: layer 3 with driven constraints and
   hyper-reduction, and layer 4's explicit tissue band, against the full-order solve on
   probe tests — measuring the explicit band's steps per frame, and the seam between the
   two layers that the draft names its biggest risk.
2. **Skinning and the pose corrective** in Bevy (layers 1–2), trained in Rust and checked
   against the PyTorch oracle.
3. **The full body**: coupled regions, the XPBD cloth and strand crate, body against body
   contact, the live Bevy loop, OpenXR.
4. **Packaging, the asset pipeline, and the gates in CI.**

## 9. Decisions and what stays open

Taken 2026-12-03:

1. **Engine: Bevy.**
2. **Layer 4: by job** (§5) — the explicit solver for tissue, XPBD for cloth and
   strands, contact into layer 3 as forces. **Switch** if Phase 1 measures the explicit
   band's steps per frame over layer 4's budget at the chosen `ν`: the next candidates
   are a coarser band or a lower `ν` in it, each measured against the full-order solve.
3. **Training: Rust** (§4.6). **Switch** if the PyTorch oracle reaches the accuracy
   target on the same data and architecture where the Rust training does not, or the
   training outgrows its share of the 24-hour bake; a Rust framework is then a new
   dependency, checked by `cargo xtask native-build`.
4. **Reference hardware: the machine that drives the headset**, specified outside this
   repo. Until it exists, performance is measured on the development machine and
   reported as that machine's; no figure is carried from one machine to another. GPU
   work goes through wgpu only, with no vendor API, so the GPU's vendor does not
   constrain the code.
5. **Assets.** The render mesh, skeleton and skin weights as glTF 2.0 binary — loaded by
   Bevy's glTF loader and read in the bake by a Rust glTF reader; neither is in
   `Cargo.lock` today, so both are dependency additions to check with
   `cargo xtask native-build`. No VRM in v1. Simulation data as flat little-endian
   `f32` arrays, 16-byte aligned, with a JSON manifest carrying a format version, content
   hashes and an SPDX license identifier — required, with no default chosen here. A
   package is a directory; its archive format is not fixed in v1. The bake's inputs are
   kept so a package can be rebaked; no tet-mesh interchange format.

Still open — the source draft's own questions, re-posed:

- Morphable body shapes: retrain per character, or condition the corrective and bases on
  shape parameters?
- At four or more characters, layer 3 on the CPU or the GPU?
- How much of a character's bake one workstation's CPU runs in the 24-hour target?
- Shared scenes: one host simulating, or each client with periodic correction?

## 10. References

Cited from memory in the source draft and not checked here.

- Barbič and James (2005), Real-Time Subspace Integration for St. Venant-Kirchhoff
  Deformable Models — subspace dynamics (layer 3).
- An, Kim and James (2008), Optimizing Cubature for Efficient Integration of Subspace
  Deformations — hyper-reduction (§4.8).
- Macklin, Müller and Chentanez (2016), XPBD: Position-Based Simulation of Compliant
  Constrained Dynamics — layer 4's cloth and strands.
- Macklin et al. (2019), Small Steps in Physics Simulation — XPBD's substepping.
- Holden et al. (2019), Subspace Neural Physics: Fast Data-Driven Interactive Simulation.
- Fulton et al. (2019), Latent-Space Dynamics for Reduced Deformable Simulation — the
  draft's v2 nonlinear subspace.
- Sharp et al. (2023), Data-Free Learning of Reduced-Order Kinematics — the draft's v2
  route to cheaper bakes.
