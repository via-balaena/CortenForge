# Soft-body character simulation — spec

> **Status: a draft to correct, not a plan of record.** Written 2026-12-03 from a draft
> prepared outside this repo — a four-layer real-time design with an offline FEM bake, on
> Godot 4, C++20, Eigen, Jolt, CUDA, fTetWild and PyTorch — and corrected against what
> CortenForge holds at `a2238cb7`. Nothing here is scheduled; the 0.10 release comes first.
>
> Every statement below is one of four kinds, and says which:
>
> - **in the tree** — with a `path:line` or a test name that shows it;
> - **to build** — absent today, with the search that found it absent where that matters;
> - **target** — a figure nobody has measured;
> - **open** — a decision not yet made (§9).

## 1. What it is for

A real-time soft-body character: a skeleton-driven body whose tissue bulges, bends,
settles and dents under contact, rendered at 90 Hz on a PC VR headset, with its expensive
high-fidelity simulation done offline and only cheap precomputed models evaluated per
frame. The source draft's aims, kept:

- **Goals.** Pose-dependent shape without hand-authored correctives; secondary dynamics
  (jiggle, momentum, settling) that respond to arbitrary motion, not only trained clips;
  stable local contact deformation from hands, props and other bodies; cloth and strands
  that collide with the deformed body; an open asset pipeline.
- **Non-goals (v1).** Tearing, cutting or fracture; fluids; network-only learned
  dynamics; standalone headsets.
- **Success criteria — all targets.** Surface error against the full-order Tet10 solve
  under 2 mm mean and 8 mm max on held-out poses; one character within 4 ms GPU and
  1.5 ms CPU per frame at 90 Hz; zero blow-ups over a 10-hour stress suite; a new
  character baked in under 24 hours of unattended compute.

## 2. The rules it is built under

- **The shipped path is Rust**, graded by `cargo xtask grade`. The crates.io release set
  compiles and ships no C++ (`xtask/src/native_build.rs:20-25`).
- **A non-Rust code enters only as an outside oracle** — a validated library run to
  generate reference data that Rust tests check against, as
  `sim/L0/tests/scripts/gen_conformance_reference.py` does for MuJoCo.

So the source draft's stack maps as follows:

| Source draft | Here | Kind |
|---|---|---|
| Sim core in C++20 | Rust crates under `sim/` | in the tree |
| Offline Tet10 Neo-Hookean FEM, C++/CUDA | sim-soft: CPU, `f64`, backward-Euler Newton (`sim/L0/soft/src/solver/backward_euler/mod.rs:164`, `CpuNewtonSolver`) | in the tree |
| Eigen | `faer` and `nalgebra` (`sim/L0/soft/Cargo.toml:148`, `:176`) | in the tree |
| Jolt Physics | sim-core, MuJoCo-aligned (`sim/L0/core/src/lib.rs:3`), coupled to soft bodies by sim-coupling (`sim/L1/coupling/src/lib.rs:89`, `StaggeredCoupling`) | in the tree |
| GLSL compute | wgpu (`sim/L0/gpu/Cargo.toml:19`) | in the tree |
| fTetWild | SDF → tetrahedra by isosurface stuffing (§4.1) | in the tree; a direct surface-mesh mesher is to build |
| PyTorch → ONNX | sim-ml-chassis: an MLP, an autograd tape and Adam, no ML framework (§4.5) | open |
| FEBio or SOFA cross-check | an outside oracle, as the rule allows | to build |
| Godot 4 + GDExtension | Bevy (`sim/L1/sim-bevy-soft`) | open |
| CMake | Cargo | in the tree |

## 3. Architecture

Kept from the source draft. An **offline bake** runs once per character; a **four-layer
runtime** runs every frame. Each layer adds displacement on top of the one below; only
layer 4 feeds back, sending contact forces into layer 3's subspace.

Per frame: read the pose → skin (layer 1) → add the pose corrective (layer 2) → step each
region's reduced dynamics (layer 3) → step the local contact layer (layer 4) → compose:

```text
vertex = skinned rest + corrective + U·q (in the skinned frame) + local surface offset
```

Layers 1 and 2 are pure functions of the pose; layers 3 and 4 carry state.

## 4. Offline bake, on sim-soft

1. **Volumetric mesh.** An SDF is meshed into tetrahedra by isosurface stuffing
   (`SdfMeshedTetMesh::from_sdf`, `sim/L0/soft/src/sdf_bridge/sdf_meshed_tet_mesh.rs:528`)
   and Tet4 is enriched to Tet10 (`enrich_tet4_to_tet10`,
   `sim/L0/soft/src/mesh/enrich.rs:76`) — in the tree. A surface mesh reaches it only
   through an SDF (`mesh/mesh-sdf/src/sdf_adapter.rs:42`). Meshing a surface mesh
   directly is to build: no tetrahedralizer is in the workspace (searched: tetgen,
   tetwild, delaunay, tetrahedraliz).
2. **Tissue layers and materials.** A material varying in space is in the tree:
   `MaterialField` (`sim/L0/soft/src/material/material_field.rs:84`) over a
   `LayeredScalarField` (`sim/L0/soft/src/field/layered.rs:64`), sampled per tet.
   Stiffness maps painted in an authoring tool are to build.
3. **Near-incompressible tissue — the first gap.** The source draft asks for a Poisson
   ratio of 0.45–0.49. Standalone Neo-Hookean and Yeoh refuse `ν ≥ 0.45`
   (`sim/L0/soft/src/material/neo_hookean.rs:72-73`,
   `sim/L0/soft/src/material/yeoh.rs:141-142`). F-bar converges at `ν = 0.49` but
   over-softens by ~21 % against the analytic Lamé oracle
   (`sim/L0/soft/src/solver/backward_euler/fbar.rs:56-66`, measured).
   `sim/L0/soft/EXAMPLE_INVENTORY.md:177` lists this work as Phase H, parked. Accurate
   `ν` up to 0.49 is to build.
4. **Bones as kinematic constraints.** Pinned and prescribed vertices are in the tree
   (`BoundaryConditions`, `sim/L0/soft/src/readout/scene.rs:890`; pose-driven pins in
   `BondedSandwich`, `sim/L1/coupling/src/bonded.rs:140`). Driving them from a skeleton
   is to build.
5. **Snapshots.** Dynamic solves by backward-Euler Newton and quasi-static ones by a zero
   density (`sim/L0/soft/src/solver/backward_euler/config.rs:206-209`) are in the tree,
   as are probes pressing rigid primitives into the tissue through IPC contact with
   friction (`IpcRigidContact`, `sim/L0/soft/src/contact/ipc.rs:72`) and a snapshot set
   (`SnapshotSet`, `sim/L0/soft/src/solver/backward_euler/reduced/snapshot.rs:17`).
   **Tet10 with friction panics** (`tet10_face_contact_with_friction_panics`,
   `sim/L0/soft/tests/tet10_face_contact.rs:395`) — to build. The draft's counts
   (20k–50k quasi-static and 5k–10k dynamic frames per character) are targets; their cost
   is unmeasured. The measured cost per Newton iteration is 0.57 ms at 540 free DOF and
   266.4 ms at 36,300 (`docs/SIM_SOFT_REALTIME_RECON.md:159-161`).
6. **Pose-corrective training.** The draft learns the residual between skinning and the
   full-order shape with a per-region MLP over a PCA basis of residuals. sim-ml-chassis
   has an MLP (`MlpPolicy`, `sim/L0/ml-chassis/src/mlp.rs:70`), an autograd tape (`Tape`,
   `sim/L0/ml-chassis/src/autograd/tape.rs:189`) and Adam
   (`sim/L0/ml-chassis/src/optimizer.rs:248`), with no ML framework
   (`sim/L0/ml-chassis/src/lib.rs:6`). They are built for reinforcement-learning
   policies; whether they fit this use is unmeasured. The training framework is open.
7. **Subspace bases.** POD by the method of snapshots is in the tree (`PodBasis`,
   `sim/L0/soft/src/solver/backward_euler/reduced/pod.rs:25`), with a reduced Galerkin
   Newton solve (`ReducedNewtonSolver`,
   `sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:145`). Contact-enriched modes
   are to build.
8. **Cubature (hyper-reduction) — the second gap.** Absent:
   `sim/L0/soft/src/solver/backward_euler/reduced/newton.rs:95-96` says "R1.1 has no
   hyper-reduction — every element is still swept", so the reduced solve still visits
   every element per iteration. ECSW is planned in `docs/SIM_SOFT_REALTIME_RECON.md` §4b.
   To build.
9. **Region coupling and surface proxies** (the draft's substructuring interfaces, its
   surface particles and collision shapes) — to build.
10. **Packaging and the four gates** (§7) — to build.

## 5. Runtime layers

- **Layer 1, skinning** — to build. No linear-blend or dual-quaternion skinning is in the
  workspace (searched: "dual quat", dqs, "linear blend", lbs, skinning, SkinnedMesh).
  MJCF `<skin>` is read but not drawn (`sim/L0/mjcf/src/types.rs:4636-4642`, registry
  `D-SKIN`).
- **Layer 2, pose corrective** — to build: inference in a wgpu compute pass, with a CPU
  reference.
- **Layer 3, subspace dynamics.** The reduced solve and the inertial predictor
  (`InitialGuess::Inertial`, `sim/L0/soft/src/solver/backward_euler/config.rs:192`) are
  in the tree. Forces from the skinned frame's acceleration, region coupling, and contact
  forces projected into the subspace are to build. Its per-frame cost at the draft's
  scale (about 10 regions of 40 modes) is unmeasured, and without cubature (§4.8) it
  scales with the full mesh.
- **Layer 4, local contact, cloth and strands.** The source draft uses XPBD. **That
  conflicts with a recorded decision:** sim-soft rejects XPBD
  (`docs/studies/soft_body_architecture/src/50-time-integration/01-projective/01-xpbd.md:28`,
  "Why sim-soft rejects XPBD"), and the earlier XPBD crate, `sim-deformable`, was deleted
  (`sim/docs/ARCHITECTURE.md:504-505`). The layer is open (§9); what the tree offers:
  - the explicit solver: central difference, Tet4, kinematic contact with Coulomb
    friction, on the CPU (`CpuExecutor`, `sim/L0/soft-explicit/src/cpu/executor.rs:278`)
    and on wgpu (`GpuExecutor`, `sim/L0/gpu/src/soft.rs:449`);
  - IPC contact, soft against kinematic rigid only. **Self-contact and body–body contact
    are absent** (`sim/L0/soft/src/contact/mod.rs:41-42`;
    `docs/SIM_SOFT_ROADMAP.md:39`) — to build;
  - cloth as MuJoCo flex (`sim/L0/mjcf/src/builder/flex.rs`,
    `sim/L0/core/src/dynamics/flex.rs`), and strands as MuJoCo's `cable` composite, a
    chain of rigid bodies (`make_cable`, `sim/L0/mjcf/src/builder/composite.rs:470`).
    Cosserat rods are absent — to build.
- **Composition and display.** `apply_soft_positions`
  (`sim/L1/sim-bevy-soft/src/mesh.rs:130`) writes positions and normals into a Bevy
  mesh, but sim-bevy-soft only replays captured frames: "The solver is NEVER invoked from
  inside Bevy's update loop" (`sim/L1/sim-bevy-soft/src/lib.rs:9-10`). A live loop is to
  build.
- **VR** — to build. No OpenXR dependency is in any `Cargo.toml`; the VR hockey example
  plans `bevy_mod_openxr` behind a `vr` feature
  (`examples/sdf-physics/gpu/01-hockey/EXPECTED_BEHAVIOR.md:155-160`).

## 6. Budgets

The source draft's per-frame budget for one character at 90 Hz (11.1 ms a frame) — every
figure a **target**, the reference hardware open:

| Layer | GPU (ms) | CPU (ms) |
|---|---:|---:|
| 1. Skinning | 0.2 | — |
| 2. Pose corrective | 0.3 | — |
| 3. Subspace dynamics | 0.2 | 1.0 |
| 4. Contact and cloth | 1.8 | 0.3 |
| 4. Strands | 1.0 | — |
| Composition and normals | 0.5 | 0.2 |
| **Total** | **4.0** | **1.5** |

What is measured in the tree, each on a single machine:

- A Tet10 stick of 360 free DOF reads 1.14 ms a frame at 60 Hz on a smooth ramp; struck
  at 90 Hz it reads ~2.2 ms at p50 and above 40 ms at p99, ~20× a ~2 ms physics budget
  (`sim/L0/soft/tests/stick_impact.rs:898-904`).
- A cantilever of 540 free DOF reads 7.93 ms a frame at 60 Hz, one step a frame
  (`docs/SIM_SOFT_REALTIME_RECON.md:191-195`), on an Apple M4 Pro
  (`docs/SIM_SOFT_REALTIME_RECON.md:88`).

Each budget is judged on its p99 and its maximum, not its mean. The maximum is needed
beside the p99: in one of the stick's runs the p99 reads 8.5–9.3 ms against a maximum of
365–395 ms, its one impact frame in three hundred
(`sim/L0/soft/tests/stick_impact.rs:59-69`).

## 7. Validation

The source draft's four gates, mapped:

- **Accuracy** — each reduced layer against the full-order sim-soft solve, which is
  itself checked against analytic oracles in the tree (for example
  `tet10_does_not_lock_in_bending_where_tet4_does`,
  `sim/L0/soft/tests/tet10_bending_locking.rs:303`); an outside FE code as a second
  oracle is to build.
- **Stability** — the 10-hour randomized suite is to build; it reports `max` with `p99`.
- **Performance** — p99 per scalability tier on the reference hardware (open).
- **Determinism** — the draft asks for identical state on the same build and hardware.
  That is the repo's scope: sim-soft is "Reproducible, not bit-identical across
  machines" (`sim/L0/soft/src/solver/mod.rs:234`), and the explicit GPU solver repeats
  bit for bit on Metal (`three_runs_on_metal_repeat_bit_for_bit`,
  `sim/L0/gpu/src/soft/tests/gates.rs:385`). Nothing is claimed across hardware.

## 8. Phases

Each phase ends at a measurement; no durations are estimated.

0. **Near-incompressible tissue** (§4.3): `ν` up to 0.49 within a stated error of the
   Lamé oracle, and Tet10 with friction (§4.5).
1. **One region**: a POD basis, its reduced dynamics and a local contact layer (§5,
   layer 4), against the full-order solve on probe tests; cubature (§4.8) only once its
   per-frame cost is measured to need it.
2. **Skinning and the pose corrective** (layers 1–2).
3. **The full body**: coupled regions, cloth, strands, a live Bevy loop, VR.
4. **Packaging, the asset pipeline, and the four gates in CI.**

## 9. Open decisions

1. **Engine**: Bevy, already in the tree, or Godot, as the source draft has it.
2. **Layer 4**: the explicit solver, a separate XPBD crate beside sim-soft, or IPC in the
   reduced solve (§5).
3. **Training framework** for the pose corrective: sim-ml-chassis in Rust, or a Python
   framework outside the shipped path. The trained weights would ship, which the oracle
   rule (§2) does not cover.
4. **Reference hardware** for the budgets (§6).
5. **Assets**: no glTF reader is in the workspace (`mesh/mesh-io/src/lib.rs:5-9` lists
   STL, OBJ, PLY, 3MF and STEP); the draft's glTF with VRM humanoid mapping, its package
   format and its default license.
6. **Surface-mesh meshing**: through an SDF (in the tree) or a direct mesher (§4.1).
7. **The source draft's own questions**: morphable body shapes (retrain per character, or
   condition on shape parameters); CPU or GPU for subspace solves at four or more
   characters; how much of the bake a single consumer GPU can run; the network model for
   shared scenes.

## 10. References

Cited from memory in the source draft and not checked here.

- Barbič and James (2005), Real-Time Subspace Integration for St. Venant-Kirchhoff
  Deformable Models.
- An, Kim and James (2008), Optimizing Cubature for Efficient Integration of Subspace
  Deformations.
- Macklin, Müller and Chentanez (2016), XPBD: Position-Based Simulation of Compliant
  Constrained Dynamics.
- Macklin et al. (2019), Small Steps in Physics Simulation.
- Holden et al. (2019), Subspace Neural Physics: Fast Data-Driven Interactive Simulation.
- Fulton et al. (2019), Latent-Space Dynamics for Reduced Deformable Simulation.
- Sharp et al. (2023), Data-Free Learning of Reduced-Order Kinematics.
