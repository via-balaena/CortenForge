# CortenForge Vision

> An open-source SDK written in pure Rust for the mechatronics and simulation space — designing, simulating, and manufacturing physical systems.
>
> **[MISSION.md](../MISSION.md) is canonical for *what* we are building and *why*.** This document is the *technical and architectural* vision. Where the two touch on identity or mission, MISSION.md wins.

---

## What CortenForge Is

CortenForge is an **open-source, pure-Rust SDK for the mechatronics and simulation space** — spanning the full arc from implicit-surface design and mesh processing to pure-Rust MuJoCo 4.1+ rigid dynamics, differentiable soft-on-rigid FEM, multi-material casting, and 3D-printable output. It demonstrates that Rust is not merely adequate but *ideal* for this domain: real-time simulation, geometric computing, implicit surface modeling, and deterministic builds with zero C/C++ compiler dependencies in the published SDK.

It is not:
- A game engine (though it runs on one)
- A CAD program (though it has CAD-grade geometry and pluggable CAD/mesh/field seams)
- A standalone physics simulator (though it ships pure-Rust rigid and soft-body physics)

It is all of these composed into a coherent system where **the design geometry IS the simulation collider IS the 3D-printable artifact**.

---

## The Core Insight

The gap between design, simulation, and manufacturing is the central tax of mechatronics. Teams design in one tool, export to another for simulation, export again for manufacturing, and spend weeks reconciling the gaps.

CortenForge eliminates this by design:

```
┌──────────────────────────────────────────────────────────────────────┐
│                         ZERO EXPORT GAPS                             │
│                                                                      │
│    cf-design            cortenforge-mj + sim-soft    mesh pipeline   │
│   ┌──────────┐            ┌──────────────────┐       ┌──────────┐    │
│   │ Implicit │───Solid───▶│ Pure-Rust MuJoCo │──Mesh▶│ Repair,  │    │
│   │ Surfaces │            │ 4.1+ & Soft FEM  │       │ Analyze, │    │
│   │ + Boolean│            │ + Soft↔Rigid     │       │ Export   │    │
│   │ + Mech.  │            │   Coupling       │       │          │    │
│   └──────────┘            └──────────────────┘       └──────────┘    │
│        │                                                   │         │
│        │                   SAME GEOMETRY                   │         │
│        └───────────────────────────────────────────────────┘         │
│                                  │                                   │
│                                  ▼                                   │
│                          ┌──────────────┐                            │
│                          │  STL / 3MF   │                            │
│                          │  3D Printing │                            │
│                          └──────────────┘                            │
└──────────────────────────────────────────────────────────────────────┘
```

A `cf_design::Solid` created from implicit surfaces and smooth booleans is directly usable as a simulation collider in `cortenforge-mj` / `sim-bridge` and `sim-soft`, directly differentiable through `sim-coupling` and `sim-autograd`, and directly meshable to STL/3MF for 3D printing or casting. No format conversion. No geometry approximation loss. One representation flows through the entire pipeline.

---

## Architecture Philosophy

### Layer 0: Pure Rust Foundation

**Zero Bevy dependencies. Zero framework lock-in.**

Every Layer 0 crate is pure Rust with zero framework dependencies and compiles to:
- Native binaries (Linux, macOS, Windows)
- WASM for browsers (`wasm32-unknown-unknown`, verified in CI)

That same purity keeps the door open — no core changes required — to Python bindings (PyO3), embedded targets, headless MCP tooling (`cf-mcp`), and other engines or VR runtimes.

This is non-negotiable. Layer 0 is the **permanent foundation**. Bevy could be replaced tomorrow and Layer 0 would remain intact.

```
Published SDK (`cortenforge` facade) — 23 crates (zero C/C++ compiler builds)
├── cortenforge              Single-dependency headless facade (`sim`, `mesh`, `fabrication`)
├── mesh/                    12 crates — Industrial mesh processing
│   └── mesh (umbrella) + mesh-types, mesh-io, mesh-repair, mesh-loft,
│       mesh-select, mesh-sdf, mesh-offset, mesh-shell, mesh-measure,
│       mesh-printability, mesh-lattice
├── design/                  3 published crates — Geometry, spatial & implicit design
│   ├── cf-geometry          Shared geometric kernel (shapes, queries, BVH; Apache-2.0)
│   ├── cf-spatial           Voxel grids, spatial indexing
│   └── cf-design            Implicit-surface design kernel, mechanism assembly,
│                            pluggable GeometrySource / MeshSink / FieldModel seams
└── sim/                     7 published crates (+ external `cortenforge-mj*` 0.1.0)
    ├── sim (umbrella)       Headless sim spine (`sim::mujoco`, `bridge`, `soft`, `coupling`, `autograd`, `codesign`)
    ├── sim-types            BodyId, Pose, and nalgebra math re-exports
    ├── sim-autograd         Reverse-mode Tape, Tensor, Adam, pluggable `DesignOptimizer` seam
    ├── sim-bridge           Layer-0 adapter over `cortenforge-mj` (nalgebra views, CSG SDF &
    │                        OpenSim/Millard muscle plugins, parameter Jacobians; Apache-2.0)
    ├── sim-soft             Backward-Euler hyperelastic FEM (Neo-Hookean/Yeoh), SDF→tet, IPC contact, IFT gradients
    ├── sim-soft-explicit    Explicit tetrahedral FEM + rigid-obstacle coupling
    └── sim-coupling         Differentiable staggered soft↔rigid coupling (L1 headless keystone)

Additional Workspace Crates (non-published / GPU / tooling / Layer 1 Bevy)
├── design/                  cf-cast (pure-Rust `manifold-rust` mold/plug casting),
│                            cf-vehicle, cf-trike, cf-assembly-checks, cf-routing, cf-fsu-geometry
├── sim/L0/                  sim-gpu (rigid wgpu pipeline), sim-cuda (CUDA PTX explicit soft backend),
│                            sim-wgsl-gen, sim-truss, sim-conformance-tests
├── sim/L1/                  sim-bevy, sim-bevy-soft, cf-fsu-model
├── Bevy support & apps      cf-bevy-common, cf-mesh-paint, cf-viewer, examples/cortenforge-lab
└── Tools                    cf-mcp (headless MCP server), cf-codesign, cf-spine-studio,
                             cf-osim, cf-anthro, cf-msk-fit, cf-msk-lib, cf-mjcf-emit

Sibling Repositories (built on the same SDK)
├── via-balaena/mujoco       Standalone 100% pure-Rust MuJoCo 4.1+ (`cortenforge-mj*`, Apache-2.0)
└── Standalone app / research repos for domain-specific workflows (farm, RL/learning,
    silicone-workshop studio, thermodynamic computing)
```

### Layer 1: Bevy Integration

**ECS-native, not wrapped legacy code.**

Layer 1 wires Layer 0 into Bevy `0.20.1`'s ECS. Components hold data. Systems process it. Resources manage state.

```
Layer 1 (Bevy)
├── sim-bevy                 Model/Data sync, debug gizmos, coordinate conversion
├── sim-bevy-soft            Soft-body simulation visualization
├── cf-bevy-common           Shared Bevy helpers (orbit camera, up-axis)
├── cf-mesh-paint            Interactive mesh face-selection painting plugin
├── cf-viewer                Workspace artifact viewer
└── examples/cortenforge-lab Curated interactive Bevy tutorial & physics/design sandbox
```

When Bevy breaks (and it will), Layer 1 adapts. Layer 0 is untouched.

### Pluggable Seams

CortenForge ships first-party implementations for every layer, while exposing clean trait seams so users can plug in external or proprietary backends:
- **Geometry & CAD (`cf-design`)**: `GeometrySource`, `MeshSink`, and `FieldModel` traits let external sculpting, B-Rep, or neural-field crates compose with `cf-design` solids and mechanisms.
- **Optimization (`sim-autograd` / `cortenforge::sim::codesign`)**: ask–tell `DesignOptimizer` seam (`CoDesignProblem`, `ScalarObjective`, `InfeasibleDesign`) lets custom or private optimizers drive differentiable co-design loops alongside built-in Adam and finite-difference descent.
- **Physics plugins (`cortenforge-mj` / `sim-bridge`)**: `ActuatorPlugin`, `SdfPlugin`, and `ModelCallbacks` allow external muscle, thermostat, and analytic SDF plugins without modifying the rigid engine.
- **Agent & tool access (`cf-mcp`)**: headless MCP server exposing the `cortenforge` SDK facade directly to external tools and agents.

---

## Domain Coverage

### What We Build vs. What We Use

| Domain | Strategy | Status |
|--------|----------|--------|
| **Mesh Processing** | Build | 12 crates (`mesh` umbrella + 11 leaves), A-grade |
| **Design** | Build (`cf-design`) | Implicit surfaces, smooth booleans, mechanism assembly, MJCF/STL export, pluggable seams |
| **Geometry** | Build (`cf-geometry`) | Shared kernel — shapes, queries, BVH acceleration structures |
| **Spatial** | Build (`cf-spatial`) | Voxel grids and spatial indexing |
| **Rigid Physics** | Build (`cortenforge-mj` + `sim-bridge`) | Pure-Rust MuJoCo 4.1+: `MjModel`/`MjData`/`MjSpec`, CRBA, RNE, Newton/PGS/CG solvers, implicit integration, sleeping, plugins |
| **Soft Physics** | Build (`sim-soft`, `sim-soft-explicit`, `sim-cuda`) | Backward-Euler & explicit hyperelastic FEM (Neo-Hookean/Yeoh), SDF→tet, IPC contact, IFT gradients, CUDA PTX explicit backend |
| **Soft↔Rigid Coupling** | Build (`sim-coupling`) | Differentiable staggered coupling — one reverse-mode tape across both engines |
| **Collision** | Build (`cortenforge-mj` + `cf-geometry`) | Analytical pairs, native GJK/EPA convex collision, BVH midphase, analytic CSG SDF collision |
| **Fabrication** | Build (`cf-cast`, `mesh-printability`) | Multi-material mold/plug generation (pure-Rust `manifold-rust`), printability gating, procedure generation |
| **Autograd & Co-Design** | Build (`sim-autograd`, `cf-codesign`) | Reverse-mode tape, Adam, pluggable `DesignOptimizer` seam |
| **Rendering / VR** | Use Bevy (`0.20.1`) | Not our domain |
| **UI** | Use `bevy_egui` | Not our domain |

### Domain Roadmap

```
SHIPPED (0.10.0):
├── Pure-Rust MuJoCo 4.1+ (`cortenforge-mj*` 0.1.0 + `sim-bridge`)
├── Mesh Domain (12 published crates)
├── Design & Geometry Domain (`cf-geometry`, `cf-spatial`, `cf-design` + pluggable seams)
├── Soft & Coupled Simulation (`sim-soft`, `sim-soft-explicit`, `sim-coupling`, `sim-autograd`, `sim-cuda` PTX)
├── Casting & Fabrication (`cf-cast` on pure-Rust `manifold-rust`, `mesh-printability`)
├── Interactive Bevy Sandbox & Tooling (`cortenforge-lab`, `sim-bevy`, `sim-bevy-soft`, `cf-mcp`, `cf-viewer`)
└── Continuous Verification (`xtask` grading, publish-set, native-build, conformance, cross-OS CI)

IN PROGRESS / NEXT (see MISSION.md):
├── System-ID / sim-to-real calibration  Rigid-param recovery landed; soft/contact fidelity & hardware validation open
├── Multi-backend soft GPU               Metal/AMD/Intel backends rebuilt from the verified `sim-cuda` PTX architecture
├── Real-time Bevy / VR workflows        Interactive mechanism & soft-on-rigid visualization on Bevy 0.20+
└── PyO3 bindings                        Python access to Layer 0 (not yet built)

FUTURE:
├── B-Rep & external CAD plugins         Plugged into `cf-design` via `GeometrySource` / `MeshSink` / `FieldModel`
├── Hardware bridges                     ROS2, custom drivers, sim/real parity
└── Surface types                        NURBS surfaces and patches where needed beyond implicit fields
```

---

## Quality Standard

**A-grade or it doesn't ship.**

This is policy, measured continuously by `cargo xtask grade` and CI:

1. **Zero `unwrap()`/`expect()` in library code** — Errors are values.
2. **≥75% test coverage (target: 90%)** — Measured locally by `cargo xtask grade` (CI runs `--skip-coverage` on PRs and weekly scheduled coverage sweeps).
3. **Zero Clippy warnings** — `pedantic` + `nursery` + `string_add` + `missing_assert_message` enabled across the published SDK.
4. **Doc examples for all public APIs** — Tested in CI.
5. **Conventional commits** — Machine-readable history enforced by pre-commit hooks.
6. **Semver compliance** — `cargo-semver-checks` in CI.
7. **Supply chain & native-build verified** — `cargo-audit`, `cargo-deny`, `xtask publish-set`, `xtask native-build` (zero C/C++ compiler builds in the 23-crate published SDK).

Why this strict? Because CortenForge targets domains where correctness is non-negotiable. The standards exist so the code earns that trust.

---

## The Behemoth Comparison

### Siemens NX / Solid Edge (+ Parasolid)
What they have: Full parametric CAD, B-Rep kernel (Parasolid), assembly constraints, simulation integration, 40 years of development.

What we have: Shared geometric kernel (`cf-geometry`), implicit-surface design kernel (`cf-design`) with smooth booleans, mechanism assembly, and pluggable CAD/mesh/field seams, pure-Rust MuJoCo 4.1+ rigid physics (`cortenforge-mj` + `sim-bridge`), differentiable soft-body FEM (`sim-soft`, `sim-coupling`), and industrial mesh processing (12 crates).

What we're building differently: Not B-Rep-first. Implicit surfaces for AI-native design of mechatronic systems. The design geometry IS the simulation collider IS the 3D-printable artifact. No export/import gap.

External CAD / B-Rep upgradability is preserved via `cf-design`'s opaque `Solid` and pluggable `GeometrySource` / `MeshSink` / `FieldModel` traits.

### MuJoCo
What they have: 15+ years of physics research, C/C++ engine, soft contacts, implicit integration, GPU acceleration, massive adoption in RL research.

What we have: A standalone, 100% pure-Rust MuJoCo 4.1+ engine (`cortenforge-mj`, Apache-2.0) continuously validated against the C reference engine, paired with `sim-bridge` (CSG SDF & OpenSim/Millard muscle plugins, `nalgebra` views, parameter Jacobians) and native differentiable soft-body FEM (`sim-soft`, `sim-coupling`) running in the same memory space. CortenForge is not affiliated with or endorsed by Google DeepMind, Stanford University, or the OpenSim project.

The honest assessment: Core rigid dynamics, MJCF/URDF compilation, solvers, sensors, tendons, sleeping, and plugins are in place and tested against C MuJoCo; broadening GPU-batched simulation and hardware sim-to-real calibration is ongoing work. See `sim/docs/ARCHITECTURE.md` and `sim/docs/MUJOCO_CONFORMANCE.md`.

---

## Target Applications

See [MISSION.md](../MISSION.md) for the canonical mission and priority order. The same SDK components serve all of these:

### Hydrogen Farm Machines & Field Robotics
- **Design:** Parametric frames, wheels, actuators, and mechanisms via `cf-design` + `cf-vehicle`
- **Simulation:** Whole-vehicle rigid dynamics, terrain contact, and control loops via `cortenforge-mj` + `sim-bridge`
- **Fabrication:** Mesh validation, lattice infill, and STL/3MF export

### Soft Robotics & Differentiable Co-Design
- **Design:** Compliant bodies, cavities, and multi-material molds (`cf-design`, `cf-cast`)
- **Simulation:** Hyperelastic FEM under rigid contact (`sim-soft`, `sim-coupling`, `sim-cuda`), end-to-end tape gradients (`sim-autograd`), and pluggable optimization (`DesignOptimizer`)
- **Mesh:** Repair, offsetting, shelling, and printability gating

### Person-Specific Assistive Robotics & Biomechanics
- **Design:** Custom-fit sockets, shells, and wearables via scan-driven implicit surfaces + graded multi-material stacks
- **Simulation:** OpenSim/Millard muscle kinematics (`sim-bridge`), soft-tissue contact (`sim-soft`), and rigid-body system ID
- **Visualization:** Real-time Bevy / VR inspection (`sim-bevy`, `sim-bevy-soft`, `cortenforge-lab`)

They share the same foundation: design in `cf-design`, simulate in `cortenforge-mj` + `sim-soft`, manufacture through the `mesh` pipeline. CortenForge is the shared substrate.

---

## Growth Model

### Architecture That Welcomes Change

The crate structure is designed for both human engineers and AI-assisted development:

1. **Small, focused crates** — Each crate fits cleanly in context.
2. **Clear boundaries** — Dependencies are explicit in `Cargo.toml` and enforced by `xtask grade`.
3. **Comprehensive tests** — Conformance suites and NaN-strict unit/integration tests verify changes work.
4. **Documentation in code** — Doc comments and tested examples are the source of truth.

The CI/CD pipeline is the immune system. It catches regressions regardless of who (or what) wrote the code.

### Breaking Changes Are Welcome

Bevy will break things. This is fine.

Layer 0 is untouched. Layer 1 adapts. The architecture absorbs change because the boundaries are clean.

### The Rebuild Scenario

What survives a rebuild?

**What survives:**
- Type definitions and trait seams (they encode domain knowledge)
- Test cases and conformance suites (they encode expected behavior)
- Documentation (it encodes intent)
- Architecture decisions (`INFRASTRUCTURE.md`, this document)

**What gets rebuilt:**
- Implementation details
- Boilerplate
- Anything that can be derived from types + tests

CortenForge is structured so the *permanent* artifacts (types, tests, docs) are maximally information-dense, and the *transient* artifacts (implementations) can be regenerated or swapped cleanly.

---

## What "Done" Means

There is no "done." Cathedrals are never finished; they're maintained and extended.

But there are milestones:

### Milestone 1: Foundation ✅ (`0.10.0`)
- 23-crate published SDK behind the headless `cortenforge` facade (zero C/C++ compiler builds)
- Pure-Rust MuJoCo 4.1+ rigid-body engine (`cortenforge-mj`) + `sim-bridge` plugins & derivatives
- Hyperelastic soft-body FEM (`sim-soft`, `sim-soft-explicit`, `sim-cuda` PTX) + differentiable soft↔rigid coupling (`sim-coupling`) + `sim-autograd` / `DesignOptimizer`
- Implicit-surface design kernel (`cf-design`) with mechanism assembly and pluggable CAD/mesh/field seams
- Pure-Rust multi-material mold/cast pipeline (`cf-cast` on `manifold-rust`) and 12-crate mesh processing suite
- Headless MCP server (`cf-mcp`) and Bevy `0.20.1` visualization & interactive sandbox (`sim-bevy`, `sim-bevy-soft`, `cortenforge-lab`)

### Milestone 2: Full Pipeline
- Design in `cf-design` — AI or human writes mechanism code (or plugs in external CAD/fields)
- Design geometry IS the simulation collider (zero export step)
- Simulate rigid and soft-on-rigid physics in memory
- Optimize geometry and policies through differentiable simulation
- Export to STL/3MF for 3D printing and casting
- Iterate

### Milestone 3: Hardware Bridge
- Real sensor data flows through shared types
- Control commands go to real actuators
- Same code runs in sim and on hardware

### Milestone 4: Community
- Documentation complete enough for external contributors
- Interactive tutorials and examples for each major use case
- Python bindings stable
- First external production use

---

## Principles

1. **Layer 0 purity is sacred.** No exceptions. Ever.
2. **Tests are documentation.** If behavior isn't tested, it's not guaranteed.
3. **Types are contracts.** Get them right first. Implementation follows.
4. **Simple > Clever.** The next person reading this code might be an AI that needs to modify it.
5. **Fail fast, fail loud.** No silent corruption or swallowed `NaN`s. Errors are values. Handle them.
6. **Own the core, use the rest.** We build what defines us. We use what doesn't.
7. **Quality over velocity.** A-grade takes longer. It's worth it.

---

## For Contributors

The bar is high. This is intentional.

Before contributing:
1. Read `docs/STANDARDS.md`
2. Read `CONTRIBUTING.md`
3. Read `docs/INFRASTRUCTURE.md`
4. Run per-crate tests and grading (`cargo test -p <crate>` and `cargo xtask grade <crate>`)
5. Understand why the rules exist

We're building something that will run on robots, in vehicles, in safety-critical systems. The stakes justify the standards.

---

*[MISSION.md](../MISSION.md) is the north star for what we are building and why. This document is the technical and architectural vision — when in doubt about identity or mission, check MISSION.md; about architecture, check here.*

*Last updated: 2026-12-18*
