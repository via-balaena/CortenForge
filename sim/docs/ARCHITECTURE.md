# Simulation Domain Architecture

## Overview

The `sim-*` crates provide a MuJoCo-aligned physics simulation stack for:

- **Robotics training** (reinforcement learning with sim-to-real transfer)
- **Headless simulation** (no Bevy dependency — Layer 0)
- **Deterministic execution** (fixed iteration counts, reproducible results)
- **Domain randomization** (tunable contact parameters for robust policies)

The primary API is a `Model`/`Data` architecture modeled after MuJoCo:
`Model` holds what stepping reads and does not write (its fields are public and may be
edited between steps; `Model::recompute_derived` then recomputes the fields
derived from them), `Data` is dynamic (the state, and what the forward pass
computes from it), and body poses are computed via forward kinematics.

## Directory Structure

```
sim/
├── L0/                    # Layer 0: Bevy-free simulation
│   ├── types/             # sim-types — Foundation types (BodyId, Pose)
│   ├── core/              # sim-core — Pipeline, collision, integration
│   ├── mjcf/              # sim-mjcf — MuJoCo format parser
│   ├── urdf/              # sim-urdf — URDF parser
│   └── tests/             # sim-conformance-tests — Model loading tests
├── L1/                    # Layer 1: Bevy integration
│   └── bevy/              # sim-bevy — Visualization
└── docs/                              # Simulation documentation
    ├── ARCHITECTURE.md                # This file
    ├── todo/                           # Roadmap and remaining work
    │   ├── index.md                   # Priority table, dependency graph, file map
    │   ├── future_work_1.md           # Phase 1 (complete)
    │   ├── future_work_2.md           # Phase 2: Correctness #1–5
    │   ├── future_work_3.md           # Phase 2: Correctness + Scaling #6–10
    │   ├── future_work_4.md           # Phase 2: Physics Completeness #11–14
    │   ├── future_work_5.md           # Phase 2: Quality of Life #15–16
    │   ├── future_work_6.md           # Phase 3A-i: Parser Fundamentals #18–22
    │   ├── future_work_6b_precursor_to_7.md # Flex Solver Unification #6B
    │   ├── future_work_7.md           # Phase 3A-ii: Inertia + Contact Parameters #23–27
    │   ├── future_work_8.md           # Phase 3A-iii: Constraint System Overhaul #28–32
    │   ├── future_work_9.md           # Phase 3A-iv: Noslip + Actuator/Dynamics #33–37
    │   ├── future_work_10.md          # Phase 3A-v: Constraint/Joint + Physics #38–42
    │   ├── future_work_11.md          # Phase 3A-vi: Cleanup + Conformance #43–45
    │   ├── future_work_12.md          # Phase 3B: Format Completeness + Performance #46–50
    │   ├── future_work_13.md          # Phase 3C: API + Pipeline Completeness #51–55
    │   ├── future_work_14.md          # Phase 3C: Data Fields + Derivatives + API #56–59
    │   ├── future_work_15.md          # Phase 3D: Edge-Case Features #60–64
    │   ├── future_work_16.md          # Phase 3D: Mesh + Plugin Infrastructure #65–66
    │   ├── POST_V1_ROADMAP.md         # Consolidated post-v1.0 deferred tasks (DT items)
    │   ├── V1_DEFERRED_ITEMS.md       # 8 medium-priority items for v1.0
    │   ├── future_work_10b–10j.md     # Detailed per-item DT context
    │   └── spec_fleshouts/            # Phase 7–13 draft specs
    ├── TRAIT_ARCHITECTURE.md            # Trait boundary vision (modeling choices vs solver variants vs core math)
    ├── MUJOCO_CONFORMANCE.md          # MuJoCo conformance testing plan
    ├── MUJOCO_GAP_ANALYSIS.md         # Feature-by-feature gap analysis
    └── MUJOCO_REFERENCE.md            # Pipeline algorithms and pseudocode
```

## Core Architecture: Model/Data

The simulation engine lives in `sim-core/src/`, organized as a module tree that
mirrors MuJoCo's C file boundaries. The former monolith (`mujoco_pipeline.rs`,
26,722 lines) has been decomposed into ~98 focused modules across these
pipeline-stage directories:

```
sim-core/src/
├── types/           # Model, Data, enums, contacts, keyframes, flags
│   ├── mod.rs             # Type re-exports
│   ├── model.rs           # Model struct (configuration)
│   ├── data.rs            # Data struct (mutable state)
│   ├── enums.rs           # MjJointType, GeomType, SolverType, etc.
│   ├── contact_types.rs   # Contact, ContactPair
│   ├── keyframe.rs        # Keyframe snapshots
│   ├── model_init.rs      # Model construction helpers
│   ├── model_factories.rs # n_link_pendulum, test factories
│   ├── flags.rs           # Runtime enable/disable flags
│   ├── callbacks.rs       # User callback types
│   ├── validation.rs      # Model validation
│   └── warning.rs         # Warning types
├── dynamics/        # CRBA, RNE, factorization, spatial algebra
│   ├── mod.rs             # Re-exports
│   ├── crba.rs            # Composite Rigid Body Algorithm
│   ├── rne.rs             # Recursive Newton-Euler
│   ├── factor.rs          # Sparse LDL factorization
│   ├── flex.rs            # Flex mass matrix + flex LDL
│   └── spatial.rs         # SpatialVector, object_velocity
├── forward/         # Pipeline orchestration + per-stage functions
│   ├── mod.rs             # step(), forward(), forward_skip_sensors()
│   ├── position.rs        # mj_fwd_position (FK from qpos)
│   ├── velocity.rs        # mj_fwd_velocity (body spatial velocities)
│   ├── passive.rs         # mj_fwd_passive (springs, dampers, friction)
│   ├── actuation.rs       # mj_fwd_actuation (gain/bias/act_dot)
│   ├── muscle.rs          # Muscle actuator computation
│   ├── hill.rs            # Hill-type muscle dynamics, force-velocity curves
│   ├── fiber.rs           # Fiber length computation, gain functions
│   ├── acceleration.rs    # mj_fwd_acceleration (qacc = M⁻¹·f)
│   └── check.rs           # Position/velocity limit checking
├── constraint/      # Constraint assembly + solver dispatch
│   ├── mod.rs             # mj_fwd_constraint, solver dispatch
│   ├── assembly.rs        # assemble_unified_constraints() orchestrator
│   ├── chain.rs           # A row's dof chain at the sparse size
│   ├── contact_assembly.rs # Contact constraint row assembly
│   ├── equality_assembly.rs # Equality constraint row assembly
│   ├── equality.rs        # Equality constraint Jacobians
│   ├── impedance.rs       # Solver impedance (solref/solimp)
│   ├── jacobian.rs        # Constraint Jacobian computation
│   ├── project.rs         # The rows' inverse inertia efc_AR (mj_projectConstraint)
│   └── solver/            # PGS, the primal solver (Newton, CG), Noslip, QCQP
│       ├── mod.rs         # Shared solver infrastructure
│       ├── dual.rs        # PGS and noslip's shared steps: warmstart, costChange, dualFinish
│       ├── pgs.rs         # Projected Gauss-Seidel (mj_solPGS)
│       ├── primal.rs      # Newton and CG: MuJoCo's mj_solPrimal
│       ├── sparse.rs      # The sparse Jacobian and Newton's sparse Hessian
│       ├── noslip.rs      # Noslip (mj_solNoSlip)
│       └── qcqp.rs        # QCQP cone projection
├── integrate/       # Time integration
│   ├── mod.rs             # integrate() dispatch
│   ├── euler.rs           # Semi-implicit Euler
│   ├── implicit.rs        # Implicit / ImplicitFast / ImplicitSpringDamper
│   └── rk4.rs             # 4th-order Runge-Kutta
├── island/          # Sleep/wake + constraint islands
│   ├── mod.rs             # mj_island (islands from the constraint rows)
│   └── sleep.rs           # Sleep state machine, wake detection
├── collision/       # Collision detection pipeline
│   ├── mod.rs             # mj_collision (broad + narrow dispatch)
│   ├── narrow.rs          # Narrow-phase dispatch table
│   ├── plane.rs           # Plane-vs-geom algorithms
│   ├── pair_convex.rs     # Convex pair algorithms
│   ├── pair_cylinder.rs   # Cylinder pair algorithms
│   ├── mj_ccd.rs          # MuJoCo's native convex collision (GJK, EPA, multi-contact; plane-convex, convex-height field)
│   ├── hfield.rs          # Height field collision
│   ├── flex_rigid.rs      # A body's geoms against a flex's elements
│   ├── flex_flex.rs       # A flex against a flex and itself (internal, BVH, SAP, direct)
│   └── sdf_collide.rs     # SDF collision
├── sensor/          # Sensor pipeline
│   ├── mod.rs             # Sensor dispatch + computed sensors
│   ├── position.rs        # Position-stage sensors
│   ├── velocity.rs        # Velocity-stage sensors
│   ├── acceleration.rs    # Acceleration-stage sensors
│   ├── postprocess.rs     # Sensor post-processing
│   └── geom_distance.rs   # Geom distance sensor
├── tendon/          # Tendon kinematics
│   ├── mod.rs             # mj_fwd_tendon dispatch
│   ├── fixed.rs           # Fixed-path tendons
│   ├── spatial.rs         # Spatial-path tendons
│   └── wrap_math.rs       # Wrapping geometry math
├── derivatives/     # Simulation transition derivatives
│   ├── mod.rs             # Public API, struct definitions
│   ├── fd.rs              # Finite-difference perturbation methods
│   ├── hybrid.rs          # Hybrid analytical/FD path
│   └── integration.rs     # Integration-specific derivative logic
├── jacobian/        # Jacobian computation
│   ├── mod.rs             # Dispatch + position diff/integration
│   └── position.rs        # Position Jacobians
├── sdf/             # Signed distance fields
│   ├── mod.rs             # Public types, API
│   ├── primitives.rs      # Sphere, box, capsule, ellipsoid distance queries
│   ├── operations.rs      # Union, intersection, transform
│   └── interpolation.rs   # Trilinear/tricubic grid interpolation
├── joint_visitor.rs # Joint visitor pattern + motion subspace
├── energy.rs        # Energy queries (potential + kinetic)
├── linalg.rs        # Cholesky, LU, sparse solve
├── contact.rs       # ContactPoint, ContactManifold, ContactForce
├── batch.rs         # BatchSim (N environments, one Model or one each)
├── collision_shape.rs # CollisionShape enum, Aabb
├── convex_hull.rs   # Convex hull computation
├── gjk_epa.rs       # GJK/EPA for convex shapes
├── mid_phase.rs     # BVH tree (median-split, traversal)
├── mesh.rs          # Triangle mesh collision functions
├── mesh_polygons.rs # A mesh's polygonal faces (MuJoCo's MakePolygons)
├── heightfield.rs   # Terrain collision
├── raycast.rs       # Ray-shape intersection
├── inverse.rs       # Inverse dynamics
├── reset.rs         # Data reset logic
└── plugin.rs        # Plugin trait + registry
```

Each directory corresponds to a MuJoCo pipeline stage. Most modules are under
1,000 lines; about 20 algorithm-heavy modules (derivatives, GJK/EPA, mesh,
collision, contact types, model/data structs) range from 1,000–4,000 lines.
The pipeline flows:
**types -> dynamics -> forward -> constraint -> integrate -> island**.

### Model

What stepping reads and does not write: the kinematic tree, joint definitions,
geometry specifications, actuator configuration, and solver parameters. Its
fields are public and may be edited between steps; `Model::recompute_derived`
then recomputes the fields derived from them.

Key fields:
- `nq`/`nv` — position coordinates vs velocity DOFs (differ for quaternion joints); includes flex vertex DOFs when `nflex > 0`
- `nq_rigid`/`nv_rigid` — rigid-only DOF counts (before flex DOFs in the state vector)
- `nflex`/`nflexvert`/`nflexedge`/`nflexelem`/`nflexhinge` — flex body dimensions
- `nu`/`na` — actuator count, total activation dimension
- `body_parent[i]` — kinematic tree topology
- `body_pos[i]`/`body_quat[i]` — local frame offsets
- `body_mass[i]`/`body_inertia[i]` — mass properties
- `jnt_type[i]` — `MjJointType` (Hinge, Slide, Ball, Free)
- `jnt_stiffness[i]`/`jnt_damping[i]`/`jnt_springref[i]` — passive dynamics
- `jnt_solref[i]`/`jnt_solimp[i]` — constraint solver parameters
- `actuator_dyntype[i]` — `ActuatorDynamics` (None, Filter, FilterExact, Integrator, Muscle)
- `actuator_gaintype[i]` — `GainType` (Fixed, Affine, Muscle) — dispatches Phase 2 gain computation
- `actuator_biastype[i]` — `BiasType` (None, Affine, Muscle) — dispatches Phase 2 bias computation
- `actuator_dynprm[i]`/`actuator_gainprm[i]`/`actuator_biasprm[i]` — dynamics and force parameters
- `timestep`, `gravity`, `integrator`, `solver_type`, `solver_iterations`, `solver_tolerance`
- `nmocap`, `body_mocapid[i]` — mocap body count and body→mocap index mapping
- `nkeyframe`, `keyframes` — named state snapshots for quick reset
- `ntree`, `tree_body_adr[t]`/`tree_body_num[t]`/`tree_dof_adr[t]`/`tree_dof_num[t]` — kinematic tree enumeration
- `body_treeid[i]`, `dof_treeid[d]` — body→tree and DOF→tree mapping
- `tree_sleep_policy[t]` — per-tree sleep policy (`Auto`→`AutoNever`/`AutoAllowed`, or user `Never`/`Allowed`/`Init`)
- `sleep_tolerance` — velocity threshold for sleeping (default `1e-4` m/s)
- `dof_length[d]` — per-DOF length scale for threshold normalization

Constructed from MJCF via `sim-mjcf` or URDF via `sim-urdf`.

### Data (mutable)

State and computed quantities. `make_data` allocates the arrays sized by the
model; a step still allocates (its vectors are not pooled).

| Category | Fields | Description |
|----------|--------|-------------|
| State, in part | `qpos`, `qvel`, `act`, `ctrl`, `time` | `Data`'s doc lists all of it (act = activation states for muscles/filters) |
| Mocap state | `mocap_pos`, `mocap_quat` | User-settable kinematic input for mocap bodies (length nmocap); FK overrides body pose |
| Body poses | `xpos`, `xquat`, `xmat` | Computed by forward kinematics |
| Mass matrix | `qM`, `qLD_data`, `qLD_diag_inv` | Computed by CRBA; sparse L^T D L factorization in flat CSR storage (diagonal D[i,i] stored as the last element of each CSR row in `qLD_data`; `qLD_diag_inv` stores precomputed 1/D[i,i] for fast solves) |
| Forces | `qfrc_bias`, `qfrc_passive`, `qfrc_actuator`, `qfrc_applied`, `qfrc_constraint` | Generalized force components |
| Actuation | `actuator_length`, `actuator_velocity`, `actuator_force`, `act_dot` | Actuator-space state and activation derivatives |
| Acceleration | `qacc` | Computed as `M^-1 * f_total` |
| Contacts | `contacts` | Active contacts (constraint forces in `efc_force` array) |
| Derivatives | `qDeriv`, `deriv_Dcvel`, `deriv_Dcacc`, `deriv_Dcfrc` | Analytical `∂(qfrc_smooth)/∂qvel` (nv×nv) and per-body chain-rule Jacobians (6×nv each) |
| Sleep state | `tree_asleep`, `tree_awake`, `body_sleep_state`, `ntree_awake`, `nv_awake` | Per-tree sleep timer/flag, per-body sleep state, awake counts |
| Awake indices | `body_awake_ind`, `dof_awake_ind`, `parent_awake_ind` | Sorted index arrays for cache-friendly awake-only iteration |
| Islands | `nisland`, `tree_island`, `island_ntree`, `dof_island`, `contact_island` | Constraint island structure from DFS flood-fill |

### Stepping

```rust
use sim_core::{Model, Data};
use sim_mjcf::{load_model, load_model_from_file};

let model = load_model(mjcf_string)?;  // From an MJCF XML string
// Or from file (supports <include> file resolution):
// let model = load_model_from_file("robot.xml")?;
let mut data = model.make_data();      // Arrays sized by the model

// Simulation loop
loop {
    data.step(&model)?;
    // data.qpos, data.xpos, etc. now updated
}
```

`Data::step()` dispatches by integrator: for Euler, ImplicitSpringDamper,
ImplicitFast, and Implicit it calls `forward()` then `integrate()`; for RK4 it
calls `forward()` then `mj_runge_kutta()` (a true 4-stage Runge-Kutta that
re-evaluates dynamics at each stage). See `MUJOCO_REFERENCE.md` for the
complete pipeline algorithm.

## Physics Pipeline

Each timestep executes these stages in order:

```
forward():
  Position     mj_fwd_position       FK from qpos → body poses (skips sleeping bodies);
                                     mj_wake inside it, after the bodies' poses, the
                                     other wake functions (tendon, collision,
                                     equality) later in the stage
               mj_fwd_tendon         Tendon lengths + Jacobians + wrap visualization data (fixed + spatial),
                                     inside mj_fwd_position
               mj_crba                Selective CRBA (skips sleeping subtrees)
               mj_collision           Broad + narrow phase contacts (skips sleeping pairs)
                                     + a body's geoms against a flex's elements (collision/flex_rigid.rs)
               mj_make_constraint     Constraint rows and their islands (mj_island), after the wakes
               mj_transmission_*      Actuator lengths and moments, after the wakes
                                     (body: from the contacts, §36)
  Velocity     mj_fwd_velocity        Body spatial velocities (skips sleeping DOFs)
               mj_actuator_velocity   Actuator velocities (lengths: position stage)
               mj_fwd_passive         Springs, dampers, flex bending;
                                      cb_passive, then passive plugins, at its end
               mj_reference_constraint  The rows' velocities (J·qvel) and reference accelerations
               mj_rne                 Bias forces (Recursive Newton-Euler)
  Control      cb_control             Unless DISABLE_ACTUATION
  Actuation    mj_fwd_actuation       act_dot computation + gain/bias force + clamping
  Constraints  mj_fwd_constraint      efc_b, then the PGS/CG/Newton solve (CG and Newton by island),
                                      then noslip; each leaves its own qacc
  Solve        mj_fwd_acceleration    qacc = M^-1 * f, only when no solve left one (no rows);
                                      ImplicitSpringDamper: qacc = (v_new − qvel) / h
integrate() [Euler / ImplicitFast / Implicit / ImplicitSpringDamper; RK4 under step2()]:
  ImplicitFast / Implicit first (MuJoCo's mj_implicitSkip):
    ImplicitFast: (M − h·D) · qacc_implicit = f on M's pattern (D = passive + actuator vel)
    Implicit: (M − h·D) · qacc_implicit = f, sparse LU (D includes Coriolis)
  History samples, then activation integration (clamped to actrange where
  actlimited; skipped with actuation disabled)
  The sleep step (mj_sleep): a tree put to sleep has its velocity and acceleration
    zeroed, and the forward pass runs again from the velocity stage
  Semi-implicit Euler (velocity first, then position with new velocity)
  Quaternion integration on SO(3) for ball/free joints (skips sleeping joints)
mj_runge_kutta() [RungeKutta4]:
  True 4-stage RK4 with Butcher tableau [1/6, 1/3, 1/3, 1/6]
  Integrates activation alongside qpos/qvel with same RK4 weights
  Stage 0 reuses initial forward(); stages 1-3 call forward_skip_sensors()
  Uses mj_integrate_pos_explicit() for quaternion-safe position updates
```

**Derivative computation** (optional, after `forward()`):

```
mjd_smooth_vel():
  Zeros data.qDeriv, then accumulates, in MuJoCo's order:
    mjd_actuator_vel       ∂(qfrc_actuator)/∂qvel (affine gain/bias velocity terms)
    mjd_passive_vel        ∂(qfrc_passive)/∂qvel (fluid §40a + damping + flex edge + tendon; all but flex edge sleep-filtered §40c)
    mjd_rne_vel            −∂(qfrc_bias)/∂qvel (MuJoCo's mjd_rne_vel + mjd_comVel_vel)
mjd_transition_fd():
  Pure FD Jacobians: A = ∂x⁺/∂x, B = ∂x⁺/∂u via centered/forward differences
  Tangent-space perturbation for quaternion joints (Ball, Free)
mjd_transition_hybrid():
  Analytical columns where it can, FD for the rest (its doc says which)
  Euler: I + h·M⁻¹·qDeriv via sparse LDL
  Implicit: (M+hD+h²K)⁻¹·(M+h·(qDeriv+D)) via Cholesky
mjd_transition():
  Public dispatch: FD-only or hybrid
```

**Integration methods** (`Integrator` enum):
- `Euler` (default) — semi-implicit Euler, velocity-first
- `RungeKutta4` — true 4th-order Runge-Kutta (O(h⁴) global error);
  uses `forward_skip_sensors()` for intermediate stage evaluations and
  `mj_integrate_pos_explicit()` for quaternion-safe position updates
- `ImplicitSpringDamper` — unconditionally stable for stiff springs/dampers; solves
  `(M + h*D + h^2*K) v_new = M*v_old + h*f_ext - h*K*(q - q_eq)` where D/K include
  both joint diagonal and tendon non-diagonal `J^T·J` coupling (DT-35)
- `Implicit` — full implicit with D including Coriolis velocity derivatives, sparse LU
- `ImplicitFast` — implicit with D skipping Coriolis terms, on the mass matrix's pattern

**Constraint enforcement (unified):**
All constraint types (equality, friction loss, limits, contacts, flex edge) are
routed through unified solver rows assembled by `assemble_unified_constraints()`
in the position stage. Every solver operates on the same constraint Jacobian and
`efc_b`, made when the solve starts, selectable via
`<option solver="Newton"/>` in MJCF or `model.solver_type = SolverType::Newton`:
- **PGS** — Dual-space Gauss-Seidel on regularized Delassus matrix AR
- **CG** — Primal Polak-Ribiere conjugate gradient sharing `mj_sol_primal` with
  Newton, M^-1 preconditioner
- **Newton** — Primal solver with H^-1 preconditioner, analytical second-order
  derivatives, sparse LDL factorization

## Collision Detection

### Pipeline

MuJoCo's two-mechanism architecture:

**Mechanism 1 (automatic pipeline):**

| Phase | Method | Output |
|-------|--------|--------|
| Broad | MuJoCo's `mj_broadphase`: bodies swept and pruned, their geoms' bounding spheres projected on the rows of `mju_eig3`'s matrix of the geoms' positions' covariance, the bounds cast to `f32` | Candidate pairs |
| Mid | MuJoCo's `mj_collideTree`: two bodies' bounding-volume hierarchies descended together, the geom pairs whose bounding spheres pass and whose boxes overlap | Geom pairs |
| Filter | Body-pair excludes, explicit pair-set suppression, same-body, parent-child; then a user's contact filter where one is set, else the contype/conaffinity bitmasks; then the bounding-sphere filter | Filtered pairs |
| Narrow | Per-pair geometry tests | Contact points |

**Mechanism 2 (explicit `<pair>` pipeline):**

Explicit `<pair>` entries bypass all kinematic and bitmask filters. They go
through a bounding-sphere distance cull and narrow-phase, then
`apply_pair_overrides` applies per-pair condim/friction/solref/solimp.

### Narrow Phase Dispatch

Each pair but a signed distance field's goes to the function MuJoCo's collision table gives it. The
primitive pairs (sphere-sphere, sphere-capsule, capsule-capsule, sphere-box,
capsule-box, box-box, sphere-cylinder) and the plane pairs have functions of
their own. An ellipsoid or a mesh against a sphere, capsule,
ellipsoid, cylinder, box or mesh, and a cylinder against a capsule, cylinder
or box, collide through MuJoCo's native convex collision (`mjc_Convex`: GJK,
EPA and its multi-contact; `collision/mj_ccd.rs`). A mesh collides as the
convex hull of its vertices; it and an ellipsoid against a plane, through
MuJoCo's `mjc_PlaneConvex` (`collision/mj_ccd.rs`). A height field against a
convex geom, through MuJoCo's `mjc_ConvexHField` (`collision/mj_ccd.rs`: each
triangular prism of its grid under the geom through `mjc_ccd`). SDFs have their
own routes.

### Supported Geometry Types

| Type | `GeomType` | Notes |
|------|------------|-------|
| Sphere | `Sphere` | Analytical collisions; `mjc_Convex` with an ellipsoid or mesh |
| Box | `Box` | MuJoCo's `mjc_BoxBox` for box-box; `mjc_Convex` with an ellipsoid, cylinder or mesh |
| Capsule | `Capsule` | Analytical line-line distance; `mjc_Convex` with an ellipsoid, cylinder or mesh |
| Cylinder | `Cylinder` | `mjc_Convex`, but with a sphere or plane |
| Ellipsoid | `Ellipsoid` | `mjc_Convex`; with a plane, `mjc_PlaneConvex` |
| Plane | `Plane` | Infinite half-space (ground) |
| Mesh | `Mesh` | Its convex hull through `mjc_Convex`; with a plane, `mjc_PlaneConvex` |

sim-core also provides collision primitives usable outside the pipeline:

| Shape | Description |
|-------|-------------|
| `CollisionShape::HeightField` | Terrain (2D height grid) |
| `CollisionShape::Sdf` | Signed distance field queries |
| `CollisionShape::TriangleMesh` | Non-convex triangle soup |
| `CollisionShape::ConvexMesh` | GJK/EPA-based convex hull |

Supporting modules: `mid_phase.rs` (BVH construction and traversal),
`collision/mj_ccd.rs` (MuJoCo's native convex collision), `gjk_epa.rs`
(sim-core's GJK/EPA, for flex vertices), `mesh.rs`
(triangle tests), `heightfield.rs`, `sdf.rs`, `raycast.rs`.

## Crate Reference

### sim-types

Foundation types with no physics logic. Minimal dependencies: nalgebra.

`BodyId`, `Pose`.

### sim-core

The physics engine. Depends on sim-types. Organized as a module
tree mirroring MuJoCo's pipeline stages (see directory listing above). Key
modules:

- `types/` — `Model` (configuration), `Data` (state and computed values), enums, contact types, keyframes, flags, callbacks
- `dynamics/` — CRBA, RNE, sparse LDL factorization, spatial algebra
- `forward/` — Pipeline orchestration (`step`, `forward`), per-stage functions (position, velocity, passive, actuation, acceleration, muscle/hill/fiber)
- `constraint/` — Unified constraint assembly (contact + equality sub-modules) + solver dispatch (PGS, CG, Newton, Noslip, QCQP)
- `integrate/` — Euler, implicit, RK4 integration
- `island/` — Constraint island discovery (DFS flood-fill) + sleep/wake state machine
- `collision/` — Broad + narrow phase collision pipeline, flex collision (a body, a flex and a flex against itself)
- `sensor/` — Position/velocity/acceleration sensor stages, geom distance, post-processing
- `tendon/` — Fixed-path and spatial-path tendon kinematics
- `derivatives/` — Simulation transition derivatives (FD, analytical qDeriv, hybrid FD+analytical, SO(3) Jacobians)
- `jacobian/` — Jacobian computation, position differentiation/integration
- `sdf/` — Signed distance fields (primitives, operations, interpolation)
- `energy.rs` — Potential and kinetic energy queries
- `collision_shape.rs` — `CollisionShape` enum, `Aabb`
- `convex_hull.rs` — Convex hull computation
- `mid_phase.rs` — BVH tree (median-split construction, traversal, ray queries)
- `gjk_epa.rs` — GJK/EPA for convex shapes
- `mesh.rs` — Triangle mesh collision functions
- `heightfield.rs` — Terrain collision
- `raycast.rs` — Ray-shape intersection
- `inverse.rs` — Inverse dynamics
- `plugin.rs` — Plugin trait + registry (actuator, sensor, passive, SDF)
- `batch.rs` — `BatchSim`: N independent `Data` environments sharing one `Arc<Model>`, parallel stepping via rayon (`parallel` feature)

### Contact Types (in sim-core)

`ContactPoint`, `ContactManifold`, and `ContactForce` live in
`sim-core/src/contact.rs`. These represent collision geometry output
(position, normal, penetration, body pair) and resulting forces.
The MuJoCo pipeline uses unified PGS/CG/Newton solvers in `constraint/solver/`
with variable condim (1/3/4/6) and elliptic friction cones.

### Flex (Deformable) Bodies

Deformable bodies are unified into the rigid pipeline as flex bodies (matching
MuJoCo's flex architecture). No separate crate — flex code is distributed
across the sim-core module tree (`dynamics/flex.rs`, `forward/passive.rs`,
`forward/position.rs`, `collision/flex_rigid.rs`, `collision/flex_flex.rs`, `integrate/euler.rs`)
and the sim-mjcf `builder/flex.rs` module.

| Dimension | Use Cases | MJCF Element |
|-----------|-----------|--------------|
| 1D | Ropes, cables | `<flex dim="1">`, `<flexcomp dim="1">` |
| 2D (shell) | Membranes, cloth, shells | `<flex dim="2">`, `<flexcomp dim="2">` |
| 3D (solid) | Tetrahedral volumetric meshes | `<flex dim="3">`, `<flexcomp dim="3">` |

**Architecture:** A flex vertex's DOFs are its body's: a `<flex>`'s vertex
bodies are declared bodies, wherever they sit in the tree; a body-level
`<flexcomp>`'s take its place among its holding body's children, as MuJoCo's.
Edge constraints enter the unified Jacobian as a flex equality's
rows (`EqualityType::Flex`, one per non-rigid edge).
Bending acts as passive spring-damper forces in `mj_fwd_passive()` (matching
MuJoCo `engine_passive.c`). Flex-rigid contacts are regular `Contact` entries
(discriminated by `flex_vertex: Option<usize>`).

**Key pipeline functions:** `collide_body_flex()` (a body's geoms against a flex's elements, `collision/flex_rigid.rs`).
Flex vertices are bodies with slide joints, so the rigid CRBA, kinematics and
integration handle them (`MUJOCO_GAP_ANALYSIS.md`, §27F).

**Material model:** Young's modulus, Poisson's ratio, thickness, damping.
Bending stiffness derived from material (Kirchhoff-Love) for a dim-2 flex
under `elastic2d` bend; a membrane (`stretch` or `both` with a Young's
modulus and a positive thickness) and a dim-3 flex's Young's modulus are
refused (registry `D-FLEX-MEMBRANE`, `D-FLEX-TET-ELASTICITY`). Pinned vertices
have `invmass = 0`.

**Parsed from MJCF:** `<flex>` (MuJoCo's form: its vertices are the bodies it
names, each jointless or with three slides along x, y and z) and a
`<flexcomp>` in a body, a frame or the world body, made as MuJoCo's
`mjCFlexcomp::Make` makes it, of every type MuJoCo 3.5.0 has but `mesh` and
`gmsh` (refused), the forms sim-core does not run refused as
`builder/flexcomp.rs`'s module doc lists them; one in `<deformable>` is
refused, as MuJoCo's schema refuses it.

See [future_work_6b](./todo/future_work_6b_precursor_to_7.md) for the full
specification. The previous `sim-deformable` crate (XPBD solver) has been
deleted — useful code migrated to `builder/flex.rs`. The bending and
elasticity models are being refactored into trait boundaries — see
[TRAIT_ARCHITECTURE.md](./TRAIT_ARCHITECTURE.md) for the vision.

### sim-mjcf

MuJoCo XML format parser. The former monolith (`model_builder.rs`, 10,184
lines) has been decomposed into ~20 modules under `builder/`:

```
sim-mjcf/src/builder/
├── mod.rs          # ModelBuilder struct, top-level build orchestration
├── build.rs        # build_model() — final assembly and validation
├── init.rs         # ModelBuilder initialization and reset
├── body.rs         # Body processing (kinematic tree, parent links)
├── joint.rs        # Joint processing (hinge, slide, ball, free)
├── geom.rs         # Geom processing (collision geometry)
├── frame.rs        # Frame processing (pose composition, childclass)
├── actuator.rs     # Actuator expansion (8 shortcut types → general)
├── sensor.rs       # Sensor wiring (32 pipeline sensor types)
├── tendon.rs       # Tendon processing (fixed + spatial)
├── flex.rs         # Flex processing (vertex bodies, edges, hinges, volumes)
├── flexcomp.rs     # <flexcomp>, made as MuJoCo's mjCFlexcomp::Make makes it
├── mass.rs         # Mass computation + post-processing
├── mesh.rs         # Mesh asset processing
├── png.rs          # A PNG's header and image (a height field's, a texture's)
├── asset.rs        # Asset path resolution and reading (mesh, height field, skin and texture files)
├── skin.rs         # A skin and its .skn file, as mjCSkin::Compile and LoadSKN read them
├── texture.rs      # A texture and its files, as mjCTexture::Compile reads them
├── discard.rs      # discardvisual, after every element is built and checked
├── fuse.rs         # fusestatic, as MuJoCo's FuseStatic, after every body is built
├── select.rs       # every body, geom and site array taken in a new order
├── contact.rs      # Contact pair/exclude processing
├── equality.rs     # Equality constraint processing
├── composite.rs    # Composite body expansion (cable)
├── fluid.rs        # Fluid model parameters
└── orientation.rs  # Orientation/quaternion utilities
```

Supports: bodies, joints (hinge, slide, ball, free),
geoms (sphere, box, capsule, cylinder, ellipsoid, plane, mesh), actuators
(motor, position, velocity, general, muscle, cylinder, damper, adhesion),
contype/conaffinity contact bitmasks, `<contact>` `<pair>`/`<exclude>` elements
(two-mechanism collision architecture with per-pair parameter overrides),
default class inheritance with full Option<T> defaults system (`DefaultResolver`
with four-stage pipeline: types → parser → merge → apply; 91+ defaultable
fields across its element kinds), `childclass` attribute (body/frame recursive
propagation with undefined-class validation), `<frame>` element (pose
composition, childclass inheritance, recursive nesting),
`<include>` file support, `<compiler>` element, `<composite>` procedural body
generation (cable type; grid/rope/cloth/loop/particle deprecated per MuJoCo 3.4.0),
plugin/extension system (`<extension>`/`<plugin>` parsing + trait dispatch), and MJB binary format.
`<include>` resolves file references as a pre-parse XML expansion step with
recursive nested includes, duplicate file detection, and path resolution
relative to the main model file. Works inside any MJCF section (`<worldbody>`,
`<asset>`, `<actuator>`, `<default>`, etc.); duplicate top-level sections are
merged. `<compiler>` controls angle units (`angle`), Euler sequence
(`eulerseq`), asset path resolution (`meshdir`/`texturedir`/`assetdir`),
automatic limit inference (`autolimits`), inertia computation
(`inertiafromgeom`), mass post-processing (`boundmass`/`boundinertia`,
`balanceinertia`, `settotalmass`), and model simplification (`strippath`,
`discardvisual`, `fusestatic`).
`<tendon>` and `<sensor>` elements are parsed and wired into the pipeline
(fixed and spatial tendons fully supported, including sphere/cylinder wrapping,
sidesite disambiguation, `wrap_inside` inverse wrapping, and pulley divisors;
all 32 pipeline sensor types functional and wired from MJCF via
`process_sensors()` in `builder/sensor.rs`). The model builder expands all 8 actuator
shortcut types to their general gain/bias/dynamics representation (matching
MuJoCo's `user_api.cc`), populating `actuator_gaintype`, `actuator_biastype`,
`actuator_gainprm`, `actuator_biasprm`, and `actuator_dynprm` per actuator.
`<general>` actuators support explicit `gaintype`, `biastype`, `dyntype`,
`gainprm`, `biasprm`, `dynprm` attributes with default class inheritance.
Muscle parameters are parsed and transferred; `compute_actuator_params()`
resolves `acc0`, and `Model::set_length_range` the length range, which the
loader calls last, as MuJoCo's compiler computes it after `mj_setConst`; a
negative `F0` stays in the model and is resolved at each call (`muscle_f0`).
A `<flex>` is parsed by `parse_flex()` (`parser/deformable.rs`) and a
`<flexcomp>` by `parse_flexcomp()` (`parser/flexcomp.rs`), made into bodies and
a flex by `builder/flexcomp.rs`; `process_flex_bodies()` in `builder/flex.rs`
computes edge/hinge topology, bending stiffness from material properties, and
element rest volumes.

### sim-urdf

URDF robot description parser. Converts URDF → MJCF via sim-mjcf. Supports:
links with mass, joints (fixed, revolute, continuous, prismatic, floating,
planar as MuJoCo's importer builds it: two slides and a hinge, and spherical,
which URDF's specification does not define, as a ball joint), geometry (box,
sphere, cylinder, capsule, mesh), dynamics, limits; read as MuJoCo 3.5.0's URDF
importer reads it (`sim/L0/urdf/src/parser.rs`), but for the differences
registered in `sim/L0/tests/assets/census/divergences.tsv` (`D-URDF-*`, and the
number and XML rows it shares with sim-mjcf).

### sim-gpu (GPU Acceleration)

The `sim-gpu` crate was removed in workspace trim (2026-03-19), then
re-introduced via PR #143 with the GPU physics pipeline scaffold
(Sessions 1–6: FK / CRBA / RNE / smooth / integrate / constraint /
collision orchestrator). One subsystem: the **physics pipeline** — a
full GPU-resident rigid-body physics step (including SDF narrowphase
collision) per `GPU_PHYSICS_PIPELINE_SPEC.md`. (An earlier standalone
"CPU sim + GPU collision offload" hybrid was removed once the
architecture settled on pure-CPU-or-pure-GPU.) Owns its own
`wgpu::Device` separate from any rendering Device to avoid Bevy
contention. No autograd surface, no chassis dependency — orthogonal to
the future `sim_ml_chassis::gpu` autograd substrate (Phase E) and the
future `sim_soft::gpu` soft-body kernels (Phase E). See `sim/L0/gpu/`
for current state.

### sim-bevy (Layer 1)

Bevy visualization layer for physics debugging:

| Component | Description |
|-----------|-------------|
| `SimViewerPlugin` | Main plugin — orbit camera, lighting, mesh generation |
| `ModelDataPlugin` | Syncs `Model`/`Data` into Bevy ECS |
| `BodyEntityMap` | Bidirectional physics-body ↔ Bevy-entity mapping |
| `CachedContacts` | Last frame's contacts for debug rendering |
| `ViewerConfig` | Toggle visibility of contacts, forces, axes, etc. |

**Coordinate system:** sim-core uses Z-up (robotics), Bevy uses Y-up (graphics).
Conversions centralized in `convert.rs`: `(x, y, z)_physics → (x, z, y)_bevy`.

Debug gizmos: contact points, contact normals, muscle/tendon paths, sensor
readings. All toggleable via `ViewerConfig`. Force vectors and joint axes are
declared in `ViewerConfig` but not yet implemented (no drawing systems).

## Sleeping / Body Deactivation

Tree-based sleeping system matching MuJoCo's deactivation model. Stationary
bodies are detected, grouped into islands, and excluded from computation.

### Architecture

Bodies are organized into **kinematic trees**: a body welded to the world is
static and in no tree; each other body belongs to the tree of its moving root.
Trees are the unit of sleep: all DOFs in a tree sleep or wake together. Trees
are grouped into **constraint islands** each pass from the constraint rows (the
trees a row reaches are joined). An island sleeps when all its trees are ready,
and a tree wakes with its whole cycle. `MUJOCO_REFERENCE.md` (Sleeping) has the
detail.

### Sleep Policy

Per-tree policy resolved at model build time:

| Policy | Source | Behavior |
|--------|--------|----------|
| `AutoNever` | Compiler: MuJoCo's automatic rules | Never sleeps |
| `AutoAllowed` | Compiler: MuJoCo's automatic rules | May sleep |
| `Never` | MJCF: `sleep="never"` | User override: never sleeps |
| `Allowed` | MJCF: `sleep="allowed"` | User override: may sleep |
| `Init` | MJCF: `sleep="init"` | Starts asleep; a model where it cannot sleep is refused |

Enabled via `<option><flag sleep="enable"/>` (maps to `ENABLE_SLEEP` bit).

### Sleep State Machine

Each tree tracks a countdown timer (`tree_asleep`):

1. **Awake** (`tree_asleep < 0`): each step a tree that can sleep (its
   policy allows it, no applied force, `dof_length[d] * |qvel[d]|` below
   `sleep_tolerance` for every DOF) counts toward `-1`; one that cannot starts
   over at `-(1 + MIN_AWAKE)`.
2. **Transition** (`tree_asleep == -1`): in the advance, an island whose
   trees are all ready sleeps; their velocities and accelerations are zeroed
   and the forward pass runs again from the velocity stage.
3. **Asleep** (`tree_asleep >= 0`): the island's trees form a cycle; the
   pipeline skips them until one wakes.

### Wake Detection

Sleeping bodies are woken by:
- **User input**: any bit of `xfrc_applied`, `qfrc_applied` or `qvel` set
- **Contact**: a contact with an awake tree (the woken trees take its countdown)
- **Tendon**: a tendon over two trees at its limit, one tree awake
- **Equality**: an active connect, weld or joint equality to an awake tree
- **qpos change**: a pose the kinematics finds changed

Wake propagates to all trees in the same constraint island.

### Pipeline Skip Logic

When sleep is enabled, pipeline stages skip sleeping bodies/DOFs:
- FK: poses frozen (not recomputed)
- Collision: a pair skipped when both bodies sleep, or one sleeps and the
  other is static
- Velocity kinematics: sleeping DOFs skipped
- Tendons: a tendon over one sleeping tree, or two both asleep, has length and
  Jacobian 0, no rows
- Transmission: a sleeping actuator keeps its length, its moment row 0
- Passive forces: sleeping joints and bodies skipped; a tendon skipped when
  asleep, or static while a tree sleeps
- Position/velocity integration: sleeping joints skipped
- Actuation: a sleeping actuator acts with no force and keeps its `act_dot`
- Sensors: a sleeping sensor keeps its value

### Performance Optimizations (Phase C)

Three optimizations reduce work proportional to the awake fraction:

1. **Awake-index iteration**: `body_awake_ind`, `dof_awake_ind`,
   `parent_awake_ind` arrays enable O(awake) loops instead of O(total)
   with per-body branch skipping.
2. **Selective CRBA + partial factor**: `mj_crba` skips sleeping
   subtrees in composite-inertia accumulation, and `mj_factor_m`
   factors only the awake rows. Sleeping DOFs retain their
   last-awake `qM`/`qLD` values (tree independence guarantees no
   cross-contamination).

### MJCF Configuration

```xml
<option sleep_tolerance="1e-4">
  <flag sleep="enable"/>
</option>
<body name="box" sleep="allowed">
  ...
</body>
```

### Tests

Integration tests in `sleeping.rs` cover all three phases:
Phase A (per-tree sleeping), Phase B (island discovery + cross-tree coupling),
Phase C (selective CRBA, partial LDL, awake-index iteration). Newton and CG
solve each island apart, unless noslip is on or under implicitspringdamper;
PGS and noslip solve every row at once.

## Design Principles

### Contact Solver

The pipeline supports three constraint solvers selectable via `model.solver_type`.
All solvers share the rows `assemble_unified_constraints()` makes in the position
stage, a unified constraint Jacobian for ALL constraint types (equality, friction
loss, limits, contacts, flex edge); `efc_b` is made when the solve starts. There is
no separate contact-only assembly path.

- **PGS** — MuJoCo's `mj_solPGS`, operation for operation, on the rows'
  inverse inertia `efc_AR` (made by the position stage, `mj_projectConstraint`;
  by the constraint stage under the implicit spring-damper integrator, over
  `M_impl`, and after an inverse pass, which makes none),
  an elliptic contact's rows as one block with MuJoCo's QCQP; warmstarted as
  MuJoCo's `warmstart` (the forces at `qacc_warmstart`, kept unless their dual
  cost is positive) and ended by `dualFinish`.
  First-order, so under-converged at the default 100 iterations on
  stiff/weakly-coupled DOFs.
- **CG** and **Newton** (Newton the default, as MuJoCo's) — MuJoCo's primal
  solver `mj_solPrimal`, ported operation for operation
  (`constraint/solver/primal.rs`): CG preconditioned by M^-1 with Polak-Ribière
  directions, Newton by the Hessian, factored and updated row by row as
  MuJoCo's: densely below MuJoCo's sparse size (`Model::is_sparse`:
  `jacobian="sparse"`, or 60 dofs under the default), as its sparse L'L at it
  (`constraint/solver/sparse.rs`). With islands enabled
  each island is solved apart, unless noslip is on or under
  implicitspringdamper. Their iterate is the acceleration; neither
  falls back to another solver.

**Variable Contact Dimensions (condim):**
- condim 1: Normal force only (frictionless contact)
- condim 3: Normal + 2D tangential (sliding friction)
- condim 4: condim 3 + torsional friction (spinning resistance via `apply_contact_torque()`)
- condim 6: condim 4 + rolling friction (full MuJoCo model)

Each contact stores `Contact.dim` and `Contact.mu: [f64; 5]` (sliding1, sliding2, torsional,
rolling1, rolling2). The `efc_offsets` array tracks each contact's starting row in the
variable-size constraint system.

**Elliptic Friction Cones:**
Projection uses a two-step physically-correct algorithm: (1) enforce unilateral constraint
lambda_n >= 0 (else release contact), (2) scale friction components to cone boundary if
`||(lambda_i/mu_i)|| > lambda_n`. This handles anisotropic friction (different coefficients
per direction).

Contact geometry types (`ContactPoint`, etc.) are in `sim-core/src/contact.rs`.

Solver selection: `<option solver="CG"/>` in MJCF or `model.solver_type = SolverType::CG`.

### Determinism

All solvers use a fixed iteration cap (`solver_iterations`, default 100) with an
early-exit tolerance. Same inputs produce same outputs. Fixed computational cost is
essential for RL training.

### Layer 0 (No Bevy)

All `sim-*` crates in `L0/` have zero Bevy dependencies. They run in headless
training loops, deploy to hardware, and integrate with other engines. `sim-bevy`
is Layer 1 only.

## Feature Flags

| Flag | Crates | Description |
|------|--------|-------------|
| `parallel` | sim-core | Rayon-based parallelization for `BatchSim::step_all()` CPU forward pass. Sequential fallback when disabled. See [future_work_3 #9](./todo/future_work_3.md) |
| `serde` | Most crates | Serialization support |
| `mjb` | sim-mjcf | Binary MuJoCo format |

## References

- [MuJoCo Documentation](https://mujoco.readthedocs.io/en/stable/modeling.html#contact)
- [MuJoCo Technical Notes](https://mujoco.readthedocs.io/en/stable/computation.html)
- Todorov, E. (2014). "Convex and analytically-invertible dynamics with contacts and constraints"
- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms*. Springer.
- Bridson, R. et al. (2003). "Simulation of Clothing with Folds and Wrinkles" (dihedral bending gradient)
- Hill, A.V. (1938). "The heat of shortening and the dynamic constants of muscle"
